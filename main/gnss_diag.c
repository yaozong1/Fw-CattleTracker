#include "gnss_diag.h"

#if CT_GNSS_DIAG

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <stdarg.h>

#include "esp_log.h"
#include "esp_partition.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/usb_serial_jtag.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_system.h"
#include "esp_timer.h"

#include "gnss_module.h"
#include "mqtt_module.h"
#include "battery_module.h"
#include "gpio_module.h"
#include "device_id.h"
#include "ct_config.h"
#include "ct_proto.h"

static const char *TAG = "DIAG";

/* ======================= Flash 布局（分区 diaglog，见 partitions.csv） =======================
 *   0x0000  diag_hdr_t      开始时写
 *   0x0200  diag_sum_t      结束时写（没有 = 诊断没正常结束：复位 / 掉电）
 *   0x1000  记录流          类型字节开头，0xFF = 结束
 *             1 = 历元（GGA，每秒）  diag_epoch_t
 *             2 = 逐星（GSV/GSA）    diag_sathdr_t + n × diag_sat_t
 * 只追加，不改写；新一次诊断开始时整个分区擦掉。
 * ============================================================================================ */

#define DIAG_PART_LABEL  "diaglog"
#define DIAG_HDR_MAGIC   0x47445443u   /* "CTDG" */
#define DIAG_SUM_MAGIC   0x53445443u   /* "CTDS" */
#define DIAG_FMT         2          /* 2 = 历元记录加了 EPE（2026-12-01） */
#define OFF_HDR          0x0000
#define OFF_SUM          0x0200
#define OFF_REC          0x1000

#define REC_EPOCH 1
#define REC_SATS  2

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint16_t fmt;
    uint16_t minutes;
    uint32_t ver;
    uint32_t boot;
    int64_t  start_utc;       /* unix 秒，0 = 开始时还没校过时 */
    uint16_t modem_on_s;      /* 第几秒给 EG800 上电，0xFFFF = 全程断电 */
    uint16_t sat_every_s;
    char     fw[16];
    char     id[24];
} diag_hdr_t;

typedef struct __attribute__((packed)) {
    uint8_t  type;            /* REC_EPOCH */
    uint8_t  fixq;
    uint8_t  sats;
    uint8_t  flags;           /* b0 有坐标 b1 海拔有效 b2 EG800 开着 b3 RMC=A b4 满足上报质量门槛 */
    uint16_t t_s;             /* 距 GNSS 复位的秒数 */
    uint16_t hdop_c;          /* HDOP × 100 */
    uint8_t  pdop_d;          /* PDOP × 10（封顶 255） */
    uint8_t  vdop_d;          /* VDOP × 10 */
    uint16_t spd_d;           /* km/h × 10 */
    int32_t  lat_e7;
    int32_t  lon_e7;
    int16_t  alt_d;           /* 米 × 10 */
    uint32_t utc_cs;          /* GGA 时间 hhmmss × 100 + 百分秒 */
    uint16_t epe_h_d;         /* 模组估计水平误差 × 10（米），0xFFFF = 没有 */
    uint16_t epe_v_d;         /* 模组估计垂直误差 × 10（米），0xFFFF = 没有 */
    uint8_t  _pad[2];
} diag_epoch_t;               /* 32 B */

typedef struct __attribute__((packed)) {
    uint8_t  type;            /* REC_SATS */
    uint8_t  n;
    uint16_t t_s;
} diag_sathdr_t;

typedef struct __attribute__((packed)) {
    uint8_t sys;
    uint8_t prn;
    int8_t  elev;             /* -1 = 没给 */
    uint8_t az2;              /* 方位 / 2，0xFF = 没给 */
    uint8_t cn0;
    uint8_t used;
} diag_sat_t;                 /* 6 B */

enum { END_OK = 0, END_LOW_BAT = 1, END_FLASH_FULL = 2, END_NO_GNSS = 3 };

typedef struct __attribute__((packed)) {
    uint32_t magic;
    uint8_t  end;             /* END_* */
    uint8_t  sats_view[7];    /* 每个星座最多同时看到（C/N0>0）几颗，[0] 不用 */
    uint32_t n_epoch;
    uint32_t n_satrec;
    uint32_t bytes;
    uint16_t dur_s;           /* 实际记录时长 */
    uint16_t ttff_ds;         /* 首次定位（fixq>0）× 10 秒，0xFFFF = 没定到 */
    uint16_t snap_s;          /* 第一次满足「连续 3 秒合格」= 平时会上报的那一点，0xFFFF = 没有 */
    uint16_t snap_err_dm;     /* 那一点离参考位置多少（× 10 m） */
    uint16_t err60_dm;        /* 第 60 s 的点离参考位置 */
    uint16_t err300_dm;       /* 第 300 s 的点离参考位置 */
    uint16_t cep50_dm;        /* 参考窗口内一半的点在多少米以内 */
    uint16_t alt_span_dm;     /* 参考窗口内海拔最高 - 最低 */
    uint16_t ref_n;           /* 参考窗口里的点数 */
    int32_t  ref_lat_e7;      /* 参考位置 = 断电段最后 5 分钟的中位数 */
    int32_t  ref_lon_e7;
    uint16_t cn0_off_d;       /* 最强 4 颗 C/N0 的平均 × 10：EG800 断电时 */
    uint16_t cn0_on_d;        /* 同上：EG800 开着时（0 = 没有这一段） */
    uint16_t used_avg_d;      /* GGA 卫星数平均 × 10 */
    uint32_t bad_cs;          /* 诊断期间校验和错误被丢掉的 NMEA 句数 */
    /* ---- fmt 2：EPE（模组自己估计的水平误差），和上面同一时刻的真实偏差对照 ---- */
    uint16_t snap_epe_dm;     /* 平时上报那一点的 EPE × 10，0xFFFF = 没有 */
    uint16_t epe60_dm;        /* 第 60 s */
    uint16_t epe300_dm;       /* 第 300 s */
    uint16_t epe_ref_dm;      /* 参考窗口内 EPE 中位数 */
    uint32_t n_epe;           /* 带 EPE 的历元数 */
} diag_sum_t;

static const esp_partition_t *s_part;

static const esp_partition_t *part(void)
{
    if (!s_part) {
        s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, DIAG_PART_LABEL);
    }
    return s_part;
}

/* ======================= 运行状态 ======================= */

static volatile bool s_active;          /* 诊断进行中（status 用） */
static uint32_t      s_act_ver;
static uint16_t      s_act_min;

static volatile bool s_modem_on;
static volatile bool s_stop;
static SemaphoreHandle_t s_done;

/* ---- 记录写入：攒满 256 B 写一页。页写入 <1 ms，GNSS UART 的硬件 FIFO 顶得住 ---- */
static uint8_t  s_pg[256];
static size_t   s_pg_len;
static uint32_t s_off;
static bool     s_full;

static void rec_flush(void)
{
    if (!s_pg_len || s_full) return;
    if (s_off + s_pg_len > part()->size) { s_full = true; return; }
    esp_partition_write(part(), s_off, s_pg, s_pg_len);
    s_off += s_pg_len;
    s_pg_len = 0;
}

static void rec_add(const void *p, size_t n)
{
    const uint8_t *b = p;
    while (n && !s_full) {
        size_t k = sizeof(s_pg) - s_pg_len;
        if (k > n) k = n;
        memcpy(s_pg + s_pg_len, b, k);
        s_pg_len += k; b += k; n -= k;
        if (s_pg_len == sizeof(s_pg)) {
            if (s_off + sizeof(s_pg) > part()->size) { s_full = true; break; }
            esp_partition_write(part(), s_off, s_pg, sizeof(s_pg));
            s_off += sizeof(s_pg);
            s_pg_len = 0;
        }
    }
}

/* ======================= 几何 ======================= */

static double dist_m(int32_t la1, int32_t lo1, int32_t la2, int32_t lo2)
{
    double lat = (la1 / 1e7) * M_PI / 180.0;
    double dn = (la1 - la2) / 1e7 * 111320.0;
    double de = (lo1 - lo2) / 1e7 * 111320.0 * cos(lat);
    return sqrt(dn * dn + de * de);
}

static int cmp_i32(const void *a, const void *b)
{
    int32_t x = *(const int32_t *)a, y = *(const int32_t *)b;
    return (x > y) - (x < y);
}
static int cmp_f(const void *a, const void *b)
{
    float x = *(const float *)a, y = *(const float *)b;
    return (x > y) - (x < y);
}

static uint16_t dm16(double m)
{
    double v = m * 10.0 + 0.5;
    return v > 65534 ? 65534 : (uint16_t)v;
}

static uint16_t epe16(float m)
{
    return m < 0.0f ? 0xFFFF : dm16(m);
}

/* ======================= 记录任务 ======================= */

#define WIN_MAX 320                       /* 参考窗口 5 分钟，每秒一点 */

typedef struct {
    uint32_t total_s;
    uint32_t modem_on_s;                  /* UINT32_MAX = 全程断电 */
    TickType_t t0;
} rec_arg_t;

static diag_sum_t s_sum;
static int32_t    s_win_lat[WIN_MAX], s_win_lon[WIN_MAX];
static float      s_win_alt[WIN_MAX];
static float      s_win_epe[WIN_MAX];
static int        s_win_epe_n;
static int        s_win_n;
static int32_t    s_at60_lat, s_at60_lon, s_at300_lat, s_at300_lon;
static bool       s_at60, s_at300;
static int32_t    s_snap_lat, s_snap_lon;
static float      s_snap_epe, s_at60_epe, s_at300_epe;

static bool epoch_good(const gnss_gga_epoch_t *e)
{
    return e->has_pos && e->fixq >= 1 && e->fixq != 6 &&
           e->sats >= CT_FIX_MIN_SATS && e->hdop > 0.0f && e->hdop <= CT_FIX_MAX_HDOP &&
           gnss_rmc_valid && gnss_rmc_mode != 'E' && gnss_rmc_mode != 'N';
}

static void rec_task(void *pv)
{
    const rec_arg_t *a = pv;
    const uint32_t win_end = (a->modem_on_s == UINT32_MAX) ? a->total_s : a->modem_on_s;
    const uint32_t win_beg = win_end > 300 ? win_end - 300 : 0;

    uint32_t last_seq = 0, last_gsv = 0, next_sat_ms = 0, next_bat_ms = 60000;
    int good_streak = 0;
    bool gsv_kick = false;
    double cn0_sum[2] = {0}, used_sum = 0;
    uint32_t cn0_cnt[2] = {0};
    uint32_t bad_cs0 = gnss_bad_cs;
    static gnss_sat_t sats[GNSS_MAX_SATS];
    static uint8_t buf[sizeof(diag_sathdr_t) + GNSS_MAX_SATS * sizeof(diag_sat_t)];

    s_sum.ttff_ds = s_sum.snap_s = 0xFFFF;

    while (!s_stop && !s_full) {
        uint32_t t_ms = (uint32_t)((xTaskGetTickCount() - a->t0) * portTICK_PERIOD_MS);
        if (t_ms >= a->total_s * 1000U) break;
        uint16_t t_s = (uint16_t)(t_ms / 1000U);

        /* ---- 历元：每句新 GGA 记一条 ---- */
        gnss_gga_epoch_t e;
        if (gnss_get_gga_epoch(&e) && e.seq != last_seq) {
            last_seq = e.seq;
            bool good = epoch_good(&e);
            diag_epoch_t r = {0};
            r.type   = REC_EPOCH;
            r.fixq   = (uint8_t)e.fixq;
            r.sats   = (uint8_t)e.sats;
            r.flags  = (e.has_pos ? 1 : 0) | (e.alt_valid ? 2 : 0) | (s_modem_on ? 4 : 0) |
                       (gnss_rmc_valid ? 8 : 0) | (good ? 16 : 0);
            r.t_s    = t_s;
            r.hdop_c = (uint16_t)fminf(e.hdop * 100.0f + 0.5f, 65535.0f);
            r.pdop_d = (uint8_t)fminf(gnss_pdop * 10.0f + 0.5f, 255.0f);
            r.vdop_d = (uint8_t)fminf(gnss_vdop * 10.0f + 0.5f, 255.0f);
            r.spd_d  = (uint16_t)fmin(gnss_last_location.spd_kn * 18.52 + 0.5, 65535.0);
            r.lat_e7 = (int32_t)lround(e.lat_deg * 1e7);
            r.lon_e7 = (int32_t)lround(e.lon_deg * 1e7);
            r.alt_d  = (int16_t)fmaxf(fminf(e.alt_m * 10.0f, 32767.0f), -32768.0f);
            double tu = atof(e.time_utc);
            r.utc_cs = (uint32_t)lround(tu * 100.0);
            r.epe_h_d = epe16(e.epe_h);
            r.epe_v_d = epe16(e.epe_v);
            rec_add(&r, sizeof(r));
            s_sum.n_epoch++;
            if (e.epe_h >= 0.0f) s_sum.n_epe++;

            bool pos = e.has_pos && e.fixq > 0;
            if (pos) {
                used_sum += e.sats;
                if (s_sum.ttff_ds == 0xFFFF) s_sum.ttff_ds = (uint16_t)(t_ms / 100U);
                if (!s_at60 && t_s >= 60)   { s_at60 = true;  s_at60_lat = r.lat_e7;  s_at60_lon = r.lon_e7;  s_at60_epe = e.epe_h; }
                if (!s_at300 && t_s >= 300) { s_at300 = true; s_at300_lat = r.lat_e7; s_at300_lon = r.lon_e7; s_at300_epe = e.epe_h; }
                if (t_s >= win_beg && t_s < win_end && s_win_n < WIN_MAX) {
                    s_win_lat[s_win_n] = r.lat_e7;
                    s_win_lon[s_win_n] = r.lon_e7;
                    s_win_alt[s_win_n] = e.alt_m;
                    s_win_n++;
                    if (e.epe_h >= 0.0f) s_win_epe[s_win_epe_n++] = e.epe_h;
                }
            }
            good_streak = good ? good_streak + 1 : 0;
            if (good_streak >= CT_FIX_STABLE_S && s_sum.snap_s == 0xFFFF) {
                s_sum.snap_s = t_s;
                s_snap_lat = r.lat_e7;
                s_snap_lon = r.lon_e7;
                s_snap_epe = e.epe_h;
                ESP_LOGI(TAG, "第 %u s：平时会在这一刻上报（连续 %d s 合格），EPE %.1f m",
                         t_s, CT_FIX_STABLE_S, (double)e.epe_h);
            }
        }

        /* ---- 逐星：每 CT_DIAG_SAT_EVERY_S 秒 ---- */
        if (t_ms >= next_sat_ms) {
            next_sat_ms += CT_DIAG_SAT_EVERY_S * 1000U;
            uint32_t gseq = 0;
            int n = gnss_get_sats(sats, GNSS_MAX_SATS, &gseq);
            if (gseq == 0 && t_ms > 5000 && !gsv_kick) {
                /* 模组默认可能不输出 GSV：PAIR062,<类型 3 = GSV>,<每 1 个定位周期> */
                gsv_kick = true;
                ESP_LOGW(TAG, "5 s 没收到 GSV，发 $PQTMCFGMSGRATE,W,GSV,1 打开");
                gnss_send_nmea_cs("PQTMCFGMSGRATE,W,GSV,1");
            }
            if (gseq != 0 && gseq != last_gsv) {
                last_gsv = gseq;
                diag_sathdr_t *h = (diag_sathdr_t *)buf;
                diag_sat_t *d = (diag_sat_t *)(buf + sizeof(*h));
                uint8_t top[4] = {0};
                uint8_t per_sys[7] = {0};
                for (int i = 0; i < n; ++i) {
                    d[i].sys  = sats[i].sys;
                    d[i].prn  = sats[i].prn;
                    d[i].elev = sats[i].elev;
                    d[i].az2  = sats[i].az == 0xFFFF ? 0xFF : (uint8_t)(sats[i].az / 2);
                    d[i].cn0  = sats[i].cn0;
                    d[i].used = sats[i].used ? 1 : 0;
                    uint8_t c = sats[i].cn0;
                    if (c > 0 && sats[i].sys < 7) per_sys[sats[i].sys]++;
                    for (int k = 0; k < 4; ++k) {          /* 最强 4 颗 */
                        if (c > top[k]) { uint8_t t = top[k]; top[k] = c; c = t; }
                    }
                }
                h->type = REC_SATS;
                h->n    = (uint8_t)n;
                h->t_s  = t_s;
                rec_add(buf, sizeof(*h) + (size_t)n * sizeof(diag_sat_t));
                s_sum.n_satrec++;
                for (int k = 1; k < 7; ++k) {
                    if (per_sys[k] > s_sum.sats_view[k]) s_sum.sats_view[k] = per_sys[k];
                }
                int nt = 0; double st = 0;
                for (int k = 0; k < 4; ++k) if (top[k]) { st += top[k]; nt++; }
                if (nt == 4) {
                    int seg = s_modem_on ? 1 : 0;
                    cn0_sum[seg] += st / 4.0;
                    cn0_cnt[seg]++;
                }
            }
        }

        /* ---- 电池：EG800 断电时才判（开着时发射电流会把电压拉低，读数不准） ---- */
        if (t_ms >= next_bat_ms) {
            next_bat_ms += 60000;
            if (!s_modem_on) {
                float v = read_battery_voltage();
                if (v > 0.5f && v < CT_DIAG_VBAT_MIN) {
                    ESP_LOGW(TAG, "电池 %.2f V < %.2f V，提前结束诊断", v, (double)CT_DIAG_VBAT_MIN);
                    s_sum.end = END_LOW_BAT;
                    break;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    rec_flush();
    if (s_full && s_sum.end == END_OK) s_sum.end = END_FLASH_FULL;
    if (s_sum.n_epoch == 0 && s_sum.end == END_OK) s_sum.end = END_NO_GNSS;

    /* ---- 汇总 ---- */
    s_sum.magic   = DIAG_SUM_MAGIC;
    s_sum.dur_s   = (uint16_t)(((xTaskGetTickCount() - a->t0) * portTICK_PERIOD_MS) / 1000U);
    s_sum.bytes   = s_off - OFF_REC;
    s_sum.bad_cs  = gnss_bad_cs - bad_cs0;
    s_sum.used_avg_d = s_sum.n_epoch ? (uint16_t)(used_sum / s_sum.n_epoch * 10.0 + 0.5) : 0;
    s_sum.cn0_off_d  = cn0_cnt[0] ? (uint16_t)(cn0_sum[0] / cn0_cnt[0] * 10.0 + 0.5) : 0;
    s_sum.cn0_on_d   = cn0_cnt[1] ? (uint16_t)(cn0_sum[1] / cn0_cnt[1] * 10.0 + 0.5) : 0;
    s_sum.ref_n      = (uint16_t)s_win_n;
    if (s_win_n > 0) {
        static int32_t tmp[WIN_MAX];
        static float   dd[WIN_MAX];
        memcpy(tmp, s_win_lat, s_win_n * sizeof(int32_t));
        qsort(tmp, s_win_n, sizeof(int32_t), cmp_i32);
        s_sum.ref_lat_e7 = tmp[s_win_n / 2];
        memcpy(tmp, s_win_lon, s_win_n * sizeof(int32_t));
        qsort(tmp, s_win_n, sizeof(int32_t), cmp_i32);
        s_sum.ref_lon_e7 = tmp[s_win_n / 2];
        float amin = s_win_alt[0], amax = s_win_alt[0];
        for (int i = 0; i < s_win_n; ++i) {
            dd[i] = (float)dist_m(s_win_lat[i], s_win_lon[i], s_sum.ref_lat_e7, s_sum.ref_lon_e7);
            if (s_win_alt[i] < amin) amin = s_win_alt[i];
            if (s_win_alt[i] > amax) amax = s_win_alt[i];
        }
        qsort(dd, s_win_n, sizeof(float), cmp_f);
        s_sum.cep50_dm    = dm16(dd[s_win_n / 2]);
        s_sum.alt_span_dm = dm16(amax - amin);
        s_sum.snap_err_dm = s_sum.snap_s == 0xFFFF ? 0xFFFF :
                            dm16(dist_m(s_snap_lat, s_snap_lon, s_sum.ref_lat_e7, s_sum.ref_lon_e7));
        s_sum.err60_dm    = s_at60  ? dm16(dist_m(s_at60_lat, s_at60_lon, s_sum.ref_lat_e7, s_sum.ref_lon_e7)) : 0xFFFF;
        s_sum.err300_dm   = s_at300 ? dm16(dist_m(s_at300_lat, s_at300_lon, s_sum.ref_lat_e7, s_sum.ref_lon_e7)) : 0xFFFF;
        if (s_win_epe_n > 0) {
            qsort(s_win_epe, s_win_epe_n, sizeof(float), cmp_f);
            s_sum.epe_ref_dm = dm16(s_win_epe[s_win_epe_n / 2]);
        } else {
            s_sum.epe_ref_dm = 0xFFFF;
        }
    } else {
        s_sum.snap_err_dm = s_sum.err60_dm = s_sum.err300_dm = s_sum.cep50_dm = s_sum.alt_span_dm = 0xFFFF;
        s_sum.epe_ref_dm = 0xFFFF;
    }
    s_sum.snap_epe_dm = s_sum.snap_s == 0xFFFF ? 0xFFFF : epe16(s_snap_epe);
    s_sum.epe60_dm    = s_at60  ? epe16(s_at60_epe)  : 0xFFFF;
    s_sum.epe300_dm   = s_at300 ? epe16(s_at300_epe) : 0xFFFF;
    esp_partition_write(part(), OFF_SUM, &s_sum, sizeof(s_sum));

    ESP_LOGW(TAG, "记录结束：%lu 条历元、%lu 条逐星，%lu B；首次定位 %.1f s；"
                  "平时上报点(第 %u s)偏 %.1f m；参考窗口 %u 点 CEP50 %.1f m、海拔跨度 %.1f m；"
                  "最强 4 颗 C/N0 断电 %.1f / 开机 %.1f dB-Hz",
             (unsigned long)s_sum.n_epoch, (unsigned long)s_sum.n_satrec, (unsigned long)s_sum.bytes,
             s_sum.ttff_ds == 0xFFFF ? -1.0 : s_sum.ttff_ds / 10.0, s_sum.snap_s,
             s_sum.snap_err_dm == 0xFFFF ? -1.0 : s_sum.snap_err_dm / 10.0,
             s_sum.ref_n, s_sum.cep50_dm == 0xFFFF ? -1.0 : s_sum.cep50_dm / 10.0,
             s_sum.alt_span_dm == 0xFFFF ? -1.0 : s_sum.alt_span_dm / 10.0,
             s_sum.cn0_off_d / 10.0, s_sum.cn0_on_d / 10.0);
    ESP_LOGW(TAG, "EPE（模组自估水平误差）：上报点 %.1f m / 60 s %.1f m / 300 s %.1f m / 参考窗口中位 %.1f m（%lu 条带 EPE）",
             s_sum.snap_epe_dm == 0xFFFF ? -1.0 : s_sum.snap_epe_dm / 10.0,
             s_sum.epe60_dm == 0xFFFF ? -1.0 : s_sum.epe60_dm / 10.0,
             s_sum.epe300_dm == 0xFFFF ? -1.0 : s_sum.epe300_dm / 10.0,
             s_sum.epe_ref_dm == 0xFFFF ? -1.0 : s_sum.epe_ref_dm / 10.0,
             (unsigned long)s_sum.n_epe);

    xSemaphoreGive(s_done);
    vTaskDelete(NULL);
}

/* ======================= 主流程 ======================= */

void gnss_diag_run(uint32_t ver, uint16_t minutes)
{
    ESP_LOGW(TAG, "===== GNSS 诊断 v%lu 开始：%u 分钟 =====", (unsigned long)ver, minutes);
    ct_diag_mark_started(ver);          /* 先记下：中途复位也不会再跑一遍 */
    if (!part()) {
        ESP_LOGE(TAG, "找不到 Flash 分区 %s —— 需要用新的分区表有线烧录一次", DIAG_PART_LABEL);
        ct_publish_status();
        return;
    }

    s_active  = true;
    s_act_ver = ver;
    s_act_min = minutes;
    ct_publish_status();                /* 后台马上看到「诊断中」 */

    /* ---- EG800 断电：前段只有 GNSS 在工作 ---- */
    s_modem_on = false;
    modem_power_down_full();

    /* ---- 擦分区、写头 ---- */
    ESP_LOGI(TAG, "擦除 %s（%lu KB）...", DIAG_PART_LABEL, (unsigned long)(part()->size / 1024));
    esp_partition_erase_range(part(), 0, part()->size);
    const uint32_t total_s    = (uint32_t)minutes * 60U;
    const uint32_t modem_on_s = (minutes > CT_DIAG_MODEM_LAST_MIN)
                                ? (uint32_t)(minutes - CT_DIAG_MODEM_LAST_MIN) * 60U : UINT32_MAX;
    diag_hdr_t h = {0};
    h.magic       = DIAG_HDR_MAGIC;
    h.fmt         = DIAG_FMT;
    h.minutes     = minutes;
    h.ver         = ver;
    h.boot        = devid_boot_count();
    h.start_utc   = (int64_t)ct_time_now(NULL);
    h.modem_on_s  = modem_on_s == UINT32_MAX ? 0xFFFF : (uint16_t)modem_on_s;
    h.sat_every_s = CT_DIAG_SAT_EVERY_S;
    snprintf(h.fw, sizeof(h.fw), "%s", CT_FW_VERSION);
    snprintf(h.id, sizeof(h.id), "%s", devid_get());
    esp_partition_write(part(), OFF_HDR, &h, sizeof(h));

    memset(&s_sum, 0, sizeof(s_sum));
    s_win_n = 0;
    s_win_epe_n = 0;
    s_snap_epe = s_at60_epe = s_at300_epe = -1.0f;
    s_at60 = s_at300 = false;
    s_pg_len = 0;
    s_off = OFF_REC;
    s_full = false;
    s_stop = false;

    /* ---- GNSS：RESET_N 唤醒（和平时每次醒来一样），之后一直开着 ---- */
    gnss_enable(true);
    gnss_reset_release();
    gnss_wake_from_standby2();
    gnss_last_location.valid = false;
    gnss_reset_state_for_ttff();

    static rec_arg_t arg;
    arg.total_s    = total_s;
    arg.modem_on_s = modem_on_s;
    arg.t0         = xTaskGetTickCount();
    if (!s_done) s_done = xSemaphoreCreateBinary();
    xSemaphoreTake(s_done, 0);
    xTaskCreate(rec_task, "diag_rec", 5120, &arg, 8, NULL);
    ESP_LOGW(TAG, "开始记录：每秒一条历元，每 %d s 一次逐星；%s",
             CT_DIAG_SAT_EVERY_S,
             modem_on_s == UINT32_MAX ? "EG800 全程断电" : "最后几分钟 EG800 上电注网");

    /* ---- 时间线：到点给 EG800 上电注网；等记录任务结束 ---- */
    uint32_t last_log_min = 0;
    while (xSemaphoreTake(s_done, pdMS_TO_TICKS(1000)) != pdTRUE) {
        uint32_t t = (uint32_t)((xTaskGetTickCount() - arg.t0) * portTICK_PERIOD_MS / 1000U);
        if (!s_modem_on && t >= modem_on_s) {
            ESP_LOGW(TAG, "第 %lu s：EG800 上电注网（看 LTE 对 GNSS 的影响）", (unsigned long)t);
            s_modem_on = true;
            modem_power_cycle();
            if (!mqtt_init_network()) ESP_LOGW(TAG, "EG800 注网失败（不影响记录）");
        }
        if (t / 60U != last_log_min) {
            last_log_min = t / 60U;
            gnss_gga_epoch_t e;
            if (gnss_get_gga_epoch(&e)) {
                ESP_LOGI(TAG, "%lu/%u min：fixq %d  卫星 %d  HDOP %.1f  %.6f, %.6f",
                         (unsigned long)last_log_min, minutes, e.fixq, e.sats, (double)e.hdop,
                         e.lat_deg, e.lon_deg);
            }
        }
        if (t > total_s + 120U) {        /* 记录任务卡住的兜底 */
            ESP_LOGE(TAG, "记录任务超时没结束，强制停止");
            s_stop = true;
        }
    }

    /* ---- 结束：发带汇总的 status ---- */
    s_active = false;
    if (!modem_is_powered()) modem_power_cycle();
    ct_publish_status();
    ESP_LOGW(TAG, "===== GNSS 诊断 v%lu 结束，回到正常循环 =====", (unsigned long)ver);
}

/* ======================= status ======================= */

static bool read_hdr_sum(diag_hdr_t *h, diag_sum_t *s, bool *has_sum)
{
    if (!part()) return false;
    if (esp_partition_read(part(), OFF_HDR, h, sizeof(*h)) != ESP_OK || h->magic != DIAG_HDR_MAGIC) return false;
    *has_sum = esp_partition_read(part(), OFF_SUM, s, sizeof(*s)) == ESP_OK && s->magic == DIAG_SUM_MAGIC;
    return true;
}

static void add_m(cJSON *o, const char *k, uint16_t dm)
{
    if (dm == 0xFFFF) cJSON_AddNullToObject(o, k);
    else              cJSON_AddNumberToObject(o, k, dm / 10.0);
}

static const char *end_str(uint8_t e)
{
    switch (e) {
        case END_OK:         return "ok";
        case END_LOW_BAT:    return "low_battery";
        case END_FLASH_FULL: return "flash_full";
        case END_NO_GNSS:    return "no_gnss";
        default:             return "?";
    }
}

void gnss_diag_add_status(cJSON *o)
{
    if (!part()) {
        /* 收到过诊断命令但固件里没有分区（没用新分区表烧录）：一直报出来，免得以为在跑 */
        if (ct_diag_ver()) {
            cJSON *d = cJSON_AddObjectToObject(o, "diag");
            cJSON_AddStringToObject(d, "state", "error");
            cJSON_AddNumberToObject(d, "ver", ct_diag_ver());
            cJSON_AddStringToObject(d, "error", "no diaglog partition: reflash with partitions.csv");
        }
        return;
    }
    if (s_active) {
        cJSON *d = cJSON_AddObjectToObject(o, "diag");
        cJSON_AddStringToObject(d, "state", "running");
        cJSON_AddNumberToObject(d, "ver", s_act_ver);
        cJSON_AddNumberToObject(d, "min", s_act_min);
        time_t t = ct_time_now(NULL);
        if (t > 0) cJSON_AddNumberToObject(d, "start", (double)t);
        return;
    }
    diag_hdr_t h;
    diag_sum_t s;
    bool has_sum = false;
    if (!read_hdr_sum(&h, &s, &has_sum)) return;

    cJSON *d = cJSON_AddObjectToObject(o, "diag");
    cJSON_AddStringToObject(d, "state", has_sum ? "done" : "incomplete");   /* incomplete = 中途复位 / 掉电 */
    cJSON_AddNumberToObject(d, "ver", h.ver);
    cJSON_AddNumberToObject(d, "min", h.minutes);
    if (h.start_utc > 0) cJSON_AddNumberToObject(d, "start", (double)h.start_utc);
    if (!has_sum) return;

    cJSON_AddStringToObject(d, "end", end_str(s.end));
    cJSON_AddNumberToObject(d, "dur_s", s.dur_s);
    cJSON_AddNumberToObject(d, "n_epoch", s.n_epoch);
    if (s.ttff_ds == 0xFFFF) cJSON_AddNullToObject(d, "ttff_s");
    else                     cJSON_AddNumberToObject(d, "ttff_s", s.ttff_ds / 10.0);
    if (s.snap_s == 0xFFFF)  cJSON_AddNullToObject(d, "snap_s");
    else                     cJSON_AddNumberToObject(d, "snap_s", s.snap_s);
    add_m(d, "snap_err_m", s.snap_err_dm);
    add_m(d, "err_60s_m", s.err60_dm);
    add_m(d, "err_300s_m", s.err300_dm);
    add_m(d, "cep50_m", s.cep50_dm);
    add_m(d, "alt_span_m", s.alt_span_dm);
    cJSON_AddNumberToObject(d, "ref_n", s.ref_n);
    if (s.ref_n) {
        cJSON_AddNumberToObject(d, "ref_lat", round(s.ref_lat_e7 / 10.0) / 1e6);
        cJSON_AddNumberToObject(d, "ref_lng", round(s.ref_lon_e7 / 10.0) / 1e6);
    }
    cJSON_AddNumberToObject(d, "cn0_top4_off", s.cn0_off_d / 10.0);
    if (s.cn0_on_d) cJSON_AddNumberToObject(d, "cn0_top4_on", s.cn0_on_d / 10.0);
    cJSON_AddNumberToObject(d, "sats_avg", s.used_avg_d / 10.0);
    cJSON *v = cJSON_AddObjectToObject(d, "sats_view");
    static const char *names[7] = { NULL, "gps", "glo", "gal", "bds", "qzss", "navic" };
    for (int k = 1; k < 7; ++k) if (s.sats_view[k]) cJSON_AddNumberToObject(v, names[k], s.sats_view[k]);
    if (s.bad_cs) cJSON_AddNumberToObject(d, "bad_nmea", s.bad_cs);
    if (h.fmt >= 2) {
        add_m(d, "snap_epe_m", s.snap_epe_dm);
        add_m(d, "epe_60s_m", s.epe60_dm);
        add_m(d, "epe_300s_m", s.epe300_dm);
        add_m(d, "epe_ref_m", s.epe_ref_dm);
        cJSON_AddNumberToObject(d, "n_epe", s.n_epe);
    }
}

/* ======================= USB 导出窗口 ======================= */

static bool s_usb_dead;

static void uw(const char *s)
{
    size_t n = strlen(s), off = 0;
    int stall = 0;
    while (off < n && !s_usb_dead) {
        int w = usb_serial_jtag_write_bytes(s + off, n - off, pdMS_TO_TICKS(100));
        if (w > 0) { off += (size_t)w; stall = 0; }
        else if (++stall > 20) s_usb_dead = true;      /* 2 s 写不出去：电脑那边没在读 */
    }
}

static void uwf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void uwf(const char *fmt, ...)
{
    char b[200];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(b, sizeof(b), fmt, ap);
    va_end(ap);
    uw(b);
}

static const char *sys_name(uint8_t s)
{
    static const char *n[7] = { "?", "GPS", "GLO", "GAL", "BDS", "QZSS", "NAVIC" };
    return s < 7 ? n[s] : "?";
}

/* 遍历记录流。emit = false 只计数 */
static void walk(bool emit, uint32_t *n_ep, uint32_t *n_sr, uint32_t *bytes)
{
    uint32_t off = OFF_REC, ne = 0, ns = 0;
    const uint32_t size = part()->size;
    static uint8_t b[sizeof(diag_sathdr_t) + 255 * sizeof(diag_sat_t)];
    /* fmt 1（0.4.2）的历元记录是 28 B、没有 EPE；fmt 2 是 32 B */
    diag_hdr_t hd;
    size_t ep_len = sizeof(diag_epoch_t);
    if (esp_partition_read(part(), OFF_HDR, &hd, sizeof(hd)) == ESP_OK && hd.magic == DIAG_HDR_MAGIC && hd.fmt < 2) {
        ep_len = 28;
    }
    while (off < size && !s_usb_dead) {
        uint8_t type;
        if (esp_partition_read(part(), off, &type, 1) != ESP_OK) break;
        if (type == REC_EPOCH) {
            if (off + ep_len > size) break;
            diag_epoch_t r;
            memset(&r, 0xFF, sizeof(r));
            esp_partition_read(part(), off, &r, ep_len);
            off += ep_len;
            ne++;
            if (emit) {
                uint32_t hh = r.utc_cs / 1000000U, mm = (r.utc_cs / 10000U) % 100U,
                         ss = (r.utc_cs / 100U) % 100U, cs = r.utc_cs % 100U;
                char eh[12] = "", ev[12] = "";
                if (r.epe_h_d != 0xFFFF) snprintf(eh, sizeof(eh), "%.1f", r.epe_h_d / 10.0);
                if (r.epe_v_d != 0xFFFF) snprintf(ev, sizeof(ev), "%.1f", r.epe_v_d / 10.0);
                uwf("E,%u,%02lu:%02lu:%02lu.%02lu,%u,%u,%.2f,%.1f,%.1f,%.7f,%.7f,%.1f,%.1f,%d,%d,%d,%s,%s\r\n",
                    r.t_s, (unsigned long)hh, (unsigned long)mm, (unsigned long)ss, (unsigned long)cs,
                    r.fixq, r.sats, r.hdop_c / 100.0, r.pdop_d / 10.0, r.vdop_d / 10.0,
                    r.lat_e7 / 1e7, r.lon_e7 / 1e7, r.alt_d / 10.0, r.spd_d / 10.0,
                    (r.flags & 4) ? 1 : 0, (r.flags & 8) ? 1 : 0, (r.flags & 16) ? 1 : 0, eh, ev);
            }
        } else if (type == REC_SATS) {
            diag_sathdr_t h;
            if (off + sizeof(h) > size) break;
            esp_partition_read(part(), off, &h, sizeof(h));
            size_t len = sizeof(h) + (size_t)h.n * sizeof(diag_sat_t);
            if (off + len > size) break;
            esp_partition_read(part(), off, b, len);
            off += len;
            ns++;
            if (emit) {
                const diag_sat_t *d = (const diag_sat_t *)(b + sizeof(h));
                for (int i = 0; i < h.n; ++i) {
                    uwf("S,%u,%s,%u,%d,%d,%u,%u\r\n", h.t_s, sys_name(d[i].sys), d[i].prn, d[i].elev,
                        d[i].az2 == 0xFF ? -1 : d[i].az2 * 2, d[i].cn0, d[i].used);
                }
            }
        } else {
            break;                       /* 0xFF = 到头 */
        }
        if (emit && ((ne + ns) % 64) == 0) vTaskDelay(1);
    }
    if (n_ep) *n_ep = ne;
    if (n_sr) *n_sr = ns;
    if (bytes) *bytes = off - OFF_REC;
}

static void print_info(bool as_comment)
{
    const char *p = as_comment ? "# " : "";
    diag_hdr_t h;
    diag_sum_t s;
    bool has_sum = false;
    if (!part()) { uwf("%s没有 diaglog 分区：要用新分区表有线烧录一次\r\n", p); return; }
    if (!read_hdr_sum(&h, &s, &has_sum)) { uwf("%s没有诊断记录\r\n", p); return; }
    uint32_t ne = 0, ns = 0, by = 0;
    walk(false, &ne, &ns, &by);
    uwf("%s设备 %s  固件 %s  boot %lu  诊断 v%lu  %u 分钟  开始 UTC %lld\r\n", p, h.id, h.fw,
        (unsigned long)h.boot, (unsigned long)h.ver, h.minutes, (long long)h.start_utc);
    if (h.modem_on_s == 0xFFFF) uwf("%sEG800 全程断电", p);
    else                        uwf("%sEG800 第 %u s 上电", p, h.modem_on_s);
    uwf("  逐星间隔 %u s  记录 %lu 条历元 / %lu 条逐星 / %lu B\r\n", h.sat_every_s,
        (unsigned long)ne, (unsigned long)ns, (unsigned long)by);
    if (!has_sum) { uwf("%s没有汇总：诊断没正常结束（复位 / 掉电）\r\n", p); return; }
    uwf("%s结束 %s  时长 %u s  首次定位 %.1f s  平时上报点 第 %u s 偏 %.1f m\r\n", p, end_str(s.end),
        s.dur_s, s.ttff_ds == 0xFFFF ? -1.0 : s.ttff_ds / 10.0, s.snap_s,
        s.snap_err_dm == 0xFFFF ? -1.0 : s.snap_err_dm / 10.0);
    uwf("%s第 60 s 偏 %.1f m  第 300 s 偏 %.1f m  参考窗口 %u 点 CEP50 %.1f m  海拔跨度 %.1f m\r\n", p,
        s.err60_dm == 0xFFFF ? -1.0 : s.err60_dm / 10.0, s.err300_dm == 0xFFFF ? -1.0 : s.err300_dm / 10.0,
        s.ref_n, s.cep50_dm == 0xFFFF ? -1.0 : s.cep50_dm / 10.0,
        s.alt_span_dm == 0xFFFF ? -1.0 : s.alt_span_dm / 10.0);
    uwf("%s参考位置 %.7f, %.7f  最强 4 颗 C/N0：断电 %.1f / 开机 %.1f dB-Hz  平均卫星 %.1f  丢弃 NMEA %lu\r\n", p,
        s.ref_lat_e7 / 1e7, s.ref_lon_e7 / 1e7, s.cn0_off_d / 10.0, s.cn0_on_d / 10.0,
        s.used_avg_d / 10.0, (unsigned long)s.bad_cs);
    uwf("%s最多同时看到：GPS %u  GLO %u  GAL %u  BDS %u  QZSS %u\r\n", p,
        s.sats_view[1], s.sats_view[2], s.sats_view[3], s.sats_view[4], s.sats_view[5]);
    if (h.fmt >= 2) {
        uwf("%sEPE（模组自估水平误差）：上报点 %.1f m  60 s %.1f m  300 s %.1f m  参考窗口中位 %.1f m  带 EPE 的历元 %lu\r\n", p,
            s.snap_epe_dm == 0xFFFF ? -1.0 : s.snap_epe_dm / 10.0, s.epe60_dm == 0xFFFF ? -1.0 : s.epe60_dm / 10.0,
            s.epe300_dm == 0xFFFF ? -1.0 : s.epe300_dm / 10.0, s.epe_ref_dm == 0xFFFF ? -1.0 : s.epe_ref_dm / 10.0,
            (unsigned long)s.n_epe);
    }
}

static void do_dump(void)
{
    uw("# ===== CT GNSS DIAG BEGIN =====\r\n");
    print_info(true);
    uw("# E,t_s,utc,fixq,sats,hdop,pdop,vdop,lat,lng,alt_m,spd_kmh,modem_on,rmc_a,good,epe_h,epe_v\r\n");
    uw("# S,t_s,sys,prn,elev,az,cn0,used\r\n");
    walk(true, NULL, NULL, NULL);
    uw("# ===== CT GNSS DIAG END =====\r\n");
}

/* ======================= GNSS 透传（P2 USB <-> LC760Z UART2） =======================
 * CT-DIAG 窗口里输入 gnss 进入。电脑上可以用 tools/gnss_console.py 或移远 QGNSS 直接和模组对话。
 * 只有「上电 / 复位 + P2 接着电脑 + 15 s 内输入 gnss」才会进来；平时不会运行。
 * 进入后：
 *   - 关掉全部日志（不能混进透传的数据流）；
 *   - GNSS 上电，RESET_N 脉冲把它从 Backup 叫醒；EG800 保持断电；不睡眠；
 *   - 固件不解析 GNSS 数据，原样双向转发（二进制命令也可以）；
 *   - CONN_LED 常亮表示在透传。
 * 电脑发 ESC ESC "CTRST" CR（7 字节）→ 固件给 RESET_N 一个 120 ms 低脉冲：把模组从 Backup 叫醒，
 * 和项圈平时的唤醒方式一样（进 Backup 用的 CFG-SLEEP 电脑自己发）。这 7 字节照样转发给模组，模组当垃圾丢掉。
 * 退出：按复位。另外两道保护（防止忘了复位就放回去，一直不上报）：
 *   - USB 拔掉超过 CT_PASSTHRU_UNPLUG_S 秒 → 自动重启；
 *   - 电脑 CT_PASSTHRU_IDLE_MIN 分钟没发过任何东西、也没在读 → 自动重启。 */
#ifndef CT_PASSTHRU_UNPLUG_S
#define CT_PASSTHRU_UNPLUG_S 5
#endif
#ifndef CT_PASSTHRU_IDLE_MIN
#define CT_PASSTHRU_IDLE_MIN 30
#endif

static void gnss_passthrough(void)
{
    uw("\r\n===== GNSS 透传：P2 USB <-> LC760Z（115200 8N1）=====\r\n");
    uw("按复位退出。USB 拔掉 5 s 或 30 min 无收发会自动重启。日志已关闭。\r\n");
    vTaskDelay(pdMS_TO_TICKS(50));
    esp_log_level_set("*", ESP_LOG_NONE);

    modem_power_enable(false);
    gpio_set_level(LED_CONN_PIN, 1);

    uart_config_t c = {
        .baud_rate = GNSS_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_driver_install(GNSS_UART_NUM, 8192, 1024, 0, NULL, 0);
    uart_param_config(GNSS_UART_NUM, &c);
    uart_set_pin(GNSS_UART_NUM, GNSS_UART_TX, GNSS_UART_RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    /* 和 gnss_init() 一样：先写电平再切方向，不让 GNSS 掉一次电 */
    gnss_enable(true);
    gpio_set_direction(GNSS_EN_PIN, GPIO_MODE_OUTPUT);
    gnss_reset_release();
    gpio_set_direction(GNSS_RST_PIN, GPIO_MODE_OUTPUT);
    gnss_exit_backup_via_reset();          /* Backup 只能用 RESET_N 叫醒 */

    static const uint8_t ESC_RST[] = { 0x1B, 0x1B, 'C', 'T', 'R', 'S', 'T', '\r' };
    size_t esc_i = 0;
    static uint8_t buf[512];
    int64_t last_host = esp_timer_get_time();     /* 最近一次电脑发来数据 / 读走数据 */
    int64_t unplug_since = 0;
    while (1) {
        int64_t now = esp_timer_get_time();

        /* 电脑 -> GNSS */
        int n = usb_serial_jtag_read_bytes(buf, sizeof(buf), pdMS_TO_TICKS(5));
        if (n > 0) {
            uart_write_bytes(GNSS_UART_NUM, (const char *)buf, n);
            last_host = now;
            for (int i = 0; i < n; ++i) {
                esc_i = (buf[i] == ESC_RST[esc_i]) ? esc_i + 1 : (buf[i] == ESC_RST[0] ? 1 : 0);
                if (esc_i == sizeof(ESC_RST)) {
                    esc_i = 0;
                    gnss_reset_assert();               /* RESET_N 低 */
                    vTaskDelay(pdMS_TO_TICKS(120));    /* >= 100 ms，和 gnss_exit_backup_via_reset 一样 */
                    gnss_reset_release();
                }
            }
        }

        /* GNSS -> 电脑。电脑不读时 USB 发送缓冲会满：丢掉，不阻塞 */
        size_t avail = 0;
        uart_get_buffered_data_len(GNSS_UART_NUM, &avail);
        while (avail > 0) {
            int r = uart_read_bytes(GNSS_UART_NUM, buf, avail > sizeof(buf) ? sizeof(buf) : avail, 0);
            if (r <= 0) break;
            int w = usb_serial_jtag_write_bytes(buf, r, 0);
            if (w > 0) last_host = now;
            avail = (size_t)r < avail ? avail - (size_t)r : 0;
        }

        /* 保护 */
        if (!usb_serial_jtag_is_connected()) {
            if (!unplug_since) unplug_since = now;
            if (now - unplug_since > (int64_t)CT_PASSTHRU_UNPLUG_S * 1000000) esp_restart();
        } else {
            unplug_since = 0;
        }
        if (now - last_host > (int64_t)CT_PASSTHRU_IDLE_MIN * 60 * 1000000) esp_restart();

        vTaskDelay(1);                     /* 让出 CPU，IDLE 喂看门狗 */
    }
}

void gnss_diag_usb_window(uint32_t window_ms)
{
    if (window_ms == 0) return;
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.tx_buffer_size = 4096;
    cfg.rx_buffer_size = 256;
    if (usb_serial_jtag_driver_install(&cfg) != ESP_OK) {
        ESP_LOGW(TAG, "USB-Serial-JTAG 驱动装不上，跳过导出窗口");
        return;
    }
    /* 电脑那边枚举好、开始发 SOF 要一点时间 */
    bool conn = false;
    for (int i = 0; i < 15 && !(conn = usb_serial_jtag_is_connected()); ++i) vTaskDelay(pdMS_TO_TICKS(100));
    if (!conn) {
        usb_serial_jtag_driver_uninstall();
        return;
    }
    s_usb_dead = false;
    uwf("\r\n===== GNSS 诊断导出（USB）=====\r\n");
    print_info(false);
    uwf("%lu 秒内输入：info / dump（打印 CSV）/ erase（清空记录）/ gnss（GNSS 透传）/ go（继续启动）\r\nCT-DIAG> ",
        (unsigned long)(window_ms / 1000));

    char line[32];
    size_t len = 0;
    TickType_t t0 = xTaskGetTickCount();
    bool done = false;
    while (!done && !s_usb_dead && (xTaskGetTickCount() - t0) < pdMS_TO_TICKS(window_ms)) {
        uint8_t c;
        if (usb_serial_jtag_read_bytes(&c, 1, pdMS_TO_TICKS(50)) != 1) continue;
        if (c == '\r' || c == '\n') {
            if (len == 0) continue;
            line[len] = '\0';
            len = 0;
            uw("\r\n");
            if (strcmp(line, "info") == 0) {
                print_info(false);
            } else if (strcmp(line, "dump") == 0) {
                if (part()) do_dump(); else print_info(false);
            } else if (strcmp(line, "erase") == 0) {
                if (part()) {
                    uw("擦除中...\r\n");
                    esp_partition_erase_range(part(), 0, part()->size);
                    uw("已清空\r\n");
                }
            } else if (strcmp(line, "gnss") == 0) {
                gnss_passthrough();          /* 不返回：复位或保护触发重启 */
            } else if (strcmp(line, "go") == 0) {
                done = true;
                break;
            } else {
                uw("命令：info / dump / erase / gnss / go\r\n");
            }
            t0 = xTaskGetTickCount();     /* 有人在操作，窗口重新计时 */
            uw("CT-DIAG> ");
        } else if ((c == 0x08 || c == 0x7F) && len) {
            len--;
            uw("\b \b");
        } else if (c >= 0x20 && c < 0x7F && len < sizeof(line) - 1) {
            line[len++] = (char)c;
            char echo[2] = { (char)c, 0 };
            uw(echo);
        }
    }
    uw("\r\n（导出窗口结束，继续启动）\r\n");
    vTaskDelay(pdMS_TO_TICKS(100));
    usb_serial_jtag_driver_uninstall();
}

#endif /* CT_GNSS_DIAG */
