#include "ct_proto.h"

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <sys/time.h>

#include "esp_log.h"
#include "esp_attr.h"
#include "esp_system.h"
#include "cJSON.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "hardware_config.h"
#include "mqtt_config.h"
#include "mqtt_module.h"
#include "gnss_module.h"
#include "battery_module.h"
#include "device_id.h"
#include "ct_config.h"
#include "gnss_diag.h"
#include "fence_run.h"
#include "gpio_module.h"
#include "stim_run.h"
#if STIM_TEST
#include "stim_test.h"
#endif

static const char *TAG = "CT";

#define CT_TOPIC_ROOT "ct/v1"

/* ======================= 时间 ======================= */

typedef enum { TS_NONE = 0, TS_GNSS = 1, TS_NET = 2 } ts_src_t;

/* RTC 慢速内存：深睡不丢。冷启动时清零 */
RTC_DATA_ATTR static int64_t  s_clock_shift;    /* 累计校时跳变量（秒），ct_mono_s 扣掉它 */
RTC_DATA_ATTR static uint8_t  s_synced;         /* 系统时间校准过 */
RTC_DATA_ATTR static uint8_t  s_last_src;       /* 最近一次校时的来源 */
RTC_DATA_ATTR static uint32_t s_last_sync_mono; /* 最近一次校时的单调时刻 */

#define CT_TIME_MIN_YEAR 2024
#define CT_TIME_MAX_YEAR 2040

/* 本条上报的时间来源判定窗口：最近这么久之内校过时，算作"本轮"来源 */
#define CT_SYNC_FRESH_S 180

static void tz_utc_once(void)
{
    static bool done = false;
    if (!done) { setenv("TZ", "UTC0", 1); tzset(); done = true; }
}

uint32_t ct_mono_s(void)
{
    return (uint32_t)((int64_t)time(NULL) - s_clock_shift);
}

static void clock_set(time_t t, ts_src_t src)
{
    time_t before = time(NULL);
    struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
    settimeofday(&tv, NULL);
    s_clock_shift   += (int64_t)t - (int64_t)before;
    s_synced         = 1;
    s_last_src       = (uint8_t)src;
    s_last_sync_mono = ct_mono_s();
}

static time_t utc_from_fields(int y, int mo, int d, int h, int mi, int s)
{
    tz_utc_once();
    /* 年份只信 2024–2040：EG800 没收到 NITZ 时 AT+QLTS 会返回自己时钟的默认值
     * （实测 2070-01-01 起算），GNSS 没定到位时 RMC 也可能带默认日期。
     * 这些都必须拒绝，否则错误时钟会被 settimeofday 写进 RTC，深睡也一直带着。 */
    if (y < CT_TIME_MIN_YEAR || y > CT_TIME_MAX_YEAR) {
        ESP_LOGW(TAG, "拒绝不可信的时间 %04d-%02d-%02d %02d:%02d:%02d（年份不在 %d–%d）",
                 y, mo, d, h, mi, s, CT_TIME_MIN_YEAR, CT_TIME_MAX_YEAR);
        return 0;
    }
    if (mo < 1 || mo > 12 || d < 1 || d > 31 ||
        h < 0 || h > 23 || mi < 0 || mi > 59 || s < 0 || s > 60) {
        return 0;
    }
    struct tm tm = {0};
    tm.tm_year = y - 1900; tm.tm_mon = mo - 1; tm.tm_mday = d;
    tm.tm_hour = h; tm.tm_min = mi; tm.tm_sec = s;
    return mktime(&tm);          /* TZ=UTC，等同 timegm */
}

static int two(const char *p) { return (p[0] - '0') * 10 + (p[1] - '0'); }

bool ct_time_from_gnss(void)
{
    const char *t = gnss_last_location.time_utc;   /* hhmmss.sss */
    const char *d = gnss_last_location.date_utc;   /* ddmmyy */
    if (!gnss_last_location.valid || strlen(t) < 6 || strlen(d) != 6) return false;
    time_t u = utc_from_fields(2000 + two(d + 4), two(d + 2), two(d), two(t), two(t + 2), two(t + 4));
    if (u == 0) return false;
    clock_set(u, TS_GNSS);
    return true;
}

/* 模组网络时间：AT+QLTS=1 → +QLTS: "2026/11/20,09:30:00+32,0"（=1 时是 GMT）。
 * 运营商不下发 NITZ 时会是空的，那就算了。模组必须已注网。 */
static bool time_from_modem(void)
{
    char resp[160];
    send_at_command("AT+QLTS=1");
    int n = uart_read_response(resp, sizeof(resp), 1500);
    if (n <= 0) return false;
    const char *p = strstr(resp, "+QLTS: \"");
    if (!p) return false;
    int y, mo, d, h, mi, s;
    if (sscanf(p + 8, "%d/%d/%d,%d:%d:%d", &y, &mo, &d, &h, &mi, &s) != 6) return false;
    time_t u = utc_from_fields(y, mo, d, h, mi, s);
    if (u == 0) return false;
    clock_set(u, TS_NET);
    return true;
}

time_t ct_time_now(const char **src_out)
{
    const char *src = "none";
    time_t now = 0;
    if (s_synced) {
        now = time(NULL);
        if (ct_mono_s() - s_last_sync_mono <= CT_SYNC_FRESH_S) {
            src = (s_last_src == TS_GNSS) ? "gnss" : "net";
        } else {
            src = "rtc";
        }
    }
    if (src_out) *src_out = src;
    return now;
}

static bool time_is_fresh(void)
{
    return s_synced && (ct_mono_s() - s_last_sync_mono <= CT_SYNC_FRESH_S);
}

/* ======================= 序号 ======================= */

RTC_DATA_ATTR static uint32_t s_seq;
RTC_DATA_ATTR static uint32_t s_seq_boot;

static uint32_t next_seq(void)
{
    /* RTC 内存在软件复位时不清零，所以用 boot 计数判断"是不是新的一次上电" */
    if (s_seq_boot != devid_boot_count()) {
        s_seq_boot = devid_boot_count();
        s_seq = 0;
    }
    return ++s_seq;
}

/* ======================= 模组查询 ======================= */

/* AT+CSQ → +CSQ: <rssi>,<ber>；rssi 0..31 → -113..-51 dBm，99 = 未知 */
int modem_get_csq_dbm(int *raw_rssi)
{
    char resp[96];
    send_at_command("AT+CSQ");
    int n = uart_read_response(resp, sizeof(resp), 1000);
    if (raw_rssi) *raw_rssi = 99;
    if (n <= 0) return 0;
    const char *p = strstr(resp, "+CSQ: ");
    if (!p) return 0;
    int r = atoi(p + 6);
    if (raw_rssi) *raw_rssi = r;
    if (r < 0 || r > 31) return 0;
    return -113 + 2 * r;
}

static void modem_get_iccid(char *out, size_t out_sz)
{
    char resp[96];
    out[0] = '\0';
    send_at_command("AT+QCCID");
    int n = uart_read_response(resp, sizeof(resp), 1000);
    if (n <= 0) return;
    const char *p = strstr(resp, "+QCCID: ");
    if (!p) return;
    p += 8;
    size_t i = 0;
    while (i < out_sz - 1 && ((p[i] >= '0' && p[i] <= '9') || p[i] == 'F' || p[i] == 'f')) {
        out[i] = p[i];
        i++;
    }
    out[i] = '\0';
}

/* ======================= JSON ======================= */

const char *ct_reason_str(ct_reason_t r)
{
    switch (r) {
        case CT_REASON_BOOT:      return "boot";
        case CT_REASON_MOTION:    return "motion";
        case CT_REASON_HEARTBEAT: return "heartbeat";
        case CT_REASON_MANUAL:    return "manual";
        case CT_REASON_FENCE:     return "fence";
        case CT_REASON_ALARM:     return "alarm";
        case CT_REASON_STIM_TEST: return "stim_test";
        case CT_REASON_LOW_BAT:   return "low_bat";
        case CT_REASON_STIM:      return "stim";
        case CT_REASON_STIM_SUP:  return "stim_sup";
        case CT_REASON_ESCAPE:    return "escape";
        default:                  return "none";
    }
}

static const char *reset_str(void)
{
    switch (esp_reset_reason()) {
        case ESP_RST_POWERON:   return "poweron";
        case ESP_RST_DEEPSLEEP: return "deepsleep";
        case ESP_RST_SW:        return "sw";
        case ESP_RST_PANIC:     return "panic";
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:       return "wdt";
        case ESP_RST_BROWNOUT:  return "brownout";
        default:                return "other";
    }
}

/* cJSON 打印 double 时会退到 %.17g，先按精度四舍五入，输出才干净 */
static double rnd(double v, double scale) { return round(v * scale) / scale; }

static char *build_status(const char *iccid)
{
    const ct_cfg_t *c = ct_cfg();
    cJSON *o = cJSON_CreateObject();
    if (!o) return NULL;

    cJSON_AddNumberToObject(o, "ts", (double)ct_time_now(NULL));
    cJSON_AddStringToObject(o, "id", devid_get());
    cJSON_AddStringToObject(o, "imei", devid_imei());
    if (iccid && iccid[0]) cJSON_AddStringToObject(o, "iccid", iccid);
#if STIM_TEST
    cJSON_AddStringToObject(o, "fw", CT_FW_VERSION "+stimtest");   /* 一眼看出这台跑的是电击测试固件 */
#else
    cJSON_AddStringToObject(o, "fw", CT_FW_VERSION);
#endif
    cJSON_AddStringToObject(o, "hw", CT_HW_NAME);
    cJSON_AddNumberToObject(o, "boot", devid_boot_count());
    cJSON_AddStringToObject(o, "reset", reset_str());

    cJSON *a = cJSON_AddObjectToObject(o, "applied");
    cJSON_AddNumberToObject(a, "cfg_ver", c->ver);
    cJSON_AddNumberToObject(a, "stim_ver", ct_stim_ver());
    cJSON_AddNumberToObject(a, "all_stim_ver", ct_all_stim_ver());
    cJSON_AddNumberToObject(a, "fence_ver", ct_fence_ver());
    cJSON_AddNumberToObject(a, "all_fence_ver", ct_all_fence_ver());
    cJSON_AddNumberToObject(a, "diag_ver", ct_diag_ver());

    stim_run_add_status_json(o);   /* 0.8.0："stim": {en, all_en, 参数, day_n, dry} */

    cJSON *g = cJSON_AddObjectToObject(o, "cfg");
    cJSON_AddNumberToObject(g, "heartbeat_min", c->heartbeat_min);
    cJSON_AddNumberToObject(g, "motion_min_s", c->motion_min_s);
    cJSON_AddNumberToObject(g, "check_s", c->check_s);
    cJSON_AddNumberToObject(g, "fix_timeout_s", c->fix_timeout_s);
    cJSON_AddNumberToObject(g, "hb_fix_timeout_s", c->hb_fix_timeout_s);
    cJSON_AddNumberToObject(g, "motion_th_mg", c->motion_th_mg);

    const ct_dl_err_t *e = ct_last_err();
    if (e) {
        cJSON *er = cJSON_AddObjectToObject(o, "err");
        cJSON_AddStringToObject(er, "topic", e->topic);
        cJSON_AddNumberToObject(er, "ver", e->ver);
        cJSON_AddStringToObject(er, "reason", e->reason);
    } else {
        cJSON_AddNullToObject(o, "err");
    }

#if CT_GNSS_DIAG
    gnss_diag_add_status(o);                           /* "diag": 诊断进行中 / 最近一次的汇总 */
#endif
#if STIM_TEST
    stim_test_add_status(o);                           /* "stim_test": 电击测试累计 + 最近一轮（只有测试固件，跑过才有） */
#endif

    char *s = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    return s;
}

static char *build_telemetry(const ct_report_t *r, int rssi_dbm, uint32_t seq)
{
    cJSON *o = cJSON_CreateObject();
    if (!o) return NULL;

    const char *src = "none";
    time_t ts = ct_time_now(&src);
    cJSON_AddNumberToObject(o, "ts", (double)ts);
    cJSON_AddStringToObject(o, "ts_src", src);
    cJSON_AddNumberToObject(o, "boot", devid_boot_count());
    cJSON_AddNumberToObject(o, "seq", seq);
    cJSON_AddStringToObject(o, "reason", ct_reason_str(r->reason));

    if (r->fix_ok && r->fix.has_pos) {
        /* 坐标、海拔、HDOP、卫星数都取被接受的那一句 GGA（同一秒、配套）；
         * 速度、航向只有 RMC 有，取最近一句 RMC */
        cJSON *g = cJSON_AddObjectToObject(o, "gps");
        cJSON_AddNumberToObject(g, "lat", rnd(r->fix.lat_deg, 1e6));
        cJSON_AddNumberToObject(g, "lng", rnd(r->fix.lon_deg, 1e6));
        if (r->fix.alt_valid) cJSON_AddNumberToObject(g, "alt", rnd(r->fix.alt_m, 10));
        cJSON_AddNumberToObject(g, "spd_kmh", rnd(gnss_last_location.spd_kn * 1.852, 10));
        cJSON_AddNumberToObject(g, "hdg", (int)(gnss_last_location.crs_deg + 0.5));
        cJSON_AddNumberToObject(g, "hdop", rnd(r->fix.hdop, 10));
        cJSON_AddNumberToObject(g, "sats", r->fix.sats);
        if (r->fix.epe_h >= 0.0f) cJSON_AddNumberToObject(g, "epe", rnd(r->fix.epe_h, 10));     /* 模组自估水平误差（米） */
        if (r->fix.epe_v >= 0.0f) cJSON_AddNumberToObject(g, "epe_v", rnd(r->fix.epe_v, 10));
        if (r->ttff_s >= 0) cJSON_AddNumberToObject(g, "ttff_s", rnd(r->ttff_s, 10));
        if (r->fix_s >= 0)  cJSON_AddNumberToObject(g, "fix_s", rnd(r->fix_s, 10));
        if (r->ext)         cJSON_AddTrueToObject(g, "ext");
    } else {
        cJSON_AddNullToObject(o, "gps");
        if (r->gnss_tried) cJSON_AddTrueToObject(o, "fix_fail");
    }

    cJSON *b = cJSON_AddObjectToObject(o, "bat");
    chg_state_t cst = chg_det_state();
    int ma = -1;
#if CT_HW_REV >= 11
    if (cst == CHG_ST_CHARGING) ma = chg_current_ma();
#endif
    /* 充电中：bat.mv 和 SOC 都用扣掉 I × R 之后的电压（hardware_config.h VBAT_R_INT_MOHM）；
     * 原始读数另放 bat.mv_raw（只在充电中带） */
    float v_ocv = battery_ocv_from(r->vbat, ma);
    cJSON_AddNumberToObject(b, "mv", (int)(v_ocv * 1000.0f + 0.5f));
    if (ma > 0) cJSON_AddNumberToObject(b, "mv_raw", (int)(r->vbat * 1000.0f + 0.5f));
    cJSON_AddNumberToObject(b, "soc", estimate_soc_from_voltage(v_ocv));
    if (cst != CHG_ST_NA) {
        cJSON_AddBoolToObject(b, "chg", cst == CHG_ST_CHARGING);
#if CT_HW_REV >= 11
        /* V1.1：三态 + 充电电流（只在充电中带） */
        cJSON_AddStringToObject(b, "chg_st", chg_state_str(cst));
        if (ma >= 0) cJSON_AddNumberToObject(b, "ichg_ma", ma);
        if (ma >= 0) ESP_LOGI(TAG, "充电检测：%s，充电电流 %d mA，电压 %.3f V → 补偿后 %.3f V（R = %d mΩ）",
                              chg_state_str(cst), ma, (double)r->vbat, (double)v_ocv, VBAT_R_INT_MOHM);
        else         ESP_LOGI(TAG, "充电检测：%s", chg_state_str(cst));
#else
        ESP_LOGI(TAG, "充电检测：IO%d → %s", CHG_DET_PIN, cst == CHG_ST_CHARGING ? "正在充电" : "没在充电");
#endif
    }

    if (r->act_event) {
        cJSON *a = cJSON_AddObjectToObject(o, "act");
        cJSON_AddStringToObject(a, "event", r->act_event);
        cJSON_AddNumberToObject(a, "act_mg", r->act_mg);
        if (r->still_min >= 0) cJSON_AddNumberToObject(a, "still_min", r->still_min);
    }

    if (rssi_dbm < 0) {
        cJSON *n = cJSON_AddObjectToObject(o, "net");
        cJSON_AddNumberToObject(n, "rssi", rssi_dbm);
    }

    /* 实际生效的许可 = 本机开关 AND 全群总闸。本版围栏只报警，许可不会引发任何动作 */
    cJSON_AddBoolToObject(o, "stim", ct_stim_effective());

    fence_run_add_json(o);    /* "fence": {st, d_m, src, ver}；没有生效的围栏就没有 */
    {
        cJSON *fo = cJSON_GetObjectItemCaseSensitive(o, "fence");
        if (fo) stim_run_add_fence_json(fo);   /* 0.8.0：stim_n / escape */
    }

    if (r->stim_ev.has) {     /* 0.8.0：电击事件明细 */
        const ct_stim_ev_t *e = &r->stim_ev;
        cJSON *se = cJSON_AddObjectToObject(o, "stim_ev");
        cJSON_AddNumberToObject(se, "n", e->n);
        cJSON_AddNumberToObject(se, "day_n", e->day_n);
        cJSON_AddNumberToObject(se, "pulses", e->pulses);
        cJSON_AddNumberToObject(se, "shots", e->shots);
        if (e->shots > 0) {
            cJSON *ca = cJSON_AddArrayToObject(se, "chg_us");
            for (int i = 0; i < e->shots && i < 10; ++i) cJSON_AddItemToArray(ca, cJSON_CreateNumber(e->chg_us[i]));
        }
        cJSON_AddNumberToObject(se, "d_m", rnd(e->d_m, 10));
        if (!isnan(e->dd_m)) cJSON_AddNumberToObject(se, "dd_m", rnd(e->dd_m, 10));
        cJSON_AddBoolToObject(se, "dry", e->dry);
        cJSON_AddStringToObject(se, "why", e->why);
    }

#if STIM_TEST
    cJSON_AddTrueToObject(o, "test");                  /* 测试固件发的上报都带这个标记 */
    if (r->reason == CT_REASON_STIM_TEST) stim_test_add_round(o);   /* "stim_test": 这一轮的明细 */
#endif

    char *s = cJSON_PrintUnformatted(o);
    cJSON_Delete(o);
    return s;
}

/* ======================= 一次上报 ======================= */

static void topic_of(char *out, size_t sz, const char *leaf)
{
    snprintf(out, sz, "%s/%s/%s", CT_TOPIC_ROOT, devid_get(), leaf);
}

#define CT_TOPIC_ALL_STIM      CT_TOPIC_ROOT "/all/stim"
#define CT_TOPIC_ALL_FENCE_VER CT_TOPIC_ROOT "/all/fence_ver"
#define CT_TOPIC_ALL_FENCE     CT_TOPIC_ROOT "/all/fence"

static char s_t_cfg[64], s_t_stim[64], s_t_diag[64], s_t_fver[64], s_t_fence[64];

/* +QMTRECV 回调：按 topic 分发到 ct_config */
static void on_downlink(const char *topic, const char *payload, int len)
{
    if (strcmp(topic, s_t_cfg) == 0)                 ct_downlink_apply(CT_DL_CONFIG, payload, len);
    else if (strcmp(topic, s_t_stim) == 0)           ct_downlink_apply(CT_DL_STIM, payload, len);
    else if (strcmp(topic, CT_TOPIC_ALL_STIM) == 0)  ct_downlink_apply(CT_DL_ALL_STIM, payload, len);
    else if (strcmp(topic, s_t_diag) == 0)           ct_downlink_apply(CT_DL_DIAG, payload, len);
    else if (strcmp(topic, s_t_fver) == 0)           ct_downlink_apply(CT_DL_FENCE_VER, payload, len);
    else if (strcmp(topic, CT_TOPIC_ALL_FENCE_VER) == 0) ct_downlink_apply(CT_DL_ALL_FENCE_VER, payload, len);
    else if (strcmp(topic, s_t_fence) == 0)          ct_downlink_apply(CT_DL_FENCE, payload, len);
    else if (strcmp(topic, CT_TOPIC_ALL_FENCE) == 0) ct_downlink_apply(CT_DL_ALL_FENCE, payload, len);
    else ESP_LOGW(TAG, "不认识的下行 topic：%s", topic);
}

/* 换了围栏之后，用本轮已有的定位马上按新围栏重判一次，不用等下一个心跳。
 * 本轮的定位是在联网之前拿到的，当时按旧围栏判过；换围栏时那次结果已被清零作废。 */
#define CT_REJUDGE_MAX_AGE_S 120

static void rejudge_with_fix(ct_report_t *r)
{
    if (!r->fix_ok || !r->fix.has_pos) {
        ESP_LOGI(TAG, "围栏换了，但本轮没有合格定位：等下一次定位再判断");
        return;
    }
    uint32_t age = ct_mono_s() - r->fix_mono_s;
    if (r->fix_mono_s == 0 || age > CT_REJUDGE_MAX_AGE_S) {
        ESP_LOGI(TAG, "围栏换了，但本轮定位已经是 %lu s 前的：不拿它判断", (unsigned long)age);
        return;
    }
    ESP_LOGW(TAG, "围栏换了：用本轮 %lu s 前的定位按新围栏重判", (unsigned long)age);
    fence_eval_t fe = fence_run_eval(r->fix.lat_deg, r->fix.lon_deg, r->fix_s);
    if (fe.step.entered_alarm || fe.step.left_alarm) r->reason = CT_REASON_FENCE;
}

bool ct_report(const ct_report_t *r_in)
{
    char topic[64];
    ct_report_t rr = *r_in;          /* 换围栏重判时可能把 reason 改成 fence */
    const ct_report_t *r = &rr;
    /* 序号每次上报只取一次：重试时沿用，后台才能用 (id, boot, seq) 认出重复 */
    uint32_t seq = next_seq();

    for (int attempt = 1; attempt <= MQTT_SEND_MAX_RETRY; ++attempt) {
        ESP_LOGI(TAG, "上报 [%s] 第 %d/%d 次", ct_reason_str(r->reason), attempt, MQTT_SEND_MAX_RETRY);

        if (!mqtt_init_network()) continue;          /* 里面会读 IMEI → devid_set_imei */

        /* 本轮没有 GNSS 校时，就用模组网络时间校一次 */
        if (!time_is_fresh()) {
            ESP_LOGI(TAG, "时间：%s", time_from_modem() ? "已用模组网络时间校准" : "模组没有网络时间");
        }
        int  rssi = modem_get_csq_dbm(NULL);
        char iccid[24];
        modem_get_iccid(iccid, sizeof(iccid));

        if (!mqtt_connect_broker()) continue;        /* Client ID = devid_get() */

        /* 下行：订阅 → 收 retained → 校验应用（协议 §3.1）。必须在 status 之前，
         * status.applied 才是"现在在用什么"的回执。订阅失败不影响上报。 */
        topic_of(s_t_cfg, sizeof(s_t_cfg), "config");
        topic_of(s_t_stim, sizeof(s_t_stim), "stim");
        topic_of(s_t_diag, sizeof(s_t_diag), "diag");
        topic_of(s_t_fver, sizeof(s_t_fver), "fence_ver");
        topic_of(s_t_fence, sizeof(s_t_fence), "fence");
        const char *subs[] = { s_t_cfg, s_t_stim, CT_TOPIC_ALL_STIM, s_t_diag, s_t_fver, CT_TOPIC_ALL_FENCE_VER };
        if (!mqtt_subscribe_collect(subs, 6, CT_DOWNLINK_WAIT_MS, on_downlink)) {
            ESP_LOGW(TAG, "订阅下行失败，本轮只上报");
        } else {
            /* 围栏内容只在版本号变了时才订阅（几百字节，不能每次连网都收，协议 §5.4）。
             * 直接接收模式不用退订（clean session，断开就没了）；缓存模式拉完退订，见下面 */
            bool need_id = false, need_all = false;
            ct_fence_fetch_needed(&need_id, &need_all);
            if (need_id || need_all) {
                const char *fs[2];
                int nf = 0;
                if (need_id)  fs[nf++] = s_t_fence;
                if (need_all) fs[nf++] = CT_TOPIC_ALL_FENCE;
                if (!mqtt_subscribe_collect(fs, nf, CT_DOWNLINK_WAIT_MS, on_downlink)) {
                    ESP_LOGW(TAG, "拉取围栏失败，下次连网再试");
                }
                /* 缓存模式：拉完就退订（0.6.2 在线待命时连接不断，不退订以后每次改围栏都会实时推过来占位置） */
                if (mqtt_recv_is_buffered()) mqtt_unsubscribe(fs, nf);
            }
            if (fence_run_sync()) {   /* 生效的围栏变了 → 判定状态清零 */
                rejudge_with_fix(&rr);
            }
        }

        /* 缓存模式：生成 status 之前再读一次，订阅之后这几秒里到的下行也能算进这一轮的 applied。
         * 之后到的（发布那一两秒）留在模组里会随断开丢掉，但它是 retained，下次连网还会再推。 */
        if (mqtt_recv_is_buffered() && mqtt_drain_downlinks(on_downlink) > 0 && fence_run_sync()) {
            rejudge_with_fix(&rr);
        }

        bool ok = false;
        char *st = build_status(iccid);
        char *tm = build_telemetry(r, rssi, seq);
        if (st && tm) {
            topic_of(topic, sizeof(topic), "status");
            ESP_LOGI(TAG, "%s  %s", topic, st);
            bool ok_st = mqtt_publish_ex(topic, st, 1, true);

            topic_of(topic, sizeof(topic), "telemetry");
            ESP_LOGI(TAG, "%s  %s", topic, tm);
            bool ok_tm = mqtt_publish_ex(topic, tm, 1, false);

            ok = ok_st && ok_tm;
            if (!ok) ESP_LOGW(TAG, "发布结果 status=%d telemetry=%d", ok_st, ok_tm);
        } else {
            ESP_LOGE(TAG, "JSON 生成失败（内存？）");
        }
        cJSON_free(st);
        cJSON_free(tm);

        mqtt_disconnect_broker();
        if (ok) return true;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    return false;
}

/* 只发一条 status（retained），不发 telemetry、不占 seq、不收下行。
 * GNSS 诊断开始 / 结束时用：让后台马上看到「诊断中 / 已完成 + 汇总」。模组必须已经开机。 */
bool ct_publish_status(void)
{
    char topic[64];
    for (int attempt = 1; attempt <= 2; ++attempt) {
        if (!mqtt_init_network()) continue;
        char iccid[24];
        modem_get_iccid(iccid, sizeof(iccid));
        if (!mqtt_connect_broker()) continue;
        bool ok = false;
        char *st = build_status(iccid);
        if (st) {
            topic_of(topic, sizeof(topic), "status");
            ESP_LOGI(TAG, "%s  %s", topic, st);
            ok = mqtt_publish_ex(topic, st, 1, true);
        }
        cJSON_free(st);
        mqtt_disconnect_broker();
        if (ok) return true;
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    return false;
}

/* ======================= 0.6.2：长连接（在线待命） =======================
 * 警戒区 / 报警期间模组不断线：连一次，之后每条上报只发 telemetry；下行靠缓存接收 + RI。
 * 只在后台上报任务（mqtt_module.c uploader）里调用，那里拿着模组总线锁。模组必须已开机、醒着（DTR 低）。
 *   ct_link_open()      注网 → 连 broker → 分批订阅 + 读缓存 → 需要时拉围栏 → status
 *   ct_link_publish()   读一次缓存（有新下行就补发 status）→ telemetry
 *   ct_link_service()   只读缓存 / 补 status / 看连接还在不在（RI 叫醒或定时）
 *   ct_link_close()     最后读一次缓存 → 断开 */
static bool s_link_open;
static char s_link_iccid[24];

static void link_fetch_fence_if_needed(void)
{
    bool need_id = false, need_all = false;
    ct_fence_fetch_needed(&need_id, &need_all);
    if (!need_id && !need_all) return;
    const char *fs[2];
    int nf = 0;
    if (need_id)  fs[nf++] = s_t_fence;
    if (need_all) fs[nf++] = CT_TOPIC_ALL_FENCE;
    if (!mqtt_subscribe_collect(fs, nf, CT_DOWNLINK_WAIT_MS, on_downlink)) {
        ESP_LOGW(TAG, "拉取围栏失败，下次再试");
    }
    if (mqtt_recv_is_buffered()) mqtt_unsubscribe(fs, nf);
}

static bool link_publish_status(void)
{
    char topic[64];
    char *st = build_status(s_link_iccid);
    if (!st) return false;
    topic_of(topic, sizeof(topic), "status");
    ESP_LOGI(TAG, "%s  %s", topic, st);
    bool ok = mqtt_publish_ex(topic, st, 1, true);
    cJSON_free(st);
    return ok;
}

/* 读缓存；读到了东西：需要时拉围栏、对齐围栏状态、补发 status。返回读出的条数，-1 = status 发失败 */
static int link_take_downlinks(void)
{
    int n = mqtt_drain_downlinks(on_downlink);
    if (n <= 0) return n;
    link_fetch_fence_if_needed();
    fence_run_sync();                 /* 换了围栏 → 判定状态清零；警戒里下一秒按新围栏判 */
    return link_publish_status() ? n : -1;
}

bool ct_link_is_open(void) { return s_link_open; }

bool ct_link_open(void)
{
    s_link_open = false;
    for (int attempt = 1; attempt <= MQTT_SEND_MAX_RETRY; ++attempt) {
        ESP_LOGI(TAG, "长连接：建立 第 %d/%d 次", attempt, MQTT_SEND_MAX_RETRY);
        if (!mqtt_init_network()) continue;
        if (!time_is_fresh()) {
            ESP_LOGI(TAG, "时间：%s", time_from_modem() ? "已用模组网络时间校准" : "模组没有网络时间");
        }
        modem_get_iccid(s_link_iccid, sizeof(s_link_iccid));
        if (!mqtt_connect_broker()) continue;

        topic_of(s_t_cfg, sizeof(s_t_cfg), "config");
        topic_of(s_t_stim, sizeof(s_t_stim), "stim");
        topic_of(s_t_diag, sizeof(s_t_diag), "diag");
        topic_of(s_t_fver, sizeof(s_t_fver), "fence_ver");
        topic_of(s_t_fence, sizeof(s_t_fence), "fence");
        const char *subs[] = { s_t_cfg, s_t_stim, CT_TOPIC_ALL_STIM, s_t_diag, s_t_fver, CT_TOPIC_ALL_FENCE_VER };
        if (!mqtt_subscribe_collect(subs, 6, CT_DOWNLINK_WAIT_MS, on_downlink)) {
            ESP_LOGW(TAG, "长连接：订阅失败，重来");
            mqtt_disconnect_broker();
            continue;
        }
        link_fetch_fence_if_needed();
        mqtt_drain_downlinks(on_downlink);
        fence_run_sync();
        if (!link_publish_status()) {
            mqtt_disconnect_broker();
            continue;
        }
        s_link_open = true;
        ESP_LOGW(TAG, "长连接：已建立（%s）", mqtt_recv_is_buffered() ? "缓存接收" : "直接接收 —— 在线待命时可能收不到下行");
        return true;
    }
    ESP_LOGW(TAG, "长连接：建立失败");
    return false;
}

bool ct_link_publish(const ct_report_t *r, uint32_t *seq)
{
    if (!s_link_open) return false;
    if (*seq == 0) *seq = next_seq();     /* 重试沿用同一个序号，后台按 (id, boot, seq) 去重 */
    if (link_take_downlinks() < 0) { s_link_open = false; return false; }
    char topic[64];
    char *tm = build_telemetry(r, modem_get_csq_dbm(NULL), *seq);
    if (!tm) return false;
    topic_of(topic, sizeof(topic), "telemetry");
    ESP_LOGI(TAG, "%s  %s", topic, tm);
    bool ok = mqtt_publish_ex(topic, tm, 1, false);
    cJSON_free(tm);
    if (!ok) s_link_open = false;         /* 发不出去：当作断了，后台任务会重连 */
    return ok;
}

int ct_link_service(void)
{
    if (!s_link_open) return -1;
    int n = link_take_downlinks();
    if (n < 0 || !mqtt_conn_alive()) { s_link_open = false; return -1; }
    return n;
}

bool ct_link_send_status(void)
{
    if (!s_link_open) return false;
    bool ok = link_publish_status();
    if (!ok) s_link_open = false;
    return ok;
}

void ct_link_close(void)
{
    if (s_link_open) link_take_downlinks();
    mqtt_disconnect_broker();
    s_link_open = false;
    ESP_LOGW(TAG, "长连接：已断开");
}
