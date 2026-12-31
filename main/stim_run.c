#include "stim_run.h"

#include <string.h>
#include <math.h>
#include <stdio.h>

#include "esp_log.h"
#include "esp_attr.h"
#include "nvs.h"

#include "hardware_config.h"
#include "ct_config.h"
#include "fence_run.h"
#include "fence_hv.h"
#include "battery_module.h"

static const char *TAG = "STIM";

/* ---------------- 状态（RTC：深睡保留） ---------------- */
#define SR_MAGIC  0x53524E31u       /* "SRN1" */
#define DAY_MAGIC 0x53544431u       /* "STD1" */
#define NVS_NS     "ct"
#define NVS_KEY_DAY "stday"

RTC_DATA_ATTR static uint32_t s_magic;
RTC_DATA_ATTR static uint32_t s_boot_mono;     /* 冷启动时刻（ct_mono_s） */
RTC_DATA_ATTR static uint32_t s_ev_start;      /* 当前出界事件的开始时刻，0 = 没有 */
RTC_DATA_ATTR static uint8_t  s_ev_n;          /* 这次出界已放几次 */
RTC_DATA_ATTR static uint32_t s_next_check;    /* 下次检查时刻 */
RTC_DATA_ATTR static bool     s_esc_reported;
RTC_DATA_ATTR static uint16_t s_sup_mask;      /* 这次出界已经上报过的 stim_sup 原因 */
RTC_DATA_ATTR static uint8_t  s_day[24];       /* 滚动 24 h：每小时一个桶 */
RTC_DATA_ATTR static uint32_t s_day_hour;      /* 桶对应的「绝对小时」 */
RTC_DATA_ATTR static int32_t  s_hour_base;     /* 绝对小时 = s_hour_base + ct_mono_s() / 3600 */

typedef struct { uint32_t magic; uint32_t hour; uint8_t b[24]; } day_store_t;

/* d 的历史（RAM，只用于算「5 s 前」）：警戒一直在跑，深睡醒来重新攒 */
#define DH_N 12
static struct { uint32_t t; float d; } s_dh[DH_N];
static int s_dh_n, s_dh_head;
static uint32_t s_wait_log;

static uint32_t abs_hour(void) { return (uint32_t)(s_hour_base + (int32_t)(ct_mono_s() / 3600U)); }

static void day_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    day_store_t v = { .magic = DAY_MAGIC, .hour = s_day_hour };
    memcpy(v.b, s_day, sizeof(v.b));
    nvs_set_blob(h, NVS_KEY_DAY, &v, sizeof(v));
    nvs_commit(h);
    nvs_close(h);
}

static void ensure(void)
{
    if (s_magic == SR_MAGIC) return;
    /* 冷启动（上电 / 复位）：事件清零，24 h 计数从 NVS 接着算（断电那段按 0 h，偏保守） */
    s_magic = SR_MAGIC;
    s_boot_mono = ct_mono_s();
    s_ev_start = 0; s_ev_n = 0; s_next_check = 0; s_esc_reported = false; s_sup_mask = 0;
    memset(s_day, 0, sizeof(s_day));
    s_day_hour = 0;
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        day_store_t v;
        size_t sz = sizeof(v);
        if (nvs_get_blob(h, NVS_KEY_DAY, &v, &sz) == ESP_OK && sz == sizeof(v) && v.magic == DAY_MAGIC) {
            memcpy(s_day, v.b, sizeof(s_day));
            s_day_hour = v.hour;
        }
        nvs_close(h);
    }
    s_hour_base = (int32_t)s_day_hour - (int32_t)(ct_mono_s() / 3600U);
}

static void day_advance(void)
{
    uint32_t cur = abs_hour();
    if (cur <= s_day_hour) return;
    uint32_t k = cur - s_day_hour;
    if (k >= 24) memset(s_day, 0, sizeof(s_day));
    else for (uint32_t i = 1; i <= k; ++i) s_day[(s_day_hour + i) % 24] = 0;
    s_day_hour = cur;
}

uint16_t stim_run_day_n(void)
{
    ensure();
    day_advance();
    uint16_t n = 0;
    for (int i = 0; i < 24; ++i) n += s_day[i];
    return n;
}

static void day_add(void)
{
    day_advance();
    if (s_day[s_day_hour % 24] < 255) s_day[s_day_hour % 24]++;
    day_save();
}

static void dh_push(uint32_t t, float d)
{
    s_dh[s_dh_head].t = t; s_dh[s_dh_head].d = d;
    s_dh_head = (s_dh_head + 1) % DH_N;
    if (s_dh_n < DH_N) s_dh_n++;
}

/* d 比约 5 s 前变了多少（取 5~10 s 前最新的那个点）；没有就 NAN */
static float dh_dd(uint32_t now, float d_now)
{
    int best = -1;
    uint32_t best_t = 0;
    for (int i = 0; i < s_dh_n; ++i) {
        uint32_t age = now - s_dh[i].t;
        if (age >= 5 && age <= 10 && (best < 0 || s_dh[i].t > best_t)) { best = i; best_t = s_dh[i].t; }
    }
    return best < 0 ? NAN : d_now - s_dh[best].d;
}

static void fill_ev(ct_stim_ev_t *e, float d, float dd, const char *why)
{
    memset(e, 0, sizeof(*e));
    e->has = true;
    e->n = s_ev_n;
    e->day_n = stim_run_day_n();
    e->pulses = ct_stim_params()->pulses;
    e->d_m = d;
    e->dd_m = dd;
    e->dry = CT_STIM_DRYRUN;
    for (int i = 0; i < 10; ++i) e->chg_us[i] = -1;
    snprintf(e->why, sizeof(e->why), "%s", why ? why : "");
}

enum { SUP_PERM = 0, SUP_LOWBAT, SUP_VBAT, SUP_INSIDE, SUP_NOT_OUT, SUP_DAY };
static const char *const SUP_CODE[] = { "perm", "lowbat", "vbat", "inside", "not_out", "day" };
static const char *const SUP_TEXT[] = { "刺激许可没开", "低电量保护中", "电池低于门槛",
                                        "已回到线内", "没在往外走", "24 h 次数已满" };

int stim_run_tick(bool alarm, bool have_d, double d_m, float on_s, int lowbat, stim_out_t out[2])
{
    ensure();
    const uint32_t now = ct_mono_s();
    int no = 0;

    if (!alarm) {
        if (s_ev_start) {
            ESP_LOGW(TAG, "报警解除：这次出界电击 %u 次（%s），计数清零", s_ev_n, CT_STIM_DRYRUN ? "干跑" : "真放电");
            s_ev_start = 0; s_ev_n = 0; s_esc_reported = false; s_sup_mask = 0;
        }
        s_dh_n = 0;
        return 0;
    }
    if (have_d) dh_push(now, (float)d_m);

    const ct_stim_params_t *p = ct_stim_params();
    uint32_t age = fence_run_alarm_age_s();
    uint32_t start = now > age ? now - age : 0;
    if (!s_ev_start || (start > s_ev_start + 5) || (start + 5 < s_ev_start)) {
        s_ev_start = start ? start : 1;
        s_ev_n = 0; s_esc_reported = false; s_sup_mask = 0;
        s_next_check = s_ev_start + p->warn_s;
        ESP_LOGW(TAG, "出界事件开始：先警告 %u s，之后每 %u s 检查一次，最多 %u 次（%s）",
                 p->warn_s, p->gap_s, p->max_ev, CT_STIM_DRYRUN ? "干跑" : "真放电");
    }
    if (now < s_next_check) return 0;

    /* 放满了：只报一次 escape，之后什么都不做（报警照常） */
    if (s_ev_n >= p->max_ev) {
        if (!s_esc_reported) {
            s_esc_reported = true;
            out[no].reason = CT_REASON_ESCAPE;
            fill_ev(&out[no].ev, (float)d_m, NAN, "");
            no++;
            ESP_LOGE(TAG, "这次出界已电击 %u 次（上限），停止电击，报警继续 → 上报 escape", s_ev_n);
        }
        return no;
    }

    /* 还没法判断（GNSS 刚开 / 没有合格点 / 刚开机 / 没有 5 s 前的点）：不消耗这次检查，下一秒再看 */
    float dd = have_d ? dh_dd(now, (float)d_m) : NAN;
    const char *wait = NULL;
    if (!have_d)                                   wait = "最近 3 s 没有合格定位";
    else if (on_s < (float)CT_STIM_MIN_ON_S)       wait = "GNSS 刚开（余量还大）";
    else if (now - s_boot_mono < CT_STIM_MIN_UP_S) wait = "刚开机";
    else if (isnan(dd))                            wait = "还没有 5 s 前的位置";
    if (wait) {
        if (now - s_wait_log >= 10) {
            s_wait_log = now;
            ESP_LOGI(TAG, "电击检查推迟：%s", wait);
        }
        return 0;
    }

    int sup = -1;
    if (!ct_stim_effective())                              sup = SUP_PERM;
    else if (lowbat > 0)                                   sup = SUP_LOWBAT;
    else if (read_battery_voltage() < CT_STIM_VBAT_MIN)    sup = SUP_VBAT;
    else if (d_m >= 0.0)                                   sup = SUP_INSIDE;
    else if (dd > -CT_STIM_OUT_DD_M)                       sup = SUP_NOT_OUT;
    else if (stim_run_day_n() >= p->day_max)               sup = SUP_DAY;

    s_next_check = now + p->gap_s;

    if (sup >= 0) {
        ESP_LOGW(TAG, "不放电（%s）：d = %.1f m，5 s 变化 %+.1f m，本次 %u/%u，24 h %u/%u",
                 SUP_TEXT[sup], d_m, (double)dd, s_ev_n, p->max_ev, stim_run_day_n(), p->day_max);
        if (!(s_sup_mask & (1u << sup))) {
            s_sup_mask |= (1u << sup);
            out[no].reason = CT_REASON_STIM_SUP;
            fill_ev(&out[no].ev, (float)d_m, dd, SUP_CODE[sup]);
            no++;
        }
        return no;
    }

    /* ---- 放电 ---- */
    ESP_LOGW(TAG, "★ 电击 %u/%u：d = %.1f m，5 s 变化 %+.1f m → 快响 %d ms → %u 发（间隔 %d ms）%s",
             s_ev_n + 1, p->max_ev, d_m, (double)dd, CT_STIM_PREBEEP_MS, p->pulses, CT_STIM_SHOT_GAP_MS,
             CT_STIM_DRYRUN ? "【干跑，不放电】" : "");
    fence_run_prebeep(CT_STIM_PREBEEP_MS, CT_STIM_PREBEEP_ON_MS);

    fence_hv_result_t hr = { .shots = 0, .why = "" };
    for (int i = 0; i < CT_STIM_PULSES_MAX; ++i) hr.chg_us[i] = -1;
#if !CT_STIM_DRYRUN
    fence_hv_burst(p->pulses, CT_STIM_SHOT_GAP_MS, &hr);
#endif
    s_ev_n++;
    day_add();

    out[no].reason = CT_REASON_STIM;
    fill_ev(&out[no].ev, (float)d_m, dd, hr.why);
    out[no].ev.shots = (uint8_t)hr.shots;
    for (int i = 0; i < hr.shots && i < 10; ++i) out[no].ev.chg_us[i] = hr.chg_us[i];
    no++;

    if (s_ev_n >= p->max_ev && !s_esc_reported) {
        s_esc_reported = true;
        out[no].reason = CT_REASON_ESCAPE;
        fill_ev(&out[no].ev, (float)d_m, dd, "");
        no++;
        ESP_LOGE(TAG, "这次出界已电击 %u 次（上限），停止电击，报警继续 → 上报 escape", s_ev_n);
    }
    return no;
}

void stim_run_add_status_json(cJSON *o)
{
    const ct_stim_params_t *p = ct_stim_params();
    cJSON *s = cJSON_AddObjectToObject(o, "stim");
    cJSON_AddBoolToObject(s, "en", ct_stim_enabled());
    cJSON_AddBoolToObject(s, "all_en", ct_all_stim_enabled());
    cJSON_AddNumberToObject(s, "warn_s", p->warn_s);
    cJSON_AddNumberToObject(s, "pulses", p->pulses);
    cJSON_AddNumberToObject(s, "max_ev", p->max_ev);
    cJSON_AddNumberToObject(s, "gap_s", p->gap_s);
    cJSON_AddNumberToObject(s, "day_max", p->day_max);
    cJSON_AddNumberToObject(s, "day_n", stim_run_day_n());
    cJSON_AddBoolToObject(s, "dry", CT_STIM_DRYRUN);
}

void stim_run_add_fence_json(cJSON *fence)
{
    ensure();
    if (!s_ev_start) return;
    if (s_ev_n > 0) cJSON_AddNumberToObject(fence, "stim_n", s_ev_n);
    if (s_esc_reported) cJSON_AddTrueToObject(fence, "escape");
}
