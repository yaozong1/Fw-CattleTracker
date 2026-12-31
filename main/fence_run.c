#include "fence_run.h"

#include <string.h>
#include <math.h>

#include "esp_log.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "esp_sleep.h"
#include "nvs.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "hardware_config.h"
#include "ct_config.h"
#include "ct_proto.h"
#include "gpio_module.h"

static const char *TAG = "FENCE";

#define FSM_MAGIC   0x4653u          /* "FS" */
#define NVS_NS      "ct"
#define NVS_KEY_FSM "fsm"

/* ---- RTC：深睡不丢 ---- */
RTC_DATA_ATTR static uint16_t   s_magic;
RTC_DATA_ATTR static uint32_t   s_key;      /* 这份状态属于哪个围栏（ct_fence_key） */
RTC_DATA_ATTR static fence_sm_t s_sm;

/* ---- 0.5.6：报警节奏、上报、延长预算（RTC，深睡不丢） ---- */
RTC_DATA_ATTR static uint32_t s_last_fix_s;   /* 最近一次用定位判过的时刻（ct_mono_s） */
RTC_DATA_ATTR static uint32_t s_alarm_rpt_s;  /* 报警期间最近一次上报的时刻 */
RTC_DATA_ATTR static uint8_t  s_rpt_code;     /* 最近一次上报出去的状态：0 不在报警 / 1 报警中 */
/* ---- 0.6.0：警戒模式 ---- */
RTC_DATA_ATTR static uint32_t s_watch_win_t0; /* 警戒预算的计时窗口起点 */
RTC_DATA_ATTR static uint32_t s_watch_used_s; /* 本窗口里已警戒的秒数（报警期间不计） */
RTC_DATA_ATTR static uint8_t  s_susp_still_n; /* 疑似出界 + 静止时已经额外醒来定位的次数 */
/* ---- 0.6.2：报警期间的节奏由 mqtt_module 的报警流程设置 ---- */
RTC_DATA_ATTR static uint32_t s_alarm_cap_s;  /* 报警期间这一觉最多睡几秒（0 = CT_ALARM_STILL_FIX_S） */
RTC_DATA_ATTR static uint32_t s_alarm_rpt_iv; /* 报警期间定期位置的间隔（0 = CT_ALARM_MOVE_RPT_S） */

/* ---- 本轮 ---- */
static fence_eval_t       s_eval;
static esp_timer_handle_t s_buz_timer;
static volatile bool      s_conn_blink;       /* 醒着时也让 CONN_LED 按报警节奏闪（报警连续定位期间） */
static bool               s_watch;            /* 本次醒来正在警戒模式 */
static bool               s_post_valid;       /* 有一条投递给后台上报、还没出结果 */
static uint8_t            s_post_code;        /* 那一条带的状态码 */
static uint32_t           s_watch_log_s;      /* 警戒中上次打判定日志的时刻 */

#define LOCK()   ct_fence_lock()
#define UNLOCK() ct_fence_unlock()

typedef struct {
    uint32_t key;
    uint8_t  st;
    uint8_t  _pad[3];
} fsm_nvs_t;

static void nvs_save(void)
{
    fsm_nvs_t v = { .key = s_key, .st = s_sm.st };
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) return;
    nvs_set_blob(h, NVS_KEY_FSM, &v, sizeof(v));
    nvs_commit(h);
    nvs_close(h);
}

/* ---------------- 报警输出（醒着的时候） ----------------
 * 只管蜂鸣器（buzzer_set：V1.1 = IO18，V1.0 = ESP_LED 模拟）。CONN_LED 醒着时照常做开机 / 上报指示，报警闪烁只在 light sleep 里。 */
static bool buz_level(int64_t ms)
{
    return (ms % (CT_ALARM_BUZ_ON_MS + CT_ALARM_BUZ_OFF_MS)) < CT_ALARM_BUZ_ON_MS;
}

static void buz_cb(void *arg)
{
    (void)arg;
    int64_t ms = esp_timer_get_time() / 1000;
    buzzer_set(buz_level(ms));
    if (s_conn_blink) gpio_set_level(LED_CONN_PIN, (ms % CT_ALARM_CONN_PERIOD_MS) < CT_ALARM_CONN_ON_MS ? 1 : 0);
}

static void buzzer_awake(bool on)
{
    if (!s_buz_timer) {
        const esp_timer_create_args_t a = { .callback = buz_cb, .name = "fence_buz" };
        if (esp_timer_create(&a, &s_buz_timer) != ESP_OK) return;
    }
    esp_timer_stop(s_buz_timer);            /* 没在跑时返回错误，无所谓 */
    if (on) {
        esp_timer_start_periodic(s_buz_timer, 50 * 1000);
    } else {
        buzzer_set(false);
    }
}

void fence_run_prebeep(uint32_t total_ms, uint32_t on_ms)
{
    if (s_buz_timer) esp_timer_stop(s_buz_timer);
    if (on_ms < 10) on_ms = 10;
    for (uint32_t t = 0; t < total_ms; t += 2 * on_ms) {
        buzzer_set(true);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
        buzzer_set(false);
        vTaskDelay(pdMS_TO_TICKS(on_ms));
    }
    buzzer_set(false);
    if (s_sm.st == FENCE_ST_ALARM) buzzer_awake(true);
}

/* ---------------- 状态 ---------------- */

/* 0 不在报警 / 1 报警中。0.6.0：returning 不再单独上报（警戒里只持续几秒），赶上正常上报就带上 */
static uint8_t state_code(void)
{
    return s_sm.st == FENCE_ST_ALARM ? 1 : 0;
}

static void reset_state(const char *why)
{
    bool was_alarm = (s_sm.st == FENCE_ST_ALARM);
    memset(&s_sm, 0, sizeof(s_sm));
    s_last_fix_s = 0;
    s_alarm_rpt_s = 0;
    s_susp_still_n = 0;
    memset(&s_eval, 0, sizeof(s_eval));      /* 本轮的距离是对旧围栏算的，不再上报 */
    s_key = ct_fence_key();
    nvs_save();
    if (was_alarm) buzzer_awake(false);
    ESP_LOGW(TAG, "判定状态清零（%s）%s", why, was_alarm ? "，报警解除" : "");
}

void fence_run_init(void)
{
    if (s_magic != FSM_MAGIC) {
        /* 上电 / 复位：RTC 是脏的，从 NVS 恢复（只恢复 st，计数从 0 开始） */
        s_magic = FSM_MAGIC;
        memset(&s_sm, 0, sizeof(s_sm));
        s_key = 0;
        nvs_handle_t h;
        if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
            fsm_nvs_t v;
            size_t sz = sizeof(v);
            if (nvs_get_blob(h, NVS_KEY_FSM, &v, &sz) == ESP_OK && sz == sizeof(v)) {
                s_key = v.key;
                s_sm.st = v.st;
                /* 复位前的报警开始时间丢了：从现在重新算（报警期间的定位节奏从头开始，偏保守） */
                s_sm.alarm_t0 = ct_mono_s();
            }
            nvs_close(h);
        }
    }
    fence_run_sync();

    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (f) {
        ESP_LOGI(TAG, "围栏：%s v%lu，%u 点，U=%u m，N=%u，W=%u m｜状态 %s%s",
                 src, (unsigned long)f->ver, f->npts, f->u_m, f->n_confirm, f->w_m,
                 fence_sm_label(&s_sm), s_sm.st == FENCE_ST_ALARM ? "【报警中】" : "");
    } else {
        ESP_LOGI(TAG, "围栏：无（%s）", src);
    }
    if (s_sm.st == FENCE_ST_ALARM) buzzer_awake(true);
}

bool fence_run_sync(void)
{
    LOCK();
    bool r = false;
    uint32_t k = ct_fence_key();
    if (k != s_key) {
        reset_state(k ? "生效的围栏换了" : "围栏已关闭 / 没有围栏");
        r = k != 0;
    }
    UNLOCK();
    return r;
}

static fence_params_t params_of(const ct_fence_t *f, float on_s)
{
    fence_params_t p = { .u_m = f->u_m, .w_m = f->w_m, .n_confirm = f->n_confirm,
                         .margin_m = fence_margin_m(on_s < 0 ? 0.0f : on_s) };
    return p;
}

static void after_step(void)
{
    if (s_eval.step.entered_alarm || s_eval.step.left_alarm) {
        nvs_save();
        buzzer_awake(s_eval.step.entered_alarm);
    }
}

fence_eval_t fence_run_eval(double lat, double lng, float fix_s)
{
    LOCK();
    memset(&s_eval, 0, sizeof(s_eval));
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (!f) { fence_eval_t r = s_eval; UNLOCK(); return r; }

    const char *lab0 = fence_sm_label(&s_sm);
    uint32_t now = ct_mono_s();
    fence_params_t p = params_of(f, fix_s);
    s_eval.evaluated = true;
    s_eval.d_m  = fence_signed_dist_m(f->pts, f->npts, lat, lng);
    s_eval.step = fence_sm_step(&s_sm, s_eval.d_m, &p, now);
    s_last_fix_s = now;

    ESP_LOGW(TAG, "围栏判定（快照，GNSS 开了 %.0f s，余量 %.0f m）：距边界 %+.1f m（U=%u W=%u）→ %s → %s%s%s",
             (double)(fix_s < 0 ? 0 : fix_s), (double)p.margin_m, s_eval.d_m, f->u_m, f->w_m,
             lab0, fence_sm_label(&s_sm),
             s_eval.step.entered_alarm ? "【出界报警】" : "",
             s_eval.step.left_alarm ? "【已返回，报警解除】" : "");
    if (s_sm.out_cnt || s_sm.in_cnt) {
        ESP_LOGI(TAG, "  确认中：界外 %u/%u，回到界内 %u/%u，下一轮醒来强制定位",
                 s_sm.out_cnt, f->n_confirm, s_sm.in_cnt, f->n_confirm);
    }
    after_step();
    fence_eval_t r = s_eval;
    UNLOCK();
    return r;
}

fence_eval_t fence_run_watch_eval(double lat, double lng, float gnss_on_s)
{
    LOCK();
    memset(&s_eval, 0, sizeof(s_eval));
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (!f) { fence_eval_t r = s_eval; UNLOCK(); return r; }

    const char *lab0 = fence_sm_label(&s_sm);
    uint32_t now = ct_mono_s();
    fence_params_t p = params_of(f, gnss_on_s);
    s_eval.evaluated = true;
    s_eval.d_m  = fence_signed_dist_m(f->pts, f->npts, lat, lng);
    s_eval.step = fence_watch_step(&s_sm, s_eval.d_m, &p, CT_WATCH_CONFIRM_S, now);
    s_last_fix_s = now;

    const char *lab1 = fence_sm_label(&s_sm);
    bool changed = strcmp(lab0, lab1) != 0;
    if (changed || now - s_watch_log_s >= 10) {
        s_watch_log_s = now;
        ESP_LOGW(TAG, "警戒 %3.0f s（余量 %.0f m）：距边界 %+.1f m → %s%s%s%s",
                 (double)gnss_on_s, (double)p.margin_m, s_eval.d_m, lab1,
                 (s_sm.out_cnt || s_sm.in_cnt) ? "（确认中）" : "",
                 s_eval.step.entered_alarm ? "【出界报警】" : "",
                 s_eval.step.left_alarm ? "【已返回，报警解除】" : "");
    }
    after_step();
    fence_eval_t r = s_eval;
    UNLOCK();
    return r;
}

float fence_run_margin_m(float gnss_on_s)
{
    return fence_margin_m(gnss_on_s < 0 ? 0.0f : gnss_on_s);
}

uint16_t fence_run_w_m(void)
{
    LOCK();
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    uint16_t w = f ? (f->w_m ? f->w_m : f->u_m) : 0;
    UNLOCK();
    return w;
}

static void watch_window(uint32_t now)
{
    if (s_watch_win_t0 == 0 || now - s_watch_win_t0 >= 3600) {
        s_watch_win_t0 = now ? now : 1;
        s_watch_used_s = 0;
    }
}

void fence_run_watch_charge(uint32_t s)
{
    LOCK();
    watch_window(ct_mono_s());
    if (!(ct_fence_key() != 0 && s_sm.st == FENCE_ST_ALARM)) s_watch_used_s += s;
    UNLOCK();
}

uint32_t fence_run_watch_left_s(void)
{
    LOCK();
    watch_window(ct_mono_s());
    uint32_t b = (uint32_t)CT_WATCH_BUDGET_MIN * 60U;
    uint32_t left = s_watch_used_s >= b ? 0 : b - s_watch_used_s;
    UNLOCK();
    return left;
}

bool fence_run_want_watch(double d, float vbat)
{
    LOCK();
    bool want = false;
    const char *why = "";
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (!f) {
        why = "没有围栏";
    } else if (fence_run_alarm()) {
        want = true; why = "报警中";
    } else {
        uint16_t w = f->w_m ? f->w_m : f->u_m;
        bool near = d < (double)w || s_sm.st == FENCE_ST_SUSPECT;
        if (!near) {
            why = "离边界远";
        } else if (fence_run_watch_left_s() == 0) {
            why = "这一小时的警戒预算用完了";
        } else if (vbat > 0.0f && vbat < CT_WATCH_VBAT_MIN) {
            why = "电池低";
        } else {
            want = true; why = d < 0 ? "在界外" : "在 W 以内";
        }
    }
    if (f && (want || d < (double)(f->w_m ? f->w_m : f->u_m)))
        ESP_LOGW(TAG, "距边界 %+.1f m，%s警戒（%s；预算剩 %lu s，电池 %.2f V）", d, want ? "进入" : "不进",
                 why, (unsigned long)fence_run_watch_left_s(), (double)vbat);
    UNLOCK();
    return want;
}

void fence_run_set_watch(bool on)
{
    LOCK();
    s_watch = on;
    s_watch_log_s = 0;
    if (!on) fence_sm_clear_counts(&s_sm);
    UNLOCK();
}

bool fence_run_watching(void) { return s_watch; }

bool fence_run_dist(double lat, double lng, double *d_out)
{
    LOCK();
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (f) *d_out = fence_signed_dist_m(f->pts, f->npts, lat, lng);
    UNLOCK();
    return f != NULL;
}

uint32_t fence_run_alarm_age_s(void)
{
    if (!fence_run_alarm()) return 0;
    return ct_mono_s() - s_sm.alarm_t0;
}

/* 0.6.2 起报警不再按时长分段（见 hardware_config.h「报警期间」），这里只剩 0 / 1 给日志用 */
int fence_run_alarm_phase(void)
{
    return fence_run_alarm() ? 1 : 0;
}

void fence_run_set_alarm_cap(uint32_t s)    { LOCK(); s_alarm_cap_s = s;  UNLOCK(); }
void fence_run_set_alarm_rpt_s(uint32_t s)  { LOCK(); s_alarm_rpt_iv = s; UNLOCK(); }

uint32_t fence_run_sleep_cap_s(bool latched)
{
    LOCK();
    uint32_t cap = 0;
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    switch (fence_run_alarm_phase()) {
        case 1:  /* 报警：报警流程定的（静止后每 10 min 看一次 / 电池低时 60 s） */
            cap = s_alarm_cap_s ? s_alarm_cap_s : CT_ALARM_STILL_FIX_S;
            break;
        default:
            /* 疑似出界、牛不动（长睡 A）：原来要等下一次走动 / 心跳才再看，
             * 现在额外每 CT_SUSPECT_STILL_S 秒醒来定位一次，最多 CT_SUSPECT_STILL_MAX 次 */
            if (f && s_sm.st == FENCE_ST_SUSPECT && !latched) {
                if (s_susp_still_n < CT_SUSPECT_STILL_MAX) {
                    s_susp_still_n++;
                    cap = CT_SUSPECT_STILL_S;
                    ESP_LOGI(TAG, "疑似出界、静止：%lu s 后再醒来定位（第 %u/%d 次）",
                             (unsigned long)cap, s_susp_still_n, CT_SUSPECT_STILL_MAX);
                } else {
                    ESP_LOGI(TAG, "疑似出界、静止：额外定位已做满 %d 次，等走动 / 心跳", CT_SUSPECT_STILL_MAX);
                }
            } else {
                s_susp_still_n = 0;
            }
            break;
    }
    UNLOCK();
    return cap;
}

bool fence_run_need_fix(void)
{
    LOCK();
    bool r = false;
    if (ct_fence_key() == 0) goto out;
    if (fence_sm_need_fix(&s_sm)) { r = true; goto out; }      /* 确认中 / 回来确认中 */
    if (fence_run_alarm()) r = true;                           /* 报警：每次醒来都定位（醒的间隔由 sleep cap 控制） */
out:
    UNLOCK();
    return r;
}

int fence_run_report_due(void)
{
    LOCK();
    int r = 0;
    if (ct_fence_key() != 0) {
        uint8_t sent = s_post_valid ? s_post_code : s_rpt_code;   /* 已投递还没出结果的按已报算，不重复投 */
        if (state_code() != sent) r = 1;
        else if (fence_run_alarm() &&
                 ct_mono_s() - s_alarm_rpt_s >= (s_alarm_rpt_iv ? s_alarm_rpt_iv : CT_ALARM_MOVE_RPT_S)) r = 2;
    }
    UNLOCK();
    return r;
}

uint8_t fence_run_state_code(void)
{
    LOCK();
    uint8_t c = state_code();
    UNLOCK();
    return c;
}

void fence_run_note_posted(uint8_t code)
{
    LOCK();
    s_post_valid = true;
    s_post_code = code;
    if (code) s_alarm_rpt_s = ct_mono_s();
    UNLOCK();
}

void fence_run_note_reported_code(uint8_t code, bool ok)
{
    LOCK();
    if (ok) {
        s_rpt_code = code;
        if (code && !s_post_valid) s_alarm_rpt_s = ct_mono_s();
    }
    if (s_post_valid && s_post_code == code) s_post_valid = false;   /* 失败了下一秒还会判到 due，重投 */
    UNLOCK();
}

void fence_run_note_reported(void)
{
    fence_run_note_reported_code(fence_run_state_code(), true);
}

void fence_run_conn_blink(bool on)
{
    s_conn_blink = on;
    if (!on) gpio_set_level(LED_CONN_PIN, 0);
}

bool fence_run_alarm(void)
{
    LOCK();
    bool r = ct_fence_key() != 0 && s_sm.st == FENCE_ST_ALARM;
    UNLOCK();
    return r;
}

void fence_run_add_json(cJSON *o)
{
    LOCK();
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (!f) { UNLOCK(); return; }
    cJSON *j = cJSON_AddObjectToObject(o, "fence");
    cJSON_AddStringToObject(j, "st", fence_sm_label(&s_sm));
    if (s_sm.st == FENCE_ST_ALARM) cJSON_AddNumberToObject(j, "alarm_s", ct_mono_s() - s_sm.alarm_t0);
    if (s_eval.evaluated) cJSON_AddNumberToObject(j, "d_m", round(s_eval.d_m * 10.0) / 10.0);
    cJSON_AddStringToObject(j, "src", src);
    cJSON_AddNumberToObject(j, "ver", f->ver);
    if (s_watch) cJSON_AddBoolToObject(j, "watch", true);
    UNLOCK();
}

/* ---------------- 报警期间的 light sleep ---------------- */

/* 距离 t（ms，从 0 起）之后下一个「亮 on_ms / 周期 period」边沿还有多少 ms */
static int64_t to_edge(int64_t t, int64_t on_ms, int64_t period)
{
    int64_t ph = t % period;
    return (ph < on_ms) ? (on_ms - ph) : (period - ph);
}

int fence_alarm_light_sleep(uint32_t seconds, bool stop_on_motion, bool stop_on_ri, uint32_t *used_s)
{
    buzzer_awake(false);
    light_sleep_keep_pins();             /* 0.6.2：模组供电 / DTR / GNSS 供电等在 light sleep 里保持（默认会被隔离） */

    gpio_set_direction(MOTION_SENSOR_INT1_PIN, GPIO_MODE_INPUT);
    gpio_pullup_dis(MOTION_SENSOR_INT1_PIN);
    gpio_pulldown_dis(MOTION_SENSOR_INT1_PIN);
    if (stop_on_motion) gpio_wakeup_enable(MOTION_SENSOR_INT1_PIN, GPIO_INTR_HIGH_LEVEL);
    uint32_t ri0 = modem_ri_edges();
    if (stop_on_ri) {
        gpio_intr_disable(MODEM_RI_PIN);                           /* 低电平唤醒期间别让中断一直进 */
        gpio_wakeup_enable(MODEM_RI_PIN, GPIO_INTR_LOW_LEVEL);
    }
    if (stop_on_motion || stop_on_ri) esp_sleep_enable_gpio_wakeup();

    ESP_LOGW(TAG, "报警中：light sleep 最多 %lu s（CONN_LED 闪、蜂鸣器间歇响）%s%s",
             (unsigned long)seconds, stop_on_motion ? "，动一下就提前醒" : "",
             stop_on_ri ? "，模组在线、来下行（RI）就醒" : "");
    uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);

    const int64_t t0  = esp_timer_get_time();
    const int64_t end = t0 + (int64_t)seconds * 1000000LL;
    const int64_t buz_period = CT_ALARM_BUZ_ON_MS + CT_ALARM_BUZ_OFF_MS;
    int64_t last_yield = t0;
    int why = 0;

    while (1) {
        int64_t now = esp_timer_get_time();
        if (now >= end) break;
        if (stop_on_motion && gpio_get_level(MOTION_SENSOR_INT1_PIN)) { why = 1; break; }
        if (stop_on_ri && (gpio_get_level(MODEM_RI_PIN) == 0 || modem_ri_edges() != ri0)) { why = 2; break; }

        int64_t ms = (now - t0) / 1000;
        gpio_set_level(LED_CONN_PIN, (ms % CT_ALARM_CONN_PERIOD_MS) < CT_ALARM_CONN_ON_MS ? 1 : 0);
        buzzer_set((ms % buz_period) < CT_ALARM_BUZ_ON_MS);

        int64_t next = to_edge(ms, CT_ALARM_CONN_ON_MS, CT_ALARM_CONN_PERIOD_MS);
        int64_t nb   = to_edge(ms, CT_ALARM_BUZ_ON_MS, buz_period);
        if (nb < next) next = nb;
        int64_t left_ms = (end - now) / 1000;
        if (left_ms < next) next = left_ms;
        if (next < 1) next = 1;

        /* 隔几秒让一次 CPU：IDLE 任务喂看门狗（TWDT 盯着 IDLE），代价约 10 ms */
        if (now - last_yield > 2000000LL) {
            vTaskDelay(1);
            last_yield = esp_timer_get_time();
            continue;
        }
        esp_sleep_enable_timer_wakeup((uint64_t)next * 1000ULL);
        esp_light_sleep_start();
    }

    gpio_set_level(LED_CONN_PIN, 0);
    buzzer_set(false);
    if (stop_on_motion) gpio_wakeup_disable(MOTION_SENSOR_INT1_PIN);
    if (stop_on_ri) {
        gpio_wakeup_disable(MODEM_RI_PIN);
        gpio_set_intr_type(MODEM_RI_PIN, GPIO_INTR_NEGEDGE);
        gpio_intr_enable(MODEM_RI_PIN);
    }
    if (stop_on_motion || stop_on_ri) esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    uint32_t used = (uint32_t)((esp_timer_get_time() - t0) / 1000000LL);
    if (used_s) *used_s = used;
    static const char *const names[] = { "到时间", "加速度计中断", "RI（来下行）" };
    ESP_LOGI(TAG, "light sleep 结束：%lu s（%s）", (unsigned long)used, names[why]);
    /* 0.6.2：开头停掉了醒着时的闪灯定时器。以前睡完一定深睡重启、重启时再打开；
     * 现在报警在线等待里被叫醒会直接回到醒着的警戒，不重新打开就不闪了 */
    if (fence_run_alarm()) buzzer_awake(true);
    return why;
}
