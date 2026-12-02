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

static const char *TAG = "FENCE";

#define FSM_MAGIC   0x4653u          /* "FS" */
#define NVS_NS      "ct"
#define NVS_KEY_FSM "fsm"

/* ---- RTC：深睡不丢 ---- */
RTC_DATA_ATTR static uint16_t   s_magic;
RTC_DATA_ATTR static uint32_t   s_key;      /* 这份状态属于哪个围栏（ct_fence_key） */
RTC_DATA_ATTR static fence_sm_t s_sm;

/* ---- 本轮 ---- */
static fence_eval_t       s_eval;
static esp_timer_handle_t s_buz_timer;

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
 * 只管 ESP_LED（蜂鸣器）。CONN_LED 醒着时照常做开机 / 上报指示，报警闪烁只在 light sleep 里。 */
static bool buz_level(int64_t ms)
{
    return (ms % (CT_ALARM_BUZ_ON_MS + CT_ALARM_BUZ_OFF_MS)) < CT_ALARM_BUZ_ON_MS;
}

static void buz_cb(void *arg)
{
    (void)arg;
    gpio_set_level(LED_ESP_PIN, buz_level(esp_timer_get_time() / 1000) ? 1 : 0);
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
        gpio_set_level(LED_ESP_PIN, 0);
    }
}

/* ---------------- 状态 ---------------- */

static void reset_state(const char *why)
{
    bool was_alarm = (s_sm.st == FENCE_ST_ALARM);
    memset(&s_sm, 0, sizeof(s_sm));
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
            }
            nvs_close(h);
        }
    }
    fence_run_sync();

    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (f) {
        ESP_LOGI(TAG, "围栏：%s v%lu，%u 点，U=%u m，N=%u｜状态 %s%s",
                 src, (unsigned long)f->ver, f->npts, f->u_m, f->n_confirm,
                 fence_st_str((fence_st_t)s_sm.st), s_sm.st == FENCE_ST_ALARM ? "【报警中】" : "");
    } else {
        ESP_LOGI(TAG, "围栏：无（%s）", src);
    }
    if (s_sm.st == FENCE_ST_ALARM) buzzer_awake(true);
}

bool fence_run_sync(void)
{
    uint32_t k = ct_fence_key();
    if (k != s_key) {
        reset_state(k ? "生效的围栏换了" : "围栏已关闭 / 没有围栏");
        return k != 0;
    }
    return false;
}

fence_eval_t fence_run_eval(double lat, double lng)
{
    memset(&s_eval, 0, sizeof(s_eval));
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (!f) return s_eval;

    s_eval.evaluated = true;
    s_eval.d_m  = fence_signed_dist_m(f->pts, f->npts, lat, lng);
    s_eval.step = fence_sm_step(&s_sm, s_eval.d_m, f->u_m, f->n_confirm);

    ESP_LOGW(TAG, "围栏判定：距边界 %+.1f m（U=%u）→ %s → %s%s%s",
             s_eval.d_m, f->u_m,
             fence_st_str(s_eval.step.before), fence_st_str(s_eval.step.after),
             s_eval.step.entered_alarm ? "【出界报警】" : "",
             s_eval.step.left_alarm ? "【已返回，报警解除】" : "");
    if (s_sm.out_cnt || s_sm.in_cnt) {
        ESP_LOGI(TAG, "  确认中：界外 %u/%u，回到界内 %u/%u，下一轮醒来强制定位",
                 s_sm.out_cnt, f->n_confirm, s_sm.in_cnt, f->n_confirm);
    }
    if (s_eval.step.entered_alarm || s_eval.step.left_alarm) {
        nvs_save();
        buzzer_awake(s_eval.step.entered_alarm);
    }
    return s_eval;
}

bool fence_run_need_fix(void)
{
    return ct_fence_key() != 0 && fence_sm_need_fix(&s_sm);
}

bool fence_run_alarm(void)
{
    return ct_fence_key() != 0 && s_sm.st == FENCE_ST_ALARM;
}

void fence_run_add_json(cJSON *o)
{
    const char *src;
    const ct_fence_t *f = ct_fence_effective(&src);
    if (!f) return;
    cJSON *j = cJSON_AddObjectToObject(o, "fence");
    cJSON_AddStringToObject(j, "st", fence_st_str((fence_st_t)s_sm.st));
    if (s_eval.evaluated) cJSON_AddNumberToObject(j, "d_m", round(s_eval.d_m * 10.0) / 10.0);
    cJSON_AddStringToObject(j, "src", src);
    cJSON_AddNumberToObject(j, "ver", f->ver);
}

/* ---------------- 报警期间的 light sleep ---------------- */

/* 距离 t（ms，从 0 起）之后下一个「亮 on_ms / 周期 period」边沿还有多少 ms */
static int64_t to_edge(int64_t t, int64_t on_ms, int64_t period)
{
    int64_t ph = t % period;
    return (ph < on_ms) ? (on_ms - ph) : (period - ph);
}

uint32_t fence_alarm_light_sleep(uint32_t seconds, bool stop_on_motion)
{
    buzzer_awake(false);

    gpio_set_direction(MOTION_SENSOR_INT1_PIN, GPIO_MODE_INPUT);
    gpio_pullup_dis(MOTION_SENSOR_INT1_PIN);
    gpio_pulldown_dis(MOTION_SENSOR_INT1_PIN);
    if (stop_on_motion) {
        gpio_wakeup_enable(MOTION_SENSOR_INT1_PIN, GPIO_INTR_HIGH_LEVEL);
        esp_sleep_enable_gpio_wakeup();
    }

    ESP_LOGW(TAG, "报警中：light sleep 最多 %lu s（CONN_LED 闪、ESP_LED 模拟蜂鸣器）%s",
             (unsigned long)seconds, stop_on_motion ? "，动一下就提前醒" : "");
    uart_wait_tx_idle_polling(CONFIG_ESP_CONSOLE_UART_NUM);

    const int64_t t0  = esp_timer_get_time();
    const int64_t end = t0 + (int64_t)seconds * 1000000LL;
    const int64_t buz_period = CT_ALARM_BUZ_ON_MS + CT_ALARM_BUZ_OFF_MS;
    int64_t last_yield = t0;
    bool moved = false;

    while (1) {
        int64_t now = esp_timer_get_time();
        if (now >= end) break;
        if (stop_on_motion && gpio_get_level(MOTION_SENSOR_INT1_PIN)) { moved = true; break; }

        int64_t ms = (now - t0) / 1000;
        gpio_set_level(LED_CONN_PIN, (ms % CT_ALARM_CONN_PERIOD_MS) < CT_ALARM_CONN_ON_MS ? 1 : 0);
        gpio_set_level(LED_ESP_PIN,  (ms % buz_period) < CT_ALARM_BUZ_ON_MS ? 1 : 0);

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
    gpio_set_level(LED_ESP_PIN, 0);
    if (stop_on_motion) {
        gpio_wakeup_disable(MOTION_SENSOR_INT1_PIN);
        esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_GPIO);
    }
    uint32_t used = (uint32_t)((esp_timer_get_time() - t0) / 1000000LL);
    ESP_LOGI(TAG, "light sleep 结束：%lu s%s", (unsigned long)used, moved ? "（加速度计中断）" : "");
    return used;
}
