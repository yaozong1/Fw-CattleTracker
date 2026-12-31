#include "fence_hv.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "gpio_module.h"

static const char *TAG = "HV";

static inline int64_t now_us(void) { return esp_timer_get_time(); }

static bool wait_done_high(int64_t max_us)
{
    int64_t t0 = now_us();
    while (gpio_get_level(FENCE_CHARGE_DONE_PIN) == 0) {
        if (now_us() - t0 >= max_us) return false;
        esp_rom_delay_us(50);
    }
    return true;
}

static int64_t charge_until_done(uint32_t max_ms)
{
    gpio_set_level(FENCE_TRIG_PIN, 0);          /* 充电期间绝不允许触发 */
    int64_t t0 = now_us();
    int64_t t_done = -1;
    gpio_set_level(FENCE_CHARGE_EN_PIN, 1);
    while ((now_us() - t0) < (int64_t)max_ms * 1000) {
        if (gpio_get_level(FENCE_CHARGE_DONE_PIN) == 0) {
            t_done = now_us() - t0;
            break;
        }
        esp_rom_delay_us(50);
    }
    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);     /* 无论如何，收尾必须拉低 */
    return t_done;
}

static void do_trigger(void)
{
    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);
    esp_rom_delay_us(FENCE_BENCH_FIRE_SETTLE_US);   /* 让 LT3750 彻底停止开关 */
    gpio_set_level(FENCE_TRIG_PIN, 1);
    esp_rom_delay_us(FENCE_BENCH_FIRE_TRIG_US);
    gpio_set_level(FENCE_TRIG_PIN, 0);
    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);
}

bool fence_hv_burst(int pulses, uint32_t gap_ms, fence_hv_result_t *r)
{
    if (pulses < 1) pulses = 1;
    if (pulses > CT_STIM_PULSES_MAX) pulses = CT_STIM_PULSES_MAX;
    r->shots = 0;
    r->why = "";
    for (int i = 0; i < CT_STIM_PULSES_MAX; ++i) r->chg_us[i] = -1;

    if (!FENCE_BENCH_D25_FITTED) { r->why = "d25_not_fitted"; return false; }

    fence_iso_enable(true);                      /* 触发链路先通电 */
    fence_12v_enable(true);
    vTaskDelay(pdMS_TO_TICKS(FENCE_BENCH_12V_SETTLE_MS));
    if (!wait_done_high((int64_t)CT_STIM_HV_READY_MS * 1000)) {
        fence_12v_enable(false);
        fence_iso_enable(false);
        fence_pins_safe_init();
        r->why = "hv_not_ready";
        ESP_LOGE(TAG, "开 12V 后 DONE 一直是低：高压块没就绪，不放电");
        return false;
    }

    UBaseType_t prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, configMAX_PRIORITIES - 1);
    /* ======== 时序敏感段：不要插入任何打印 ======== */
    int64_t iv = (int64_t)gap_ms * 1000;
    for (int i = 0; i < pulses; ++i) {
        int64_t st = now_us();
        if (!wait_done_high(5000)) { r->why = "done_low_before"; break; }
        int64_t us = charge_until_done(FENCE_BENCH_FIRE_CHARGE_MAX_MS);
        r->chg_us[i] = (us < 0) ? -1 : (int32_t)us;
        do_trigger();                            /* 异常时也触发一次：电容里有电，放掉比留着安全 */
        r->shots++;
        if (us < 0) { r->why = "chg_timeout"; break; }
        if (us < (int64_t)FENCE_BENCH_FIRE_MIN_MS * 1000) { r->why = "chg_early"; break; }
        if (i < pulses - 1) {
            while ((now_us() - st) < iv) esp_rom_delay_us(50);
        }
    }
    /* ======== 时序敏感段结束 ======== */
    vTaskPrioritySet(NULL, prio);

    gpio_set_level(FENCE_CHARGE_EN_PIN, 0);
    gpio_set_level(FENCE_TRIG_PIN, 0);
    fence_12v_enable(false);
    fence_iso_enable(false);
    fence_pins_safe_init();

    ESP_LOGW(TAG, "放电 %d/%d 发%s%s", r->shots, pulses, r->why[0] ? "，停在：" : "", r->why);
    return r->why[0] == 0;
}
