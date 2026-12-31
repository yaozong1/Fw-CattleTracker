/* 蜂鸣器测试固件（BUZZER_TEST = 1）。说明见 buzzer_test.h。
 * 节奏用正式固件同一组参数（CT_ALARM_BUZ_ON_MS / _OFF_MS / CT_ALARM_CONN_ON_MS / _PERIOD_MS），
 * 改 hardware_config.h 里的这几个值，正式固件和测试一起变。
 * 模组 3.8 V 轨保持关（gpio_init 之后就是关的）；GNSS 供电是开着的（gpio_init 默认），量电流时看差值。 */
#include "buzzer_test.h"
#include "hardware_config.h"
#include "gpio_module.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "BUZTEST";
static volatile int s_state;            /* 0 / 1 / 2 = 状态 1 / 2 / 3 */

static void print_state(void)
{
    static const char *const names[] = {
        "状态 1/3：报警节奏 —— 蜂鸣器（V1.1 IO18 / V1.0 IO46）响 1 s / 停 2 s，CONN_LED 每秒亮 0.1 s",
        "状态 2/3：蜂鸣器（V1.1 IO18 / V1.0 IO46）一直开 —— 量稳态电流、听音量",
        "状态 3/3：全关 —— 量基线电流",
    };
    ESP_LOGW(TAG, "==================================================");
    ESP_LOGW(TAG, " %s", names[s_state]);
    ESP_LOGW(TAG, " （单击 IO0 切到下一个状态）");
    ESP_LOGW(TAG, "==================================================");
}

static void button_task(void *pv)
{
    (void)pv;
    gpio_set_direction(BUTTON_PIN, GPIO_MODE_INPUT);
    gpio_set_pull_mode(BUTTON_PIN, GPIO_PULLUP_ONLY);
    int low_ms = 0;
    while (1) {
        if (gpio_get_level(BUTTON_PIN) == 0) {
            low_ms += 20;
        } else {
            if (low_ms >= 40) {              /* 松开时算一次单击（按下 ≥ 40 ms 防抖） */
                s_state = (s_state + 1) % 3;
                print_state();
            }
            low_ms = 0;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void buzzer_test_start(void)
{
    ESP_LOGW(TAG, "******** 蜂鸣器测试固件（BUZZER_TEST=1）：单击 IO0 切换状态 ********");
    buzzer_set(false);
    gpio_set_level(LED_CONN_PIN, 0);
    s_state = 0;
    print_state();
    xTaskCreate(button_task, "buz_btn", 2048, NULL, 6, NULL);

    const int64_t buz_period = CT_ALARM_BUZ_ON_MS + CT_ALARM_BUZ_OFF_MS;
    int last = -1;
    while (1) {
        int st = s_state;
        int64_t ms = esp_timer_get_time() / 1000;
        int buz = 0, conn = 0;
        if (st == 0) {
            buz  = (ms % buz_period) < CT_ALARM_BUZ_ON_MS;
            conn = (ms % CT_ALARM_CONN_PERIOD_MS) < CT_ALARM_CONN_ON_MS;
        } else if (st == 1) {
            buz = 1;
        }
        buzzer_set(buz);
        gpio_set_level(LED_CONN_PIN, conn);
        if (st == 0 && buz != last) {
            ESP_LOGI(TAG, "蜂鸣器 %s", buz ? "响" : "停");
        }
        last = (st == 0) ? buz : -1;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}
