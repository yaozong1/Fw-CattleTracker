#ifndef GPIO_MODULE_H
#define GPIO_MODULE_H

#include <stdint.h>
#include <stdbool.h>

// GPIO控制函数
void gpio_init(void);
void led_set(int led_pin, bool state);
bool button_is_pressed(void);
void power_control_init(void);

// LED控制函数（led1 = ESP_LED/IO46, led3 = CONN_LED/IO45）
void led1_on(void);
void led1_off(void);
void led3_on(void);
void led3_off(void);

// 闪烁指定 LED 若干次，结束后恢复闪烁之前的亮灭状态
void led_blink(int led_pin, int times, uint32_t on_ms, uint32_t off_ms);

// 蜂窝模组电源控制（IO48 低有效：0 = 打开 3.8V 供电）
void modem_power_enable(bool on);
bool modem_is_powered(void);

// GNSS 状态引脚
int  gnss_get_3dfix_level(void);
int  gnss_get_geofence_level(void);
int  gnss_get_jam_level(void);
/* 充电检测（0.6.0）：1 = 接着充电器、正在充电，0 = 没在充电（没接 / 充满），-1 = 这个板子没开（CT_CHG_DET=0） */
int  chg_det_read(void);

/* 充电状态（V1.1 能分出充满；V1.0 只有 CHG_ST_CHARGING / CHG_ST_NONE） */
typedef enum {
    CHG_ST_NA = -1,       /* 这个板子没有充电检测（CT_CHG_DET=0） */
    CHG_ST_NONE = 0,      /* 没接充电器 / 充电器没输出（V1.0 上也包括充满） */
    CHG_ST_CHARGING = 1,  /* CHRG 低 */
    CHG_ST_FULL = 2,      /* DONE 低（只有 V1.1） */
    CHG_ST_ERR = 3,       /* CHRG 和 DONE 都低，不应出现（只有 V1.1） */
} chg_state_t;
chg_state_t chg_det_state(void);
const char *chg_state_str(chg_state_t st);   /* "chg" / "full" / "none" / "err" */

/* 蜂鸣器：V1.1 = IO18（有源直接开关 / 无源 PWM），V1.0 = ESP_LED 模拟 */
void buzzer_set(bool on);

/* 模组 RI（IO39，0.6.1）：每吐一条 URC 拉低约 120 ms。上电默认是 JTAG MTCK，modem_ri_init() 切成 GPIO、
 * 用下降沿中断计数。只当「可能有事」的提示（实测每条消息约 2 个下降沿），以查缓存为准。 */
void     modem_ri_init(void);
uint32_t modem_ri_edges(void);

/* 模组 DTR（IO40，0.6.2）：默认是 JTAG MTDO，第一次用时切成 GPIO。
 * 低 = 模组保持醒着；高 + AT+QSCLK=1 = 允许模组睡（在线待命）。模组断电时保持低 */
void modem_dtr_set(int level);
/* light sleep 期间要保持电平 / 功能的引脚（模组供电和控制、GNSS 供电、LED、围栏、按键、RI、IO17）。
 * 默认 GPIO 在 sleep 时被隔离，模组供电脚浮空会掉电（recv_test 实测这一组能让模组在 light sleep 里保持在线） */
void light_sleep_keep_pins(void);

// 电子围栏引脚安全状态（充电关闭、不触发）
void fence_pins_safe_init(void);
// LT3750 DONE# 为低电平表示充电完成
bool fence_charge_done(void);

/* ---- deep sleep 引脚保持 ----
 * ESP32-S3 只有 IO0~IO21 是 RTC GPIO，深睡期间只有它们能靠 hold 维持电平，
 * 其余引脚一律浮空。进 deep sleep 前调 prepare，醒来 gpio_init() 后调 release。 */
void deep_sleep_prepare_pins(void);
void deep_sleep_release_pins(void);

// 电子围栏电源轨（12V_EN + 5V0_ISO_EN）。
// 只开/关供电轨，CHARGE 与 TRIG 始终保持低电平，不会充电也不会放电。
void fence_rails_enable(bool on);

// 单独控制两条供电轨（台架测试用；fence_rails_enable 内部也走这两个）
// 注意：D25 未焊时不要打开 12V —— MT3608 没有输出通路会持续雪崩。
void fence_iso_enable(bool on);
void fence_12v_enable(bool on);
bool fence_iso_is_on(void);
bool fence_12v_is_on(void);
bool fence_rails_are_on(void);

// Trig 方波测试：拉高 on_ms、拉低 off_ms，重复 times 次，结束后保证停在低电平。
// 用于没接变压器时验证 PC817 / 可控硅驱动这段电路。
// CHARGE (IO9) 在整个过程中保持低电平，储能电容不会被充电。
void fence_trig_pulse_train(int times, uint32_t on_ms, uint32_t off_ms);

#endif // GPIO_MODULE_H
