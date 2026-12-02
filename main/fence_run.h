#ifndef FENCE_RUN_H
#define FENCE_RUN_H

#include <stdint.h>
#include <stdbool.h>
#include "fence_logic.h"
#include "cJSON.h"

/* ================= 电子围栏：运行时（状态、报警输出、light sleep） =================
 * 判定状态放 RTC 内存（深睡不丢）；进入 / 解除报警时另存一份到 NVS，复位后报警还在。
 * 围栏（单只 / 全群）换了或关了 → 状态清零、报警解除。
 * 本版只报警（CONN_LED 闪 + ESP_LED 模拟蜂鸣器），不碰任何围栏高压引脚。
 * ================================================================================== */

/* 开机调用一次（ct_cfg_load 之后、gpio_init 之后） */
void fence_run_init(void);

/* 下行处理完之后调用：生效的围栏变了就重置状态。
 * 返回 true = 刚刚换成了一个新的（有效的）围栏，调用方可以用手头的定位马上重判 */
bool fence_run_sync(void);

typedef struct {
    bool         evaluated;    /* 本轮用一个有效定位判过 */
    double       d_m;          /* 到边界距离，界内为正 */
    fence_step_t step;
} fence_eval_t;

/* 本轮拿到合格定位后调用 */
fence_eval_t fence_run_eval(double lat, double lng);

bool fence_run_need_fix(void);      /* 有确认在进行中：下一轮醒来要强制定位 */
bool fence_run_alarm(void);         /* 正在报警 */

/* telemetry 里的 "fence" 对象。没有生效的围栏就不加 */
void fence_run_add_json(cJSON *o);

/* 报警期间代替 deep sleep：light sleep 最多 seconds 秒，期间按节奏闪灯。
 * stop_on_motion = true 时 IO17（加速度计锁存中断）变高就提前结束（对应 ext1 的长睡）。
 * 返回实际睡了多少秒。结束时两颗灯都灭。 */
uint32_t fence_alarm_light_sleep(uint32_t seconds, bool stop_on_motion);

#endif /* FENCE_RUN_H */
