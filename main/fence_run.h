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

/* 快照判定：本轮拿到合格定位后调用。fix_s = GNSS 这次开了多久（秒，决定回来的余量 m；<0 按 0） */
fence_eval_t fence_run_eval(double lat, double lng, float fix_s);

bool fence_run_need_fix(void);      /* 这一轮醒来要强制定位：确认中，或报警期间到了定位时间 */
bool fence_run_alarm(void);         /* 正在报警（含 returning） */

/* ---- 0.5.6 ---- */
/* 有生效的围栏就算出 d（界内为正）返回 true，不推进状态机 */
bool     fence_run_dist(double lat, double lng, double *d_out);
/* 报警持续了多久；阶段 0 不在报警 / 1 一直开 / 2 每 2 min 开一次 / 3 走动 + 每 10 min */
uint32_t fence_run_alarm_age_s(void);
int      fence_run_alarm_phase(void);
/* 这一觉最多睡多久（0 = 不限制）：报警各阶段；疑似出界 + 静止（latched=0）时每 2 min 一次，最多 3 次 */
uint32_t fence_run_sleep_cap_s(bool latched);
/* 要不要上报：0 不用 / 1 状态变了（进入报警 / 解除；0.6.0 起 returning 不算）/ 2 报警中到了定期上报时间 */
int      fence_run_report_due(void);
void     fence_run_note_reported(void);     /* 上报成功后调用 */
void     fence_run_conn_blink(bool on);     /* 醒着时 CONN_LED 也按报警节奏闪 */
/* 0.8.0：放电前快响（on_ms 响 / on_ms 停，共 total_ms），完了恢复报警节奏。阻塞调用 */
void     fence_run_prebeep(uint32_t total_ms, uint32_t on_ms);

/* ---- 0.6.0：警戒模式（FENCE_LOGIC.md）---- */
/* 快速定位之后要不要进警戒：d < W 或在界外（疑似），预算没用完，电池够（vbat<=0 不判电池）。
 * 报警期间一律警戒（节奏由 mqtt_module.c 的报警流程定，0.6.2） */
bool     fence_run_want_watch(double d, float vbat);
/* 警戒中每秒调用一次：用最近几秒的中位位置推进状态机。gnss_on_s = GNSS 这次开了多久 */
fence_eval_t fence_run_watch_eval(double lat, double lng, float gnss_on_s);
/* 当前余量 m（警戒用；日志 / 退出条件「d > W + m」） */
float    fence_run_margin_m(float gnss_on_s);
uint16_t fence_run_w_m(void);                /* W（w_m 为 0 时退回 U），无围栏 0 */
/* 进 / 出警戒。出的时候清掉计数（秒计数和快照的点计数不能混用） */
void     fence_run_set_watch(bool on);
bool     fence_run_watching(void);
/* 警戒预算：不在报警时每秒扣 1 s；返回本小时还剩多少秒 */
void     fence_run_watch_charge(uint32_t s);
uint32_t fence_run_watch_left_s(void);
/* 后台上报（0.6.0）：投递时取状态码（0 不在报警 / 1 报警中）并 note_posted，
 * 发完交回 note_reported_code。投递了还没出结果时 report_due 不再重复要求上报 */
uint8_t  fence_run_state_code(void);
void     fence_run_note_posted(uint8_t code);
void     fence_run_note_reported_code(uint8_t code, bool ok);

/* telemetry 里的 "fence" 对象。没有生效的围栏就不加 */
void fence_run_add_json(cJSON *o);

/* 报警期间代替 deep sleep：light sleep 最多 seconds 秒，期间按节奏闪灯。
 * stop_on_motion = true 时 IO17（加速度计锁存中断）变高就提前结束（对应 ext1 的长睡）。
 * 返回实际睡了多少秒。结束时两颗灯都灭。 */
/* 报警期间的 light sleep（灯照闪）。返回 0 到时间 / 1 加速度计中断 / 2 RI（模组吐了通知，可能来了下行） */
int fence_alarm_light_sleep(uint32_t seconds, bool stop_on_motion, bool stop_on_ri, uint32_t *used_s);
/* 0.6.2：报警流程设置这一觉最多睡多久、定期位置间隔（0 = 默认） */
void fence_run_set_alarm_cap(uint32_t s);
void fence_run_set_alarm_rpt_s(uint32_t s);

#endif /* FENCE_RUN_H */
