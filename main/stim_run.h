#ifndef STIM_RUN_H
#define STIM_RUN_H

#include <stdint.h>
#include <stdbool.h>
#include "cJSON.h"
#include "ct_proto.h"

/* ================= 电击：判断 + 计数（0.8.0，FENCE_LOGIC.md §11） =================
 * 只在警戒模式里、每秒调一次 stim_run_tick()（mqtt_module.c fence_watch_run）。
 * 到了检查时间就按 §11.2 逐条检查，全过 → 快响 1 s → fence_hv_burst()（CT_STIM_DRYRUN=1 时只走流程不放电）。
 * 要上报的条目通过 out 返回，由调用方投递（upload_post）。
 * 事件状态放 RTC（深睡保留）；滚动 24 h 计数另存 NVS（断电重启接着算）。 */

typedef struct {
    ct_reason_t  reason;      /* CT_REASON_STIM / STIM_SUP / ESCAPE */
    ct_stim_ev_t ev;
} stim_out_t;

/* alarm = 正在报警；have_d = 本秒有可信的距离（最近 3 s 有合格点）；d_m 界内为正；on_s = GNSS 开了多久；
 * lowbat = 低电量保护档位（0 正常）。返回 out 里填了几条（0~2） */
int  stim_run_tick(bool alarm, bool have_d, double d_m, float on_s, int lowbat, stim_out_t out[2]);

/* status 里的 "stim": {en, all_en, warn_s, pulses, max_ev, gap_s, day_max, day_n, dry} */
void stim_run_add_status_json(cJSON *o);

uint16_t stim_run_day_n(void);

/* telemetry 的 "fence" 对象里加：stim_n（这次出界已电击几次，>0 才带）、escape（已放满停止，true 才带） */
void stim_run_add_fence_json(cJSON *fence);

#endif /* STIM_RUN_H */
