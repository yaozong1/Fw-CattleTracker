#ifndef FENCE_HV_H
#define FENCE_HV_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware_config.h"

/* ================= 高压块：生产固件里的一次放电（0.8.0） =================
 * 时序和止损照抄 STIM_TEST 的 fire()（stim_test.c，12-08 / 12-31 台架验证过）：
 *   开 ISO 5V + 12V → 等 FENCE_BENCH_12V_SETTLE_MS → 最多 CT_STIM_HV_READY_MS 等 DONE 变高
 *   每发：DONE 必须高 → 充电到 DONE 低（FENCE_BENCH_FIRE_MIN_MS ~ FENCE_BENCH_FIRE_CHARGE_MAX_MS）→ 触发可控硅
 *   任何一发异常就停；收尾关 12V / ISO、引脚回安全态
 * 只有 stim_run.c 调用。调用方负责所有许可 / 条件检查。 */

typedef struct {
    int         shots;                          /* 实际触发了几发 */
    int32_t     chg_us[CT_STIM_PULSES_MAX];     /* 每发充电时间，-1 = 超时 / 没打 */
    const char *why;                            /* "" = 正常；否则 hv_not_ready / chg_timeout / chg_early / done_low_before / d25_not_fitted */
} fence_hv_result_t;

/* pulses 发，两发起点间隔至少 gap_ms。返回 true = 全部正常打完 */
bool fence_hv_burst(int pulses, uint32_t gap_ms, fence_hv_result_t *r);

#endif /* FENCE_HV_H */
