#ifndef GNSS_DIAG_H
#define GNSS_DIAG_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware_config.h"

/* ================= GNSS 诊断（2026-11-30） =================
 * 查静止漂移：GNSS 连续开 N 分钟，每秒的 GGA + 每 CT_DIAG_SAT_EVERY_S 秒的逐星数据
 * 写进 Flash 分区 diaglog，回来用 P2（USB）导出。
 *
 * 流程（gnss_diag_run）：
 *   1. 记下版本号（NVS，一次性）→ 发 status：diag.state = running
 *   2. EG800 断电，擦分区，RESET_N 唤醒 GNSS，开始记录
 *   3. 最后 CT_DIAG_MODEM_LAST_MIN 分钟 EG800 上电注网（看 LTE 干扰）
 *   4. 到点 / 电池过低 → 写汇总 → 发 status：diag.state = done + 汇总
 *   返回时 GNSS 醒着、EG800 开着，由调用方送回 Backup / 关机。
 *
 * 导出：P2 接电脑，复位（或打开 idf.py monitor 自动复位），开机 15 s 内在 USB 口输入
 *   info  看记录概况 / dump  打印 CSV / erase  清空 / go  继续启动
 * ========================================================== */

#if CT_GNSS_DIAG

struct cJSON;

/* 周期任务在上报之后调用。阻塞 minutes 分钟（加上模组开关机）。
 * 调用时必须持有模组总线锁、EG800 是开着的（刚上报完）。 */
void gnss_diag_run(uint32_t ver, uint16_t minutes);

/* 星座对比实验（diag 下行 mode = "exp"）：调用条件和 gnss_diag_run 一样。
 * 用同一个 Flash 分区（会覆盖上一次诊断的记录），汇总也走 status.diag（mode = "exp"）。 */
#include "ct_config.h"
void gnss_exp_run(const ct_diag_req_t *req);

/* status 里加 "diag" 对象：诊断进行中，或者 Flash 里最近一次诊断的汇总。没做过就不加 */
void gnss_diag_add_status(struct cJSON *status);

/* 上电 / 复位时调用：P2 接着电脑就在 USB 口开一个导出窗口，没接就立刻返回 */
void gnss_diag_usb_window(uint32_t window_ms);

#endif

#endif /* GNSS_DIAG_H */
