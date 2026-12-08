#ifndef STIM_TEST_H
#define STIM_TEST_H

/* 电击测试固件（STIM_TEST = 1，hardware_config.h）—— 操作见 STIM_TEST.md
 *
 * 目的：模拟「出界 → 蜂鸣器报警 10 s → 电击」，然后检查放电的强干扰有没有把其他部件
 * 打坏 / 打掉线 / 打复位。出界是按键模拟的，不看 GNSS 位置、不看 stim 许可。
 *
 * 开机：GNSS 开着输出、加速度计按生产配置布防、模组注网 + MQTT 长连接（不睡，DTR 低）。
 * 按键（IO0）：
 *   单击            → arm（60 s 内有效，CONN_LED 快闪）；已 arm 时单击 = 取消
 *   已 arm 时双击   → 跑 1 轮
 *   已 arm 时长按 2 s → 自动连跑 STIM_TEST_AUTO_ROUNDS 轮（间隔 STIM_TEST_AUTO_GAP_S）；跑的时候单击 = 跑完这轮就停
 *   没 arm 时长按 2 s → 累计计数清零（计数存在 NVS，重启不丢）
 * 每一轮：放电前快照 → 上报 alarm(test) → 报警节奏 10 s → 10 连发 → +1 s / +10 s 两次检查
 *        → 放电后在线到 +STIM_TEST_DL_WINDOW_S 秒看下行（可以在云端点一次 Send config）→ 判定 → telemetry(reason=stim_test) + status
 *
 * 结果：status.stim_test（累计 + 最近一轮摘要）、telemetry.stim_test（每轮明细）。
 * 生产固件（STIM_TEST = 0）不编译这些代码，消息里也没有这些字段。 */

#include "cJSON.h"

void stim_test_start(void);

/* ct_proto.c 在组 status / telemetry 时调用 */
void stim_test_add_status(cJSON *o);
void stim_test_add_round(cJSON *o);

#endif /* STIM_TEST_H */
