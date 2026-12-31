#ifndef BUZZER_TEST_H
#define BUZZER_TEST_H

/* 蜂鸣器测试固件（BUZZER_TEST = 1，hardware_config.h）。
 * 不联网、不定位、不进睡眠，只驱动报警输出：
 *   状态 1：报警节奏（和正式固件一样）：蜂鸣器（V1.1 IO18 / V1.0 IO46）1 s 响 / 2 s 停，CONN_LED（IO45）每秒亮 0.1 s
 *   状态 2：蜂鸣器一直开（量蜂鸣器稳态电流 / 听音量）
 *   状态 3：全关（量基线电流）
 * 单击 IO0 依次切换 1 → 2 → 3 → 1。上电进状态 1。 */
void buzzer_test_start(void);

#endif /* BUZZER_TEST_H */
