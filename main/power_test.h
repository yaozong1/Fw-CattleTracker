#ifndef POWER_TEST_H
#define POWER_TEST_H

/* 功耗测试固件（POWER_TEST = 1，hardware_config.h）。
 * 单击 IO0 依次切换 7 个状态，ESP_LED 闪 N 下 = 第 N 个状态；UART0 打印状态、电池电压、定位。
 * 不进深睡，不跑正常的定位上报流程。说明见 POWER_TEST.md。 */
void power_test_start(void);

#endif /* POWER_TEST_H */
