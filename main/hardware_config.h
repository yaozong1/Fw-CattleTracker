#ifndef HARDWARE_CONFIG_H
#define HARDWARE_CONFIG_H

/* =====================================================================
 * Cattle Tracker (Cattle_T) 硬件配置
 * ---------------------------------------------------------------------
 * 主控   : ESP32-S3-MINI-1 (U25)
 * 蜂窝   : Quectel EG800  (J10)  —— 经 TXB0108 (U11) 1V8/3V3 电平转换
 * GNSS   : LC760Z (U20)   —— 供电由 LP5907 (U21) 使能控制
 * 加速度 : LIS2DH12TR (U13) I2C
 * 电子围栏: LT3750 (U12) 电容充电 + BT151 可控硅 + PC817 隔离触发
 *
 * 本板没有 CAN / RS485 / IGN / Immobilizer 光耦，相关代码已在移植时裁剪。
 * ===================================================================== */

/* ---------------- 硬件版本（2026-12-25，分支 TrackerV1.1_Fw） ----------------
 * 10 = V1.0（CT-001 / CT-002）：IO4 飞线做充电检测（拆 R50），ESP_LED（IO46）模拟蜂鸣器
 * 11 = V1.1（KiCad 分支 p1.1）：和 V1.0 比只多了 4 个脚 ——
 *        IO21 CHRG_DET（CN3163 ~CHRG）/ IO26 DONE_DET（~DONE）/ IO16 CHG_ISET（充电电流）/ IO18 BUZZER（Q10 低边）
 *      IO4 接回 GNSS JAM_IND（R50 装回），不能再当充电检测读。
 * 这个分支默认 11；给 V1.0 的板子编固件时改成 10（其余代码不用动）。 */
#ifndef CT_HW_REV
#define CT_HW_REV 11
#endif

/* ---------------- 按键 / 指示灯 ---------------- */
#ifndef BUTTON_PIN
#define BUTTON_PIN 0                 // IO0  -> SW2 到 GND，内部上拉，低有效
#endif

#ifndef LED_ESP_PIN
#define LED_ESP_PIN 46               // IO46 -> D3 (ESP_LED)，高有效
#endif

/* IO0 按键手势参数（双击 -> 打开围栏供电轨） */
#ifndef BUTTON_POLL_MS
#define BUTTON_POLL_MS 10            // 轮询周期
#endif
#ifndef BUTTON_DEBOUNCE_MS
#define BUTTON_DEBOUNCE_MS 30        // 去抖时间
#endif
#ifndef BUTTON_DBLCLICK_WINDOW_MS
#define BUTTON_DBLCLICK_WINDOW_MS 400 // 两次按下之间的最大间隔
#endif
#ifndef BUTTON_LONGPRESS_MS
#define BUTTON_LONGPRESS_MS 2000     // 长按判定门限
#endif
#ifndef BUTTON_LONGPRESS_OFF
#define BUTTON_LONGPRESS_OFF 1       // 1 = 长按把围栏供电轨关回安全状态
#endif
#ifndef BUTTON_ACK_BLINK_TIMES
#define BUTTON_ACK_BLINK_TIMES 3     // 动作确认闪烁次数
#endif
#ifndef BUTTON_ACK_BLINK_ON_MS
#define BUTTON_ACK_BLINK_ON_MS 120
#endif
#ifndef BUTTON_ACK_BLINK_OFF_MS
#define BUTTON_ACK_BLINK_OFF_MS 120
#endif
// 自测开关：1 = 只跑工厂自测任务，0 = 跑正常业务
// 定义提前到这里，因为下面的双击动作要跟着它走
#ifndef SELFTEST
#define SELFTEST 0
#endif

/* ---- IO0 双击的动作 ----
 *   业务模式 (SELFTEST=0) → 手动向 MQTT 发一条 payload，完全不碰可控硅
 *   自测模式 (SELFTEST=1) → 由 SELFTEST_DBLCLICK_MQTT 决定：
 *        1 = 联网发一条 MQTT（用来在台面上验证模组联网和上报）
 *        0 = 打开围栏供电轨 + Trig 方波（可控硅测试）
 * 想要别的组合就显式覆盖下面两个宏（同时置 1 也能编，两件事会依次做）。 */
#ifndef SELFTEST_DBLCLICK_MQTT
#define SELFTEST_DBLCLICK_MQTT 1
#endif

#ifndef BUTTON_DBLCLICK_FENCE_TEST
#define BUTTON_DBLCLICK_FENCE_TEST   (SELFTEST && !SELFTEST_DBLCLICK_MQTT)
#endif
#ifndef BUTTON_DBLCLICK_MQTT_PUBLISH
#define BUTTON_DBLCLICK_MQTT_PUBLISH (!SELFTEST || SELFTEST_DBLCLICK_MQTT)
#endif

/* 长按 IO0 的动作。
 *   1 = 进入模组调试保持模式：把模组开起来之后 ESP32 彻底不碰它
 *       （不发 AT、不 power cycle、不 CFUN=0、不断轨），交给模组自己的
 *       USB 口去调试。只能靠复位退出。自测模式下默认打开。
 *   0 = 保持原行为，看 BUTTON_LONGPRESS_OFF（长按把围栏供电轨关回安全态）*/
#ifndef BUTTON_LONGPRESS_MODEM_DEBUG
#define BUTTON_LONGPRESS_MODEM_DEBUG SELFTEST
#endif

// 围栏动作里是否包含 Trig 方波（0 = 只开供电轨，不触发可控硅）
#ifndef FENCE_TRIG_TEST_AFTER_DBLCLICK
#define FENCE_TRIG_TEST_AFTER_DBLCLICK 1
#endif
#ifndef FENCE_TRIG_TEST_PULSES
#define FENCE_TRIG_TEST_PULSES 5           // 重复次数
#endif
#ifndef FENCE_TRIG_TEST_ON_MS
#define FENCE_TRIG_TEST_ON_MS 500          // 高电平时长
#endif
#ifndef FENCE_TRIG_TEST_OFF_MS
#define FENCE_TRIG_TEST_OFF_MS 500         // 低电平时长（500+500 = 1Hz）
#endif
#ifndef FENCE_TRIG_TEST_SETTLE_MS
#define FENCE_TRIG_TEST_SETTLE_MS 200      // 供电轨建立后等待多久再发 Trig
#endif

// pe_board 时期"按一下 IO0 就重启模组"的行为。IO0 现在用于双击手势，
// 两者同时打开会让双击顺带重启模组，因此默认关闭。
#ifndef BUTTON_LEGACY_MODEM_CYCLE
#define BUTTON_LEGACY_MODEM_CYCLE 0
#endif
#ifndef LED_CONN_PIN
#define LED_CONN_PIN 45              // IO45 -> D4 (CONN_LED)，高有效
#endif

// 兼容旧代码的命名（pe_board 时期的 led1 / led3）
#ifndef LED_PIN_1
#define LED_PIN_1 LED_ESP_PIN
#endif
#ifndef LED_PIN_3
#define LED_PIN_3 LED_CONN_PIN
#endif

/* ---------------- 电池采样 (IBL) ---------------- */
// VBAT --[R93 100K]-- IO1 --[R94 330K]-- GND
// 分压比 = (100K + 330K) / 330K = 1.303
#ifndef IBL_PIN
#define IBL_PIN 1                    // IO1 = ADC1_CH0
#endif
#define ADC1_CHANNEL ADC1_CHANNEL_0  // IO1 对应 ADC1_CHANNEL_0
#ifndef NO_OF_SAMPLES
#define NO_OF_SAMPLES 64
#endif
#ifndef VBAT_DIVIDER_RATIO
#define VBAT_DIVIDER_RATIO 1.303f    // (100k+330k)/330k
#endif
// 单节锂电池（CN3163 太阳能充电）电量估算区间
#ifndef VBAT_EMPTY_V
#define VBAT_EMPTY_V 3.30f
#endif
#ifndef VBAT_FULL_V
#define VBAT_FULL_V 4.15f
#endif
/* 充电时的电压补偿（V1.1，2026-12-31）：充电中端电压被 I × R 抬高，
 * 开路电压 ≈ 测得电压 − 充电电流（ISET）× VBAT_R_INT_MOHM。
 * R = 电池内阻 + 连接器 + 走线。2026-12-31 CT-004 实测：充电 973 mA 时 3.816 V，拔充电器后 3.74 V → 76 mV / 0.973 A ≈ 78 mΩ，取 80。
 * 换电池型号 / 连接器后按同样方法重测：
 *   充电中记 bat.mv 和 ichg_ma → 拔充电器等 5~10 s 再读电压 → R = ΔV / I。
 * 用于上报的 bat.mv、SOC 和低电量保护的判断；充电时原始读数另带 bat.mv_raw。 */
#ifndef VBAT_R_INT_MOHM
#define VBAT_R_INT_MOHM 80
#endif

/* ---------------- 运动传感器 LIS2DH12TR ---------------- */
#ifndef MOTION_SENSOR_SDA_PIN
#define MOTION_SENSOR_SDA_PIN 14     // IO14 -> SDA (4K7 上拉)
#endif
#ifndef MOTION_SENSOR_SCL_PIN
#define MOTION_SENSOR_SCL_PIN 15     // IO15 -> SCL (4K7 上拉)
#endif
#ifndef MOTION_SENSOR_INT1_PIN
#define MOTION_SENSOR_INT1_PIN 17    // IO17 <- ACC_INT (LIS2DH12 INT_1)
#endif

/* ---------------- GNSS (LC760Z, UART2) ---------------- */
#ifndef EX_UART_NUM
#define EX_UART_NUM UART_NUM_2
#endif
#ifndef BUF_SIZE
#define BUF_SIZE 1024
#endif

#define GNSS_UART_NUM EX_UART_NUM
#define GNSS_BAUD 115200
#define GNSS_UART_TX 7               // IO7  -> GNSS_RXD (ESP 发)
#define GNSS_UART_RX 6               // IO6  <- GNSS_TXD (ESP 收)

#ifndef GNSS_EN_PIN
#define GNSS_EN_PIN 11               // IO11 -> LP5907 EN，高=GNSS 供电
#endif
#ifndef GNSS_RST_PIN
// IO2 -> Q6(NPN) 基极 -> LC760Z RESET_N
// 注意是反相驱动：IO2 = 1 表示 RESET_N 被拉低（复位有效）
#define GNSS_RST_PIN 2
#endif
#ifndef GNSS_PPS_PIN
#define GNSS_PPS_PIN 8               // IO8  <- 1PPS
#endif
#ifndef GNSS_3DFIX_PIN
#define GNSS_3DFIX_PIN 5             // IO5  <- 3D_FIX
#endif
#ifndef GNSS_GEOFENCE_PIN
#define GNSS_GEOFENCE_PIN 3          // IO3  <- GEOFENCE
#endif
#ifndef GNSS_JAMIND_PIN
#define GNSS_JAMIND_PIN 4            // IO4  <- JAM_IND（0.6.0 起改作充电检测，见 CHG_DET_PIN）
#endif
/* 充电检测
 * V1.0（0.6.0）：拆掉 R50（JAM_IND 0Ω），IO4 经肖特基接 CN3163 ~CHRG（7 脚，开漏，充电中拉低）。
 *   没改板的项圈 IO4 还连着 GNSS JAM_IND，读数没有意义：这种板子把 CT_CHG_DET 设成 0。
 * V1.1：~CHRG → 肖特基 → IO21，~DONE → 肖特基 → IO26（两路都是开漏、低有效）。
 *   CHRG 低 = 充电中；DONE 低 = 充满；都高 = 没接充电器 / 充电器没输出；都低不应出现（记日志，报 "err"）。
 * 两版读法一样：读的时候才开内部上拉（约 45 kΩ），读完关掉（深睡不漏电）。 */
#ifndef CT_CHG_DET
#define CT_CHG_DET 1
#endif
#if CT_HW_REV >= 11
#ifndef CHG_DET_PIN
#define CHG_DET_PIN 21               // IO21 <- CHRG_DET（CN3163 ~CHRG）
#endif
#ifndef CHG_DONE_PIN
#define CHG_DONE_PIN 26              // IO26 <- DONE_DET（CN3163 ~DONE）。没开 PSRAM，IO26 是普通 GPIO
#endif
/* 充电电流：CN3163 ISET → IO16（ADC2_CH5）。I(mA) = V_ISET(mV) / R62(Ω) × 986。
 * R62 现在 1.2 kΩ（2026-12-31 由 2 kΩ 改，设定约 0.99 A，满电流时 V_ISET ≈ 1.2 V）。只在充电中有意义。
 * ADC2：以后开 Wi-Fi 会冲突，现在不用 Wi-Fi，没影响。 */
#ifndef CHG_ISET_PIN
#define CHG_ISET_PIN 16
#endif
#ifndef CHG_ISET_ADC2_CH
#define CHG_ISET_ADC2_CH 5           // ADC2_CHANNEL_5 = GPIO16
#endif
#ifndef CHG_ISET_R_OHM
#define CHG_ISET_R_OHM 1200          // R62（V1.1 第一批改成 1.2 kΩ；以前 2 kΩ）
#endif
#ifndef CHG_ISET_K
#define CHG_ISET_K 986               // CN3163 规格书系数
#endif
#else
#ifndef CHG_DET_PIN
#define CHG_DET_PIN 4
#endif
#endif

/* ---------------- 蜂鸣器 ----------------
 * V1.1：IO18 → R109 → Q10 AO3400A 低边开关（蜂鸣器接 VBAT），R110 100k 下拉（深睡 / 复位时不响），D29 续流。高 = 响。
 * V1.0：没有蜂鸣器驱动，ESP_LED（IO46）模拟（报警时间歇亮）。
 * 代码里一律调 buzzer_set()（gpio_module.c），不要直接写引脚。 */
#if CT_HW_REV >= 11
#ifndef BUZZER_PIN
#define BUZZER_PIN 18
#endif
#endif
/* 0 = 有源蜂鸣器（IO18 直接开关）；1 = 无源（IO18 出 PWM，频率 CT_BUZZER_FREQ_HZ）。
 * 注意：无源模式用 LEDC，light sleep 期间 PWM 会停 → 报警静止阶段（light sleep）不响，要用无源的话再改。 */
#ifndef CT_BUZZER_PASSIVE
#define CT_BUZZER_PASSIVE 0
#endif
#ifndef CT_BUZZER_FREQ_HZ
#define CT_BUZZER_FREQ_HZ 2700
#endif

// 兼容旧命名
#define LED_PIN_EN_GNSS  GNSS_EN_PIN
#define LED_PIN_RST_GNSS GNSS_RST_PIN

/* ---------------- 蜂窝模组 EG800 (UART1) ---------------- */
#ifndef UART_EG800_NUM
#define UART_EG800_NUM UART_NUM_1
#endif
// 兼容 pe_board 时期的命名
#ifndef UART_EG915U_NUM
#define UART_EG915U_NUM UART_EG800_NUM
#endif

// uart_set_pin(port, tx_io, rx_io, ...)
#define MODEM_UART_TX_PIN 42         // IO42 -> MODEM_RX_3V3 -> EG800 MAIN_RXD
#define MODEM_UART_RX_PIN 41         // IO41 <- MODEM_TX_3V3 <- EG800 MAIN_TXD

// 兼容旧命名（旧代码里 EG915U_RX_PIN 实际指"模组的 RX"，即 ESP 的 TX）
#define EG915U_RX_PIN MODEM_UART_TX_PIN
#define EG915U_TX_PIN MODEM_UART_RX_PIN

#ifndef QT_POWER_PIN
// IO33 -> Q8(NPN) -> EG800 PWRKEY（反相）：IO33 = 1 时 PWRKEY 被拉低
#define QT_POWER_PIN 33
#endif
#ifndef MODEM_RESET_PIN
// IO34 -> Q4(NPN) -> EG800 RESET_N（反相）：IO34 = 1 时复位有效
#define MODEM_RESET_PIN 34
#endif
#ifndef MODEM_EN_PIN
// IO48 -> U27(MIC29302, 3.8V LDO) 的 EN
#define MODEM_EN_PIN 48
#endif

/* MODEM_EN 的极性。
 *
 * 1 = 高有效（改版后的硬件）：IO48 直驱 U27 的 EN，EN 对地有下拉电阻。
 *     IO48 = 1 -> 3.8V 开；IO48 = 0 或悬空 -> 3.8V 关。
 *     关键好处：IO48 不是 RTC GPIO，deep sleep 期间必然变高阻，
 *     此时外部下拉把 EN 按在地上，3.8V 轨真正断开，不需要软件保持。
 *
 * 0 = 低有效（初版硬件）：IO48 -> Q5(KRC106S, 内含基极下拉) -> EN，R25 51k 上拉到 5V0。
 *     IO48 悬空 -> Q5 截止 -> EN 被拉高 -> 轨会自己恢复通电，软件按不住。
 *
 * 换回旧板只需把这里改成 0，其余代码不用动。 */
#ifndef MODEM_EN_ACTIVE_HIGH
#define MODEM_EN_ACTIVE_HIGH 1
#endif

#if MODEM_EN_ACTIVE_HIGH
#define MODEM_EN_ON_LEVEL   1
#define MODEM_EN_OFF_LEVEL  0
#else
#define MODEM_EN_ON_LEVEL   0
#define MODEM_EN_OFF_LEVEL  1
#endif

/* 3.8V 轨默认状态。
 * 1 = 开机即通电（初版行为，模组还没开机就白烧 LDO 静态电流）
 * 0 = 开机不通电，等到真要用模组（PWRKEY 之前）才开 —— 现在的默认 */
#ifndef MODEM_RAIL_ON_AT_BOOT
#define MODEM_RAIL_ON_AT_BOOT 0
#endif

// 开轨到 PWRKEY 之间的稳压建立时间
#ifndef MODEM_RAIL_SETTLE_MS
#define MODEM_RAIL_SETTLE_MS 100
#endif
#ifndef MODEM_STATUS_PIN
// IO35 <- STATUS_LED_3V3（EG800 STATUS 经 TXB0108 B8 输出），高=模组已开机
#define MODEM_STATUS_PIN 35
#endif
// 兼容旧命名：读取模组上电状态
#define EG915U_POWER MODEM_STATUS_PIN

// 硬件流控 / 状态线（当前固件未使用，保留定义）
#define MODEM_RTS_PIN 36             // IO36
#define MODEM_CTS_PIN 37             // IO37
#define MODEM_DCD_PIN 38             // IO38
#define MODEM_RI_PIN  39             // IO39
#define MODEM_DTR_PIN 40             // IO40

/* ---------------- 电子围栏高压模块 ---------------- */
// 注意：上电后必须保持安全状态（充电关闭、不触发）。
// 本次移植只做引脚安全初始化，不实现放电逻辑。
#ifndef FENCE_12V_EN_PIN
#define FENCE_12V_EN_PIN 47          // IO47 -> 12V_EN
#endif
#ifndef FENCE_5V_ISO_EN_PIN
#define FENCE_5V_ISO_EN_PIN 12       // IO12 -> 5V0_ISO_EN
#endif
#ifndef FENCE_CHARGE_EN_PIN
#define FENCE_CHARGE_EN_PIN 9        // IO9  -> LT3750 CHARGE（高有效）
#endif
#ifndef FENCE_CHARGE_DONE_PIN
#define FENCE_CHARGE_DONE_PIN 10     // IO10 <- LT3750 DONE#（低=充满，100K 上拉）
#endif
#ifndef FENCE_TRIG_PIN
#define FENCE_TRIG_PIN 13            // IO13 -> PC817 -> 可控硅触发（高=放电）
#endif

/* ---------------- 工厂治具 UART0 ---------------- */
// ESP32-S3 默认 U0TXD=GPIO43 / U0RXD=GPIO44，板上引到 TP1 / TP10
#ifndef U0TXD_PIN
#define U0TXD_PIN 43
#endif
#ifndef U0RXD_PIN
#define U0RXD_PIN 44
#endif

/* ---------------- 功能开关 ---------------- */
#ifndef ENABLE_MQTT
#define ENABLE_MQTT 1
#endif

#ifndef ENABLE_GNSS_LP
#define ENABLE_GNSS_LP 0
#endif

// 自测开关 SELFTEST 已在本文件前面（按键手势那一段之前）定义，
// 因为 FENCE_TRIG_TEST_AFTER_DBLCLICK 要跟随它。改值请改那一处。

// 是否使用产线治具：
//   0 = 独立模式。自测跑完直接在 USB-JTAG 调试口打印全部结果并点亮结果 LED，
//       不碰 UART0、不等 ACK（当前这版硬件没有治具，默认用这个）。
//   1 = 治具模式。跑完后在 UART0 (IO43/IO44) 等待 GUI 发送 !GUI_SELFTEST_ACK，
//       收到后再把 JSON 结果发回治具。
#ifndef SELFTEST_USE_JIG
#define SELFTEST_USE_JIG 0
#endif

// 治具模式下等待 ACK 的超时（毫秒）；0 = 一直等到收到为止
#ifndef SELFTEST_ACK_TIMEOUT_MS
#define SELFTEST_ACK_TIMEOUT_MS 15000
#endif

#ifndef UNUSED_ATTR
#define UNUSED_ATTR __attribute__((unused, used))
#endif

/* ---------------- GNSS 调试日志 ---------------- */
#ifndef GNSS_RAW_LOG_ENABLED
#define GNSS_RAW_LOG_ENABLED 0
#endif
#ifndef GNSS_UBX_LOG_ENABLED
#define GNSS_UBX_LOG_ENABLED 0
#endif
#ifndef GNSS_PARSE_LOG_ENABLED
#define GNSS_PARSE_LOG_ENABLED 0
#endif

#if GNSS_RAW_LOG_ENABLED
#define GNSS_RAW_LOG(fmt, ...) ESP_LOGI("GNSS_RAW", fmt, ##__VA_ARGS__)
#else
#define GNSS_RAW_LOG(...) do { } while (0)
#endif

#if GNSS_UBX_LOG_ENABLED
#define GNSS_UBX_LOG(fmt, ...) ESP_LOGI("GNSS_UBX", fmt, ##__VA_ARGS__)
#else
#define GNSS_UBX_LOG(...) do { } while (0)
#endif

#if GNSS_PARSE_LOG_ENABLED
#define GNSS_PARSE_LOG(fmt, ...) ESP_LOGI("GNSS", fmt, ##__VA_ARGS__)
#else
#define GNSS_PARSE_LOG(...) do { } while (0)
#endif

/* ---------------- 低功耗 / 上报周期 ---------------- */
#ifndef GNSS_LP_OFF_SEC
#define GNSS_LP_OFF_SEC 60
#endif
#ifndef GNSS_TTFF_TIMEOUT_SEC
#define GNSS_TTFF_TIMEOUT_SEC 120
#endif
#ifndef GNSS_LP_ON_HOLD_SEC
#define GNSS_LP_ON_HOLD_SEC 15
#endif
#ifndef GNSS_LP_METHOD
#define GNSS_LP_METHOD 2
#endif

/* ---- GNSS 低功耗（方案 E）----
 * LC760Z 属 LC76G 系列，用 $PAIR NMEA 命令，不是 UBX 二进制。
 *   1 = Backup/RTC ($PAIR650)，13 µA @3.3V，星历保留，RESET_N 唤醒后热启动 ~1 s
 *   0 = Standby   ($PAIR003)，$PAIR002 恢复
 * 两种都保持 U21 使能不动，VCC 与 V_BCKP 持续供电。 */
#ifndef GNSS_LP_USE_BACKUP
#define GNSS_LP_USE_BACKUP 1
#endif
// $PAIR650 的睡眠秒数，0 = 一直睡直到 RESET_N 唤醒（时序由 MCU 掌握，最可控）
#ifndef GNSS_BACKUP_SLEEP_SEC
#define GNSS_BACKUP_SLEEP_SEC 0
#endif
// 等待 $PAIR001 ACK 的超时（手册/论坛给的是 1 秒内回）
#ifndef GNSS_PAIR_ACK_TIMEOUT_MS
#define GNSS_PAIR_ACK_TIMEOUT_MS 1500
#endif
// CFG-SLEEP 的 ACK 等待时间。这条命令执行后模组立刻休眠，本来就发不出 ACK
// （同手册里 CFG-SIMPLERST 的软件复位"系统命令，无 ACK"），所以等一小会儿就够
#ifndef GNSS_SLEEP_ACK_TIMEOUT_MS
#define GNSS_SLEEP_ACK_TIMEOUT_MS 500
#endif
// 等待 Quectel 二进制 ACK-ACK 的超时
#ifndef GNSS_QBIN_ACK_TIMEOUT_MS
#define GNSS_QBIN_ACK_TIMEOUT_MS 1500
#endif
// 唤醒后等首条 NMEA 的超时
#ifndef GNSS_WAKE_TIMEOUT_MS
#define GNSS_WAKE_TIMEOUT_MS 5000
#endif

// 自测模式里跑 GNSS 低功耗协议探测（约 40 秒，输出一份完整报告）
// 确定了模组认哪条命令之后可以关掉
#ifndef GNSS_LP_SELFTEST
#define GNSS_LP_SELFTEST 1
#endif

/* ---- 方案 E：ESP32 deep sleep ----
 * 睡眠期把 ESP32 深睡，醒来等同复位、从 app_main 重新开始。
 * 注意 ESP32-S3 只有 IO0~IO21 是 RTC GPIO，深睡期间只有这些能靠 hold 保持电平。 */
#ifndef ENABLE_DEEP_SLEEP
#define ENABLE_DEEP_SLEEP 1
#endif
/* deep sleep 期间是否允许 IO0 按键唤醒（按下为低）。
 *
 * ⚠ 这个开关很贵：ext0 唤醒由 RTC_PERIPH 电源域实现，打开它这个域整个休眠期
 *   不能断电，实测要多耗约 400 uA——和当初那五个 gpio_hold_en() 是同一笔钱。
 *   深睡底噪 112 uA -> 约 510 uA，续航差 4.5 倍。
 *   （同样的原因，深睡引脚电平一律靠板上的电阻保持，不用 gpio_hold_en()，
 *     见 gpio_module.c 里 deep_sleep_prepare_pins() 上方的说明。）
 *
 *   周期 1 分钟时无所谓（醒着的时间占比本来就高）；
 *   周期拉到 10 分钟以上时，它会变成整机功耗的绝对大头。
 *
 *   替代方案：不挂按键唤醒，靠定时器醒来后在等定位阶段双击 IO0 手动上报。 */
#ifndef DEEPSLEEP_WAKE_ON_BUTTON
#define DEEPSLEEP_WAKE_ON_BUTTON 0
#endif


/* ================= 运动驱动的上报频率（阶段一） =================
 * 机制：深睡时 LIS2DH12 以 10 Hz 低功耗跑着并锁存中断（约 3 µA）。
 * 醒来先读一个 bit「整个睡眠窗口动过没有」，动过才花 5 秒采样数次数。
 *
 *   次数 >= 门限        -> 有动作：mode = HIGH，streak 清零
 *   锁存位 = 0          -> 确定静止：streak++
 *   锁存位 = 1 但次数不够 -> 存疑：streak 不变（连续存疑太多次才算静止）
 *   streak >= 3         -> mode = LOW
 *
 * HIGH / LOW 只影响唤醒周期；两种模式下都照常定位，定到位就上报。 */

#ifndef ENABLE_TRACKING_POLICY
#define ENABLE_TRACKING_POLICY 1      // 0 = 退回原来的固定周期行为
#endif

/* 唤醒周期（分钟）。
 * 测试期两者都设成 3，先验证状态机逻辑；验证完再拉开
 * （计划：HIGH -> 1，LOW -> 15 或 30）。 */
/* 固定唤醒周期（秒）。当前阶段不区分高低频：每 TRACK_CYCLE_SEC 醒一次，
 * 读一次锁存位做判定，只有判定为「有动作」才唤醒 GNSS 去定位上报。 */
/* ---- 醒着时长的压缩（静止轮次的功耗几乎全在这里）----
 * 静止不动时每轮要醒 7.2 s 却什么都不做，占空比 24%，这是现在的功耗大头。
 * 下面这些都是可调的延时上限；如果压得太短导致静止误判成"动过"，
 * 或者 GNSS 没能回到 Backup（睡眠电流从 150 µA 跳到 40 mA），
 * 把对应的值调回括号里的原值即可，不用改代码。 */

/* 深睡唤醒时跳过 I2C 总线扫描（纯诊断，约 430 ms）。
 * 设备识别由 lis2dh12_check_device_id() 独立完成，不依赖扫描。
 * 置 1 则每轮都扫。 */
#ifndef MOTION_I2C_SCAN_ON_WAKE
#define MOTION_I2C_SCAN_ON_WAKE 0
#endif

/* 深睡唤醒时加速度计从未掉电，不需要再等稳定（原 200 ms） */
#ifndef MOTION_INIT_SETTLE_MS
#define MOTION_INIT_SETTLE_MS 200
#endif

/* 睡眠布防各段延时。SETTLE 是给高通滤波器收敛的，压太短会让
 * 布防完立刻误锁存 —— 静止被判成"动过"就是这里出问题。（原 500 / 200 / 120） */
#ifndef MOTION_ARM_SETTLE_MS
#define MOTION_ARM_SETTLE_MS 300
#endif
#ifndef MOTION_ARM_REF_WAIT_MS
#define MOTION_ARM_REF_WAIT_MS 120
#endif
#ifndef MOTION_ARM_CLEAR_STEP_MS
#define MOTION_ARM_CLEAR_STEP_MS 100
#endif

/* 跳过轮次确认 GNSS 是否还在 Backup 的探测窗口。
 * GNSS 醒着时是 26~56 句/秒，400 ms 能看到 10~22 句，足够判定。
 * 探测到 0 句就认为仍在 Backup，跳过整套 CFG-SLEEP 流程（省约 4 s）。 */
#ifndef GNSS_STANDBY_PROBE_MS
#define GNSS_STANDBY_PROBE_MS 400
#endif

#ifndef TRACK_CYCLE_SEC
#define TRACK_CYCLE_SEC 30
#endif
#ifndef TRACK_FIX_TIMEOUT_S
#define TRACK_FIX_TIMEOUT_S 90
#endif

/* 下面这两组是 HIGH/LOW 双档用的，当前被 TRACK_CYCLE_SEC 取代，
 * 逻辑还在 tracking_policy.c 里（streak/doubt 照常维护），只是不再影响周期。 */
#ifndef TRACK_HIGH_PERIOD_MIN
#define TRACK_HIGH_PERIOD_MIN 1
#endif
#ifndef TRACK_LOW_PERIOD_MIN
#define TRACK_LOW_PERIOD_MIN  1
#endif

/* 定位超时（秒） */
#ifndef TRACK_FIX_TIMEOUT_HIGH_S
#define TRACK_FIX_TIMEOUT_HIGH_S 90
#endif
#ifndef TRACK_FIX_TIMEOUT_LOW_S
#define TRACK_FIX_TIMEOUT_LOW_S  90
#endif

/* ==================== 电子围栏台架测试（fence_bench） ====================
 * FENCE_BENCH=1 编出来的是一版【专用台架测试固件】，不是生产固件：
 *   - 不启动 gps_mqtt_cycle_task，所以不会进深睡（否则测到一半就睡了）
 *   - 不启动 GNSS / MQTT / 运动传感器，串口输出干净
 *   - 在控制台上开一组 `f` 开头的命令
 *
 * 生产固件里【绝对不要】保留"从串口给储能电容充电"这条路径。
 * ======================================================================== */
#ifndef FENCE_BENCH
#define FENCE_BENCH 0
#endif

/* ======================================================================
 * POWER_TEST=1：【功耗测试固件】（POWER_TEST.md）。单击 IO0 依次切换 7 个状态
 * （GNSS Backup / 定位 × 4G 断电 / 连着不发 / 连着每 10 s 发一条），CONN_LED 闪 N 下 = 状态 N。
 * 不进深睡、不跑定位上报流程。测完改回 0。优先于 FENCE_BENCH / SELFTEST。
 * ====================================================================== */
#ifndef POWER_TEST
#define POWER_TEST 0
#endif

/* ======================================================================
 * RECV_TEST=1：【MQTT 缓存接收测试固件】（RECV_TEST.md）。验证 EG800K 的缓存接收模式
 * （recv/mode 缓存 + AT+QMTRECV 读），单击 IO0 在「MCU 醒着」和「MCU + 模组都睡」之间切换。
 * 读到的下行只打印、不应用。测完改回 0。POWER_TEST 优先。
 * ====================================================================== */
#ifndef RECV_TEST
#define RECV_TEST 0
#endif

/* ======================================================================
 * BUZZER_TEST=1：【蜂鸣器测试固件】（buzzer_test.h）。不联网、不定位、不睡，只驱动报警输出：
 * 单击 IO0 在「报警节奏」「蜂鸣器常开」「全关」之间切换。测完改回 0。POWER_TEST / RECV_TEST 优先。
 * ====================================================================== */
#ifndef BUZZER_TEST
#define BUZZER_TEST 0
#endif

/* ======================================================================
 * STIM_TEST=1：【电击测试固件】（STIM_TEST.md / stim_test.h）。模拟「出界 → 报警 10 s → 电击」，
 * 检查放电后模组 / GNSS / 加速度计 / MCU / 电池是否正常，结果进 status.stim_test 和
 * telemetry(reason=stim_test)。IO0 单击 arm，arm 后双击跑 1 轮、长按 2 s 自动连跑。
 * 会真的放电：输出端接 500 Ω 负载、电池供电（FENCE_BRINGUP.md 第 4 节）。测完改回 0。
 * POWER_TEST / RECV_TEST / BUZZER_TEST 优先，优先于 FENCE_BENCH。
 * ====================================================================== */
#ifndef STIM_TEST
#define STIM_TEST 0
#endif
#ifndef STIM_TEST_ALARM_S
#define STIM_TEST_ALARM_S 10              // 放电前报警（蜂鸣器）多久
#endif
#ifndef STIM_TEST_SHOTS
#define STIM_TEST_SHOTS 10                // 每轮几连发（台架对照：`f burst 10 100`）
#endif
#ifndef STIM_TEST_SHOT_INTERVAL_MS
/* 2026-12-31 由 1 改 100：空载时 1 ms 间隔第 2 发充电超时（可控硅来不及关断 / C51 振荡后反向），
 * 台架 `f burst 5 100` 空载通过。100 ms 一发 → 10 发约 0.9 s */
#define STIM_TEST_SHOT_INTERVAL_MS 100    // 两发起点的最小间隔
#endif
#ifndef STIM_TEST_ARM_S
#define STIM_TEST_ARM_S 60                // 单击 arm 后多久内有效
#endif
#ifndef STIM_TEST_AUTO_ROUNDS
#define STIM_TEST_AUTO_ROUNDS 20          // 长按自动连跑几轮
#endif
#ifndef STIM_TEST_AUTO_GAP_S
#define STIM_TEST_AUTO_GAP_S 30           // 自动连跑时两轮之间歇多久
#endif
#ifndef STIM_TEST_POST_S
#define STIM_TEST_POST_S 10               // 放电后第二次检查的时刻（第一次固定 +1 s）
#endif
#ifndef STIM_TEST_DL_WINDOW_S
#define STIM_TEST_DL_WINDOW_S 40          // 放电后继续在线收下行到第几秒，然后判定、上报
#endif
#ifndef STIM_TEST_RECONNECT_MAX_S
#define STIM_TEST_RECONNECT_MAX_S 120     // MQTT 被打断后最多重连多久，超过判 FAIL
#endif
#ifndef STIM_TEST_VBAT_START_MV
#define STIM_TEST_VBAT_START_MV 3500      // 放电前电池低于这个不放电（这一轮判 FAIL）
#endif
#ifndef STIM_TEST_VBAT_FAIL_MV
#define STIM_TEST_VBAT_FAIL_MV 3300       // 放电后 300 ms 内最低电压低于这个判 FAIL（模组 / MCU 掉电风险）
#endif
#ifndef STIM_TEST_HV_READY_MS
#define STIM_TEST_HV_READY_MS 500         // 开 12V（+50 ms）后最多再等多久 DONE 变高，等不到 = 高压未就绪，不放电
#endif
#ifndef STIM_TEST_GGA_GAP_WARN_MS
#define STIM_TEST_GGA_GAP_WARN_MS 3000    // 放电后两句 GGA 间隔超过这个判 WARN（正常 1 s 一句）
#endif

/* D25 (SS14) 焊了没有。
 * D25 是 5V->12V 升压(U18 MT3608)的整流二极管，而 12V 就是 LT3750 的 VCC。
 * D25 不在 => 12V 轨恒为 0 => LT3750 完全无法工作 => 整个高压部分是死的。
 * 这是阶段 1 能零风险做完的根本原因，所以把它做成一个显式开关：
 *   0 = 未焊，阶段 1。拒绝一切会打开 12V 或充电的命令。
 *   1 = 已焊，阶段 2。开放充电（阶段 2 代码另行加入，现在还没有）。
 *
 * 为什么 D25 没焊时连 12V_EN 都不许开：MT3608 没有输出通路，FB 恒为 0，
 * 它会一直按最大占空比开关，L14 每周期攒的能量无处可去，只能靠内部开关
 * 反复雪崩泄放。单次脉冲无所谓，持续几十毫秒就足以把它打死。 */
#ifndef FENCE_BENCH_D25_FITTED
#define FENCE_BENCH_D25_FITTED 1
#endif

/* 控制台走哪个口：0 = UART0 (TXD0/RXD0)，1 = USB-Serial-JTAG */
#ifndef FENCE_BENCH_CONSOLE_USB
#define FENCE_BENCH_CONSOLE_USB 0
#endif

/* `f arm` 之后多少秒自动解除。解除后 trig 一律拒绝执行。 */
#ifndef FENCE_BENCH_ARM_TIMEOUT_S
#define FENCE_BENCH_ARM_TIMEOUT_S 60
#endif

/* `f 12v pulse` 的脉宽（ms）。只为了用示波器确认 IO47 能翻转，
 * 短到 MT3608 的软启动都还没结束。不要调大。 */
#ifndef FENCE_BENCH_12V_PULSE_MS
#define FENCE_BENCH_12V_PULSE_MS 2
#endif

/* `f trig` 的硬上限，命令行传再大也会被钳到这里 */
/* ---- 阶段 2：充电 ---- */

/* 单次充电命令的硬上限（ms）。命令行传再大都会被钳到这里。
 * 为什么是 2000：充电采样是忙等（200 µs 一次），这期间同核的 idle 任务跑不了，
 * 而 CONFIG_ESP_TASK_WDT_TIMEOUT_S = 5，留 2.5 倍余量。不要调大。 */
#ifndef FENCE_BENCH_CHARGE_MAX_MS
#define FENCE_BENCH_CHARGE_MAX_MS 2000
#endif

/* `f charge` 不带参数时的默认时长。第一次充电请从这个量级开始。 */
#ifndef FENCE_BENCH_CHARGE_DEFAULT_MS
#define FENCE_BENCH_CHARGE_DEFAULT_MS 50
#endif

/* 打开 12V 之后等 MT3608 软启动完成再开始充电 */
#ifndef FENCE_BENCH_12V_SETTLE_MS
#define FENCE_BENCH_12V_SETTLE_MS 50
#endif

/* ---- 维持模式 `f hold` ----
 * 万用表 10 MΩ 并上板载 9.9 MΩ 泄放串 = 4.97 MΩ，τ 只有 1.9 秒，
 * 不补电的话读数一路往下掉。维持模式按「充 CHARGE_MS / 歇 REST_MS」
 * 反复补，让表能读稳。
 * 这个做法不依赖 DONE 的极性 —— LT3750 到达目标电压后会自己停，
 * 多余的补电脉冲只是空跑一两个开关周期，没有副作用。 */
#ifndef FENCE_BENCH_HOLD_MAX_S
#define FENCE_BENCH_HOLD_MAX_S 60
#endif
#ifndef FENCE_BENCH_HOLD_CHARGE_MS
#define FENCE_BENCH_HOLD_CHARGE_MS 100
#endif
#ifndef FENCE_BENCH_HOLD_REST_MS
#define FENCE_BENCH_HOLD_REST_MS 100
#endif

/* ---- 阶段 3：单发放电 `f fire` ----
 * 流程：充电直到 DONE 跌落 -> 撤 CHARGE -> 等稳定 -> TRIG 脉冲 -> 可控硅导通放电
 *
 * DONE 极性已由数据手册确认：开集输出，**充电中保持高电平，停止充电时拉低**。
 * 拉低有两种原因 —— 到达目标电压，或者故障（UVLO / 热关断）。
 * 固件无法直接区分，所以用"最短合理充电时间"来判断（见下）。*/

/* 等 DONE 的最长时间。超时说明根本没充到目标。 */
#ifndef FENCE_BENCH_FIRE_CHARGE_MAX_MS
#define FENCE_BENCH_FIRE_CHARGE_MAX_MS 2000
#endif

/* 最短合理充电时间（ms）。早于这个时刻的 DONE 一定不是"充满"。
 * 依据：C51 充到 411 V 需要 32.9 mJ，每个开关周期送 ½×10µH×I_pk² ，
 * R66=12mΩ 时 I_pk=6.5A、每周期 211 µJ，需要约 156 个周期 ≈ 3.3 ms。
 * 取 2 ms 留余量。改了 R66 或目标电压要同步改这个值。 */
#ifndef FENCE_BENCH_FIRE_MIN_MS
#define FENCE_BENCH_FIRE_MIN_MS 2
#endif

/* 撤掉 CHARGE 到发出 TRIG 之间的间隔，确保 LT3750 完全停止开关。
 * 绝对不能在充电过程中触发可控硅。
 * 单位是【微秒】—— 不能用 vTaskDelay：CONFIG_FREERTOS_HZ=100，一个 tick 就是
 * 10 ms，pdMS_TO_TICKS(5) 会被整除成 0，延时直接消失。所以这里走忙等。
 * 物理上只需要超过 LT3750 的一个开关周期（约 19 µs）。
 * 500 µs 留了 26 倍余量，同时把连发的单发开销从 5 ms 降到 0.5 ms。
 * 再往下压意义不大，而且会侵蚀这个余量。 */
#ifndef FENCE_BENCH_FIRE_SETTLE_US
#define FENCE_BENCH_FIRE_SETTLE_US 500
#endif

/* TRIG 高电平时长（微秒）。PC817 的传输延时是十几 µs 量级，可控硅一旦擎住
 * 就自己走完，C51 在 10 µs 内放空、电流归零自然关断。
 * 200 µs 对 PC817 约 15 µs 的传输延时留了 13 倍余量。
 * 如果连发中出现某发没打出去（表现为下一发充电异常快，因为电容没放空），
 * 优先怀疑这个值，往回加到 500 µs 试。 */
#ifndef FENCE_BENCH_FIRE_TRIG_US
#define FENCE_BENCH_FIRE_TRIG_US 200
#endif

/* ---- 连发 `f burst` ---- */
#ifndef FENCE_BENCH_BURST_MAX_SHOTS
#define FENCE_BENCH_BURST_MAX_SHOTS 10
#endif
#ifndef FENCE_BENCH_BURST_DEFAULT_SHOTS
#define FENCE_BENCH_BURST_DEFAULT_SHOTS 3
#endif
/* 默认节奏。第一次测连发用宽松的 100 ms，确认机制没问题再往下压。
 * 目标是 10 ms/发（100 ms 打 10 发）。 */
#ifndef FENCE_BENCH_BURST_DEFAULT_INTERVAL_MS
#define FENCE_BENCH_BURST_DEFAULT_INTERVAL_MS 100
#endif
#ifndef FENCE_BENCH_BURST_MIN_INTERVAL_MS
#define FENCE_BENCH_BURST_MIN_INTERVAL_MS 1
#endif
#ifndef FENCE_BENCH_BURST_MAX_INTERVAL_MS
#define FENCE_BENCH_BURST_MAX_INTERVAL_MS 200
#endif

#ifndef FENCE_BENCH_TRIG_MAX_PULSES
#define FENCE_BENCH_TRIG_MAX_PULSES 20
#endif
#ifndef FENCE_BENCH_TRIG_MAX_MS
#define FENCE_BENCH_TRIG_MAX_MS 2000
#endif

/* ---- 醒着时的 5 秒采样窗口 ---- */
#ifndef MOTION_WINDOW_MS
#define MOTION_WINDOW_MS 5000
#endif
/* 主判据的门限：相邻两个采样点的加速度矢量差 ‖a[n] − a[n-1]‖ 超过这个值，
 * 这一帧算「在动」。单位 mg，采样间隔 MOTION_SAMPLE_PERIOD_MS。
 *
 * 为什么用「相邻帧差」而不是「模长偏离 1g」：
 *   ‖a‖ 是旋转不变量。板子绕轴翻转/摇晃时重力只是在三个轴之间重新分配，
 *   模长始终 ≈1 g，|‖a‖−1g| 几乎为 0 —— 用力晃动实测峰值只有 206 mg、
 *   活动占比 4%，完全漏判。牛低头/甩头/走路同样以旋转为主。
 *   帧差把姿态变化也算进来，旋转和平移都抓得到。
 *
 * 量级参考（50 Hz 采样）：静止噪声 <10 mg，手持慢晃 100~400 mg，
 * 用力摇 500 mg 以上。60 mg 是起点，现场标定。 */
#ifndef MOTION_DELTA_TH_MG
#define MOTION_DELTA_TH_MG 60
#endif

/* 主判据：5 秒窗口内帧差的【平均值】(mg)。超过这个值判为「有动作」。
 *
 * 为什么不用「超阈值样本占比」：占比丢掉了幅度信息，而且帧差的能量集中在
 * 运动换向的瞬间 —— 用力晃动实测占比也只有 19%，逐秒 22/14/18/26/18 很均匀，
 * 说明不是断断续续，而是这个统计量本身的上限就在 20% 附近。
 * 用平均帧差就没有这个问题：它对幅度和持续时间都单调，一个阈值就够。
 *
 * 量级参考（50 Hz 采样、HR 模式）：
 *   传感器噪声底 ~4 mg（静止时就是这个数，不是 0）
 *   轻微摇头/碰一下   10~15 mg
 *   手持用力晃动      20~40 mg
 * 标定方法：静止跑一轮记下平均值 a，真实运动跑一轮记下 b，取 sqrt(a*b)。 */
#ifndef MOTION_MEAN_DELTA_TH_MG
#define MOTION_MEAN_DELTA_TH_MG 20
#endif
/* 旧判据 |‖a‖ − 1g| 的门限，现在只用于日志里的对照输出，不参与判定。 */
#ifndef MOTION_EVENT_TH_MG
#define MOTION_EVENT_TH_MG 120
#endif
/* 去抖：两次计数之间至少间隔这么久。200 ms 等于上限 5 Hz，
 * 高于任何真实步频，防止一次晃动被数成好几次。 */
#ifndef MOTION_EVENT_DEBOUNCE_MS
#define MOTION_EVENT_DEBOUNCE_MS 200
#endif
/* 「有动作」的主判据：5 秒窗口里超过阈值的样本占比（%）。
 * 换掉原来的「上升沿次数」—— 那个判据靠迟滞复位，持续晃动时信号一直
 * 待在迟滞下沿之上，above 永不复位，整段晃动只数到 1 次。
 * 占比天生区分「持续 vs 瞬态」，不需要靠去抖和迟滞去凑：
 *   持续走路/晃动 60~90%  |  摇头、敲一下 5~15%  |  静止 0%
 * 现场标定就调这个值。 */
#ifndef MOTION_ACTIVE_PCT_THRESHOLD
#define MOTION_ACTIVE_PCT_THRESHOLD 30
#endif

/* 采样间隔。传感器 ODR 开到 100 Hz、这里每 20 ms 取一次，
 * 保证每次读到的都是新样本（帧差判据下读到重复样本会被算成「没动」）。
 * 5 秒窗口 = 250 个点。 */
#ifndef MOTION_SAMPLE_PERIOD_MS
#define MOTION_SAMPLE_PERIOD_MS 20
#endif

/* 上升沿次数只作诊断输出，不再参与判定（保留是为了和历史日志对照） */
#ifndef MOTION_COUNT_THRESHOLD
#define MOTION_COUNT_THRESHOLD 5
#endif

/* ---- 深睡布防（锁存中断）---- */
/* 锁存阈值要比上面的事件阈值更灵敏 —— 它只负责回答「有没有动过」，
 * 宁可多锁存（进入存疑分支再采样确认），也不要漏。
 * ±2g 量程下 INT1_THS 是 16 mg/LSB，96 mg -> THS = 6。 */
#ifndef MOTION_LATCH_THS_MG
#define MOTION_LATCH_THS_MG 96
#endif
/* 0 = 任何一次超阈值立刻锁存。1 LSB = 1/ODR = 100 ms @10Hz。 */
#ifndef MOTION_LATCH_DUR_MS
#define MOTION_LATCH_DUR_MS 0
#endif

/* ---- 状态机 ---- */
#ifndef TRACK_NO_MOTION_STREAK
#define TRACK_NO_MOTION_STREAK 3      // 连续几轮无动作退回 LOW
#endif
/* 连续这么多轮「存疑」（锁存说动过但次数不够）也当作一轮静止。
 * 没有这个上限的话，一头每轮都甩一下头的牛会永远卡在 HIGH。 */
#ifndef TRACK_DOUBT_MAX
#define TRACK_DOUBT_MAX 5
#endif

/* ---------------- 模组开机 / 联网时序 ----------------
 * 下面这些是**超时上限**，不是固定等待。
 * 原来的代码里有一堆 vTaskDelay 盲等（开机后 2 s、清 URC 3 s、"等模组稳定" 3 s），
 * 现在全部换成等事件：等 RDY、等 AT 回 OK、轮询 CPIN/CEREG 直到就绪。
 * 正常情况下远远用不到这些上限。 */

/* PWRKEY 脉冲宽度。
 * 实测结论（本板 EG800，rail-on 到 RDY 的总时间固定约 2.29 s）：
 *   脉冲 2000 ms -> 释放后 290 ms 收到 RDY，模组开机段合计 2490 ms
 *   脉冲 1000 ms -> 释放后 1290 ms 收到 RDY，模组开机段合计 2490 ms
 *   脉冲  600 ms -> 开不了机
 * 即 RDY 的时刻由 PWRKEY 的【下降沿】决定，与脉冲宽度无关，
 * 缩短脉冲一秒也省不下来。所以这里取回 2000 ms —— 时间代价为零，
 * 离 600 ms 那个失败点的余量最大。不要再为了'省时间'调小它。 */
#ifndef MODEM_PWRKEY_PULSE_MS
#define MODEM_PWRKEY_PULSE_MS 2000
#endif
#ifndef MODEM_PWRKEY_PULSE_RETRY_MS
#define MODEM_PWRKEY_PULSE_RETRY_MS 2000
#endif
// 脉冲之后等模组吐 "RDY"（取代原来盲等 2 秒）；等不到也不致命，后面 AT 轮询兜底
#ifndef MODEM_BOOT_RDY_TIMEOUT_MS
#define MODEM_BOOT_RDY_TIMEOUT_MS 8000
#endif
// 清开机 URC：连续静默这么久就认为模组说完了（取代原来死等 3000 ms）
#ifndef MODEM_DRAIN_QUIET_MS
#define MODEM_DRAIN_QUIET_MS 300
#endif
#ifndef MODEM_DRAIN_MAX_MS
#define MODEM_DRAIN_MAX_MS 3000
#endif
// 反复发 AT 等模组应答的上限（取代原来 5 次握手 + 盲等 3 秒"让模组稳定"）
#ifndef MODEM_AT_READY_TIMEOUT_MS
#define MODEM_AT_READY_TIMEOUT_MS 10000
#endif
// 轮询 AT+CPIN? 等 SIM 就绪的上限
#ifndef MODEM_SIM_TIMEOUT_MS
#define MODEM_SIM_TIMEOUT_MS 8000
#endif
/* 轮询 AT+CEREG? 等注册上网的上限。
 * 原代码没有这一步，没注上网就直接发 CGACT，会一路卡到 CGACT 的 30 秒超时。 */
#ifndef MODEM_REG_TIMEOUT_MS
#define MODEM_REG_TIMEOUT_MS 60000
#endif

// 等 AT+QPOWD 回 "POWERED DOWN" 的超时
#ifndef MODEM_QPOWD_TIMEOUT_MS
#define MODEM_QPOWD_TIMEOUT_MS 15000
#endif

#ifndef GPS_CYCLE_SLEEP_MIN
#define GPS_CYCLE_SLEEP_MIN 1
#endif
#ifndef GPS_FIX_TIMEOUT_SEC
#define GPS_FIX_TIMEOUT_SEC 60
#endif
#ifndef MQTT_SEND_MAX_RETRY
#define MQTT_SEND_MAX_RETRY 3
#endif

// 定位成功、准备上云前 CONN_LED (IO45) 的闪烁提示
#ifndef GPS_UPLOAD_BLINK_TIMES
#define GPS_UPLOAD_BLINK_TIMES 2
#endif
#ifndef GPS_UPLOAD_BLINK_ON_MS
#define GPS_UPLOAD_BLINK_ON_MS 150
#endif
#ifndef GPS_UPLOAD_BLINK_OFF_MS
#define GPS_UPLOAD_BLINK_OFF_MS 150
#endif

/* MQTT 主题统一在 mqtt_config.h 定义，避免宏重复定义 */

/* ==================== P1：ct/v1 协议（MQTT_PROTOCOL.md） ====================
 * 固件版本 / 硬件名出现在 status 里。
 * CT_CFG_* 是运行配置的出厂默认值（开发阶段的值），服务器下发 config 后被覆盖。
 * 业务代码通过 ct_cfg() 取值，不直接用这些宏。
 * ========================================================================== */
#ifndef CT_FW_VERSION
#define CT_FW_VERSION "0.8.0-p1"     // 0.8.0：报警期间电击（FENCE_LOGIC.md §11，默认干跑）；0.7.0：V1.1 硬件适配 + 低电量保护
#endif

/* ---- 深睡唤醒方式 ----
 * 1 = ext1：IO17 ← LIS2DH12 INT1（锁存，高有效）。两种睡法：
 *       A 长睡：ext1 开 + 定时到下次心跳。牛不动时只有心跳会醒。
 *       B 冷却：ext1 关 + 定时到下次允许运动上报（距上次运动上报满 motion_min_s，
 *               至少 check_s，不超过距心跳）。这一觉醒来锁存位=1 时用；
 *               醒来看锁存位：=1 继续 B，=0 回 A。
 *     P0 ① 实测（p0-bench，2026-11-24）：定时 162 µA / ext1 163 µA，晃动能叫醒。
 * 0 = 轮询：每 check_s 定时醒一次读锁存位（P1 原来的做法），留着做对比 / 回退。 */
#ifndef CT_WAKE_EXT1
#define CT_WAKE_EXT1 1
#endif

#ifndef CT_HW_NAME
#if CT_HW_REV >= 11
#define CT_HW_NAME "Cattle_T-1.1"     // status.hw
#else
#define CT_HW_NAME "Cattle_T"
#endif
#endif

/* ---- 软件低电量保护（V1.1，2026-12-25）----
 * V1.1 的 U30 比较器在电池约 3.07 V 时直接切掉 5V0 → 整机断电（充到约 3.60 V 才重新上电，= 冷启动）。
 * 固件在它之上加两档（电压在模组关着时量）：
 *   < CT_LOWBAT_NET_V  （3.40）：不联网。进入的那一刻先发一条 reason = "low_bat"（不定位，成功失败只试一次）。
 *                               本地照常：运动判定、定位、围栏判定、报警蜂鸣器。
 *   < CT_LOWBAT_DEEP_V （3.20）：再加上不开 GNSS、不开高压、不处理报警，每 CT_LOWBAT_SLEEP_S 醒来量一次电压。
 *   回升：深度保护 ≥ CT_LOWBAT_DEEP_EXIT_V（3.40）回到「不联网」；≥ CT_LOWBAT_EXIT_V（3.50）恢复正常。
 *         不联网那档多留 0.1 V 回差：电压在 3.40 附近来回跳时不会反复报 low_bat。
 * 焊了 R112（模组直接接电池，EG800K 最低约 3.3 V）的板子也靠 3.40 这一档保护。 */
#ifndef CT_LOWBAT_NET_V
#define CT_LOWBAT_NET_V 3.40f
#endif
#ifndef CT_LOWBAT_DEEP_V
#define CT_LOWBAT_DEEP_V 3.20f
#endif
#ifndef CT_LOWBAT_DEEP_EXIT_V
#define CT_LOWBAT_DEEP_EXIT_V 3.40f
#endif
#ifndef CT_LOWBAT_EXIT_V
#define CT_LOWBAT_EXIT_V 3.50f
#endif
#ifndef CT_LOWBAT_SLEEP_S
#define CT_LOWBAT_SLEEP_S 600
#endif

/* ---- 电击（0.8.0，FENCE_LOGIC.md §11，2026-12-31）----
 * 报警期间、警戒模式里（GNSS 开着），刺激许可打开时：警告 warn_s → 检查 → 快响 1 s → pulses 发。
 * 下面 5 个参数后台可以在 stim 下行里调（ct_config.c 校验），范围写死在这里。 */
#ifndef CT_STIM_DRYRUN
#define CT_STIM_DRYRUN 1              /* 1 = 干跑：流程、计数、上报都照常，只是不放电。确认无误后改 0 */
#endif
#define CT_STIM_WARN_S_DEF   10
#define CT_STIM_WARN_S_MIN   3
#define CT_STIM_WARN_S_MAX   60
#define CT_STIM_PULSES_DEF   5
#define CT_STIM_PULSES_MIN   1
#define CT_STIM_PULSES_MAX   10
#define CT_STIM_MAX_EV_DEF   10
#define CT_STIM_MAX_EV_MIN   1
#define CT_STIM_MAX_EV_MAX   20
#define CT_STIM_GAP_S_DEF    10
#define CT_STIM_GAP_S_MIN    5
#define CT_STIM_GAP_S_MAX    120
#define CT_STIM_DAY_MAX_DEF  100
#define CT_STIM_DAY_MAX_MIN  1
#define CT_STIM_DAY_MAX_MAX  200
/* 固定的（不给后台调） */
#ifndef CT_STIM_SHOT_GAP_MS
#define CT_STIM_SHOT_GAP_MS  100      /* 两发起点的最小间隔：空载时 1 ms 第 2 发充电超时（12-31 实测），100 ms 能过 */
#endif
#ifndef CT_STIM_PREBEEP_MS
#define CT_STIM_PREBEEP_MS   1000     /* 放电前快响多久 */
#endif
#ifndef CT_STIM_PREBEEP_ON_MS
#define CT_STIM_PREBEEP_ON_MS 100     /* 快响：100 ms 响 / 100 ms 停 */
#endif
#ifndef CT_STIM_VBAT_MIN
#define CT_STIM_VBAT_MIN     3.50f    /* 电池低于这个不放 */
#endif
#ifndef CT_STIM_MIN_ON_S
#define CT_STIM_MIN_ON_S     30       /* GNSS 开了至少多久才放（余量 m ≤ 10 m） */
#endif
#ifndef CT_STIM_MIN_UP_S
#define CT_STIM_MIN_UP_S     120      /* 开机至少多久才放 */
#endif
#ifndef CT_STIM_OUT_DD_M
#define CT_STIM_OUT_DD_M     1.0f     /* 「还在往外走」：d 比 5 s 前又小了至少这么多 */
#endif
#ifndef CT_STIM_HV_READY_MS
#define CT_STIM_HV_READY_MS  500      /* 开 12V（+50 ms）后最多再等多久 DONE 变高 */
#endif

#ifndef CT_CFG_HEARTBEAT_MIN
#define CT_CFG_HEARTBEAT_MIN 10       // 心跳间隔：不动时每 10 分钟报一次（开发值；量产几小时）
#endif
#ifndef CT_CFG_MOTION_MIN_S
#define CT_CFG_MOTION_MIN_S 300       // 走动时的上报间隔：一直在动时每 5 分钟报一次；报完睡到下次能报
#endif
#ifndef CT_CFG_CHECK_S
#define CT_CFG_CHECK_S 60             // 晃一下后多久再看：被叫醒但不算在动时 60 s 后再看；也是最短睡眠。轮询版：检查间隔
#endif
#ifndef CT_CFG_FIX_TIMEOUT_S
#define CT_CFG_FIX_TIMEOUT_S 90       // 定位等待（走动 / 开机 / 手动）：最多等这么久，没定到也照样报
#endif
#ifndef CT_CFG_HB_FIX_TIMEOUT_S
#define CT_CFG_HB_FIX_TIMEOUT_S 30    // 定位等待（心跳）；0 = 心跳不开 GNSS
#endif

/* SUBACK 之后等 retained 下行的时间（协议 §6） */
/* ---- 定位质量门槛（2026-11-27）----
 * 等定位时每秒看一句 GGA，同时满足才算「好」，连续 CT_FIX_STABLE_S 秒都好才接受：
 *   GGA 定位质量 >= 1 且不是 6（推算）、卫星 >= CT_FIX_MIN_SATS、0 < HDOP <= CT_FIX_MAX_HDOP、
 *   RMC 状态 A 且模式不是 E / N。
 * 超时还达不到 → 按定位失败上报（fix_fail），不报质量差的位置。
 * 实测（11-26 户外）：0 颗 / 3 颗卫星的定位偏了 300~600 m，好的定位 6~11 颗、HDOP 1~2.8。 */
#ifndef CT_FIX_MIN_SATS
#define CT_FIX_MIN_SATS 5
#endif
#ifndef CT_FIX_MAX_HDOP
#define CT_FIX_MAX_HDOP 3.0f
#endif
#ifndef CT_FIX_STABLE_S
#define CT_FIX_STABLE_S 3
#endif

#ifndef CT_DOWNLINK_WAIT_MS
#define CT_DOWNLINK_WAIT_MS 3000      // 0.6.0 直接接收：订阅后统一等多久（缓存模式不用）
#endif

/* 0.6.1：下行用 MQTT 缓存接收（RECV_TEST.md）。1 = 缓存模式（设不上自动退回直接接收），
 * 0 = 整体退回 0.6.0 的直接接收 */
#ifndef CT_RECV_BUFFERED
#define CT_RECV_BUFFERED 1
#endif
/* 缓存模式：每批订阅收到 SUBACK 后等多久再读缓存（等 retained 推完） */
#ifndef CT_SUB_SETTLE_MS
#define CT_SUB_SETTLE_MS 1000
#endif

/* EG800 一条 AT+QMTSUB 里最多放几个 topic。2026-12-02 实测 6 个回 ERROR，4 个一直正常。
 * mqtt_subscribe_collect() 按这个数分批订阅 */
#ifndef MQTT_SUB_MAX_PER_CMD
#define MQTT_SUB_MAX_PER_CMD 4
#endif

/* ==================== 电子围栏报警（2026-12-02，协议 v1.1 §5.4） ====================
 * 围栏由项圈自己判断（fence_logic.c / fence_run.c），后台只下发围栏和看状态。
 * 本版只报警，不电击：判定结果不会碰任何围栏高压引脚，也不看 stim 许可。
 *
 * 报警输出：
 *   CONN_LED（IO45）：报警时闪烁（亮 CT_ALARM_CONN_ON_MS / 每 CT_ALARM_CONN_PERIOD_MS）。
 *                     平时的指示（开机、按键、上报）也都在这颗灯上。
 *   蜂鸣器（buzzer_set）：V1.1 = IO18 真驱动；V1.0 = ESP_LED（IO46）模拟。下面说的 ESP_LED 指 V1.0。
 *   ESP_LED（IO46）  ：V1.0 只用来模拟蜂鸣器驱动，报警时间歇亮（CT_ALARM_BUZ_ON_MS 亮 /
 *                     CT_ALARM_BUZ_OFF_MS 灭），其他时候一律不亮。
 *                     IO46 是 strapping 脚但只在 IO0=低（下载模式）时要求为低，上电不受影响；
 *                     IO45 决定 VDD_SPI 电压，复位时不能被拉高，所以不接蜂鸣器。
 * 报警期间不进 deep sleep，改 light sleep（RAM 和 GPIO 电平都保持），每次灯要变化时定时器叫醒一下。
 * 加速度计中断（IO17）在 light sleep 里每次醒来顺便看一眼，变高就结束这一觉走正常唤醒流程。 */
#ifndef CT_FENCE_U_DEF
#define CT_FENCE_U_DEF 30             // 定位误差缓冲 U（米）。下发 u_m 可改
#endif
#define CT_FENCE_U_MIN 10
#define CT_FENCE_U_MAX 200
#ifndef CT_FENCE_N_DEF
#define CT_FENCE_N_DEF 2              // 连续几个点确认出界 / 解除
#endif
#define CT_FENCE_N_MIN 1
#define CT_FENCE_N_MAX 5
/* ---- 警戒区 W（0.6.0：只用来进警戒模式、区分 near / safe）----
 * 0.5.6 的延长定位（ext_s、每小时次数）0.6.0 起去掉。下行里的 ext_s 收到也忽略（不报错）。 */
#ifndef CT_FENCE_W_DEF
#define CT_FENCE_W_DEF 50             // 线内警戒区（米）；0 = 用 U 代替
#endif
#define CT_FENCE_W_MAX 500
/* ---- 报警期间（0.6.2 方案 2，FENCE_LOGIC.md §6）----
 *   在动：警戒模式（GNSS 开、每秒判），模组在线，每 CT_ALARM_MOVE_RPT_S 秒报一次位置（reason "alarm"）
 *   静止 CT_WATCH_STILL_S 秒：关 GNSS，MCU light sleep（灯照闪），模组再在线 CT_ALARM_HOLD_S 秒，
 *     下行靠 RI 叫醒处理；一动就回到「在动」
 *   在线满 CT_ALARM_HOLD_S 还没动：关模组，每 CT_ALARM_STILL_FIX_S 秒醒来一次：GNSS + 模组，警戒 CT_ALARM_SEG_S 秒 + 上报，
 *     没动就再睡（不再在线 10 min），动了回到「在动」
 *   电池 < CT_WATCH_VBAT_MIN：不保持在线，警戒 CT_ALARM_SEG_S 秒 / 睡 CT_ALARM_LOWBAT_OFF_S 秒交替，
 *     定期位置改成每 CT_ALARM_LOWBAT_RPT_S 秒（状态变化照样立刻报）
 * 进入报警 / 解除立刻报。 */
/* ---- 警戒模式（0.6.0，FENCE_LOGIC.md）----
 * 定位落在 W 以内、界外、或报警第一段：GNSS 不关，ESP32 不睡，每秒用最近 CT_WATCH_CONFIRM_S 秒
 * 合格点的中位位置判一次；出界 / 回来都要连续 CT_WATCH_CONFIRM_S 秒越过余量 m（随 GNSS 开机时长收敛）。
 * 上报交给后台上报任务，不打断判定。不在报警时满足任一就退出：
 *   d > W + m 持续 CT_WATCH_DEEP_S 秒 / 静止 CT_WATCH_STILL_S 秒 / 预算用完 / CT_WATCH_NOFIX_S 秒没有合格定位 / 围栏关了 */
#ifndef CT_WATCH_CONFIRM_S
#define CT_WATCH_CONFIRM_S 3
#endif
#ifndef CT_WATCH_STILL_S
#define CT_WATCH_STILL_S 120
#endif
#ifndef CT_WATCH_BUDGET_MIN
#define CT_WATCH_BUDGET_MIN 30        // 每小时最多警戒几分钟（报警期间不计）
#endif
#ifndef CT_WATCH_VBAT_MIN
#define CT_WATCH_VBAT_MIN 3.50f       // 电池低于这个不进警戒（报警期间不看）
#endif
#ifndef CT_WATCH_DEEP_S
#define CT_WATCH_DEEP_S 10
#endif
#ifndef CT_WATCH_NOFIX_S
#define CT_WATCH_NOFIX_S 60
#endif
#ifndef CT_WATCH_FLUSH_S
#define CT_WATCH_FLUSH_S 120          // 退出前最多等后台上报做完
#endif
/* 疑似出界 + 静止：额外每 CT_SUSPECT_STILL_S 秒醒来定位一次，最多 CT_SUSPECT_STILL_MAX 次 */
#ifndef CT_SUSPECT_STILL_S
#define CT_SUSPECT_STILL_S 120
#endif
#ifndef CT_SUSPECT_STILL_MAX
#define CT_SUSPECT_STILL_MAX 3
#endif

#ifndef CT_ALARM_MOVE_RPT_S
#define CT_ALARM_MOVE_RPT_S 30        // 报警在动：每几秒报一次位置
#endif
#ifndef CT_ALARM_HOLD_S
#define CT_ALARM_HOLD_S 600           // 报警静止后模组再在线多久
#endif
#ifndef CT_ALARM_STILL_FIX_S
#define CT_ALARM_STILL_FIX_S 600      // 报警静止、模组关了以后每几秒醒来看一次
#endif
#ifndef CT_ALARM_LOWBAT_OFF_S
#define CT_ALARM_LOWBAT_OFF_S 60      // 报警 + 电池低：每段警戒之后睡几秒
#endif
#ifndef CT_ALARM_LOWBAT_RPT_S
#define CT_ALARM_LOWBAT_RPT_S 300     // 报警 + 电池低：定期位置间隔
#endif
/* ---- 在线待命（0.6.2）---- */
#ifndef CT_UPLOAD_QUEUE
#define CT_UPLOAD_QUEUE 16            // 上报队列；满了先丢最旧的运动 / 心跳 / 定期位置，围栏状态变化不丢
#endif
#ifndef CT_LINK_RETRY_S
#define CT_LINK_RETRY_S 30            // 在线待命时连不上，隔几秒再试
#endif
#ifndef CT_ALARM_SEG_S
#define CT_ALARM_SEG_S 60             // 报警第二、三段每次醒来警戒多久（秒）
#endif

#ifndef CT_ALARM_CONN_PERIOD_MS
#define CT_ALARM_CONN_PERIOD_MS 1000
#endif
#ifndef CT_ALARM_CONN_ON_MS
#define CT_ALARM_CONN_ON_MS 100
#endif
#ifndef CT_ALARM_BUZ_ON_MS
#define CT_ALARM_BUZ_ON_MS 1000       // 蜂鸣器响 1 s（V1.0 是 ESP_LED 模拟）
#endif
#ifndef CT_ALARM_BUZ_OFF_MS
#define CT_ALARM_BUZ_OFF_MS 2000      // 停 2 s
#endif

/* 上电 / 复位时开放的串口窗口（写设备编号用），深睡唤醒不开。0 = 关掉 */
#ifndef CT_PROVISION_WINDOW_MS
#define CT_PROVISION_WINDOW_MS 10000
#endif

/* ==================== GNSS 诊断（2026-11-30，gnss_diag.c） ====================
 * 查静止漂移用。FleetManager 下发 ct/v1/{id}/diag {"ver":n,"minutes":m}，项圈在那一轮
 * 上报之后进入诊断：GNSS 连续开 m 分钟（不进 Backup、不深睡），每秒记一条 GGA 历元、
 * 每 CT_DIAG_SAT_EVERY_S 秒记一次逐星数据（GSV/GSA：星座、编号、仰角、方位、C/N0、是否参与解算）
 * 到 Flash 分区 diaglog。前 m-5 分钟 EG800 断电，最后 5 分钟上电注网（看 LTE 对 GNSS 的影响）。
 * 结束后 status 里带汇总，回到正常循环。数据用 P2（USB）导出：复位后 15 s 内输入 dump。
 * 每个 ver 只执行一次（存 NVS），中途复位不续跑。
 * 0 = 不编译诊断代码，收到 diag 下行回拒收。出货前改 0。 */
#ifndef CT_GNSS_DIAG
#define CT_GNSS_DIAG 1
#endif
/* ---- GNSS 星座对比实验（diag 下行 mode = "exp"，2026-12-04）----
 * 参考：配置 1 连续跟踪 CT_EXP_REF_S，取最后 5 分钟中位位置。
 * 每轮对每个配置：切换 → 运行 CT_EXP_SETTLE_S → Backup CT_EXP_GAP_S → RESET 唤醒 → 记录 CT_EXP_OBS_S。
 * 配置字母（CFG-NAVSAT 掩码）：
 *   A 0x4075 GPS+Galileo+北斗(B1I+B1C)+QZSS+SBAS（模组出厂）  B 0x4065 关 Galileo
 *   C 0x4055 关 QZSS                                            D 0x4045 GPS+北斗+SBAS */
#define CT_EXP_REF_S       900
#define CT_EXP_SETTLE_S    90
#define CT_EXP_GAP_S       60     // 默认值；下行 gap_s 可改（0.5.6），用来测睡久了再醒的收敛
#define CT_EXP_GAP_MIN     60
#define CT_EXP_GAP_MAX     1800
#define CT_EXP_OBS_S       300
/* 模组星座设置的出厂 / 我们要求的值（CFG-NAVSAT）：GPS + 北斗 B1I/B1C + Galileo + QZSS + SBAS。
 * 2026-12-04 天台实验：开 Galileo 比关掉准（60 s 中位 1.9 vs 4.0 m）。
 * 冷启动时检查一次，不是这个值就改回来并 CFG-CFG 存进模组 Flash（运行中改了不存，睡一觉醒来会变回去） */
#ifndef CT_GNSS_NAVSAT_DEF
#define CT_GNSS_NAVSAT_DEF 0x4075
#endif

#define CT_EXP_CYCLES_MIN  3
#define CT_EXP_CYCLES_MAX  10
#define CT_EXP_CYCLES_DEF  5

#ifndef CT_DIAG_MIN_MAX
#define CT_DIAG_MIN_MAX 60            // 下发分钟数上限
#endif
#ifndef CT_DIAG_MODEM_LAST_MIN
#define CT_DIAG_MODEM_LAST_MIN 5      // 最后几分钟给 EG800 上电注网；总时长不超过这个数时全程断电
#endif
#ifndef CT_DIAG_SAT_EVERY_S
#define CT_DIAG_SAT_EVERY_S 2         // 逐星记录间隔（秒）
#endif
#ifndef CT_DIAG_VBAT_MIN
#define CT_DIAG_VBAT_MIN 3.45f        // 诊断中电池低于这个电压就提前结束
#endif
#ifndef CT_DIAG_USB_WINDOW_MS
#define CT_DIAG_USB_WINDOW_MS 15000   // 上电 / 复位时，P2 接着电脑就在 USB 口等这么久的导出命令
#endif

#endif // HARDWARE_CONFIG_H
