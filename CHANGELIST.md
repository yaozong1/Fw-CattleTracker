# CHANGELIST

固件改动记录，最新的在最上面。0.6.0 及以前的记录见 `CLAUDE.md` 第 1 节。

---

## 0.8.0-p1：报警期间电击（2026-12-31，默认干跑，ESP-IDF 编译通过 + 判断逻辑主机测试，未上板）

设计见 `FENCE_LOGIC.md` §11，协议见 `MQTT_PROTOCOL.md` §4.1 / §4.2 / §5.2。

流程：确认出界 → 报警 `warn_s`（10 s）→ 检查（许可 / 低电量 / 电池 ≥ 3.50 V / 定位可信 / 在线外 / 5 s 内又往外 ≥ 1 m / 24 h 次数）
→ 快响 1 s（100/100 ms）→ `pulses`（5）发、间隔 100 ms → 每 `gap_s`（10 s）再查 → 本次出界满 `max_ev`（10）次停止并报 `escape`；滚动 24 h 上限 `day_max`（100）。
只在警戒模式里判断（报警静止阶段 GNSS 关着，不放）。**`CT_STIM_DRYRUN = 1`（默认）只走流程不放电**。

| 文件 | 改动 |
|---|---|
| `hardware_config.h` | `CT_STIM_DRYRUN`、5 个可调参数的默认 / 范围、固定参数（发间隔 100 ms、快响 1 s、电池 3.50 V、GNSS ≥ 30 s、开机 ≥ 120 s、往外 1.0 m、高压就绪 500 ms）；固件 0.8.0-p1 |
| `ct_config.c/.h` | stim 下行带参数（没带取默认，超范围整条拒收），存 NVS `stp`；`ct_stim_params()`、`ct_all_stim_enabled()`；stim 被清空时参数回默认 |
| `stim_run.c/.h`（新） | 判断 + 事件计数（RTC）+ 滚动 24 h（24 个小时桶，RTC + NVS `stday`）；status `stim`、telemetry `fence.stim_n` / `fence.escape` |
| `fence_hv.c/.h`（新） | 生产固件的一次放电，时序和止损照抄 STIM_TEST 的 `fire()` |
| `fence_run.c/.h` | `fence_run_prebeep()` 快响 |
| `mqtt_module.c` | 警戒模式每秒调 `stim_run_tick()`，结果投递上报（stim / stim_sup / escape） |
| `ct_proto.c/.h` | 新 reason `stim` / `stim_sup` / `escape`、telemetry `stim_ev`、status `stim` |
| `MQTT_PROTOCOL.md` / `_zh.md`、`FENCE_LOGIC.md` §11 | 同步 |

FleetManager（同日）：Control 里电击开关下加 5 个参数 + "Send stimulus settings"，显示项圈回报的 `status.stim`（含 DRY RUN 标记、24 h 次数）；
Recent reports 里 stim / stim_sup / escape 的明细；Overview「需要处理」显示 ESCAPED 和本次电击次数；`/api/collar/control` 校验参数。

---

## STIM_TEST 连发间隔 1 ms → 100 ms（2026-12-31）

V1.1（CT-004）空载跑 STIM_TEST：第 1 发 5.37 ms 正常，第 2 发 `chg_timeout`（止损生效，只打 2 发，板子无异常）。
推测是空载时可控硅来不及关断 / C51 振荡后带反向电压，1 ms 后就开始下一次充电。台架 `f burst 5 100` 空载通过。
`STIM_TEST_SHOT_INTERVAL_MS` 1 → 100（10 发约 0.9 s）。带 500 Ω 负载时 1 ms 间隔本来就能过。
**业务固件以后真正放电时也要按这个下限设间隔**（项圈电极接触不良 = 空载）。

---

## 充电时电压补偿 I × R（2026-12-31，编译通过，未上板）

充电中端电压被 I × R 抬高（约 990 mA × 0.15 Ω ≈ 150 mV），SOC 和低电量判断会偏乐观。
同时 `CHG_ISET_R_OHM` 2000 → 1200（R62 已改成 1.2 kΩ，设定充电电流约 0.99 A）。

| 文件 | 改动 |
|---|---|
| `hardware_config.h` | `VBAT_R_INT_MOHM` = 80 mΩ（CT-004 实测：973 mA 时 3.816 V → 拔充电器 3.74 V，≈ 78 mΩ） |
| `battery_module.c/.h` | `battery_ocv_from(v, ichg_ma)` = v − ichg × R（没在充电时原样返回） |
| `ct_proto.c` | 充电中 `bat.mv` 上报补偿后的电压、`bat.soc` 也按它算；原始读数放 `bat.mv_raw`（只在充电中带） |
| `mqtt_module.c` | 低电量保护用补偿后的电压判断（晒太阳时不会误判「电回来了」） |

没改：警戒入口的 3.50 V（`CT_WATCH_VBAT_MIN`）仍用原始电压。

---

## 0.7.0-p1：V1.1 硬件适配 + 软件低电量保护（2026-12-25，分支 `TrackerV1.1_Fw`，ESP-IDF 5.3.2 编译通过，未上板）

依据：`TODO.md` 1.0 节、KiCad `p1.1`（逐脚核对 U25：和 V1.0 比只多了 IO16 / IO18 / IO21 / IO26 四个网络，其余不变）。
编译验证：默认（V1.1）、`CT_HW_REV=10`、`CT_BUZZER_PASSIVE=1`、`STIM_TEST=1`、`BUZZER_TEST=1` 五种都编译通过，新代码没有新告警。

| 文件 | 改动 |
|---|---|
| `hardware_config.h` | `CT_HW_REV`（10 / 11，默认 11）；V1.1：`CHG_DET_PIN` 21、`CHG_DONE_PIN` 26、`CHG_ISET_PIN` 16（ADC2_CH5，R62 = 2 kΩ，系数 986）、`BUZZER_PIN` 18；`CT_BUZZER_PASSIVE`（0 有源 / 1 无源 PWM `CT_BUZZER_FREQ_HZ` 2.7 kHz）；`CT_LOWBAT_*`；`CT_HW_NAME` V1.1 = `Cattle_T-1.1`；固件版本 0.7.0-p1 |
| `gpio_module.c/.h` | `chg_det_state()`（none / chg / full / err，V1.1 读 IO21 + IO26，读时才开上拉）；`chg_det_read()` 保留（只回答"在充电吗"）；`buzzer_set()`（V1.1 = IO18，V1.0 = ESP_LED 模拟）；`gpio_init()` 配 IO18（先写低再切输出）和 IO16/21/26（浮空输入）；IO18 加进 `light_sleep_keep_pins()`；深睡前关蜂鸣器 |
| `battery_module.c/.h` | `chg_current_ma()`：ADC2_CH5、6 dB 衰减、16 次平均，I = mV × 986 / 2000 |
| `fence_run.c` / `stim_test.c` / `buzzer_test.c` | 蜂鸣器全部改走 `buzzer_set()`。V1.1 上 ESP_LED 不再跟着报警闪 |
| `ct_proto.c/.h` | telemetry `bat` 加 `chg_st`、充电中加 `ichg_ma`（只有 V1.1；`bat.chg` 不变）；新 `reason` = `low_bat` |
| `mqtt_module.c` | 低电量保护：每轮开头（模组关着时）量电压。< 3.40 V 不联网（进入时先报一条 `low_bat`，不定位，只试一次；本地运动 / 定位 / 围栏 / 蜂鸣器照常）；< 3.20 V 深度保护（不开模组 / GNSS / 高压、不处理报警，每 600 s 醒来量一次）；回升 ≥ 3.40 V 回到不联网、≥ 3.50 V 恢复正常。报警 / 警戒的后台上报在低电量时直接丢弃。手动上报（IO0 双击）不受限制 |
| `MQTT_PROTOCOL.md` / `_zh.md` | `bat.chg_st`、`bat.ichg_ma`、`reason = low_bat` |
| `V1.1_TEST.md`（新） | V1.1 + 0.7.0 上板测试清单 |

没改的：`MODEM_EN_ACTIVE_HIGH` 保持 1（深睡浮空告警本来就只在 =0 时打印）；12 V 开启后等 50 ms 没改（上板实测再定）；
C_EN / Trig 下拉、IO0 上拉、LIS2DH12 双地址探测这些旧硬件的绕过代码保留。FleetManager 没改（新字段它会忽略，上板验证后再加显示）。

---

## USB 口也能写设备编号（2026-12-25，已做逻辑单测，未用 ESP-IDF 编译 / 未上板）

以前编号窗口（`id CT-001`）只听 UART0，只接 USB 口时写不了编号。现在上电时 USB 口的 `CT-DIAG>` 窗口也认 `id` 命令。

| 文件 | 改动 |
|---|---|
| `device_id.c/.h` | 抽出 `devid_handle_cmd()`（`id` / `id CT-001` / `id clear`），UART0 编号窗口和 USB 诊断窗口共用；UART0 窗口行为不变。两个文件换行符恢复成 LF |
| `gnss_diag.c` | `CT-DIAG>` 窗口：开头显示当前编号，提示里加 `id CT-001（写编号）`，命令处理里加 `id` 系列 |

---

## APN 按 SIM 卡自动选（2026-12-22，已做逻辑单测，未用 ESP-IDF 编译 / 未上板）

起因：换 1NCE 卡测试。APN 存在 EG800K 自己的 NVM 里，以前 `APN_NAME` 为空时固件不动它，
每颗模组里存的 APN 取决于它的"历史"（CT-001 里是 `iot2.safaricom.com`，来源不明）。

| 文件 | 改动 |
|---|---|
| `mqtt_config.h` | 去掉 `APN_NAME / APN_USERNAME / APN_PASSWORD`，换成 `APN_TABLE`（ICCID 前缀 → APN，现在只有 1NCE：`89882280` → `iot.1nce.net`）和 `APN_FALLBACK_FAILS`（6）。文件换行符恢复成 LF（之前被编辑器存成了 CRLF） |
| `mqtt_module.c` | 新 `apn_ensure()`，在 `mqtt_init_network()` 等 SIM 就绪之后、等注网之前：读 ICCID → 查表 → 读模组里的 APN（`CGDCONT?`）→ 不一样才 `CFUN=0 → CGDCONT=1,"IP","<apn>" → CFUN=1`。表里没有的卡不动模组。计时多一步「APN 核对」（平时约 0.1 s，换卡后第一次约多 3~5 s） |
| `mqtt_module.c` | 兜底：注网超时 / 激活 PDP 失败 / 改 APN 时 CFUN 失败 / 连 broker 3 次都失败，各算一次联网失败；连上 broker 清零。连续 6 次失败就在「表里的 APN」和「空 APN（网络按签约分配）」之间切换。计数放 `RTC_DATA_ATTR`，深睡保留，复位后从表里的 APN 开始 |

加新卡：在 `APN_TABLE` 加一行 `{ "ICCID 前缀", "APN" },`。

**待上板确认**：1NCE 卡开机日志出现 `APN：卡 89882280… → iot.1nce.net` 和 `模组里已是 "iot.1nce.net"，不用改`；
把模组 APN 手动改成别的（`AT+CGDCONT=1,"IP","test"`）后重启，应看到自动改回。

---

## 电击测试固件 STIM_TEST（2026-12-08，两种形态都已编译通过，未上板）

生产固件行为不变（`STIM_TEST=0` 时新代码不编译，status / telemetry 一个字段都不多）。操作和判据见 `STIM_TEST.md`。

| 文件 | 改动 |
|---|---|
| `stim_test.c/.h`（新） | 测试形态：IO0 单击 arm、双击跑一轮、长按自动 20 轮、未 arm 长按清零；每轮 放电前快照 → alarm(test) → 报警 10 s → 10 连发（照抄 `fence_bench.c` 时序）→ +1 s / +10 s 检查 → 等下行到 +40 s → 判定 → telemetry(`stim_test`) + status；轮号先存 NVS，MCU 复位打断的那一轮下次开机补报 FAIL |
| `hardware_config.h` | `STIM_TEST` 开关和 `STIM_TEST_*` 参数（报警 10 s、10 发、间隔 1 ms、arm 60 s、自动 20 轮 / 30 s、+10 s、+40 s、重连 120 s、放电前 ≥ 3.50 V、放电后 ≥ 3.30 V、GGA 间隔 3 s） |
| `main.c` / `CMakeLists.txt` | `#elif STIM_TEST` 分支（在 BUZZER_TEST 之后、FENCE_BENCH 之前）；加 `stim_test.c` |
| `ct_proto.c/.h` | `CT_REASON_STIM_TEST`（"stim_test"）；`ct_link_send_status()`；`STIM_TEST` 时 status 加 `stim_test`、`fw` 带 `+stimtest`，telemetry 带 `test: true`，reason = stim_test 时带本轮明细 |
| `mqtt_module.c/.h` | `mqtt_at_query()`：发一条查询 AT、拿整段回复（健康检查用） |

**12-08 晚补：止损**（CT-001 摔坏后暴露，`FENCE_BRINGUP.md` §8）：`fire()` 开 12V 后最多等 `STIM_TEST_HV_READY_MS`（500 ms）DONE 变高，
否则 `hv_not_ready` 不放电；每发前 DONE 必须高；超时 / < 2 ms /充电前 DONE 低 → 立刻停；DONE 回高的检查挪到关 12V 之前。
FleetManager 加 `hv_not_ready` 说明。

---

## 0.6.2-p1（2026-12-07，未编译 / 未上板）—— 警戒区和报警期间模组在线待命（方案 2）

设计见 `FENCE_LOGIC.md` §5、§6。依据：`POWER_TEST.md`（模组睡眠 + 在网约 +16 mA）、`RECV_TEST.md`（缓存接收、RI 唤醒）。

### 行为变化

| 场景 | 0.6.1 | 0.6.2 |
|---|---|---|
| 警戒区（W 以内 / 界外） | 每条上报单独联网一次（约 15 s） | 进警戒就联网并保持，上报立刻发；下行约 1 s 收到 |
| 报警在动 | 0~20 min 连续警戒，每 5 min 报位置 | 警戒 + 在线，每 30 s 报位置 |
| 报警静止 | 20 min~2 h 每 2 min 一小段；2 h 后每 10 min | 静止 120 s 后关 GNSS、模组再在线 10 min（RI 叫醒处理下行）；之后关模组，每 10 min 醒来警戒 60 s + 上报 |
| 报警 + 电池 < 3.50 V | 同上 | 不在线，警戒 60 s / 睡 60 s，定期位置每 5 min |
| 上报排队 | 1 个槽，新的覆盖旧的 | 16 条队列，同一次连接发完；满了先丢非状态变化 |

### 改动

| 文件 | 改动 |
|---|---|
| `mqtt_module.c` | 上报任务改成队列 + 长连接（`link_hold()`、`link_wait_idle()`；在线时模组 `AT+QSCLK=1` + DTR 高，RI 有动静就读下行、查连接，断了重连）；`fence_watch_run()` 加一小段参数、报警静止退出、不再自己等上报；新报警流程 `alarm_cycle()` / `alarm_after_watch()` / `alarm_hold()`；警戒区进警戒时打开在线待命 |
| `ct_proto.c` | 长连接 `ct_link_open/publish/service/close()`：连上时发 status，之后每条只发 telemetry；收到新下行补 status、需要时拉围栏 |
| `fence_run.c` | 去掉报警三段（`fence_run_alarm_phase()` 只剩 0/1）；`fence_run_set_alarm_cap()` / `fence_run_set_alarm_rpt_s()`；`fence_alarm_light_sleep()` 加 RI 唤醒、返回唤醒原因、light sleep 期间保持引脚 |
| `gpio_module.c` | `modem_dtr_set()`（IO40 切 GPIO）、`light_sleep_keep_pins()` |
| `mqtt_module.c` | `mqtt_conn_alive()`、`mqtt_ri_at_last_drain()` |
| `hardware_config.h` | `0.6.2-p1`；新增 `CT_ALARM_MOVE_RPT_S 30`、`CT_ALARM_HOLD_S 600`、`CT_ALARM_STILL_FIX_S 600`、`CT_ALARM_LOWBAT_OFF_S 60`、`CT_ALARM_LOWBAT_RPT_S 300`、`CT_UPLOAD_QUEUE 16`、`CT_LINK_RETRY_S 30`；删除 `CT_ALARM_CONT_MIN`、`CT_ALARM_DUTY_*`、`CT_ALARM_LATE_FIX_S`、`CT_ALARM_RPT_S` |
| FleetManager | 每只上报记录 200 → 1000 条（`MAX_HISTORY`；GPS 轨迹读 1000，Cattle 页仍读 200） |

协议不变（不加字段）。

### 上板修正（12-07 天台测试后）

| 问题 | 原因 | 修改 |
|---|---|---|
| 报警时盒子没动，放下约 2 min 后灯不闪了，再过约 2 min 又闪；上报里 GNSS `@` 无故归零 | ① 进在线等待时重新布防加速度计，高通滤波没稳锁了个假中断 → 刚睡就当成「动了」回到警戒；② light sleep 开头停了醒着时的闪灯定时器，没睡满就回到醒着时没重新打开 | ① 在线等待不再重新布防，只清锁存；刚睡 2 s 内的中断清掉再睡一次，第二次才算动了；报警深睡前也先等 1 s 再清锁存。② light sleep 结束时还在报警就重新打开闪灯定时器 |
| 报警期间 alarm 和 motion 交替出现，间隔忽长忽短 | 警戒里的 motion 上报照发，motion 也会重置报警 30 s 计时 | 报警期间不单独发 motion；alarm / fence 上报带 `act.event` = `motion`（最近 10 s 动过）/ `still`。警戒区（未报警）的 motion 照旧 |

---

## 0.6.1-p1（2026-12-07）—— 下行改用 MQTT 缓存接收

依据：`RECV_TEST.md`（EG800K 实测：5 个缓存位置、读出格式、睡眠期间存得住、789 B 长消息完整、
溢出时静默丢新来的、RI 能叫醒 light sleep 的 MCU）。

**正常流程的行为不变**（什么时候联网、报什么、怎么睡都和 0.6.0 一样），只换了收下行的方式。
实时性的提升在 0.6.2（警戒区 / 报警期间模组在线待命）。

### 改动

| 文件 | 改动 |
|---|---|
| `mqtt_module.c` | 每次连接前设 `AT+QMTCFG="recv/mode",0,1,1`；设不上这一轮退回 0.6.0 直接接收（不算连接失败，照常收下行、照常上报） |
| `mqtt_module.c` | 新增 `mqtt_drain_downlinks()`：`AT+QMTRECV?` 查 → 逐个位置 `AT+QMTRECV=0,n` 读 → 再查，直到读空（最多 8 轮）；收到 OK 就返回，不再固定等待；按长度字段截内容 |
| `mqtt_module.c` | `mqtt_subscribe_collect()` 缓存模式下改成**每批（≤ 4 个 topic）SUBACK 后等 1 s 就 drain**；drain 时 5 个位置全满 → 按同样批次重新订阅一次 |
| `mqtt_module.c` | 新增 `mqtt_unsubscribe()`（`AT+QMTUNS`） |
| `ct_proto.c` | 围栏内容拉完退订；发 status 之前再 drain 一次（订阅后这几秒到的下行也算进本轮 `applied`） |
| `gpio_module.c` | `modem_ri_init()`：IO39 切成 GPIO（默认 JTAG MTCK）、下降沿中断计数；`modem_ri_edges()`。0.6.1 只打日志 |
| `hardware_config.h` | `CT_FW_VERSION "0.6.1-p1"`；`CT_RECV_BUFFERED 1`（0 = 整体退回 0.6.0 接收）；`CT_SUB_SETTLE_MS 1000` |
| `recv_test.c` | 状态 3（RI 唤醒）；drain 读到空为止 + 睡前比较 RI 计数；日志不再打印 MQTT 用户名密码 |
| 文档 | `MQTT_PROTOCOL.md` / `_zh.md` §3.1 缓存接收说明，§5 写明下行必须 retained + `ver`；`RECV_TEST.md` 结果；`TODO.md`；`CLAUDE.md` |

协议不变，FleetManager 不用改。

### 回归测试

见 `RECV_TEST.md` 之后的「0.6.1 上板回归」（`TODO.md` 第 4 节）。
