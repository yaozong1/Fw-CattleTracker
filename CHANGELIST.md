# CHANGELIST

固件改动记录，最新的在最上面。0.6.0 及以前的记录见 `CLAUDE.md` 第 1 节。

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
