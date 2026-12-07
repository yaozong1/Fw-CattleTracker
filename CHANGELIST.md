# CHANGELIST

固件改动记录，最新的在最上面。0.6.0 及以前的记录见 `CLAUDE.md` 第 1 节。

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
