# 电击测试固件（`STIM_TEST = 1`）

> 2026-12-08 新增。代码 `main/stim_test.c` / `stim_test.h`，开关和参数在 `hardware_config.h`（`STIM_TEST_*`）。
> 发射部分照抄 `fence_bench.c` 验收过的时序（`FENCE_BENCH_FIRE_*`），电路和验收数据见 `FENCE_BRINGUP.md`。

## 1. 测什么

模拟「出界 → 蜂鸣器报警 10 s → 电击」，然后检查放电的强干扰有没有把其他部件**打坏 / 打掉线 / 打复位**。

- 出界是**按键模拟**的：不看 GNSS 位置，也不看 stim 许可、全群总闸（测试固件，不进生产流程）。
- 放电时的状态尽量接近真实：模组注网 + MQTT 长连接在线、GNSS 开着在输出、加速度计按生产配置布防。
- 模组整个测试期间**不睡**（DTR 低），随时能查。生产的在线待命是模组睡着（QSCLK=1 + DTR 高）的，这一点和生产不同。

## 2. 安全（和台架测试一样）

- **电池供电**，不要用程控电源（`FENCE_BRINGUP.md` 第 4 节）；拔掉 USB 充电器。
- 输出端接 **500 Ω 测试负载**，周围无人，单手操作。
- 串口日志最好用**隔离型** USB 转串口接 UART0；没有隔离就不接线，只看云端结果。
- 机壳、电极、天线尽量按装机位置摆，干扰和摆放关系很大。
- 固件里的保护：必须先 arm（60 s 内有效）；放电前电池 < 3.50 V 不放电；5V_ISO 先于 12V 打开；收尾强制 CHARGE / TRIG = 0、关 12V / ISO、再走一遍 `fence_pins_safe_init()`。
- **止损（12-08 加）**：开 12V 后 DONE 不变高 = 高压未就绪，不放电；任何一发超时、太快「充满」、充电前 DONE 低 → 立刻停，不再连打。
  原因：CT-001 摔坏后高压块不工作，旧版照样「0 ms 充满」连打 10 发，结果看起来像放了电；次级断开时每「充」一次都是一次约 160 V 的漏极尖峰（`FENCE_BRINGUP.md` §8）。

## 3. 怎么用

1. `hardware_config.h`：`STIM_TEST` 改成 `1`（其他测试开关都是 0），编译烧录。
2. 开机：串口打印说明，GNSS 唤醒，模组注网、连 MQTT（status 的 `fw` 会带 `+stimtest`）。CONN_LED 每 2 s 闪一下 = 在线。
3. 按键（IO0）：

| 操作 | 作用 |
|---|---|
| 单击 | arm（60 s，CONN_LED 快闪）；已 arm 时单击 = 取消 |
| arm 后双击 | 跑 1 轮 |
| arm 后长按 2 s | 自动连跑 20 轮，每轮间隔 30 s；跑的时候单击 = 跑完这一轮就停 |
| 没 arm 时长按 2 s | 累计计数清零（计数存在 NVS，重启不丢） |

4. 每一轮（约 55 s）：

```
放电前快照 → 上报 alarm(test) → 报警节奏 10 s（ESP_LED 模拟蜂鸣器）
→ ★ 10 连发（约 50 ms）→ 300 ms 内采最低电池电压
→ +1 s 检查 → +10 s 检查（期间每 100 ms 记 GNSS 输出间隔，每 2 s 读下行 / 看连接）
→ MQTT 断了就重连（最多 120 s）→ 继续在线到 +40 s（这段时间可以在云端点一次 Send config 测下行）
→ 判定 → telemetry(reason = stim_test) + status
```

5. 测完 `STIM_TEST` 改回 `0`。

## 4. 检查项和判据

每一项在 **放电前 / +1 s / +10 s** 各查一次。

| 部件 | 查什么 | FAIL | WARN |
|---|---|---|---|
| 高压块 | 开 12V 后 DONE 是否变高、每发充电时间、打完后 DONE 回高 | `hv_not_ready` 开 12V 后 550 ms DONE 还是低（芯片没电 / 欠压 / 故障锁存），**不放电**；`chg_timeout` 有一发 2 s 没充满；`chg_early` 早于 2 ms「充满」（疑次级断开）；`done_low_before` 某一发充电前 DONE 是低；`done_stuck_low` 打完后（12V 还开着）DONE 50 ms 内没回高。前四个都是**出现就立刻停，后面的不打** | |
| 电池 | 放电前、放电后 300 ms 内最低、+10 s | `vbat_dip` 最低 < 3.30 V；`vbat_low_start` 放电前 < 3.50 V（没放电） | |
| MCU | 复位 | `mcu_reset_<原因>`：这一轮跑到一半复位了（下次开机补报） | |
| 模组 | `AT` 应答、CSQ、`AT+CEREG?`、`AT+QMTCONN?` | `at_dead` +10 s 不回 AT；`reg_lost` +10 s 掉网；`mqtt_lost` 断了且 120 s 内没重连上 | `at_1s` / `reg_1s` +1 s 有问题、+10 s 恢复；`mqtt_drop` 断了但重连上了（`rec_s` = 几秒）；`mqtt_drop_late` 后面又断了一次 |
| 下行 | 放电后收到几条 | —（没发就是 0，不算失败） | |
| GNSS | 2.5 s 内有没有新 GGA、卫星数、定位 | `nmea_stop` +10 s 没输出 | `nmea_1s`；`nmea_gap` 放电后两句 GGA 间隔 > 3 s（可能模组自己重启了）；`fix_lost` 放电前有定位、+10 s 没了 |
| 加速度计 | WHO_AM_I、9 个配置寄存器（CTRL_REG1~6、INT1_CFG/THS/DURATION） | `acc_i2c` 读不到；`acc_reg` 寄存器和放电前不一样（被打回默认） | |

信号强度、内存只记录，不判。有任何 FAIL → 这一轮 FAIL；否则有 WARN → WARN；都没有 → PASS。

另外：这次开机如果是异常复位（brownout / 看门狗 / 崩溃），status 里会带 `boot_reset`。

## 5. 结果在哪看

- **串口**：每轮开头、三次快照、每发充电时间、结果和累计。
- **FleetManager → Cattle → 项圈详情 → Diagnostics → Stimulus test**（折叠项，标题上就是累计和最近一轮结果，有失败标红）。
- **每一轮的明细**：Recent reports 里 reason = `stim_test` 的那一行，点开有放电前 / +1 s / +10 s 对比表。
- 原始数据：`/api/collar?list=1` 里 `status.stim_test`；MQTT 订阅 `ct/v1/<id>/status` / `telemetry`。

### status.stim_test（累计 + 最近一轮摘要）

```json
"stim_test": {
  "rounds": 12, "pass": 11, "warn": 1, "fail": 0,
  "auto_left": 8,
  "boot_reset": "brownout",
  "last": { "n": 12, "ts": 1796721234, "res": "warn", "why": "mqtt_drop",
            "shots": 10, "chg_us": [4700, 4850, 5300], "vmin_mv": 3610, "dl": 1 }
}
```

`auto_left` 只在自动连跑时有，`boot_reset` 只在异常复位后有。`chg_us` = 最快 / 平均 / 最慢。

### telemetry.stim_test（reason = "stim_test"，每轮一条）

```json
"stim_test": {
  "n": 12, "res": "warn", "why": "mqtt_drop",
  "shots": 10, "chg_us": [4700, 4810, ...], "done_ok": true,
  "vbat_mv": [3980, 3610, 3950],
  "heap": [180000, 179800, 179900],
  "modem": { "at": [1,1,1], "csq": [-71,-73,-71], "reg": [1,1,1], "mqtt": [1,0,1], "rec_s": 8, "dl": 1 },
  "gnss":  { "nmea": [1,1,1], "sats": [9,9,9], "fix": [1,1,1], "gap_ms": 1100 },
  "acc":   { "id": [1,1,1], "reg_same": [1,1,1] }
}
```

数组都是 `[放电前, +1 s, +10 s]`，只有 `vbat_mv` 是 `[放电前, 放电后最低, +10 s]`。`rec_s`：-1 没断，≥ 0 断了几秒后重连上，-2 没重连上。
被复位打断的那一轮只有 `n / res / why / interrupted: true / reset`。

测试固件发的所有 telemetry（包括 alarm）都带 `"test": true`，FleetManager 上显示为 `alarm (test)`。

## 6. 限制

- 放电**过程中**（约 50 ms）不采电池电压，只采放电后 300 ms 内的最低值，真正的谷底会更低。要看谷底用示波器。
- 「GNSS 自己重启了」没有直接信号，只能靠 NMEA 断档（`nmea_gap`）推断。
- 模组在测试里一直醒着，没有测「模组睡着时放电」。
