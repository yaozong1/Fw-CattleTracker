# Cattle Tracker —— MQTT 协议 v1（中文版）

状态：**草案 v1.1** —— 2026-12-02（v1.1：电子围栏 `fence` / `fence_ver` 下行、`telemetry.fence`、`reason=fence`，固件 ≥ 0.5.0）。v1.0 —— 2026-11-20。供固件（Yaozong）和后端评审。
固件分支：`p1-protocol`。Topic 前缀：`ct/v1/`。

> 本文是 `MQTT_PROTOCOL.md`（英文）的中文对照版。两者内容一致；如有出入，以英文版为准（英文版是发给后端的正式契约）。

本文是项圈固件与所有后端之间的契约。这里的后端包括正式后端，也包括 FleetManager：正式 broker 就绪之前，用 FleetManager 当测试平台。双方都严格按本文实现。

---

## 1. 基本原则

### 1.1 设备几乎一直是离线的

项圈两次上报之间处于睡眠状态，**蜂窝模组是断电的**。只有在连网上报的大约 10–60 秒里才能联系到它。由此带来几条要求：

- **所有下行消息必须用 `retained` + QoS 1 发布。**
  设备用 clean session 连接；它睡眠期间发出的非 retained 消息会直接丢失。
- **下行延迟最长为一个心跳间隔**（开发阶段默认 10 分钟，量产时为几小时）。后台界面必须区分两种状态：「已下发，等待设备」和「设备已生效」，见 §5.3。
- **离线靠"沉默"判断**，不看 MQTT 会话状态。
  超过 `1.5 × heartbeat_min` 没有收到 `telemetry`，就判定设备离线。不使用遗嘱消息（Last Will）：设备每轮都会正常断开连接，真出故障时遗嘱反而不会触发。

### 1.2 服务器不能触发刺激

本协议里**没有任何一条能让设备放电的消息**。
服务器能做的只有两件事：设置一个宏观许可（`stim.enabled`，§5.2），以及将来下发围栏几何（§5.4）。是否警告、何时刺激，完全由固件里的围栏逻辑决定；相关上限写死在固件里，服务器改不了。`stim.enabled = false` 永远优先。

### 1.3 约定

| 项 | 约定 |
|---|---|
| 编码 | UTF-8 JSON，每条消息一个对象，末尾不带换行 |
| 时间 | `ts` = Unix 秒，UTC |
| 坐标 | WGS-84 十进制度，6 位小数（约 0.1 m） |
| 单位 | 不直观的写进字段名：`_s`、`_min`、`_mv`、`_mg`、`_kmh` |
| 未知 / 未测量 | 省略该字段，或按说明写 `null` |
| 大小 | 上行每条 ≤ 1 KB；下行上限待定（见 §9） |

---

## 2. 设备身份

| | 值 | 来源 |
|---|---|---|
| `id` | `CT-001`、`CT-002` …… | 通过串口控制台写入设备 NVS，一次性操作（产测或首次烧录时）。升级固件后仍然保留 |
| 备用 `id` | `IMEI-<15位数字>` | NVS 里还没有 `id` 时使用。后台应把这类设备标为**未登记** |
| `imei` | 15 位数字 | 每次开机从模组读取，在 `status` 里上报（§4.2） |

`id` 既是下文 topic 里的 `{id}` 段，也是 MQTT Client ID。

---

## 3. Topic

| Topic | 方向 | QoS | Retained | 什么时候发 |
|---|---|---|---|---|
| `ct/v1/{id}/status` | 上行 | 1 | **是** | 每次连接，最先发 |
| `ct/v1/{id}/telemetry` | 上行 | 1 | 否 | 每次上报（动作 / 心跳 / 开机 / 手动 / 围栏） |
| `ct/v1/{id}/event` | 上行 | 1 | 否 | 预留，给围栏事件用，v1.0 不使用 |
| `ct/v1/{id}/config` | 下行 | 1 | **是** | 后台修改设置时 |
| `ct/v1/{id}/stim` | 下行 | 1 | **是** | 刺激许可变更时 |
| `ct/v1/all/stim` | 下行 | 1 | **是** | 全群刺激总闸（一键全关） |
| `ct/v1/{id}/fence_ver` | 下行 | 1 | **是** | 单只围栏的版本号（§5.4），和 `fence` 一起改 |
| `ct/v1/all/fence_ver` | 下行 | 1 | **是** | 全群围栏的版本号 |
| `ct/v1/{id}/fence` | 下行 | 1 | **是** | 单只围栏内容（§5.4）。设备只在版本号变了时才订阅 |
| `ct/v1/all/fence` | 下行 | 1 | **是** | 全群围栏内容 |
| `ct/v1/{id}/diag` | 下行 | 1 | **是** | 仅测试阶段：一次性的 GNSS 诊断（§5.5） |

### 3.1 一次连接的顺序

```
CONNECT  （clientId = id，clean session，keepalive 60 s）
SUBSCRIBE ct/v1/{id}/config, ct/v1/{id}/stim, ct/v1/all/stim, ct/v1/{id}/diag,
          ct/v1/{id}/fence_ver, ct/v1/all/fence_ver                       （QoS 1）
  最多等 3 s 收 retained 消息；校验；应用；存入 NVS
[只在 fence_ver 和已生效的版本不一样时]
SUBSCRIBE ct/v1/{id}/fence 和/或 ct/v1/all/fence
  最多等 3 s；校验；应用；存入 NVS（不退订：clean session，断开就没了）
PUBLISH  ct/v1/{id}/status      （retained）—— 带上现在已生效的各项版本号
PUBLISH  ct/v1/{id}/telemetry
DISCONNECT
```

`status` 放在下行**应用之后**才发，所以它就是"设备现在在用什么"的回执。

---

## 4. 上行

### 4.1 `telemetry`

```json
{
  "ts": 1763625600, "ts_src": "gnss",
  "boot": 7, "seq": 1234,
  "reason": "heartbeat",
  "gps": { "lat": -1.292066, "lng": 36.821946, "alt": 1661.2,
           "spd_kmh": 0.4, "hdg": 212, "hdop": 0.9, "sats": 14, "ttff_s": 3.2 },
  "bat": { "mv": 3910, "soc": 72 },
  "act": { "event": "still", "act_mg": 0, "still_min": 41 },
  "net": { "rssi": -87 },
  "stim": false
}
```

| 字段 | 类型 | 含义 |
|---|---|---|
| `ts` | int | 本条上报的 Unix 秒（UTC）。还没有任何时间来源时为 `0` |
| `ts_src` | string | `gnss`（本轮来自 RMC 的日期 + 时间）· `net`（本轮来自模组网络时间）· `rtc`（设备时钟：之前用 `gnss`/`net` 校准过，深睡期间一直在走）· `none`（上电以来从没校准过） |
| `boot` | int | 上电计数（存 NVS）。每次冷启动 / 复位加 1，深睡唤醒不加 |
| `seq` | int | 本次上电内的消息序号，从 1 开始。去重键 =（`id`, `boot`, `seq`） |
| `reason` | string | `motion`（有动作）· `heartbeat`（心跳）· `boot`（上电后第一次上报）· `manual`（IO0 双击）· `fence`（本轮确认出界，或报警解除，§5.4） |
| `gps` | object \| `null` | 本轮没拿到定位时为 `null` |
| `gps.lat` / `gps.lng` | number | 度 |
| `gps.alt` | number | 海拔（米，来自 GGA）；拿不到时省略 |
| `gps.spd_kmh` / `gps.hdg` | number | 对地速度 / 对地航向（度） |
| `gps.hdop` / `gps.sats` | number / int | 定位质量。后台应把 `hdop > 5` 视为不可靠 |
| `gps.epe` / `gps.epe_v` | number（米），可选 | 模组自己估计的这一点的水平 / 垂直误差（`$PQTMEPE`，固件 ≥ 0.4.3）。模组没给就没有这个字段。正在和真实误差对照验证（2026-12），先别依赖它 |
| `gps.ttff_s` | number | 本轮从唤醒 GNSS 到定位的耗时；`manual` 上报时省略（直接用最近一次定位，不等待） |
| `fix_fail` | bool | 只有在尝试了定位但超时时才出现，值为 `true` |
| `bat.mv` / `bat.soc` | int | 电池电压（mV）/ 估算电量（%） |
| `act.event` | string | 本轮运动判定：`motion` · `still` · `doubt` |
| `act.act_mg` | int | 5 秒窗口内相邻帧加速度差的平均值；`-1` = 本轮没采样 |
| `act.still_min` | int | 距上一次判定为 `motion` 过了多少分钟 |
| `net.rssi` | int | 信号强度 dBm，来自 `AT+CSQ`；未知时省略 |
| `stim` | bool | 设备上当前生效的刺激许可（§5.2） |
| `fence` | object，可选 | 固件 ≥ 0.5.0，有生效的围栏时才有：`{ "st": "alarm", "d_m": -42.3, "src": "all", "ver": 3 }` |
| `fence.st` | string | 判定状态：`safe`（界内 > U）· `near`（界内 ≤ U）· `suspect`（界外 ≤ U，或界外 > U 但还没连续确认）· `alarm`（已确认出界）· `none`（换了围栏后还没判断过） |
| `fence.d_m` | number | 本轮这个点到边界的距离（米），**界内为正**。本轮没有合格定位就没有这个字段 |
| `fence.src` / `fence.ver` | string / int | 生效的围栏来自 `id`（单只）还是 `all`（全群），以及它的版本 |

### 4.2 `status`（retained）

```json
{
  "ts": 1763625600,
  "id": "CT-001", "imei": "865058080796511", "iccid": "8986…",
  "fw": "0.3.0", "hw": "Cattle_T-A",
  "boot": 7, "reset": "deepsleep",
  "applied": { "cfg_ver": 3, "stim_ver": 2, "all_stim_ver": 1, "fence_ver": 0, "all_fence_ver": 2, "diag_ver": 0 },
  "cfg": { "heartbeat_min": 10, "motion_min_s": 300, "check_s": 60,
           "fix_timeout_s": 90, "hb_fix_timeout_s": 30, "motion_th_mg": 20 },
  "err": null
}
```

| 字段 | 含义 |
|---|---|
| `reset` | 本次启动的 ESP32 复位原因：`poweron` · `deepsleep` · `sw` · `panic` · `wdt` · `brownout` · `other` |
| `applied.*_ver` | 各类下行当前生效的版本号；`0` = 从没收到过（使用固件默认值） |
| `cfg` | **实际生效**的配置（已补全默认值、通过校验） |
| `err` | `null`，或最近一次被拒收的下行，例如 `{ "topic": "config", "ver": 4, "reason": "heartbeat_min must be an integer 5-1440" }`。`topic` 取值为 `config` · `stim` · `all/stim` · `diag` · `fence` · `all/fence` · `fence_ver` · `all/fence_ver`。同一 topic 之后有消息被成功应用时清除 |
| `diag` | 只有编译了 GNSS 诊断（§5.5）、并且做过诊断的固件才有：进行中为 `running`，之后是最近一次诊断的汇总（存在 Flash 里）。否则没有这个字段 |

因为是 retained，即使设备在睡觉，`status` 也始终保存着它最近一次的身份、固件版本和已生效的版本号。

### 4.3 `event` —— 预留

围栏逻辑做好后计划使用的类型：`warning`（警告）、`stimulus`（刺激）、`stim_suppressed`（刺激被抑制）、`escape`（逃逸）、`fence_fault`（围栏故障）、`low_battery`（低电量）。
具体格式和围栏设计一起定义。

---

## 5. 下行

所有下行消息：**retained，QoS 1**，都是带整数 `ver` 字段的 JSON 对象。

设备对每个下行 topic 的处理规则：

1. `ver` 等于已生效的版本 → 忽略（已经应用过）。
2. `ver` 不相同 → 校验**整条**消息。只要有一个字段不合法，就拒收整条消息，继续用之前的，并在 `status.err` 里报告。
3. 校验通过 → 从下一轮开始生效，存入 NVS，在 `status.applied` 里报告。
4. retained 消息被清空（空 payload）→ 恢复固件默认值（`config`），或 `enabled: false`（`stim`）。

判断条件用"不相同"而不是"更大"：后台数据库重置、版本号从 1 重新开始时，设备不会被卡住。

### 5.1 `config`

```json
{ "ver": 3, "heartbeat_min": 10, "motion_min_s": 300, "check_s": 60,
  "fix_timeout_s": 90, "hb_fix_timeout_s": 30, "motion_th_mg": 20 }
```

| 字段 | 默认 | 范围 | 含义 |
|---|---|---|---|
| `heartbeat_min` | 10 | 5 – 1440 | **心跳间隔。** 牛不动时多久报一次（任何上报都会让它重新计时）。后台超过 1.5 倍没收到 telemetry 就判离线 |
| `motion_min_s` | 300 | 60 – 3600 | **走动时的上报间隔。** 牛一直在动时多久报一次位置；报完一次运动后，设备睡到下一次能报为止 |
| `check_s` | 60 | 10 – 600 | **晃一下后多久再看。** 被加速度计叫醒、但判定不算在动（没上报）时，过多久再看一次。也是最短的睡眠时间，所以应 ≤ `motion_min_s`（比它大时以它为准）。轮询版本：多久醒来检查一次 |
| `fix_timeout_s` | 90 | 30 – 300 | **定位等待 —— 走动 / 开机 / 手动。** 最多等多久定位；没定到也照样上报（`fix_fail`） |
| `hb_fix_timeout_s` | 30 | 0 – 120 | **定位等待 —— 心跳。** 心跳时最多等多久定位。`0` = 心跳不开 GNSS |
| `motion_th_mg` | 20 | 5 – 200 | **算「在动」的门限。** 5 秒采样里相邻帧加速度差的平均值，≥ 这个值才算在动。（能把设备叫醒要先有一次 96 mg 的晃动，写死在固件里） |

一句话说睡眠：不动 → 睡到下次心跳；一直在动 → 每 `motion_min_s` 报一次；晃一下但不算动 → `check_s` 后再看。任何情况都不睡过下次心跳。

省略的字段取默认值。不认识的字段忽略（为以后加字段留余地）。

任何一次上报都会把心跳计时清零：`motion` 上报也算"没有沉默"。

**上报失败**（没信号、连不上 broker）也会把计时清零。设备不会每 `check_s` 重试一次 —— 在没信号的地方那样会把电池耗光 —— 而是等下一个心跳或下一次动作上报再试。对后台的影响：进了信号盲区的项圈，`1.5 × heartbeat_min` 后显示离线，信号恢复后自己会回来。

### 5.2 `stim` 和 `all/stim`

```json
{ "ver": 2, "enabled": false }
```

- 实际生效的许可 = `ct/v1/{id}/stim.enabled` **且** `ct/v1/all/stim.enabled`。
- `ct/v1/{id}/stim` 从没收到过 → `false`（安全默认）。
- `ct/v1/all/stim` 从没收到过 → 不起拦截作用。它是一键全关的总闸，后台初始化时应先发布一次 `{ "ver": 1, "enabled": true }`。
- `enabled: true` 的意思是固件围栏逻辑**可以**警告和刺激，它本身永远不会引发刺激。
- 固件 0.5.0 的围栏只报警（LED / 蜂鸣器），不电击：这个值只存储、只回报（`telemetry.stim`、`status.applied`），不产生任何效果。围栏报警**不受**这个许可控制，只看 `fence.enabled`。

### 5.3 后台显示什么

| 后台状态 | 条件 |
|---|---|
| 已生效 | `status.applied.<x>_ver` == 最后发布的版本 |
| 等待设备 | 最后发布的版本 ≠ `status.applied.<x>_ver`，设备还没重新连上 |
| 被拒收 | `status.err.ver` == 最后发布的版本 |
| 离线 | 超过 `1.5 × heartbeat_min` 没有 `telemetry` |

### 5.4 `fence` / `fence_ver` —— 电子围栏（v1.1，固件 ≥ 0.5.0）

**围栏由项圈自己判断**：后台只下发围栏和开关，没有任何消息能直接命令设备报警或放电（§1.2）。

#### 为什么分成版本号和内容两个 topic

retained 消息在**每次**订阅时都会被 broker 重推。32 个顶点的围栏约 800 字节，项圈走动时一天上线几百次，
每次都收一遍会多出约 0.5 MB/天。所以：

- `fence_ver` 很小（`{"ver":3}`），每次连网都订阅；
- `fence` 只在 `fence_ver.ver` 和设备已生效的版本**不一样**时才订阅一次；
- 被拒收过的版本不会再去拉（直到后台发新版本），避免坏围栏每次都浪费流量。

**后台发布顺序**：先发 `fence`，再发 `fence_ver`，两者的 `ver` 相同。两个都 retained、QoS 1。
**不要清空**这两个 topic 的 retained：要关掉围栏就发 `{"enabled": false}`。设备收到空 payload 会忽略。

#### 内容

```json
{ "ver": 3, "enabled": true,
  "poly": [[22.69983, 114.20135], [22.70012, 114.20201], [22.69950, 114.20230]],
  "u_m": 30, "n_confirm": 2 }
```

| 字段 | 默认 | 范围 | 含义 |
|---|---|---|---|
| `enabled` | —— | bool，必填（除非用 `use`） | `false` = 关闭围栏 |
| `poly` | —— | 3–32 个 `[lat, lng]` | WGS-84，度；首尾不重复。`enabled: true` 时必填 |
| `u_m` | 30 | 10–200 | **定位误差缓冲 U**（米） |
| `n_confirm` | 2 | 1–5 | 连续几个点确认出界；解除报警也用同一个数 |
| `use` | —— | 只能是 `"all"`，只能用在 `ct/v1/{id}/fence` | 跟随全群围栏（撤销单只设置） |

多边形校验（不通过就整条拒收，`status.err` 报原因）：顶点 3–32 个、坐标在范围内、任一顶点离第一个顶点 ≤ 20 km、
相邻顶点不重复（≥ 0.5 m）、面积 ≥ 100 m²、**不能自相交**。凹多边形可以。

#### 单只和全群

- 单只 = 多边形 → 用单只的。单只 = `enabled: false` → 这只**不参与**围栏（不跟随全群）。
- 单只没收到过，或 `use: "all"` → 用全群的。全群也没有或关闭 → 无围栏。
- 生效的围栏换了（来源或版本变了）→ 判定状态清零，正在报警的会解除，用新围栏重新判断。
  如果这次连网之前刚拿到合格定位（2 分钟内），收到新围栏后**马上用它按新围栏判断一次**，
  结果就带在同一轮的 telemetry 里（进入报警时 `reason = "fence"`），不用等下一次定位。

#### 判定（固件）

d = 这个点到多边形边界的距离，界内为正。只用合格的定位（`fix_fail`、沿用旧位置的都不算）。

| 区间 | 状态 | 动作 |
|---|---|---|
| d > U | `safe` | —— |
| 0 < d ≤ U | `near` | 只记录 |
| −U ≤ d ≤ 0 | `suspect` | 不动作 |
| d < −U | `suspect`，计数 +1 | 连续 `n_confirm` 个点 → `alarm` |
| d < −2U | `alarm` | 单点直接确认（快速通道，2 倍写死在固件里） |
| 报警中 d > U | `alarm`，计数 +1 | 连续 `n_confirm` 个点 → 解除，回 `safe` |

- 状态是 `suspect`，或报警中已有点回到界内 → 下一轮醒来**强制定位**（不上报的轮次也定位）；
  牛在动时这一觉最长 `check_s`。牛不动（长睡）时不额外唤醒。
- 进入 / 解除报警的那一轮**立即上报**，`reason = "fence"`。其余判定只随正常上报带出（`telemetry.fence`）。
- 报警状态存在 NVS 里，复位后还在。

#### 报警输出（固件 0.5.0）

- 不电击，不看 `stim` 许可。
- CONN_LED（IO45）闪烁；ESP_LED（IO46）间歇亮（亮 1 s / 灭 2 s），模拟以后外接的有源蜂鸣器。
- 报警期间设备不进 deep sleep，改用 light sleep（约 0.3 mA + LED 电流），报警解除后回到 deep sleep。

### 5.5 `diag` —— GNSS 诊断（仅测试阶段）

```json
{ "ver": 4, "minutes": 30 }
```

一次性命令，不是配置。`minutes`：1 – 60。

- `ver` 的处理和其他下行一样（等于 `status.applied.diag_ver` 就忽略），但版本号是在
  **开始执行时**存下的：每个版本只跑一次，诊断途中复位也不会重跑。要再测一次就发新的 `ver`。
- 在收到它的那次上报之后立刻开始，所以从下发到开始，最长要等一个心跳间隔。
- 诊断期间：GNSS 一直开着（不进 Backup、不深睡），每句 GGA（每秒）记一条，每 2 秒记一次
  逐星表（GSV/GSA），写进 Flash 分区 `diaglog`。EG800 断电，只在最后 5 分钟上电注网
  （看 LTE 对 GNSS 的干扰）。诊断期间不做运动上报。
- 开始时发一条 `status`，`diag.state = "running"`；结束时再发一条带汇总的 `status`。
  诊断超过了心跳时间，所以结束后几秒内就会补一次心跳。
- 没编译诊断的固件（`CT_GNSS_DIAG = 0`）会拒收（`status.err.topic = "diag"`）。出货固件就是这样编的。
- retained 被清空：什么都不做。
- 原始记录不走 MQTT，用 USB（P2）导出：`tools/diag_dump.py`。

诊断结束后的 `status.diag`：

```json
"diag": { "state": "done", "ver": 4, "min": 30, "start": 1796020000,
          "end": "ok", "dur_s": 1800, "n_epoch": 1799,
          "ttff_s": 3.8, "snap_s": 6, "snap_err_m": 14.2,
          "err_60s_m": 3.1, "err_300s_m": 1.9, "cep50_m": 1.4, "alt_span_m": 6.0,
          "ref_n": 300, "ref_lat": 22.699828, "ref_lng": 114.201474,
          "cn0_top4_off": 44.5, "cn0_top4_on": 41.0, "sats_avg": 15.3,
          "sats_view": { "gps": 9, "gal": 7, "bds": 14, "qzss": 2 } }
```

| 字段 | 含义 |
|---|---|
| `state` | `running` 进行中 · `done` 完成 · `incomplete` 中途复位 / 掉电 · `error` 没有 `diaglog` 分区（要用新分区表重新烧录） |
| `end` | `ok` · `low_battery`（低于 3.45 V 提前结束）· `flash_full` · `no_gnss`（一句 GGA 都没收到） |
| `ttff_s` | 从 GNSS 复位到首次定位的秒数 |
| `snap_s`、`snap_err_m` | 平时的固件会在第几秒上报（连续 3 秒合格），那一点离参考位置多远 |
| `err_60s_m`、`err_300s_m` | 第 60 秒、第 300 秒的点离参考位置多远 |
| `ref_lat/lng`、`ref_n` | 参考位置 = EG800 断电段最后 5 分钟的中位数位置，以及参与计算的点数 |
| `cep50_m`、`alt_span_m` | 参考窗口内：一半的点在多少米以内；海拔最高与最低之差 |
| `cn0_top4_off/on` | 最强 4 颗星的平均 C/N0，EG800 断电 / 开机时（dB-Hz） |
| `sats_avg`、`sats_view` | 平均参与解算的卫星数（GGA）；每个星座最多同时跟踪到几颗 |
| `snap_epe_m`、`epe_60s_m`、`epe_300s_m`、`epe_ref_m`、`n_epe` | 固件 ≥ 0.4.3：模组自估的水平误差（`$PQTMEPE`），分别对应 `snap_err_m` / `err_60s_m` / `err_300s_m` 同一时刻，以及参考窗口内的中位数、带 EPE 的历元数。和真实偏差对照，看 EPE 靠不靠得住 |

---

## 6. 固件默认值和时序（开发阶段）

| | 值 |
|---|---|
| 心跳 | 10 分钟 |
| 动作上报最小间隔 | 5 分钟 |
| 加速度计检查（轮询方式） | 60 s |
| GNSS 超时 —— 动作 / 心跳 | 90 s / 30 s |
| SUBSCRIBE 后等下行的时间 | 3 s |

量产值通过 `config` 下发，不需要重新烧固件。

---

## 7. 连接与安全

| | v1.0（现在，测试 broker） | 量产（后端团队） |
|---|---|---|
| 传输 | TCP 1883 | **TLS 8883**（EG800 `AT+QSSLCFG`，CA 证书存在模组里） |
| 凭据 | 共用测试账号 | **每个项圈独立**的用户名 / 密码（或客户端证书），存在设备 NVS 里 |
| Client ID | `{id}` | `{id}` |
| ACL（建议） | —— | 设备 `{id}` 只能发布 `ct/v1/{id}/status|telemetry|event`，只能订阅 `ct/v1/{id}/config|stim|diag|fence|fence_ver` 和 `ct/v1/all/stim|fence|fence_ver` |

---

## 8. 版本管理

- 不兼容的改动 → 换新前缀 `ct/v2/`。迁移期间设备和后台可以两套并行。
- 兼容的改动（新增可选字段）留在 v1；接收方忽略不认识的字段。

---

## 9. 待后端团队回答的问题

1. **下行大小上限**：EG800 的接收缓冲限制了 retained 消息的大小。固件收下行的缓冲是 4 KB，围栏最多 32 个顶点（约 800 字节）；EG800 一次能推多长的消息还要实测。
2. **每个项圈独立凭据的形式**：用户名 / 密码，还是 X.509 客户端证书？怎么生成？怎么交给工厂写进 NVS？
3. **`all/stim` 的范围**：一个全群总闸，还是按牧场 / 按分组（`ct/v1/group/{gid}/stim`）？
4. **时间**：设备的 `ts` 能否作为历史记录的时间依据？后台是否同时记录接收时间？（建议两个都存。）
5. **保存期限**：telemetry 历史在服务端保留多久？
