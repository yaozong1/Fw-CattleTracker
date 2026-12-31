# Cattle Tracker — MQTT Protocol v1

Status: **DRAFT v1.1** — 2026-12-07 (fw 0.6.0: watch mode, margin m(t), W splits near/safe, `fence.watch`, no 60 s minimum alarm, `returning` not reported on its own, extended fixes and `ext_s` removed, `bat.chg`). 2026-12-04 (fw 0.5.6: fence release rule B, `returning`, extended fixes `w_m` / `ext_s`, alarm-time tracking, `reason=alarm`, `gps.fix_s` / `gps.ext`, experiment `gap_s`). 2026-12-02 (v1.1: geofence `fence` / `fence_ver` downlinks, `telemetry.fence`, `reason=fence`; firmware ≥ 0.5.0). v1.0 — 2026-11-20. For review by firmware (Yaozong) and backend.
Firmware branch: `p1-protocol`. Topic prefix: `ct/v1/`.

This document is the contract between the collar firmware and any backend
(the production backend, and FleetManager, which is used as a test harness
until the production broker is ready). Both sides implement exactly this.

---

## 1. Ground rules

### 1.1 The device is offline almost all the time

The collar sleeps between reports with the cellular modem **powered off**.
It is reachable only during the ~10–60 s it is connected to publish.
Consequences:

- **Every downlink message MUST be published `retained`, QoS 1.**
  The device uses a clean session; non-retained messages sent while it
  sleeps are lost.
- **Downlink latency is up to one heartbeat interval** (default 10 min in
  development, several hours in production). The backend UI must show
  "sent, waiting for device" vs "applied by device" — see §6.
- **Offline detection is by silence**, not by MQTT session state.
  A device is "offline" when no `telemetry` has arrived for
  `1.5 × heartbeat_min`. Last Will is not used (the device disconnects
  cleanly every cycle, so a Will would never fire on a real failure).

### 1.2 The server cannot trigger a stimulus

There is **no message in this protocol that delivers a shock**.
The server can only set a macro permission (`stim.enabled`, §5.2) and,
later, the fence geometry (§5.4). Whether and when to warn / stimulate is
decided entirely by firmware fence logic, with hard-coded limits the server
cannot change. `stim.enabled = false` always wins.

### 1.3 Conventions

| Item | Convention |
|---|---|
| Encoding | UTF-8 JSON, one object per message, no trailing newline |
| Time | `ts` = Unix seconds, UTC |
| Coordinates | WGS-84 decimal degrees, 6 decimals (~0.1 m) |
| Units | in the field name where not obvious: `_s`, `_min`, `_mv`, `_mg`, `_kmh` |
| Unknown / not measured | field omitted, or `null` where stated |
| Size | uplink ≤ 1 KB per message; downlink limit TBD (see §9) |

---

## 2. Device identity

| | Value | Where it comes from |
|---|---|---|
| `id` | `CT-001`, `CT-002`, … | Written once into the device's NVS over the serial console (factory / first flash). Survives firmware updates. |
| Fallback `id` | `IMEI-<15 digits>` | Used when NVS has no `id` yet. Backend should list such devices as **unregistered**. |
| `imei` | 15 digits | Read from the modem at every boot; reported in `status` (§4.2). |

`id` is the topic segment `{id}` below, and the MQTT Client ID.

---

## 3. Topics

| Topic | Dir | QoS | Retained | Sent when |
|---|---|---|---|---|
| `ct/v1/{id}/status` | up | 1 | **yes** | every connection, first |
| `ct/v1/{id}/telemetry` | up | 1 | no | every report (motion / heartbeat / boot / manual / fence) |
| `ct/v1/{id}/event` | up | 1 | no | reserved — fence events, not used in v1.0 |
| `ct/v1/{id}/config` | down | 1 | **yes** | whenever backend changes settings |
| `ct/v1/{id}/stim` | down | 1 | **yes** | whenever the stimulus permission changes |
| `ct/v1/all/stim` | down | 1 | **yes** | herd-wide stimulus kill switch |
| `ct/v1/{id}/fence_ver` | down | 1 | **yes** | per-collar fence version (§5.4); changed together with `fence` |
| `ct/v1/all/fence_ver` | down | 1 | **yes** | herd-wide fence version |
| `ct/v1/{id}/fence` | down | 1 | **yes** | per-collar fence content (§5.4). Subscribed only when the version changed |
| `ct/v1/all/fence` | down | 1 | **yes** | herd-wide fence content |
| `ct/v1/{id}/diag` | down | 1 | **yes** | test phase only: one-shot GNSS diagnostic (§5.5) |

### 3.1 One connection, in order

```
CONNECT  (clientId = id, clean session, keepalive 60 s)
SUBSCRIBE ct/v1/{id}/config, ct/v1/{id}/stim, ct/v1/all/stim, ct/v1/{id}/diag,
          ct/v1/{id}/fence_ver, ct/v1/all/fence_ver                       (QoS 1)
  wait ≤ 3 s for retained messages; validate; apply; save to NVS
[only if a fence_ver differs from the applied version]
SUBSCRIBE ct/v1/{id}/fence and/or ct/v1/all/fence
  wait ≤ 3 s; validate; apply; save to NVS (no UNSUBSCRIBE: clean session ends it)
PUBLISH  ct/v1/{id}/status      (retained)  — includes the versions now applied
PUBLISH  ct/v1/{id}/telemetry
DISCONNECT
```

Firmware ≥ 0.6.1 receives in the modem's **buffered mode** (5 message slots in the
modem, read out with `AT+QMTRECV`). The order is the same, with these differences —
invisible to the backend:

```
SUBSCRIBE in batches of ≤ 4 topics (config, stim, all/stim, diag | fence_ver, all/fence_ver);
  after each SUBACK wait ~1 s, then read the buffer until empty
  buffer ever full → subscribe the same batches once more (gets the latest retained of each)
fence / all/fence: subscribe, read, then UNSUBSCRIBE
read the buffer once more just before PUBLISH status
```

`status` is published **after** downlinks are applied, so it is the
acknowledgement of what the device is now running.

---

## 4. Uplink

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

| Field | Type | Meaning |
|---|---|---|
| `ts` | int | Unix seconds UTC of this report. `0` if no time source yet |
| `ts_src` | string | `gnss` (from RMC date+time this cycle) · `net` (modem network time this cycle) · `rtc` (device clock, set by an earlier `gnss`/`net` sync and kept running through deep sleep) · `none` (never synced since power-on) |
| `boot` | int | Power-on counter (NVS). Increments on every cold boot / reset, not on deep-sleep wake |
| `seq` | int | Message counter within this `boot`, starts at 1. Dedup key = (`id`, `boot`, `seq`) |
| `reason` | string | `motion` · `heartbeat` · `boot` (first report after power-on) · `manual` (IO0 double-click) · `fence` (fence alarm entered or cleared, §5.4; before 0.6.0 also on `returning`) · `alarm` (fw ≥ 0.5.6: periodic position while alarming; fw ≥ 0.6.2: every 30 s while the animal moves, every 10 min while still, every 5 min on low battery) · `stim` (fw ≥ 0.8.0: a stimulus was delivered — or would have been, in dry-run firmware; details in `stim_ev`) · `stim_sup` (fw ≥ 0.8.0: a stimulus check failed and nothing was delivered; `stim_ev.why` says why; reported once per reason per escape event) · `escape` (fw ≥ 0.8.0: `max_ev` stimuli delivered in this escape event, stimulation stopped, alarm continues — needs a person) · `low_bat` (fw ≥ 0.7.0: battery fell below 3.40 V; sent once (no fix), after which the collar stops connecting until the battery is back to ≥ 3.50 V; below 3.20 V it only sleeps. On V1.1 the hardware cuts all power at about 3.07 V and powers up again at about 3.60 V — a long offline period followed by a `boot` report is expected) |
| `gps` | object \| `null` | `null` when no fix was obtained this cycle |
| `gps.lat` / `gps.lng` | number | degrees |
| `gps.alt` | number | metres above MSL (from GGA); omitted if unavailable |
| `gps.spd_kmh` / `gps.hdg` | number | ground speed, course over ground (deg) |
| `gps.hdop` / `gps.sats` | number / int | fix quality — backend should treat `hdop > 5` as unreliable |
| `gps.epe` / `gps.epe_v` | number (m), optional | the module's own estimate of the horizontal / vertical error of this fix (`$PQTMEPE`, fw ≥ 0.4.3). Absent when the module gave none. **Not used for any decision**: in the 2026-11-30 ~ 12-03 tests it did not track the real error (night r = 0.19; morning only 0–11 % of fixes within EPE). Still reported; to be re-evaluated with another antenna / site / module firmware — this is not a permanent verdict |
| `gps.ttff_s` | number | time from GNSS wake to fix this cycle; omitted for `manual` reports (position taken from the last fix, no wait) |
| `gps.fix_s` | number, optional | fw ≥ 0.5.6: seconds after the GNSS wake at which the reported position was taken. For a quick fix it equals `ttff_s` (in practice 5–7 s); in watch mode (fw ≥ 0.6.0) it is the time since GNSS was switched on; fw 0.5.6 extended fixes used `ext_s`. Error shrinks with time after wake, so this is the best available hint of how far off the point may be |
| `gps.ext` | bool, optional | fw 0.5.6 only: `true` = the position is the median of the last 10 s of an extended fix (§5.4), not the first quick fix |
| `fix_fail` | bool | present and `true` only when a fix was attempted and timed out |
| `bat.mv` / `bat.soc` | int | battery voltage (mV) / estimated state of charge (%). fw ≥ 0.7.0 on V1.1: while charging, `mv` is already compensated (raw reading minus charge current × internal resistance) and `soc` is computed from it |
| `bat.chg` | bool, optional | fw ≥ 0.6.0, boards with the charge-detect mod only: `true` = charger connected and charging. Absent on boards without the mod |
| `bat.chg_st` | string, optional | fw ≥ 0.7.0, hardware V1.1 only (`status.hw = "Cattle_T-1.1"`): `chg` (charging) · `full` (charge complete) · `none` (no charger / charger has no output) · `err` (both CN3163 outputs low — should not happen). `bat.chg` is still sent (`true` only for `chg`) |
| `bat.mv_raw` | int, optional | fw ≥ 0.7.0, V1.1, only while charging: the raw ADC battery reading before compensation. `bat.mv = mv_raw − ichg_ma × R` (`VBAT_R_INT_MOHM` = 80 mΩ, measured on CT-004) |
| `bat.ichg_ma` | int, optional | fw ≥ 0.7.0, V1.1 only, only while `chg_st = "chg"`: charge current in mA, from the CN3163 ISET pin (I = V_ISET / R62 × 986, R62 = 1.2 kΩ → set point ≈ 990 mA). Shows the real current (lower in the CV phase, under thermal fold-back or weak sun) |
| `act.event` | string | motion classification this cycle: `motion` · `still` · `doubt` |
| `act.act_mg` | int | mean frame-to-frame acceleration delta over the 5 s window; `-1` = not sampled |
| `act.still_min` | int | minutes since last `motion` classification |
| `net.rssi` | int | dBm, from `AT+CSQ`; omitted if unknown |
| `stim` | bool | effective stimulus permission on the device (§5.2) |
| `stim_ev` | object, optional | fw ≥ 0.8.0, only with `reason` = `stim` / `stim_sup` / `escape`: `{ "n": 3, "day_n": 7, "pulses": 5, "shots": 5, "chg_us": [5360, …], "d_m": -8.4, "dd_m": -2.1, "dry": true, "why": "" }`. `n` = stimuli so far in this escape event, `day_n` = in the last 24 h, `pulses` = planned, `shots` = actually fired (0 in dry run), `chg_us` = charge time of each shot (µs, −1 = timeout), `d_m` = distance to the fence (negative = outside), `dd_m` = change of `d_m` over the last 5 s (negative = moving further out), `dry` = dry-run firmware (nothing fired), `why` = reason code (`perm` · `lowbat` · `vbat` · `fix` · `inside` · `not_out` · `day` for `stim_sup`; `hv_not_ready` · `chg_timeout` · `chg_early` · `done_low_before` for a failed `stim`; empty otherwise). See `FENCE_LOGIC.md` §11 |
| `fence` | object, optional | fw ≥ 0.5.0, present only when a fence is in effect: `{ "st": "alarm", "d_m": -42.3, "src": "all", "ver": 3, "alarm_s": 340 }` |
| `fence.st` | string | `safe` (inside by > W; before 0.6.0: > U) · `near` (inside by ≤ W) · `suspect` (outside by ≤ U, or by > U but not yet confirmed) · `alarm` (confirmed outside) · `returning` (fw ≥ 0.5.6: alarming, but a fix is already back inside; waiting for confirmation) · `none` (not evaluated since the fence changed) |
| `fence.watch` | bool, optional | fw ≥ 0.6.0: `true` = this report was built in watch mode (GNSS on, one decision per second) |
| `fence.alarm_s` | int, optional | fw ≥ 0.5.6: seconds since the alarm started (only while `alarm` / `returning`) |
| `fence.d_m` | number | distance of this round's fix to the boundary in metres, **positive inside**. Omitted when there was no accepted fix this round |
| `fence.stim_n` / `fence.escape` | int / bool, optional | fw ≥ 0.8.0, during an alarm: stimuli so far in this escape event (only when > 0); `true` once `max_ev` is reached and stimulation has stopped |
| `fence.src` / `fence.ver` | string / int | whether the effective fence is the per-collar (`id`) or herd-wide (`all`) one, and its version |

### 4.2 `status` (retained)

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

| Field | Meaning |
|---|---|
| `reset` | ESP32 reset reason of this boot: `poweron` · `deepsleep` · `sw` · `panic` · `wdt` · `brownout` · `other` |
| `applied.*_ver` | version of each downlink currently in effect; `0` = never received (using firmware defaults) |
| `cfg` | the **effective** configuration (after defaults and validation) |
| `err` | `null`, or `{ "topic": "config", "ver": 4, "reason": "heartbeat_min must be an integer 5-1440" }` for the last rejected downlink. `topic` is `config` · `stim` · `all/stim` · `diag` · `fence` · `all/fence` · `fence_ver` · `all/fence_ver`. Cleared when a later message on the same topic is applied |
| `stim` | fw ≥ 0.8.0: `{ "en": true, "all_en": false, "warn_s": 10, "pulses": 5, "max_ev": 10, "gap_s": 10, "day_max": 100, "day_n": 3, "dry": true }` — this collar's own switch (`en`), the herd switch (`all_en`; `true` if never received), the stimulus parameters in effect (§5.2), stimuli in the last 24 h (`day_n`) and whether the firmware is a dry run |
| `diag` | only on firmware built with the GNSS diagnostic (§5.5), and only once a diagnostic has been run: `running` while it runs, then the summary of the last one (kept in flash). Absent otherwise |

Because it is retained, `status` always holds the device's latest known
identity, firmware and applied versions — even while it sleeps.

### 4.3 `event` — reserved

Not used. Fence and stimulus events are telemetry `reason`s instead:
`fence` / `alarm` (§5.4), `stim` / `stim_sup` / `escape` (fw ≥ 0.8.0, `telemetry.stim_ev`), `low_bat`.

---

## 5. Downlink

All downlinks: **retained, QoS 1**, JSON object with an integer `ver`.
This is required, not a recommendation: the device only ever needs the **latest** message of
each topic, and relies on the broker's retained copy to catch up after being offline or when
its 5-slot buffer overflowed (firmware ≥ 0.6.1). A non-retained downlink can be lost.

Device behaviour, for every downlink topic:

1. `ver` equal to the applied version → ignore (already applied).
2. `ver` different → validate the **whole** message. Any field invalid →
   reject the whole message, keep the previous one, report in `status.err`.
3. Valid → apply from the next cycle, save to NVS, report in `status.applied`.
4. Empty retained payload (topic cleared) → revert to firmware defaults
   (`config`) or `enabled: false` (`stim`).

"Different" rather than "greater", so that a backend database reset
(versions restarting at 1) does not lock devices out.

### 5.1 `config`

```json
{ "ver": 3, "heartbeat_min": 10, "motion_min_s": 300, "check_s": 60,
  "fix_timeout_s": 90, "hb_fix_timeout_s": 30, "motion_th_mg": 20 }
```

| Field | Default | Range | Meaning |
|---|---|---|---|
| `heartbeat_min` | 10 | 5 – 1440 | **Heartbeat interval.** A still animal reports this often (any report restarts the count). The backend marks a collar offline after 1.5 × this with no telemetry |
| `motion_min_s` | 300 | 60 – 3600 | **Report interval while moving.** A moving animal gets one `motion` report this often; after a `motion` report the collar sleeps until the next one is due |
| `check_s` | 60 | 10 – 600 | **Re-check after a small jolt.** Woken by the accelerometer but not really moving (no report): look again after this long. Also the shortest sleep, so keep it ≤ `motion_min_s` (if larger, it wins). Polling build: how often to wake and check |
| `fix_timeout_s` | 90 | 30 – 300 | **GPS wait — moving / boot / manual.** Longest wait for a fix; reports anyway (`fix_fail`) if none |
| `hb_fix_timeout_s` | 30 | 0 – 120 | **GPS wait — heartbeat.** Same for heartbeats. `0` = heartbeat without GNSS |
| `motion_th_mg` | 20 | 5 – 200 | **Moving threshold.** Mean frame-to-frame acceleration delta over the 5 s sample; at or above this = moving. (Waking up needs a 96 mg jolt first — fixed in firmware) |

Sleep in one line: still → until the next heartbeat; moving → one report every `motion_min_s`;
a jolt that isn't real movement → look again after `check_s`. Never longer than the next heartbeat.

Omitted fields take their default. Unknown fields are ignored (forward
compatibility).

Any report resets the heartbeat timer — a `motion` report counts as
"not silent".

A report **attempt that fails** (no coverage, broker unreachable) also resets
the timers. The device does not retry every `check_s` — in a dead zone that
would drain the battery — it tries again at the next heartbeat or motion
report. Backend effect: a collar in a dead zone goes "offline" after
`1.5 × heartbeat_min` and recovers on its own when coverage returns.

### 5.2 `stim` and `all/stim`

```json
{ "ver": 4, "enabled": true, "warn_s": 10, "pulses": 5, "max_ev": 10, "gap_s": 10, "day_max": 100 }
```

| Field | Default | Range | Meaning (fw ≥ 0.8.0, `ct/v1/{id}/stim` only) |
|---|---|---|---|
| `warn_s` | 10 | 3–60 | seconds of alarm (warning) after the escape is confirmed before the first stimulus check |
| `pulses` | 5 | 1–10 | pulses per stimulus (≥ 100 ms apart) |
| `max_ev` | 10 | 1–20 | stimuli per escape event; then stop and report `escape` |
| `gap_s` | 10 | 5–120 | seconds between stimulus checks |
| `day_max` | 100 | 1–200 | stimuli in any rolling 24 h |

Missing parameters take the default; a value out of range rejects the whole message (`status.err`).
The ranges are fixed in firmware. `ct/v1/all/stim` carries only `enabled`.

- Effective permission = `ct/v1/{id}/stim.enabled` **AND** `ct/v1/all/stim.enabled`.
- `ct/v1/{id}/stim` never received → `false` (safe default).
- `ct/v1/all/stim` never received → does not block (it is a kill switch; the
  backend should publish `{ "ver": 1, "enabled": true }` once at setup).
- `enabled: true` means the firmware fence logic **may** warn and stimulate.
  It never causes a stimulus by itself.
- Firmware 0.5.0 – 0.7.x fences only alarm (LED / buzzer), never stimulate: the value is
  stored and reported (`telemetry.stim`, `status.applied`) but has no effect.
  Firmware ≥ 0.8.0 may stimulate during an alarm when the permission is on (rules in
  `FENCE_LOGIC.md` §11; the first build is a dry run). Fence alarms themselves are **not**
  gated by this permission, only by `fence.enabled`.

### 5.3 What the backend shows

| Backend state | Condition |
|---|---|
| Applied | `status.applied.<x>_ver` == version last published |
| Pending | published version ≠ `status.applied.<x>_ver`, device not yet reconnected |
| Rejected | `status.err.ver` == version last published |
| Offline | no `telemetry` for `1.5 × heartbeat_min` |

### 5.4 `fence` / `fence_ver` — geofence (v1.1, firmware ≥ 0.5.0)

**The collar decides.** The backend only publishes fences and on/off; no message
can directly command the device to alarm or stimulate (§1.2).

#### Why a version topic and a content topic

The broker re-sends retained messages on **every** subscribe. A 32-vertex fence
is ~800 bytes and a moving collar connects hundreds of times a day, which would
cost ~0.5 MB/day. Therefore:

- `fence_ver` is tiny (`{"ver":3}`) and subscribed on every connection;
- `fence` is subscribed only when `fence_ver.ver` **differs** from the version the device has applied;
- a version that was rejected is not fetched again until a new version appears.

**Backend publish order**: `fence` first, then `fence_ver`, same `ver`, both retained, QoS 1.
**Never clear** these retained topics; to disable a fence publish `{"enabled": false}`.
The device ignores an empty payload on these topics.

#### Content

```json
{ "ver": 3, "enabled": true,
  "poly": [[22.69983, 114.20135], [22.70012, 114.20201], [22.69950, 114.20230]],
  "u_m": 30, "n_confirm": 2, "w_m": 50 }
```

| Field | Default | Range | Meaning |
|---|---|---|---|
| `enabled` | — | bool, required (unless `use`) | `false` = fence off |
| `poly` | — | 3–32 `[lat, lng]` | WGS-84 degrees, first point not repeated. Required when `enabled: true` |
| `u_m` | 30 | 10–200 | **position-error buffer U** (metres) |
| `n_confirm` | 2 | 1–5 | consecutive fixes needed to confirm an exit; the same number of fixes back inside clears an alarm |
| `w_m` | 50 | 0–500 | fw ≥ 0.5.6: **careful zone W** inside the line (metres). fw ≥ 0.6.0: d < W enters watch mode and is reported as `near`; 0 = use U instead |
| `ext_s` | — | — | fw 0.5.6 only (extended fixes). fw ≥ 0.6.0 ignores it (not rejected) |
| `use` | — | `"all"` only, `ct/v1/{id}/fence` only | follow the herd-wide fence (undo a per-collar setting) |

Polygon checks (any failure rejects the whole message, reason in `status.err`):
3–32 vertices, coordinates in range, every vertex within 20 km of the first,
no repeated neighbours (≥ 0.5 m), area ≥ 100 m², **not self-intersecting**. Concave is fine.

#### Per-collar vs herd-wide

- Per-collar polygon → used. Per-collar `enabled: false` → this collar has **no** fence (does not fall back to herd-wide).
- Per-collar never received, or `use: "all"` → herd-wide is used. Herd-wide missing or off → no fence.
- When the effective fence changes (source or version) the decision state is reset; an active alarm clears.
  If the device took an accepted fix just before this connection (≤ 2 min old), it **re-evaluates that
  fix against the new fence immediately** and the result goes into the same round's telemetry
  (`reason = "fence"` if it enters an alarm) — no need to wait for the next fix.

#### Decision (firmware ≥ 0.6.0, details in `FENCE_LOGIC.md`)

d = distance from the position to the polygon boundary, positive inside. Only accepted fixes count
(not `fix_fail`, not a re-used old position).

**Two lines inside / outside.** U (`u_m`) is used only outside, as the snapshot buffer.
W (`w_m`) is used only inside: it splits `near` from `safe` and triggers *watch mode*.

**Margin m(t).** The error of a fix shrinks the longer the GNSS has been on (rooftop test 2026-12-04:
5 s → median 6.6 / max 13 m; 60 s → 3.1 / 11.8 m; 300 s → 3.6 / 5.7 m). Both exit and return use a
margin chosen from the GNSS on-time of the fix:

| GNSS on for | < 30 s | 30–60 s | 60–120 s | 120–240 s | ≥ 240 s |
|---|---|---|---|---|---|
| margin m | 12 m | 10 m | 8 m | 6 m | 3 m |

| State | Meaning |
|---|---|
| `safe` | d > W |
| `near` | 0 < d ≤ W |
| `suspect` | outside but not confirmed |
| `alarm` | confirmed outside |
| `returning` | alarming, already counting back inside (shown only if a report happens to catch it) |

**Watch mode** (one decision per second, position = median of the good fixes of the last 3 s):

| Condition | Result |
|---|---|
| 3 s in a row d < −m | `alarm` |
| d < −U | `alarm` immediately |
| alarming, 3 s in a row d > +m | cleared |
| alarming, d > +U | cleared immediately |
| −m ≤ d ≤ +m | counters reset; state kept (hysteresis: no flapping on the line) |

**Snapshot** (normal motion-driven fixes; m from the fix's own on-time):

| Condition | Result |
|---|---|
| d < −U, `n_confirm` fixes in a row | `alarm` |
| d < −2U | `alarm` (single fix) |
| alarming, d > m, `n_confirm` fixes in a row | cleared |
| alarming, d > U | cleared (single fix) |

There is no minimum alarm duration any more (0.5.6 held an alarm for at least 60 s).

#### Watch mode (fw ≥ 0.6.0)

Entered right after a quick fix when **d < W or outside** (always while alarming),
as long as this hour's watch budget (30 min, not charged while alarming) is left and the battery
is ≥ 3.50 V. The quick fix itself is not used for the decision. GNSS stays on and the MCU stays awake.

Leaves watch mode (when not alarming) on any of: 10 s in a row with d > W + m; still for 120 s
(accelerometer); budget used up; 60 s without a good fix; fence removed.
When the budget is used up or the battery is low, the quick fix alone is used (snapshot rules).
The 0.5.6 extended fix (`ext_s`, at most N per hour) no longer exists.

While suspect and still (snapshot mode), the collar wakes every 2 min for an extra fix, at most 3 times.

Reports are sent by a background task, so decisions and the alarm output never wait for LTE.
Only the latest pending report is kept (a newer one replaces one that has not started yet).

| When | `reason` |
|---|---|
| alarm entered / cleared | `fence` |
| periodically while alarming (fw ≥ 0.6.2: 30 s moving / 10 min still / 5 min low battery) | `alarm` |
| in watch mode, moving and `motion_min_s` due | `motion` |
| heartbeat due | `heartbeat` |

A report built in watch mode carries `fence.watch = true`; `gps.fix_s` is the GNSS on-time.

- The alarm state is kept in NVS and survives a reset (the alarm timer restarts).

#### Alarm-time tracking

| Time since alarm started | GNSS | Decisions |
|---|---|---|
| 0–20 min | watch mode (on continuously, MCU awake) | every second |
| 20 min – 2 h | wake every 2 min, quick fix, then watch for up to 60 s | every second during the 60 s |
| > 2 h | normal motion-driven fixes + a forced wake every 10 min, each followed by up to 60 s of watch | every second during the 60 s |

If the animal comes back during a 60 s watch, the alarm clears and the collar stays in watch mode under
the normal (not alarming) rules; otherwise it sleeps until the next round.

Heartbeats continue.

#### Alarm output (firmware 0.5.0)

- No stimulus; `stim` permission is not consulted.
- CONN_LED (IO45) blinks; ESP_LED (IO46) is on 1 s / off 2 s, standing in for a future active buzzer.
- While alarming the device uses light sleep instead of deep sleep (~0.3 mA + LED current);
  it returns to deep sleep when the alarm clears. During the first 20 min (watch mode)
  it stays awake with GNSS on (to be measured: roughly 50–70 mA).

### 5.5 `diag` — GNSS diagnostic (test phase only)

```json
{ "ver": 4, "minutes": 30 }
```

A one-shot command, not a setting. `minutes`: 1 – 60.

- Handled like the other downlinks for `ver` (equal to `status.applied.diag_ver`
  → ignore), but the version is stored **when the run starts**: each version runs
  once, a reset during the run does not restart it. To run again, publish a new `ver`.
- Starts right after the report in which it was received (so up to one heartbeat
  interval after publishing).
- During the run: GNSS stays on (no Backup, no deep sleep), one record per GGA
  (1 Hz) and the per-satellite table (GSV/GSA) every 2 s go to the flash
  partition `diaglog`. EG800 is powered off except for the last 5 minutes
  (to see LTE interference on GNSS). No motion reports during the run.
- Start: one `status` with `diag.state = "running"`. End: one `status` with the summary.
  The next heartbeat follows within a few seconds (the run overran it).
- Firmware built without the diagnostic (`CT_GNSS_DIAG = 0`) rejects it
  (`status.err.topic = "diag"`). Production firmware is built that way.
- Empty retained payload: nothing happens.
- The raw log is read over USB (P2), not over MQTT: `tools/diag_dump.py`.

`status.diag` after a run:

```json
"diag": { "state": "done", "ver": 4, "min": 30, "start": 1796020000,
          "end": "ok", "dur_s": 1800, "n_epoch": 1799,
          "ttff_s": 3.8, "snap_s": 6, "snap_err_m": 14.2,
          "err_60s_m": 3.1, "err_300s_m": 1.9, "cep50_m": 1.4, "alt_span_m": 6.0,
          "ref_n": 300, "ref_lat": 22.699828, "ref_lng": 114.201474,
          "cn0_top4_off": 44.5, "cn0_top4_on": 41.0, "sats_avg": 15.3,
          "sats_view": { "gps": 9, "gal": 7, "bds": 14, "qzss": 2 } }
```

| Field | Meaning |
|---|---|
| `state` | `running` · `done` · `incomplete` (reset / power loss during the run) · `error` (no `diaglog` partition: reflash with the new partition table) |
| `end` | `ok` · `low_battery` (stopped below 3.45 V) · `flash_full` · `no_gnss` (no GGA at all) |
| `ttff_s` | seconds from the GNSS reset to the first fix |
| `snap_s`, `snap_err_m` | when the normal firmware would have reported (3 consecutive good seconds) and how far that point is from the reference |
| `err_60s_m`, `err_300s_m` | distance from the reference at 60 s and 300 s |
| `ref_lat/lng`, `ref_n` | reference = median position over the last 5 minutes with EG800 off, and the number of points in it |
| `cep50_m`, `alt_span_m` | inside the reference window: half the points within this distance; highest − lowest altitude |
| `cn0_top4_off/on` | mean C/N0 of the 4 strongest satellites, EG800 off / on (dB-Hz) |
| `sats_avg`, `sats_view` | mean satellites used (GGA); most satellites tracked at once per constellation |
| `snap_epe_m`, `epe_60s_m`, `epe_300s_m`, `epe_ref_m`, `n_epe` | fw ≥ 0.4.3: the module's estimated horizontal error (`$PQTMEPE`) at the same moments as `snap_err_m` / `err_60s_m` / `err_300s_m`, its median inside the reference window, and how many epochs carried an EPE. Compare against the real errors to see whether EPE can be trusted |

#### 5.5.1 Constellation experiment (`mode: "exp"`, fw ≥ 0.5.5)

```json
{ "ver": 7, "mode": "exp", "setups": ["A", "B"], "cycles": 5, "gap_s": 60 }
```

Compares constellation settings (`CFG-NAVSAT` mask) under the real wake pattern.
`setups`: 1–3 different of

| id | mask | systems |
|---|---|---|
| `A` | `0x4075` | GPS + BeiDou B1I/B1C + Galileo + QZSS + SBAS (module default) |
| `B` | `0x4065` | A without Galileo |
| `C` | `0x4055` | A without QZSS |
| `D` | `0x4045` | GPS + BeiDou + SBAS |

`cycles`: 3–10 (default 5). `gap_s`: 60–1800 (default 60, fw ≥ 0.5.6) — how long the module sleeps in Backup
before each wake; use 600 / 1800 to see convergence after long sleeps like real operation. Flow, EG800 off throughout:
reference 15 min with the first setup (median of the last 5 min) → for each round, for each setup:
set the mask → run 90 s → Backup `gap_s` → RESET wake → record 305 s.
Each switch is saved to the module's flash (CFG-CFG; fw ≥ 0.5.6 — a mask changed without saving reverts
after Backup + RESET). At the end the default 0x4075 is restored and saved. The firmware also checks the mask
on every cold boot and restores 0x4075 if it differs (fw ≥ 0.5.6).
Duration ≈ 15 + n_setups × cycles × (6.7 + gap_s / 60) min (A+B × 5, gap 60 s ≈ 92 min; A × 5, gap 600 s ≈ 98 min). Overwrites the last diagnostic in flash.

`status.diag` while running: `{ "mode": "exp", "state": "running", "ver", "min", "cycles", "gap_s", "plan": "AB", "start" }`.
The summary also carries `gap_s`.
After:

```json
"diag": { "mode": "exp", "state": "done", "ver": 7, "min": 92, "cycles": 5, "start": 1796020000,
          "end": "ok", "dur_s": 5520, "n_wakes": 10, "ref_n": 300, "cep50_m": 1.2,
          "ref_lat": 22.699828, "ref_lng": 114.201474, "marks": [5, 10, 30, 60, 120, 300],
          "setups": [ { "id": "A", "mask": 16501, "n": 5, "mask_ok": 5,
                        "err": [[4.8, 21.6, 5], [4.1, 12.0, 5], …],
                        "ttff_s": 2.1, "sbas": [3, 48],
                        "used": { "gps": 9.5, "gal": 0.4, "bds": 0.0, "qzss": 2.8 } }, … ] }
```

| field | meaning |
|---|---|
| `err[k]` | at `marks[k]` s after RESET: [median, worst, wakes with a fix] distance from the reference (m) |
| `mask_ok` | wakes where the module already had this setting at the moment it woke. When it did not, the firmware set it again right away, so the recorded 300 s still used the right setting; only the first 1–2 s differ (and newly enabled systems need tens of seconds to be tracked) |
| `sbas` | [wakes that reached fix quality 2 within 5 min, median seconds] |
| `used` | mean satellites used 3–30 s after wake per system |

Raw log over USB: `R` lines (one per wake) and `X` lines (one per epoch), see `diag_dump.py`.

---

## 6. Firmware defaults and timing (development)

| | Value |
|---|---|
| Heartbeat | 10 min |
| Motion report min interval | 5 min |
| Accelerometer check (polling mode) | 60 s |
| GNSS timeout — motion / heartbeat | 90 s / 30 s |
| Downlink wait after SUBSCRIBE | 3 s |

Production values will be pushed via `config`, no reflash needed.

---

## 7. Connection and security

| | v1.0 (now, test broker) | Production (backend team) |
|---|---|---|
| Transport | TCP 1883 | **TLS 8883** (EG800 `AT+QSSLCFG`, CA cert stored on modem) |
| Credentials | shared test account | **per-collar** username/password (or client cert), stored in device NVS |
| Client ID | `{id}` | `{id}` |
| ACL (recommended) | — | device `{id}` may publish only `ct/v1/{id}/status|telemetry|event`, subscribe only `ct/v1/{id}/config|stim|diag|fence|fence_ver` and `ct/v1/all/stim|fence|fence_ver` |

---

## 8. Versioning

- Breaking changes → new prefix `ct/v2/`. Devices and backend can run both during migration.
- Additive changes (new optional fields) stay in v1; receivers ignore unknown fields.

---

## 9. Open questions (for backend team)

1. **Downlink size limit** — the firmware downlink buffer is 4 KB and fences are capped at 32 vertices (~800 bytes); the longest message EG800 will push in one URC still has to be measured.
2. **Per-collar credentials format** — username/password or X.509 client certificates? How are they generated and handed to the factory for writing into NVS?
3. **`all/stim` scope** — one herd-wide switch, or per farm / per group (`ct/v1/group/{gid}/stim`)?
4. **Time** — is device `ts` trusted for history, or does the backend also stamp receive time? (Recommend: store both.)
5. **Retention** — how long is telemetry history kept server-side?
