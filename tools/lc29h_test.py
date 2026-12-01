#!/usr/bin/env python3
"""LC29H snapshot-accuracy test (compare with the collar's LC760Z).

Wiring: LC29H UART <-> USB-UART (CH340). Set the CH340 to 3.3 V, never 5 V.
If the LC29H pins are bare (I/O 2.8 V, no level shifter on your board), use a
level shifter or check the board design first.

Usage (any Python 3 with pyserial; the ESP-IDF terminal has it):
    python tools/lc29h_test.py COM5                 # default: 15 min reference + 12 hot starts every 150 s
    python tools/lc29h_test.py COM5 --ref-min 25 --restarts 12 --interval 300
    python tools/lc29h_test.py COM5 --baud 115200 --skip-setup

What it does
  0. finds the baud rate, reads the firmware version ($PQTMVERNO)
  1. setup (once per module; skip later with --skip-setup):
       GGA/GSA/GSV/RMC every fix ($PAIR062), $PQTMEPE V2 every fix,
       save ($PQTMSAVEPAR). The manual says the EPE setting takes effect after
       saving + a module reset: if no $PQTMEPE shows up, the script asks you to
       power-cycle the LC29H and press Enter.
  2. hot start ($PAIR004), then records --ref-min minutes continuously
     -> reference position = median of the last 5 minutes
  3. --restarts hot starts, one every --interval seconds
     -> where the module is 5 / 10 / 30 / 60 s after each restart
  Everything (every NMEA line with a PC timestamp, and the commands) goes to
  lc29h_<time>.log. Send me that file. A quick summary is printed at the end.

Keep the PC awake and plugged in for the whole run (~45 min with defaults).
"""
import argparse
import math
import statistics as st
import sys
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("pyserial not found: run inside the ESP-IDF terminal, or pip install pyserial")

BAUDS = [115200, 460800, 921600, 230400, 9600, 38400]


def cs(body: str) -> str:
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"${body}*{c:02X}\r\n"


def nmea_ok(line: str) -> bool:
    if not line.startswith("$") or "*" not in line:
        return False
    body, _, tail = line[1:].partition("*")
    c = 0
    for ch in body:
        c ^= ord(ch)
    try:
        return int(tail[:2], 16) == c
    except ValueError:
        return False


def dm2deg(v: str, hemi: str):
    if not v:
        return None
    x = float(v)
    d = int(x / 100)
    deg = d + (x - d * 100) / 60.0
    return -deg if hemi in ("S", "W") else deg


class Rx:
    """Line reader that logs everything with a PC timestamp."""

    def __init__(self, ser, log):
        self.s = ser
        self.log = log
        self.buf = b""
        self.last_gga = None      # (t, fixq, sats, hdop, lat, lon, alt)
        self.last_epe = None      # (t, epe2d, epe_down)
        self.epe_count = 0
        self.ggas = []            # (t, fixq, sats, hdop, lat, lon, alt, epe2d)

    def note(self, text):
        self.log.write(f"{datetime.now().isoformat(timespec='milliseconds')}\t# {text}\n")
        self.log.flush()
        print(f"  [{datetime.now():%H:%M:%S}] {text}")

    def send(self, body):
        msg = cs(body)
        self.s.write(msg.encode())
        self.note(f"SEND {msg.strip()}")

    def pump(self, seconds):
        """Read for `seconds`, return list of (t, line)."""
        out = []
        t_end = time.time() + seconds
        while time.time() < t_end:
            chunk = self.s.read(2048)
            if not chunk:
                continue
            self.buf += chunk
            while b"\n" in self.buf:
                raw, self.buf = self.buf.split(b"\n", 1)
                line = raw.decode("ascii", "replace").strip()
                if not line:
                    continue
                t = time.time()
                self.log.write(f"{datetime.fromtimestamp(t).isoformat(timespec='milliseconds')}\t{line}\n")
                out.append((t, line))
                self._parse(t, line)
        self.log.flush()
        return out

    def _parse(self, t, line):
        if not nmea_ok(line):
            return
        f = line.split("*")[0].split(",")
        if f[0].endswith("GGA") and len(f) > 9:
            try:
                fixq = int(f[6] or 0)
                sats = int(f[7] or 0)
                hdop = float(f[8] or 99)
                lat = dm2deg(f[2], f[3])
                lon = dm2deg(f[4], f[5])
                alt = float(f[9]) if f[9] else None
            except ValueError:
                return
            epe = self.last_epe[1] if self.last_epe and t - self.last_epe[0] < 2.5 else None
            self.last_gga = (t, fixq, sats, hdop, lat, lon, alt)
            self.ggas.append((t, fixq, sats, hdop, lat, lon, alt, epe))
        elif f[0] == "$PQTMEPE" and len(f) >= 6 and f[1] == "2":
            try:
                self.last_epe = (t, float(f[5]), float(f[4]))
                self.epe_count += 1
            except ValueError:
                pass


def find_baud(port, forced):
    for b in ([forced] if forced else BAUDS):
        try:
            s = serial.Serial(port, b, timeout=0.2)
        except serial.SerialException as e:
            sys.exit(f">>> cannot open {port}: {e}")
        data = b""
        t_end = time.time() + 2.5
        while time.time() < t_end:
            data += s.read(512)
        if b"$G" in data or b"$PQTM" in data or b"$PAIR" in data:
            print(f">>> {port} @ {b} baud: NMEA seen")
            return s
        s.close()
        print(f"    {b} baud: no NMEA")
    sys.exit(">>> no NMEA at any baud rate: check wiring (TX<->RX, GND), level, power")


def wait_reply(rx, prefix, seconds=3.0):
    t_end = time.time() + seconds
    while time.time() < t_end:
        for _, line in rx.pump(0.3):
            if line.startswith(prefix):
                return line
    return None


def enu(lat, lon, rlat, rlon):
    m = 111320.0
    return ((lon - rlon) * m * math.cos(math.radians(rlat)), (lat - rlat) * m)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=None)
    ap.add_argument("--ref-min", type=float, default=15, help="continuous minutes for the reference (default 15)")
    ap.add_argument("--restarts", type=int, default=12, help="number of hot starts after the reference (default 12)")
    ap.add_argument("--interval", type=int, default=150, help="seconds between hot starts (default 150)")
    ap.add_argument("--skip-setup", action="store_true", help="do not (re)configure outputs")
    a = ap.parse_args()

    logname = datetime.now().strftime("lc29h_%Y%m%d_%H%M%S.log")
    log = open(logname, "w", encoding="utf-8")
    s = find_baud(a.port, a.baud)
    rx = Rx(s, log)
    rx.note(f"lc29h_test start: ref {a.ref_min} min, {a.restarts} hot starts every {a.interval} s, baud {s.baudrate}")

    # ---- 0) version ----
    rx.send("PQTMVERNO")
    v = wait_reply(rx, "$PQTMVERNO", 3)
    rx.note(f"version: {v or 'no reply'}")

    # ---- 1) setup ----
    if not a.skip_setup:
        for t in (0, 2, 3, 4):                       # GGA, GSA, GSV, RMC every fix
            rx.send(f"PAIR062,{t},1")
            r = wait_reply(rx, "$PAIR001,062", 2)
            rx.note(f"  -> {r or 'no ACK'}")
        rx.send("PQTMCFGMSGRATE,W,PQTMEPE,1,2")
        rx.note(f"  -> {wait_reply(rx, '$PQTMCFGMSGRATE', 3) or 'no reply'}")
        rx.send("PQTMSAVEPAR")
        rx.note(f"  -> {wait_reply(rx, '$PQTMSAVEPAR', 3) or 'no reply'}")
    rx.pump(6)
    if rx.epe_count == 0:
        rx.note("no $PQTMEPE yet. The manual: EPE takes effect after save + module reset.")
        input("\n>>> Power-cycle the LC29H now (off 3 s, on), then press Enter here... ")
        try:
            s.close()
        except Exception:
            pass
        time.sleep(1)
        s = serial.Serial(a.port, s.baudrate, timeout=0.2)
        rx.s = s
        rx.pump(8)
        if rx.epe_count == 0:
            rx.note("still no $PQTMEPE (LC29H (EA) does not support it). Continuing without EPE.")
        else:
            rx.note("$PQTMEPE is coming out")
    else:
        rx.note("$PQTMEPE is coming out")

    def live(label):
        g = rx.last_gga
        if not g:
            return
        epe = rx.last_epe[1] if rx.last_epe else None
        print(f"    {label}  fixq {g[1]}  sats {g[2]}  HDOP {g[3]:.1f}  EPE {epe if epe is not None else '-'}  "
              f"{g[4] if g[4] is None else round(g[4], 6)}, {g[5] if g[5] is None else round(g[5], 6)}  alt {g[6]}")

    # ---- 2) reference: hot start then continuous ----
    rx.send("PAIR004")
    rx.note(f"  -> {wait_reply(rx, '$PAIR001,004', 2) or 'no ACK'}")
    t_ref0 = time.time()
    rx.note(f"REFERENCE phase start ({a.ref_min} min)")
    while time.time() - t_ref0 < a.ref_min * 60:
        rx.pump(10)
        live(f"ref {int(time.time() - t_ref0):4d}s")
    t_ref1 = time.time()

    # ---- 3) hot starts ----
    starts = []
    for k in range(1, a.restarts + 1):
        rx.send("PAIR004")
        t_k = time.time()
        starts.append(t_k)
        rx.note(f"HOTSTART {k}/{a.restarts}")
        while time.time() - t_k < a.interval:
            rx.pump(10)
            live(f"hs{k:02d} {int(time.time() - t_k):3d}s")
    rx.note("done")
    log.close()
    s.close()

    # ---- quick summary ----
    G = rx.ggas
    win = [g for g in G if t_ref1 - 300 <= g[0] <= t_ref1 and g[1] > 0 and g[4] is not None]
    print("\n" + "=" * 70)
    print(f"log: {logname}   EPE sentences: {rx.epe_count}")
    if len(win) < 30:
        print("not enough fixes in the reference window - no summary (send me the log anyway)")
        return
    rlat = st.median(g[4] for g in win)
    rlon = st.median(g[5] for g in win)
    dref = sorted(math.hypot(*enu(g[4], g[5], rlat, rlon)) for g in win)
    print(f"reference {rlat:.7f}, {rlon:.7f}  ({len(win)} pts, CEP50 {dref[len(dref) // 2]:.1f} m)")
    print(f"{'#':>3} {'TTFF':>6} {'@5s':>7} {'@10s':>7} {'@30s':>7} {'@60s':>7}   EPE@5s")
    rows = {5: [], 10: [], 30: [], 60: []}
    for k, t_k in enumerate(starts, 1):
        after = [g for g in G if t_k < g[0] < t_k + a.interval]
        first = next((g for g in after if g[1] > 0 and g[4] is not None), None)
        ttff = f"{first[0] - t_k:5.1f}s" if first else "  none"
        cells = []
        epe5 = "-"
        for sec in (5, 10, 30, 60):
            cand = [g for g in after if g[1] > 0 and g[4] is not None and g[0] - t_k >= sec]
            if cand:
                d = math.hypot(*enu(cand[0][4], cand[0][5], rlat, rlon))
                rows[sec].append(d)
                cells.append(f"{d:6.1f}m")
                if sec == 5 and cand[0][7] is not None:
                    epe5 = f"{cand[0][7]:.1f}m"
            else:
                cells.append("     - ")
        print(f"{k:>3} {ttff:>6} {' '.join(cells)}   {epe5}")
    print("median  " + "  ".join(f"@{sec}s {st.median(v):.1f}m" for sec, v in rows.items() if v))
    print("=" * 70)
    print("Send me the .log file for the full analysis.")


if __name__ == "__main__":
    main()
