#!/usr/bin/env python3
"""LC760Z console over the collar's GNSS pass-through (P2 USB, firmware >= 0.5.3).

Usage (ESP-IDF terminal; pyserial comes with it):
    python tools/gnss_console.py COM7                    # enter pass-through, read the module setup, live view
    python tools/gnss_console.py COM7 --exp "gps,gal,bds,qzss" "gps,bds,qzss,sbas"
                                                         # compare constellation setups (see below)
    python tools/gnss_console.py COM7 --no-enter         # board already in pass-through

How it gets in: resets the board over USB, waits for the CT-DIAG> prompt
(15 s after power-on/reset), types "gnss". From then on the collar only forwards
bytes between P2 and the LC760Z (CONN_LED on). Press the board's reset button
to leave; unplugging USB for 5 s also restarts it.

1. Setup read-out (always): firmware version, enabled constellations
   (CFG-NAVSAT), elevation masks (CFG-ELEV), DOP mask (CFG-DOP).

2. Live view (default): one line per second
       fix / sats used / per-system tracked / HDOP / top-4 C/N0 / EPE / distance from the running mean
   and you can type commands (Enter after each):
       navsat gps,bds,qzss,sbas   set constellations (gps glo gal bds qzss sbas; LC760Z: never glo together with bds)
       elev 10                    navigation elevation mask in degrees (tracking mask stays at the default 1 deg)
       hot | warm | cold          restart the GNSS engine
       save                       save all settings in the module (CFG-CFG) - otherwise they are lost on power-off
       query                      read the setup again
       $PQTMVERNO                 any NMEA body; the checksum is added for you
       bin 06 0C 00 00            any binary message: group sub len_lo len_hi payload... (header + checksum added)
       quit

3. Experiment (--exp A B ...): the collar's real problem is the error during the
   first minutes after a wake-up. First --ref-min minutes of continuous tracking
   give the reference position (median of the last 5 minutes). Then for each
   setup in turn: set it, let the module run --settle s with it (new systems get
   their ephemeris; the setting is kept through Backup), put it in Backup for --gap s, wake it with a
   RESET_N pulse (exactly like the collar; --wake hot = software hot start
   instead), record --obs s; repeat --cycles times, setups interleaved so time of
   day hits all of them equally.
   Summary: error at 5/10/30/60/120/300 s per setup.
   Also per setup: satellites used per system 3-30 s after wake, and when SBAS kicked in.
   Defaults (2 setups): 15 + 5 x 2 x (1.5 + 1 + 5) = 90 min.

Everything (each NMEA line / binary frame with a PC timestamp, and the commands)
goes to gnss_<time>.log. Send me that file.
"""
import argparse
import math
import statistics as st
import struct
import sys
import threading
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("pyserial not found: run inside the ESP-IDF terminal, or pip install pyserial")

import os  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from diag_dump import try_open, reset, wait_prompt  # noqa: E402  (same folder)

SYS_BITS = {"gps": 1 << 0, "glo": 1 << 1, "bds": (1 << 2) | (1 << 14), "gal": 1 << 4, "qzss": 1 << 5, "sbas": 1 << 6}
GSA_SYS = {"1": "GPS", "2": "GLO", "3": "GAL", "4": "BDS", "5": "QZSS"}   # NMEA 4.11 system id in GSA
TALKER = {"GP": "GPS", "GL": "GLO", "GA": "GAL", "GB": "BDS", "BD": "BDS", "GQ": "QZSS", "QZ": "QZSS"}
M_PER_DEG = 111320.0


# ---------------------------------------------------------------- framing
def nmea(body: str) -> bytes:
    body = body.lstrip("$").split("*")[0]
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"${body}*{c:02X}\r\n".encode()


def binmsg(grp: int, sub: int, payload: bytes = b"") -> bytes:
    core = bytes([grp, sub]) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for x in core:
        a = (a + x) & 0xFF
        b = (b + a) & 0xFF
    return b"\xF1\xD9" + core + bytes([a, b])


assert binmsg(0x06, 0x0C, bytes.fromhex("35400000")).hex() == "f1d9060c0400354000008b30"   # manual's example
assert binmsg(0x06, 0x0C).hex() == "f1d9060c0000123c"


def mask_of(spec: str) -> int:
    m = 0
    for k in spec.lower().replace("+", ",").split(","):
        k = k.strip()
        if not k:
            continue
        if k not in SYS_BITS:
            raise ValueError(f"unknown system '{k}' (gps glo gal bds qzss sbas)")
        m |= SYS_BITS[k]
    if (m & SYS_BITS["glo"]) and (m & SYS_BITS["bds"]):
        raise ValueError("LC760Z cannot use GLONASS and BDS together")
    if not m & SYS_BITS["gps"]:
        raise ValueError("keep gps on")
    return m


def mask_str(m: int) -> str:
    out = [k for k, b in SYS_BITS.items() if k != "bds" and m & b]
    if m & (1 << 2):
        out.append("bds-B1I")
    if m & (1 << 14):
        out.append("bds-B1C")
    return "+".join(out) + f"  (0x{m:X})"


# ---------------------------------------------------------------- state
class State:
    def __init__(self):
        self.fixq = 0
        self.lat = self.lng = None
        self.hdop = None
        self.used = 0
        self.epe = None
        self.gsv = {}            # (sys, prn) -> cn0, refreshed per GSV cycle
        self.gsv_new = {}
        self.t_fix = 0.0
        self.mean = None         # running mean (live view)
        self.n_mean = 0


def ddmm(v: str, hemi: str):
    if not v:
        return None
    d = float(v)
    deg = int(d // 100)
    val = deg + (d - deg * 100) / 60
    return -val if hemi in ("S", "W") else val


class Link:
    def __init__(self, ser, log):
        self.s = ser
        self.log = log
        self.st = State()
        self.lock = threading.Lock()
        self.bin_q = []          # received binary frames (grp, sub, payload)
        self.lines = []          # NMEA lines since last take() (for the experiment)
        self.collect = False
        self.buf = b""
        self.stop = False
        self.t_line = 0.0        # PC time of the last NMEA line (Backup = silence)

    def w(self, text):
        self.log.write(f"{time.time():.3f} {text}\n")

    def send(self, data: bytes, note=""):
        self.s.write(data)
        self.w(f">> {data.hex() if data[:2] == b'\xF1\xD9' else data.decode().strip()} {note}")

    def reader(self):
        while not self.stop:
            try:
                chunk = self.s.read(4096)
            except serial.SerialException:
                print("\n>>> serial port lost (board reset?)")
                self.stop = True
                return
            if chunk:
                self.feed(chunk)

    def feed(self, chunk):
        """Split the byte stream into binary frames (F1 D9 ...) and NMEA lines ($...\n)."""
        self.buf += chunk
        while self.buf:
            if self.buf[:2] == b"\xF1\xD9":
                if len(self.buf) < 6:
                    return
                ln = struct.unpack("<H", self.buf[4:6])[0]
                if ln > 2048:                       # not a real frame: skip the header bytes
                    self.buf = self.buf[2:]
                    continue
                if len(self.buf) < 8 + ln:
                    return
                fr, self.buf = self.buf[:8 + ln], self.buf[8 + ln:]
                self.w(f"<< {fr.hex()}")
                with self.lock:
                    self.bin_q.append((fr[2], fr[3], fr[6:6 + ln]))
                continue
            if self.buf[:1] == b"$":
                i_nl = self.buf.find(b"\n")
                if i_nl == -1:
                    if len(self.buf) > 4096:
                        self.buf = b""
                    return
                raw, self.buf = self.buf[:i_nl], self.buf[i_nl + 1:]
                line = raw.decode("ascii", "replace").strip()
                self.t_line = time.time()
                self.w(line)
                self.parse(line)
                continue
            # junk (CR/LF, partial data): jump to the next frame or line start
            cand = [k for k in (self.buf.find(b"$"), self.buf.find(b"\xF1\xD9")) if k != -1]
            if not cand:
                self.buf = self.buf[-1:] if self.buf[-1:] == b"\xF1" else b""
                return
            self.buf = self.buf[min(cand):]

    def parse(self, line):
        if not line.startswith("$") or "*" not in line:
            return
        body = line[1:line.index("*")]
        c = 0
        for ch in body:
            c ^= ord(ch)
        try:
            if int(line[line.index("*") + 1:][:2], 16) != c:
                return
        except ValueError:
            return
        f = body.split(",")
        typ = f[0][2:] if not f[0].startswith("PQTM") else f[0]
        st_ = self.st
        with self.lock:
            if self.collect:
                self.lines.append((time.time(), f))
            if typ == "GGA" and len(f) > 9:
                st_.fixq = int(f[6] or 0)
                st_.used = int(f[7] or 0)
                st_.hdop = float(f[8]) if f[8] else None
                st_.lat, st_.lng = ddmm(f[2], f[3]), ddmm(f[4], f[5])
                if st_.fixq > 0 and st_.lat is not None:
                    st_.t_fix = time.time()
                    if st_.mean is None:
                        st_.mean = [st_.lat, st_.lng]
                        st_.n_mean = 1
                    else:
                        st_.n_mean += 1
                        k = 1.0 / min(st_.n_mean, 300)
                        st_.mean[0] += (st_.lat - st_.mean[0]) * k
                        st_.mean[1] += (st_.lng - st_.mean[1]) * k
            elif typ == "GSV" and len(f) > 3:
                sysn = TALKER.get(f[0][:2], f[0][:2])
                if f[2] == "1":
                    for k in [k for k in st_.gsv_new if k[0] == sysn]:
                        del st_.gsv_new[k]
                for i in range(4, len(f) - 3, 4):
                    if f[i] and f[i + 3]:
                        st_.gsv_new[(sysn, f[i])] = int(f[i + 3])
                if f[1] == f[2]:
                    st_.gsv = {k: v for k, v in st_.gsv_new.items()}
            elif typ == "PQTMEPE" and len(f) > 5:
                try:
                    st_.epe = float(f[5]) if f[1] == "2" else float(f[4])
                except ValueError:
                    pass

    def wait_bin(self, grp, sub, timeout=1.5):
        t_end = time.time() + timeout
        while time.time() < t_end:
            with self.lock:
                for i, (g, s_, p) in enumerate(self.bin_q):
                    if g == grp and s_ == sub:
                        return self.bin_q.pop(i)[2]
                    if g == 0x05 and len(p) >= 2 and p[0] == grp and p[1] == sub:
                        self.bin_q.pop(i)
                        return "ACK" if s_ == 0x01 else "NAK"
            time.sleep(0.02)
        return None

    def wait_nmea(self, prefix, timeout=1.5):
        t_end = time.time() + timeout
        with self.lock:
            self.collect = True
            self.lines = []
        while time.time() < t_end:
            with self.lock:
                for _, f in self.lines:
                    if f[0] == prefix:
                        self.collect = False
                        return ",".join(f)
            time.sleep(0.05)
        with self.lock:
            self.collect = False
        return None


# ---------------------------------------------------------------- commands
def query(L: Link):
    L.send(nmea("PQTMVERNO"))
    v = L.wait_nmea("PQTMVERNO")
    print(f"  firmware   : {v or '(no reply)'}")
    L.send(binmsg(0x06, 0x0C))
    p = L.wait_bin(0x06, 0x0C)
    print(f"  systems    : {mask_str(struct.unpack('<I', p[:4])[0]) if isinstance(p, bytes) and len(p) >= 4 else p}")
    L.send(binmsg(0x06, 0x0B))
    p = L.wait_bin(0x06, 0x0B)
    if isinstance(p, bytes) and len(p) >= 8:
        trk, nav = struct.unpack("<ff", p[:8])
        print(f"  elevation  : tracking {math.degrees(trk):.1f} deg, navigation {math.degrees(nav):.1f} deg")
    else:
        print(f"  elevation  : {p}")
    L.send(binmsg(0x06, 0x0A))
    p = L.wait_bin(0x06, 0x0A)
    print(f"  DOP mask   : {struct.unpack('<H', p[:2])[0] / 100:.2f}" if isinstance(p, bytes) and len(p) >= 2 else f"  DOP mask   : {p}")


def set_navsat(L: Link, mask: int):
    L.send(binmsg(0x06, 0x0C, struct.pack("<I", mask)), f"navsat {mask_str(mask)}")
    r = L.wait_bin(0x06, 0x0C)
    return r


def restart(L: Link, kind: str):
    code = {"hot": 3, "warm": 2, "cold": 1}[kind]
    L.send(binmsg(0x06, 0x40, bytes([code])), kind)
    return L.wait_bin(0x06, 0x40, 2.0)


ESC_RST = b"\x1b\x1bCTRST\r"     # firmware >= 0.5.3: pulse RESET_N (the collar's real wake-up)


def backup_cycle(L: Link, gap_s: float) -> str:
    """Same path as the collar: CFG-SLEEP mode 3 (Backup) -> wait gap_s -> RESET_N pulse.
    Returns a short status string."""
    L.send(binmsg(0x06, 0x41, struct.pack("<IB", 0, 3)), "CFG-SLEEP backup")
    t0 = time.time()
    while time.time() - t0 < 6:                       # Backup = output stops
        if time.time() - L.t_line > 2.0:
            break
        time.sleep(0.1)
    else:
        return "module did not go quiet (not in Backup?)"
    slept_from = time.time()
    while time.time() - slept_from < gap_s and not L.stop:
        time.sleep(0.2)
    if time.time() - L.t_line < gap_s * 0.9:
        return "module talked during Backup?"
    L.send(ESC_RST, "RESET_N pulse")
    t1 = time.time()
    while time.time() - t1 < 4:
        if L.t_line > t1:
            return f"woke in {L.t_line - t1:.2f} s"
        time.sleep(0.05)
    return "no NMEA after RESET (firmware < 0.5.3?)"


def setup_output(L: Link):
    # NMEA we need: GSV for C/N0, EPE v2. (The firmware turns these on at every wake; the module may have lost them.)
    for body in ("PQTMCFGMSGRATE,W,GSV,1", "PQTMCFGMSGRATE,W,PQTMEPE,1,2"):
        L.send(nmea(body))
        time.sleep(0.3)


def handle(L: Link, cmd: str):
    c = cmd.strip()
    if not c:
        return True
    lo = c.lower()
    try:
        if lo in ("quit", "exit", "q"):
            return False
        if lo.startswith("navsat"):
            m = mask_of(c.split(None, 1)[1])
            print(f"  navsat -> {mask_str(m)}: {set_navsat(L, m)}")
        elif lo.startswith("elev"):
            deg = float(c.split()[1])
            L.send(binmsg(0x06, 0x0B, struct.pack("<ff", 0.0174, math.radians(deg))), f"elev nav {deg}")
            print(f"  elev -> {deg} deg: {L.wait_bin(0x06, 0x0B)}")
        elif lo.startswith("backup"):
            gap = float(c.split()[1]) if len(c.split()) > 1 else 30
            print(f"  Backup {gap:.0f} s + RESET: {backup_cycle(L, gap)}")
            setup_output(L)
        elif lo in ("hot", "warm", "cold"):
            print(f"  {lo} start: {restart(L, lo)}")
            with L.lock:
                L.st.mean, L.st.n_mean = None, 0
        elif lo == "save":
            L.send(binmsg(0x06, 0x09, struct.pack("<II", 0, 0x2F)), "save all")
            print(f"  save: {L.wait_bin(0x06, 0x09)}")
        elif lo == "query":
            query(L)
        elif lo.startswith("bin"):
            h = bytes.fromhex(c[3:].replace(" ", ""))
            ln = struct.unpack("<H", h[2:4])[0]
            L.send(binmsg(h[0], h[1], h[4:4 + ln]))
            print(f"  reply: {L.wait_bin(h[0], h[1])}")
        elif c.startswith("$") or c.upper().startswith("PQTM") or c.upper().startswith("PAIR"):
            L.send(nmea(c))
        else:
            print("  ? navsat / elev / backup [s] / hot / warm / cold / save / query / $NMEA / bin ... / quit")
    except Exception as e:      # bad input must not kill the session
        print(f"  error: {e}")
    return True


# ---------------------------------------------------------------- live view
def live(L: Link):
    def ui():
        while not L.stop:
            try:
                cmd = input()
            except EOFError:
                break
            if not handle(L, cmd):
                L.stop = True
    threading.Thread(target=ui, daemon=True).start()
    print("\n  live view (type a command + Enter at any time; 'quit' to stop)")
    while not L.stop:
        time.sleep(1.0)
        with L.lock:
            s = L.st
            per = {}
            for (sy, _), _cn in s.gsv.items():
                per[sy] = per.get(sy, 0) + 1
            top = sorted(s.gsv.values(), reverse=True)[:4]
            d = None
            if s.mean and s.lat is not None:
                d = math.hypot((s.lng - s.mean[1]) * M_PER_DEG * math.cos(math.radians(s.mean[0])),
                               (s.lat - s.mean[0]) * M_PER_DEG)
            row = f"{datetime.now():%H:%M:%S} fix={s.fixq} used={s.used:2d} "
            row += f"trk[{' '.join(f'{k}{v}' for k, v in sorted(per.items()))}] " if per else "trk[-] "
            row += f"hdop={s.hdop if s.hdop is not None else '-'} "
            row += f"cn0top4={st.mean(top):.1f} " if top else ""
            row += f"epe={s.epe if s.epe is not None else '-'} "
            row += f"d_mean={d:.1f}m" if d is not None else ""
        print(row)


# ---------------------------------------------------------------- experiment
def experiment(L: Link, setups, ref_min, cycles, obs, wake="backup", gap=60, settle=90):
    masks = [mask_of(x) for x in setups]

    def record(seconds, t0=None):
        """Collect NMEA until `seconds` after t0. t0 given = the wake-up moment, and the
        lines collected since before the wake are kept; times are relative to t0."""
        if t0 is None:
            with L.lock:
                L.lines = []
                L.collect = True
            t0 = time.time()
        while time.time() - t0 < seconds and not L.stop:
            time.sleep(0.5)
        with L.lock:
            L.collect = False
            rows = [(t - t0, f) for t, f in L.lines]
        fixes = []          # (t, lat, lng, fixq, {system: used})
        used = {}
        for t, f in rows:
            if t < 0:                       # before the wake-up (old, converged fixes)
                continue
            if f[0] == "GNGSA" and len(f) > 15:
                used[GSA_SYS.get(f[-1], f[-1])] = sum(1 for x in f[3:15] if x)
            if f[0][2:] == "GGA" and len(f) > 9:
                if f[6] and int(f[6]) > 0:
                    la, ln = ddmm(f[2], f[3]), ddmm(f[4], f[5])
                    if la is not None:
                        fixes.append((t, la, ln, int(f[6]), dict(used)))
                used = {}
        return fixes

    print(f"\n>>> reference: {ref_min} min continuous tracking with {mask_str(masks[0])}")
    set_navsat(L, masks[0])
    ref_fix = record(ref_min * 60)
    tail = [p for p in ref_fix if p[0] > ref_min * 60 - 300]
    if len(tail) < 60:
        sys.exit(">>> not enough fixes for the reference - is the antenna outside?")
    rl, rn = st.median(p[1] for p in tail), st.median(p[2] for p in tail)
    ml = M_PER_DEG * math.cos(math.radians(rl))
    print(f">>> reference {rl:.7f}, {rn:.7f} ({len(tail)} fixes)")
    L.w(f"REF {rl:.7f} {rn:.7f}")

    marks = [5, 10, 30, 60, 120, 300]
    res = {i: {m: [] for m in marks} for i in range(len(masks))}
    ttff = {i: [] for i in range(len(masks))}
    lost = 0
    used_early = {i: [] for i in range(len(masks))}     # per wake: mean used per system, 3-30 s
    sbas_t = {i: [] for i in range(len(masks))}
    for c in range(cycles):
        for i, m in enumerate(masks):
            # 1) switch to this setup while the module is running, and let it run `settle` s:
            #    newly enabled systems get acquired and their ephemeris decoded, and the setting
            #    is what the module goes to sleep with (a change sent right before Backup is not kept)
            ns = set_navsat(L, m)
            print(f">>> {datetime.now():%H:%M:%S} cycle {c + 1}/{cycles}  setup {i + 1}: {mask_str(m)}  navsat={ns}, running {settle:.0f} s ...")
            t_set = time.time()
            while time.time() - t_set < settle and not L.stop:
                time.sleep(0.5)
            # start collecting before the wake so the first seconds are not lost
            with L.lock:
                L.lines = []
                L.collect = True
            if wake == "backup":
                how = backup_cycle(L, gap)
                t_wake = L.t_line if L.t_line else time.time()
                L.send(binmsg(0x06, 0x0C))
                p = L.wait_bin(0x06, 0x0C)
                now_m = struct.unpack("<I", p[:4])[0] if isinstance(p, bytes) and len(p) >= 4 else None
                if now_m != m:
                    lost += 1
                    how += f" | setting after wake 0x{now_m or 0:X} != 0x{m:X}, set again: {set_navsat(L, m)}"
                setup_output(L)
            else:
                t_wake = time.time()
                how = f"hot={restart(L, 'hot')}"
            print(f"    {how}")
            L.w(f"RUN cycle={c + 1} setup={i + 1} mask=0x{m:X} wake={wake} {how}")
            fx = record(obs + 5, t_wake)            # +5 s so the 300 s mark has a fix
            this = {}
            if fx:
                ttff[i].append(fx[0][0])
                sb = [p[0] for p in fx if p[3] == 2]
                sbas_t[i].append(sb[0] if sb else None)
                early = [p[4] for p in fx if 3 <= p[0] < 30]
                if early:
                    systems = sorted({k for e in early for k in e})
                    used_early[i].append({k: st.mean(e.get(k, 0) for e in early) for k in systems})
            for mk in marks:
                if mk > obs:
                    continue
                pts = [p for p in fx if p[0] >= mk]
                if pts:
                    p = pts[0]
                    this[mk] = math.hypot((p[2] - rn) * ml, (p[1] - rl) * M_PER_DEG)
                    res[i][mk].append(this[mk])
            got = ", ".join(f"{mk}s {v:.1f}m" for mk, v in this.items())
            ue = used_early[i][-1] if fx and used_early[i] else {}
            print(f"    {got}  | used 3-30 s: {' '.join(f'{k}{v:.1f}' for k, v in ue.items())}")

    if lost:
        print(f"\n>>> note: the setting was not what we set before Backup {lost} times (re-set right after wake)")
    print("\n===== summary: error vs reference (median / max, metres) =====")
    for i, m in enumerate(masks):
        print(f"setup {i + 1}: {mask_str(m)}   first fix median {st.median(ttff[i]):.1f} s" if ttff[i] else f"setup {i + 1}: no fixes")
        for mk in marks:
            v = res[i][mk]
            if v:
                print(f"    {mk:4d} s : {st.median(v):6.1f} / {max(v):6.1f}   (n={len(v)})")
        if used_early[i]:
            systems = sorted({k for d in used_early[i] for k in d})
            print("    satellites used 3-30 s after wake (mean): "
                  + " ".join(f"{k} {st.mean(d.get(k, 0) for d in used_early[i]):.1f}" for k in systems))
        sb = [x for x in sbas_t[i] if x is not None]
        print(f"    SBAS (fix quality 2) reached in {len(sb)}/{len(sbas_t[i])} wakes"
              + (f", median {st.median(sb):.0f} s after wake" if sb else ""))
    print("\nSend me the log file.")


# ---------------------------------------------------------------- main
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--no-enter", action="store_true", help="board is already in pass-through")
    ap.add_argument("--exp", nargs="+", metavar="SETUP", help='e.g. "gps,gal,bds,qzss" "gps,bds,qzss,sbas"')
    ap.add_argument("--ref-min", type=float, default=15)
    ap.add_argument("--cycles", type=int, default=5)
    ap.add_argument("--obs", type=int, default=300, help="seconds recorded after each wake")
    ap.add_argument("--wake", choices=["backup", "hot"], default="backup",
                    help="backup = CFG-SLEEP Backup + RESET_N (like the collar, default); hot = software hot start")
    ap.add_argument("--gap", type=float, default=60, help="seconds in Backup before each wake")
    ap.add_argument("--settle", type=float, default=90,
                    help="seconds the module runs with the new setup before going to Backup")
    a = ap.parse_args()

    if a.exp:
        for x in a.exp:
            mask_of(x)       # fail early on typos

    logname = datetime.now().strftime("gnss_%Y%m%d_%H%M%S.log")
    log = open(logname, "w", encoding="utf-8", buffering=1)
    print(f">>> logging to {logname}")

    if a.no_enter:
        s = try_open(a.port)
        if s is None:
            sys.exit(f">>> cannot open {a.port}")
    else:
        s = try_open(a.port)
        if s is not None:
            print(">>> resetting board over USB ...")
            reset(s)
        s, ok = wait_prompt(a.port, s, 8)
        if not ok:
            print("\n>>> no prompt yet: press the EN / reset button on the board now (waiting 40 s)")
            s, ok = wait_prompt(a.port, s, 40)
        if not ok or s is None:
            sys.exit(">>> no CT-DIAG> prompt. Is P2 connected and the firmware >= 0.5.3 with CT_GNSS_DIAG=1?")
        time.sleep(0.5)
        s.reset_input_buffer()
        s.write(b"gnss\r\n")
        t_end = time.time() + 3
        banner = b""
        while time.time() < t_end and "透传".encode() not in banner:
            banner += s.read(256)
        if "透传".encode() not in banner:
            sys.exit(">>> the firmware did not accept 'gnss' - flash firmware >= 0.5.3")
        print(">>> in pass-through (CONN_LED on). Press the board's reset button to leave.")
        time.sleep(1.5)      # module wakes from Backup

    s.timeout = 0.1
    L = Link(s, log)
    threading.Thread(target=L.reader, daemon=True).start()
    time.sleep(1.0)
    setup_output(L)
    print("\n>>> module setup")
    query(L)

    try:
        if a.exp:
            experiment(L, a.exp, a.ref_min, a.cycles, a.obs, a.wake, a.gap, a.settle)
        else:
            live(L)
    except KeyboardInterrupt:
        pass
    L.stop = True
    log.close()
    print(f">>> log: {logname}")


if __name__ == "__main__":
    main()
