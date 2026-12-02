#!/usr/bin/env python3
"""Check that firmware 0.4.3 (EPE) is on the collar and that EPE really comes out.

Usage (ESP-IDF PowerShell / CMD, P2 USB connected, monitor closed):
    python tools/check_epe.py COM3
    python tools/check_epe.py COM3 --seconds 300

What it does:
  1. resets the board over USB (if the board is in deep sleep and COM3 is
     missing, press the EN / reset button - it waits for the port);
  2. sends "go" to skip the 15 s USB export window;
  3. records the boot log until the board goes to deep sleep (USB disappears)
     or --seconds runs out, and saves it to check_epe_<time>.log;
  4. prints a checklist:
       - build time of the running image
       - firmware version reported in status ("fw")
       - module accepted $PQTMCFGMSGRATE,W,PQTMEPE (reply OK)
       - "合格 n/3 ... EPE x m" lines carry a real EPE (not -1.0)
       - telemetry JSON contains "epe"

The boot report only tries GNSS if it can get a fix, so run it where the
antenna sees the sky; indoors the EPE value checks will stay empty.
"""
import argparse
import re
import sys
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("pyserial not found: run this inside the ESP-IDF environment, or pip install pyserial")

EXPECT_FW = "0.4.3-p1"
ANSI = re.compile(r"\x1b\[[0-9;]*m")


def try_open(name):
    s = serial.Serial()
    s.port = name
    s.baudrate = 115200
    s.timeout = 0.2
    s.dtr = False
    s.rts = False
    try:
        s.open()
        return s
    except serial.SerialException:
        return None


def set_rts(s, state):
    s.rts = state
    s.dtr = s.dtr          # Windows usbser.sys: re-write DTR so the RTS change is sent


def reset(s):
    set_rts(s, True)
    time.sleep(0.2)
    set_rts(s, False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("--seconds", type=int, default=240, help="max recording time (default 240)")
    ap.add_argument("--no-reset", action="store_true")
    a = ap.parse_args()
    logname = datetime.now().strftime("check_epe_%Y%m%d_%H%M%S.log")

    s = try_open(a.port)
    if s is None:
        print(f">>> {a.port} not present (board asleep?) - press the EN / reset button now")
        t_end = time.time() + 40
        while s is None and time.time() < t_end:
            time.sleep(0.3)
            s = try_open(a.port)
        if s is None:
            sys.exit(">>> port never appeared")
    elif not a.no_reset:
        print(">>> resetting board over USB ...")
        reset(s)

    lines = []
    pending = b""
    sent_go = False
    t0 = time.time()
    seen_connected_after_reset = True
    print(f">>> recording up to {a.seconds} s (stops when the board goes to deep sleep) ...\n")
    while time.time() - t0 < a.seconds:
        try:
            chunk = s.read(1024)
        except serial.SerialException:
            # USB gone: reset in progress, or deep sleep. Give it a few seconds to come back.
            try:
                s.close()
            except Exception:
                pass
            s = None
            t_back = time.time() + 6
            while s is None and time.time() < t_back:
                time.sleep(0.3)
                s = try_open(a.port)
            if s is None:
                print("\n>>> USB disconnected and did not come back: board is in deep sleep, stopping")
                break
            continue
        if not chunk:
            continue
        pending += chunk
        while b"\n" in pending:
            raw, pending = pending.split(b"\n", 1)
            line = ANSI.sub("", raw.decode("utf-8", "replace")).rstrip("\r")
            lines.append(line)
            print(line)
        if not sent_go and b"CT-DIAG>" in pending + chunk:
            s.write(b"go\r\n")
            sent_go = True
    if s is not None:
        s.close()

    with open(logname, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")

    text = "\n".join(lines)
    compile_time = re.findall(r"Compile time:\s*(.+)", text)
    fws = re.findall(r'"fw"\s*:\s*"([^"]+)"', text)
    cfg_ok = [l for l in lines if "PQTMCFGMSGRATE,OK" in l]
    cfg_err = [l for l in lines if "PQTMCFGMSGRATE,ERROR" in l]
    gave_up = [l for l in lines if "PQTMEPE 3" in l]
    epe_vals = [float(x) for x in re.findall(r"合格 \d+/\d+：.*EPE (-?[\d.]+) m", text)]
    tele_epe = re.findall(r'"epe"\s*:\s*([\d.]+)', text)
    fix_fail = "fix_fail" in text and not tele_epe

    def mark(ok):
        return "OK " if ok else "-- "

    print("\n" + "=" * 60)
    print(f"log saved: {logname}  ({len(lines)} lines)")
    print("=" * 60)
    print(f"{mark(bool(compile_time))}build time of running image : {compile_time[-1] if compile_time else 'not seen'}")
    fw = fws[-1] if fws else None
    print(f"{mark(fw == EXPECT_FW)}firmware version (status fw)  : {fw or 'not seen (no status published yet)'}"
          f"{'' if fw in (None, EXPECT_FW) else '   <-- expected ' + EXPECT_FW + ', flash did not take'}")
    if cfg_ok:
        print(f"{mark(True)}module accepted PQTMEPE cmd  : {cfg_ok[0].strip()[-40:]}")
    elif cfg_err:
        print(f"{mark(False)}module REJECTED the command  : {cfg_err[0].strip()[-60:]}")
    else:
        print(f"{mark(False)}module reply to PQTMEPE cmd  : not seen (GNSS not woken in this log?)")
    if gave_up:
        print(f"{mark(False)}firmware gave up enabling EPE: {gave_up[0].strip()[-60:]}")
    if epe_vals:
        good = [v for v in epe_vals if v >= 0]
        print(f"{mark(bool(good))}EPE in fix lines              : {len(good)}/{len(epe_vals)} real values"
              f"{'  e.g. ' + ', '.join(f'{v:.1f} m' for v in good[:5]) if good else '  (all -1.0 = no EPE from module)'}")
    else:
        print(f"{mark(False)}EPE in fix lines              : no '合格 n/3' lines (no fix in this log - indoors?)")
    print(f"{mark(bool(tele_epe))}telemetry has \"epe\"          : "
          f"{', '.join(tele_epe[:3]) + ' m' if tele_epe else ('no - this report had no fix' if fix_fail else 'not seen')}")
    print()
    if fw == EXPECT_FW and cfg_ok and epe_vals and any(v >= 0 for v in epe_vals) and tele_epe:
        print(">>> ALL GOOD: 0.4.3 is running and EPE is recorded.")
    elif fw and fw != EXPECT_FW:
        print(">>> Old firmware is still running: flash again (BOOT + EN into download mode first).")
    elif not epe_vals:
        print(">>> Firmware may be fine but there was no GNSS fix: put the antenna under open sky and run again.")
    else:
        print(">>> Something is missing: send me the .log file.")


if __name__ == "__main__":
    main()
