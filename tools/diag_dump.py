#!/usr/bin/env python3
"""Dump the GNSS diagnostic log from a Cattle_T collar over USB (P2).

Usage (ESP-IDF PowerShell / CMD, pyserial comes with ESP-IDF):
    python tools/diag_dump.py COM7
    python tools/diag_dump.py COM7 -o diag_ct001.csv

The script resets the board over USB (RTS), waits for the "CT-DIAG>" prompt
that the firmware shows for 15 s after power-on/reset, sends "dump", saves the
CSV, then sends "go" so the collar continues its normal loop.

If the collar is in deep sleep its COM port does not exist: start the script
anyway, then press the EN / reset button - it waits for the port to appear.
"""
import argparse
import sys
import time
from datetime import datetime

try:
    import serial
except ImportError:
    sys.exit("pyserial not found: run this inside the ESP-IDF environment, or pip install pyserial")

PROMPT = b"CT-DIAG>"
BEGIN = "# ===== CT GNSS DIAG BEGIN"
END = "# ===== CT GNSS DIAG END"


def try_open(name):
    s = serial.Serial()
    s.port = name
    s.baudrate = 115200
    s.timeout = 0.2
    s.dtr = False          # keep DTR low: DTR high during reset = download mode
    s.rts = False
    try:
        s.open()
        return s
    except serial.SerialException:
        return None


def set_rts(s, state):
    # Windows usbser.sys only sends the control-line request when DTR is written,
    # so re-write DTR after every RTS change (same trick as esptool).
    s.rts = state
    s.dtr = s.dtr


def reset(s):
    set_rts(s, True)       # USB-Serial-JTAG: RTS high = chip in reset
    time.sleep(0.2)
    set_rts(s, False)


def wait_prompt(name, s, seconds):
    """Read until the CT-DIAG> prompt shows up. Reconnects when the COM port
    disappears (reset button / deep sleep) and pokes the board with 'info'
    every second, so a prompt printed while we were reconnecting is not missed."""
    t_end = time.time() + seconds
    buf = b""
    last_poke = 0.0
    told = False
    while time.time() < t_end:
        if s is None:
            s = try_open(name)
            if s is None:
                if not told:
                    print(f">>> {name} not present (board asleep?) - press the EN / reset button")
                    told = True
                time.sleep(0.3)
                continue
            print(f">>> {name} connected")
            buf = b""
        try:
            chunk = s.read(512)
            if time.time() - last_poke > 1.0:
                s.write(b"info\r\n")       # ignored outside the window, re-prints the prompt inside it
                last_poke = time.time()
        except serial.SerialException:
            try:
                s.close()
            except Exception:
                pass
            s = None
            continue
        if chunk:
            sys.stdout.write(chunk.decode("utf-8", "replace"))
            sys.stdout.flush()
            buf = (buf + chunk)[-256:]
            if PROMPT in buf:
                return s, True
    return s, False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port")
    ap.add_argument("-o", "--out", default=None)
    ap.add_argument("--no-reset", action="store_true", help="do not reset, just wait for the prompt")
    a = ap.parse_args()
    out = a.out or datetime.now().strftime("diag_%Y%m%d_%H%M%S.csv")

    s = try_open(a.port)
    if s is not None and not a.no_reset:
        print(">>> resetting board over USB ...")
        reset(s)
    s, ok = wait_prompt(a.port, s, 8)
    if not ok:
        print("\n>>> no prompt yet: press the EN / reset button on the board now (waiting 40 s)")
        s, ok = wait_prompt(a.port, s, 40)
    if not ok or s is None:
        sys.exit(">>> no CT-DIAG> prompt. Is P2 connected and the firmware built with CT_GNSS_DIAG=1?")
    time.sleep(0.5)          # let the replies to our 'info' pokes finish

    print("\n>>> sending dump ...")
    s.reset_input_buffer()
    s.write(b"dump\r\n")
    lines, started, done, t_last = [], False, False, time.time()
    pending = b""
    while not done and time.time() - t_last < 10:
        chunk = s.read(4096)
        if not chunk:
            continue
        t_last = time.time()
        pending += chunk
        while b"\n" in pending and not done:
            raw, pending = pending.split(b"\n", 1)
            line = raw.decode("utf-8", "replace").rstrip("\r")
            if line.startswith(BEGIN):
                started = True
            if started:
                lines.append(line)
                if len(lines) % 2000 == 0:
                    print(f"    {len(lines)} lines ...")
            if line.startswith(END):
                done = True

    s.write(b"go\r\n")
    time.sleep(0.3)
    s.close()

    if not lines or not lines[-1].startswith(END):
        print(f">>> WARNING: dump incomplete ({len(lines)} lines)")
    with open(out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines) + "\n")
    n_e = sum(1 for l in lines if l.startswith("E,"))
    n_s = sum(1 for l in lines if l.startswith("S,"))
    n_x = sum(1 for l in lines if l.startswith("X,"))
    n_r = sum(1 for l in lines if l.startswith("R,"))
    if n_x or n_r:   # 0.5.5 星座对比实验：R = 一次唤醒，X = 历元，# W = 每次唤醒的汇总
        print(f">>> saved {out}: constellation experiment, {n_r} wakes, {n_x} epoch lines")
    else:
        print(f">>> saved {out}: {n_e} epoch lines, {n_s} satellite lines")


if __name__ == "__main__":
    main()
