#!/usr/bin/env python3
"""
baro_record.py - record the Pixhawk barometer (SCALED_PRESSURE, 20 Hz) to a CSV, with labels,
so the simulation can use your real barometer's noise and drift.

  python ~/capstone_sim/tools/baro_record.py            # auto-detects /dev/tty.usbmodem*
  python ~/capstone_sim/tools/baro_record.py /dev/tty.usbmodem01

While it runs: type a label and press Enter to mark what you are doing now, e.g.
  still        (Pixhawk lying on the table)
  h0.5         (held 0.5 m above the start point, tape-measured)
  h1.0, h1.5   ...
The label is stored on every following sample until you type a new one. Ctrl+C = stop + summary.
Output: ~/capstone_sim/tools/baro_logs/baro_<time>.csv  (t_s, press_hpa, temp_c, rel_alt_m, label)
QGroundControl must be closed (it holds the USB port).
"""
import glob
import statistics
import sys
import threading
import time
from datetime import datetime
from pathlib import Path

from pymavlink import mavutil
from serial import SerialException

RATE_HZ = 20
OUT_DIR = Path(__file__).resolve().parent / "baro_logs"


def find_port(wait_s=30):
    """Newest-stable Pixhawk port. Right after plugging in, PX4 sits ~5 s in its bootloader and then
    re-appears as a new port - so wait until the same port has existed for 3 s."""
    t_end, seen, since = time.time() + wait_s, None, 0.0
    while time.time() < t_end:
        ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/ttyACM*"))
        cur = ports[-1] if ports else None
        if cur != seen:
            seen, since = cur, time.time()
        elif cur and time.time() - since >= 3.0:
            return cur
        time.sleep(0.5)
    sys.exit("No stable Pixhawk port. Is the USB cable data-capable? Is QGroundControl closed?")


def connect(port_arg):
    """Open the port and wait for a heartbeat; retry (the Pixhawk may still be rebooting)."""
    for attempt in range(1, 6):
        port = port_arg or find_port()
        print(f"Connecting to {port} ...")
        try:
            m = mavutil.mavlink_connection(port, baud=115200)
            if m.wait_heartbeat(timeout=10) is not None:
                m.mav.command_long_send(m.target_system, m.target_component,
                                        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
                                        mavutil.mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE, int(1e6 / RATE_HZ),
                                        0, 0, 0, 0, 0)
                print(f"Connected ({port})")
                return m
            print("   no heartbeat yet")
        except (SerialException, OSError) as err:
            print(f"   port not ready ({err}) - retrying")
        time.sleep(3)
    sys.exit("Could not connect. Unplug, wait 5 s, plug in again, wait 10 s, then start this again.")


def alt_from_pressure(p, p0):
    return 44330.0 * (1.0 - (p / p0) ** (1.0 / 5.255))


def main():
    port_arg = sys.argv[1] if len(sys.argv) > 1 else None
    m = connect(port_arg)

    OUT_DIR.mkdir(exist_ok=True)
    path = OUT_DIR / datetime.now().strftime("baro_%Y%m%d_%H%M%S.csv")
    label = ["still"]

    def read_labels():
        while True:
            try:
                txt = input().strip()
            except EOFError:
                return
            if txt:
                label[0] = txt
                print(f"   label -> {txt}")

    threading.Thread(target=read_labels, daemon=True).start()
    print(f"Recording to {path}")
    print("Label now: 'still'. Type a new label + Enter at any time (e.g. h0.5). Ctrl+C to stop.\n")

    rows, p0, t0, last_print = [], None, time.time(), 0.0
    window = []
    with open(path, "w") as f:
        f.write("t_s,press_hpa,temp_c,rel_alt_m,label\n")
        try:
            while True:
                try:
                    msg = m.recv_match(type="SCALED_PRESSURE", blocking=True, timeout=3)
                except (SerialException, OSError):
                    print("   !! USB connection lost - reconnecting (the recording continues in the same file)")
                    m = connect(port_arg)
                    continue
                if msg is None:
                    print("   (no SCALED_PRESSURE - check the cable)")
                    continue
                t, p, temp = time.time() - t0, msg.press_abs, msg.temperature / 100
                if p0 is None and t > 2.0:                     # reference = mean of the first 2 s
                    p0 = statistics.mean(r[1] for r in rows) if rows else p
                h = alt_from_pressure(p, p0) if p0 else 0.0
                rows.append((t, p, temp, h, label[0]))
                f.write(f"{t:.3f},{p:.4f},{temp:.2f},{h:.4f},{label[0]}\n")
                window.append(h)
                if t - last_print >= 1.0 and p0:
                    sd = statistics.pstdev(window) if len(window) > 2 else 0.0
                    print(f"{t:7.0f} s  [{label[0]:>8}]  rel alt {statistics.mean(window):+6.2f} m  "
                          f"noise {sd * 100:4.1f} cm  T {temp:5.2f} C", flush=True)
                    window, last_print = [], t
                    f.flush()
        except KeyboardInterrupt:
            pass

    print(f"\nSaved {len(rows)} samples ({rows[-1][0] / 60 if rows else 0:.1f} min) to {path}")
    by = {}
    for t, p, temp, h, lab in rows:
        if p0:
            by.setdefault(lab, []).append((t, h))
    for lab, v in by.items():
        hs = [h for _, h in v]
        dur = v[-1][0] - v[0][0]
        drift = (sum(h for _, h in v[-40:]) / len(v[-40:]) - sum(h for _, h in v[:40]) / len(v[:40])) if len(v) > 80 else 0
        print(f"  {lab:>8}: {dur:5.0f} s  mean {statistics.mean(hs):+6.3f} m  std {statistics.pstdev(hs) * 100:4.1f} cm  "
              f"start->end {drift * 100:+5.1f} cm")
    print("Send me the file name - I'll build the barometer model for the simulation from it.")


if __name__ == "__main__":
    main()
