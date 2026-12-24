#!/usr/bin/env python3
"""Barometer test for a Pixhawk (PX4) over USB."""
import glob
import statistics
import sys
import time

from pymavlink import mavutil

BASELINE_S = 5.0
RATE_HZ = 20


def find_port():
    ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        sys.exit("No Pixhawk found. Is the USB cable data-capable? Is QGC closed?")
    return ports[0]


def alt_from_pressure(p, p0):
    return 44330.0 * (1.0 - (p / p0) ** (1.0 / 5.255))


def request_rate(m, msg_id, hz):
    m.mav.command_long_send(
        m.target_system, m.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
        msg_id, int(1e6 / hz), 0, 0, 0, 0, 0)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    print(f"Connecting to {port} ...")
    m = mavutil.mavlink_connection(port, baud=115200)
    m.wait_heartbeat(timeout=10)
    print(f"Heartbeat from system {m.target_system}")

    request_rate(m, mavutil.mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE, RATE_HZ)

    base, p0, samples = [], None, []
    t0 = time.time()
    last_print = 0.0
    print(f"Baseline for {BASELINE_S:.0f} s, keep it still...")
    try:
        while True:
            msg = m.recv_match(type="SCALED_PRESSURE", blocking=True, timeout=3)
            if msg is None:
                print("No SCALED_PRESSURE received (check connection / stream).")
                continue
            p = msg.press_abs
            temp = msg.temperature / 100
            now = time.time()

            if p0 is None:
                base.append(p)
                if now - t0 >= BASELINE_S:
                    p0 = statistics.mean(base)
                    sd_pa = statistics.pstdev(base) * 100
                    print(f"Baseline: {p0:.2f} hPa, noise {sd_pa:.1f} Pa "
                          f"(~{sd_pa / 12:.2f} m), {len(base)} samples")
                    print(f"{'p [hPa]':>10} {'T [C]':>7} {'rel_alt [m]':>12}")
                continue

            h = alt_from_pressure(p, p0)
            samples.append(h)
            if now - last_print >= 0.2:
                print(f"{p:10.2f} {temp:7.2f} {h:12.2f}")
                last_print = now
    except KeyboardInterrupt:
        pass

    if samples:
        print(f"\n{len(samples)} samples | rel_alt min {min(samples):.2f} m, "
              f"max {max(samples):.2f} m, std {statistics.pstdev(samples):.2f} m")


if __name__ == "__main__":
    main()
