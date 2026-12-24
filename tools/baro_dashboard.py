#!/usr/bin/env python3
"""Live barometer dashboard for a Pixhawk (PX4) over USB.

Usage:
    python baro_dashboard.py                    # auto-detect /dev/tty.usbmodem*
    python baro_dashboard.py /dev/tty.usbmodem01

Keys (click the window first):
    z  -> re-zero altitude (use the current pressure as the reference)
    q  -> quit
"""
import glob
import statistics
import sys
import threading
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
from pymavlink import mavutil

WINDOW_S = 30.0      # seconds shown on the plots
RATE_HZ = 20         # requested SCALED_PRESSURE rate
BASELINE_S = 3.0     # initial zeroing time
SMOOTH_S = 0.5       # moving-average window for the thick line
NOISE_S = 2.0        # window for the noise estimate


def find_port():
    ports = sorted(glob.glob("/dev/tty.usbmodem*") + glob.glob("/dev/ttyACM*"))
    if not ports:
        sys.exit("No Pixhawk found. Data-capable USB cable? QGroundControl closed?")
    return ports[0]


def alt_from_pressure(p, p0):
    return 44330.0 * (1.0 - (p / p0) ** (1.0 / 5.255))


class BaroReader(threading.Thread):
    def __init__(self, port):
        super().__init__(daemon=True)
        self.lock = threading.Lock()
        self.t = deque()
        self.p = deque()
        self.temp = deque()
        self.p0 = None
        self.t_start = None
        self.status = f"Connecting to {port}..."
        self.m = mavutil.mavlink_connection(port, baud=115200)

    def request_stream(self):
        self.m.mav.command_long_send(
            self.m.target_system, self.m.target_component,
            mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL, 0,
            mavutil.mavlink.MAVLINK_MSG_ID_SCALED_PRESSURE,
            int(1e6 / RATE_HZ), 0, 0, 0, 0, 0)

    def rezero(self):
        with self.lock:
            if not self.t:
                return
            t_end = self.t[-1]
            recent = [p for t, p in zip(self.t, self.p) if t >= t_end - 1.0]
            self.p0 = statistics.mean(recent)

    def run(self):
        if self.m.wait_heartbeat(timeout=10) is None:
            self.status = "No heartbeat. Check the cable / close QGroundControl."
            return
        self.status = f"Connected (system {self.m.target_system})"
        self.request_stream()
        last_rx = time.time()
        last_req = time.time()
        while True:
            msg = self.m.recv_match(type="SCALED_PRESSURE", blocking=True, timeout=1)
            now = time.time()
            if msg is None:
                if now - last_rx > 3 and now - last_req > 3:
                    self.status = "No SCALED_PRESSURE data; re-requesting stream..."
                    self.request_stream()
                    last_req = now
                continue
            last_rx = now
            with self.lock:
                if self.t_start is None:
                    self.t_start = now
                ts = now - self.t_start
                self.t.append(ts)
                self.p.append(msg.press_abs)          # hPa
                self.temp.append(msg.temperature / 100.0)  # degC
                while self.t and self.t[0] < ts - WINDOW_S:
                    self.t.popleft()
                    self.p.popleft()
                    self.temp.popleft()
                if self.p0 is None and ts >= BASELINE_S:
                    self.p0 = statistics.mean(self.p)
            self.status = f"Connected (system {self.m.target_system})"

    def snapshot(self):
        with self.lock:
            return list(self.t), list(self.p), list(self.temp), self.p0


def moving_average(t, y, win):
    out, j, s = [], 0, 0.0
    for i in range(len(y)):
        s += y[i]
        while t[i] - t[j] > win:
            s -= y[j]
            j += 1
        out.append(s / (i - j + 1))
    return out


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port()
    reader = BaroReader(port)
    reader.start()

    plt.style.use("dark_background")
    fig = plt.figure(figsize=(12, 8))
    fig.canvas.manager.set_window_title("Pixhawk barometer")
    gs = fig.add_gridspec(3, 2, width_ratios=[3, 1], height_ratios=[2, 1, 1])
    ax_alt = fig.add_subplot(gs[0, 0])
    ax_p = fig.add_subplot(gs[1, 0], sharex=ax_alt)
    ax_t = fig.add_subplot(gs[2, 0], sharex=ax_alt)
    ax_txt = fig.add_subplot(gs[:, 1])
    ax_txt.axis("off")

    raw_line, = ax_alt.plot([], [], lw=0.8, alpha=0.5, color="#7fb3ff", label="raw")
    avg_line, = ax_alt.plot([], [], lw=2.2, color="#ffb000",
                            label=f"avg {SMOOTH_S:.1f} s")
    ax_alt.axhline(0, color="white", lw=0.6, ls="--", alpha=0.5)
    ax_alt.axhline(1, color="#55dd77", lw=0.8, ls="--", alpha=0.7)
    ax_alt.text(0.995, 1, "+1 m ", color="#55dd77", va="bottom", ha="right",
                transform=ax_alt.get_yaxis_transform())
    ax_alt.set_ylabel("Relative altitude [m]")
    ax_alt.legend(loc="upper left")
    ax_alt.grid(alpha=0.2)

    p_line, = ax_p.plot([], [], color="#7fb3ff")
    ax_p.set_ylabel("Pressure [hPa]")
    ax_p.grid(alpha=0.2)
    ax_p.ticklabel_format(useOffset=False)

    t_line, = ax_t.plot([], [], color="#ff6f6f")
    ax_t.set_ylabel("Temp [°C]")
    ax_t.set_xlabel("Time [s]")
    ax_t.grid(alpha=0.2)

    info = ax_txt.text(0.02, 0.98, "", va="top", family="monospace", fontsize=12)

    def on_key(event):
        if event.key == "z":
            reader.rezero()

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_):
        t, p, temp, p0 = reader.snapshot()
        if len(t) < 2:
            info.set_text(reader.status + "\n\nWaiting for data...")
            return
        p_line.set_data(t, p)
        t_line.set_data(t, temp)

        rate = (len(t) - 1) / (t[-1] - t[0]) if t[-1] > t[0] else 0.0
        if p0 is None:
            info.set_text(f"{reader.status}\n\nZeroing... keep it still\n"
                          f"({BASELINE_S - t[-1]:.1f} s)")
            alt = []
        else:
            alt = [alt_from_pressure(x, p0) for x in p]
            avg = moving_average(t, alt, SMOOTH_S)
            raw_line.set_data(t, alt)
            avg_line.set_data(t, avg)
            recent = [a for ti, a in zip(t, alt) if ti >= t[-1] - NOISE_S]
            noise_cm = statistics.pstdev(recent) * 100 if len(recent) > 1 else 0.0
            info.set_text(
                f"{reader.status}\n\n"
                f"Pressure   {p[-1]:9.2f} hPa\n"
                f"Reference  {p0:9.2f} hPa\n"
                f"Temp       {temp[-1]:9.2f} °C\n\n"
                f"Alt (raw)  {alt[-1]:+9.2f} m\n"
                f"Alt (avg)  {avg[-1]:+9.2f} m\n\n"
                f"Noise {NOISE_S:.0f}s  {noise_cm:9.1f} cm\n"
                f"Rate       {rate:9.1f} Hz\n\n"
                f"Keys:\n  z = re-zero\n  q = quit")

        x0 = max(0.0, t[-1] - WINDOW_S)
        ax_alt.set_xlim(x0, x0 + WINDOW_S)
        if alt:
            lo, hi = min(min(alt), -0.2), max(max(alt), 1.2)
            pad = 0.1 * (hi - lo)
            ax_alt.set_ylim(lo - pad, hi + pad)
        for ax, ys in ((ax_p, p), (ax_t, temp)):
            lo, hi = min(ys), max(ys)
            pad = max(0.05 * (hi - lo), 0.02)
            ax.set_ylim(lo - pad, hi + pad)

    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()
