"""
gz_truth.py - true drone pose from Gazebo, for evaluating tests (never used for control).

Streams /world/<world>/dynamic_pose/info with the `gz` CLI and keeps the latest position
(Gazebo ENU, m) and yaw (ENU, rad, counter-clockwise from +x) of one model.
"""
import math
import os
import re
import subprocess
import threading
import time
from collections import deque

os.environ.setdefault("GZ_IP", "127.0.0.1")


def image_stamp(msg):
    """Simulation time (s) at which Gazebo rendered an image (header stamp in `gz topic -e` text), or None."""
    m = re.search(rb"stamp\s*\{([^}]*)\}", msg[:4000])
    if not m:
        return None
    f = dict(re.findall(rb"\b(sec|nsec):\s*(\d+)", m.group(1)))
    return int(f.get(b"sec", 0)) + int(f.get(b"nsec", 0)) * 1e-9


class SimClock:
    """Maps Gazebo's simulation time to this Mac's clock, fed with the lines of the pose stream (each message
    carries its simulation time). Lets us know WHEN a photo was really taken, not when it reached us."""

    def __init__(self):
        self.offs, self.t, self.f = deque(maxlen=20), 0.0, None

    def feed(self, s):
        if s.startswith("stamp {"):
            self.f = {"sec": 0, "nsec": 0}
        elif self.f is not None:
            if s == "}":
                self.t = time.time()
                self.offs.append(self.t - (self.f["sec"] + self.f["nsec"] * 1e-9))
                self.f = None
            else:
                k, _, v = s.partition(":")
                if k in self.f:
                    self.f[k] = int(v)

    def to_wall(self, sim_t):
        if sim_t is None or not self.offs or time.time() - self.t > 2.0:
            return None
        return min(sim_t + min(list(self.offs)), time.time())


class TruthReader:
    def __init__(self, world, model="x500_mono_cam_0"):
        self.model, self.pos, self.yaw, self.t = model, None, None, 0.0
        self.clock = SimClock()
        self.topic = f"/world/{world}/dynamic_pose/info"
        try:
            self.proc = subprocess.Popen(["gz", "topic", "-e", "-t", self.topic], stdout=subprocess.PIPE,
                                         stderr=subprocess.DEVNULL, text=True, bufsize=1)
        except OSError:
            self.proc = None
            return
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        name, block, vals = None, None, {}
        num = re.compile(r"^\s*([xyzw]):\s*(-?[\d.eE+-]+)")
        for line in self.proc.stdout:
            s = line.strip()
            self.clock.feed(s)
            if s.startswith("name:"):
                name = s.split(":", 1)[1].strip().strip('"')
            elif s.startswith("position {"):
                block, vals["p"] = "p", {"x": 0.0, "y": 0.0, "z": 0.0}     # protobuf text omits zeros
            elif s.startswith("orientation {"):
                block, vals["q"] = "q", {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0}
            elif block and (m := num.match(s)):
                vals[block][m.group(1)] = float(m.group(2))
            elif block and s == "}":
                if block == "q" and name == self.model and "p" in vals:
                    p, q = vals["p"], vals["q"]
                    self.pos = (p["x"], p["y"], p["z"])
                    self.yaw = math.atan2(2 * (q["w"] * q["z"] + q["x"] * q["y"]), 1 - 2 * (q["y"] ** 2 + q["z"] ** 2))
                    self.t = time.time()
                block = None

    def fresh(self, max_age=1.0):
        return self.pos is not None and time.time() - self.t < max_age

    def close(self):
        if self.proc:
            self.proc.terminate()
