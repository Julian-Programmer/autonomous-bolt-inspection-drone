#!/usr/bin/env python3
"""
virtual_uwb.py - simulated UWB positioning for PX4 SITL (replaces GPS).

Pipeline (30 Hz):
  Gazebo true drone position  ->  ranges to each anchor + UWB errors
  ->  trilateration (least squares, outlier rejection)  ->  PX4 EKF2 via MAVLink ODOMETRY

UWB error model, either
  --real-errors uwb_real_errors.csv : REPLAY the range errors measured with the real
      ESP32 + DWM3000 anchors (Dec 8 tests: per anchor, in time order, ~3 Hz, looped)
or the synthetic model (default; per anchor, per measurement, all adjustable):
  * Gaussian noise          sigma = 0.05 m           (--sigma)
  * NLOS outliers           2 % of ranges, +0.3..1.0 m (always too long) (--nlos-prob)
  * Dropouts                3 % of ranges missing     (--drop-prob)

Frames: anchors and truth are in Gazebo ENU; PX4 gets NED (n = y - pad_y, e = x - pad_x,
d = -(z - z0)), where pad = launch_pad_enu from the ground-truth JSON ((0,0) in factory_v2,
(8,12) in factory_v3) and z0 = the drone's height on the pad at start, so PX4's local origin = the H pad.

The script also answers PX4's TIMESYNC requests (needed for correct timestamps) and
sets the EKF global origin once, so AUTO.LAND works without GPS.

Run (Mac, simulation running, PX4 parameters set - see uwb/README.md):
  cd ~/PX4-Autopilot && source .venv/bin/activate
  python ~/capstone_sim/uwb/virtual_uwb.py
Leave it running; start teleop/mission in another tab.
"""
import argparse
import csv
import json
import math
import os
import random
import re
import subprocess
import sys
import threading
import time
import xml.etree.ElementTree as ET
from datetime import datetime
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")     # ODOMETRY (id 331) only exists in MAVLink 2
from pymavlink import mavutil              # noqa: E402  (must come after MAVLINK20 is set)

M = mavutil.mavlink
os.environ.setdefault("GZ_IP", "127.0.0.1")
NAN = float("nan")
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "teleop"))
from gz_truth import SimClock               # noqa: E402
from vision_link import PORT_STATUS, PORT_VEL, Link, Motion, camera_now   # noqa: E402


# ------------------------------------------------------------------ Gazebo truth
class TruthReader:
    """Streams /world/<w>/dynamic_pose/info (text) and keeps the latest model position."""

    def __init__(self, world, model):
        self.model, self.pos, self.t = model, None, 0.0
        self.clock = SimClock()
        self.topic = f"/world/{world}/dynamic_pose/info"
        self.proc = subprocess.Popen(["gz", "topic", "-e", "-t", self.topic],
                                     stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, bufsize=1)
        threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        name, in_pos, p = None, False, None
        num = re.compile(r"^\s*([xyz]):\s*(-?[\d.eE+-]+)")
        for line in self.proc.stdout:
            s = line.strip()
            self.clock.feed(s)
            if s.startswith("name:"):
                name = s.split(":", 1)[1].strip().strip('"')
            elif s.startswith("position {"):
                in_pos, p = True, {"x": 0.0, "y": 0.0, "z": 0.0}   # protobuf text omits zeros
            elif in_pos and (m := num.match(s)):
                p[m.group(1)] = float(m.group(2))
            elif in_pos and s == "}":
                in_pos = False
                if name == self.model:
                    self.pos, self.t = (p["x"], p["y"], p["z"]), time.time()

    def close(self):
        self.proc.terminate()


# ------------------------------------------------------------------ real measured errors
class RealErrors:
    """Replays measured range errors (measured - true distance) per anchor, in real time.
    CSV columns: test, elapsed_s, anchor_id, range_error_m. Each test (~30 s) is played
    in turn and looped; between two measurements the last value is held (real rate ~3 Hz)."""

    def __init__(self, path, rng):
        seq = {}
        with open(Path(path).expanduser()) as f:
            for r in csv.DictReader(f):
                seq.setdefault(int(r["test"]), {}).setdefault(int(r["anchor_id"]), []).append(
                    (float(r["elapsed_s"]), float(r["range_error_m"])))
        self.tests = [{a: sorted(v) for a, v in seq[t].items()} for t in sorted(seq)]
        self.span = [max(v[-1][0] for v in t.values()) for t in self.tests]
        self.t0 = time.monotonic() - rng.uniform(0, sum(self.span))     # random start point

    def error(self, anchor_id):
        t = (time.monotonic() - self.t0) % sum(self.span)
        for test, span in zip(self.tests, self.span):
            if t <= span:
                break
            t -= span
        s = test.get(anchor_id)
        if not s:
            return 0.0
        e = s[0][1]
        for ts, v in s:                       # last measurement at or before t
            if ts > t:
                break
            e = v
        return e


# ------------------------------------------------------------------ UWB model + solver
class UwbModel:
    def __init__(self, anchors, sigma, nlos_prob, drop_prob, seed=None, real_errors=None, extra=(0.0, 0.0, 0.0)):
        self.anchors, self.sigma, self.nlos, self.drop = anchors, sigma, nlos_prob, drop_prob
        self.extra_sigma, self.extra_nlos, self.extra_drop = extra    # added on top of the real errors
        self.rng = random.Random(seed)
        self.real = RealErrors(real_errors, self.rng) if real_errors else None

    def measure(self, p):
        out = []
        for a in self.anchors:
            if self.real:                                       # measured errors (+ optional extra noise)
                if self.rng.random() < self.extra_drop:
                    continue
                d = math.dist(p, a["pos"]) + self.real.error(int(a["name"].lstrip("Aa")))
                if self.extra_sigma:
                    d += self.rng.gauss(0, self.extra_sigma)
                if self.rng.random() < self.extra_nlos:
                    d += self.rng.uniform(0.3, 1.0)             # multipath spike
                out.append((a, max(d, 0.0)))
                continue
            if self.rng.random() < self.drop:
                continue
            d = math.dist(p, a["pos"]) + self.rng.gauss(0, self.sigma)
            if self.rng.random() < self.nlos:
                d += self.rng.uniform(0.3, 1.0)             # NLOS: signal took a longer path
            out.append((a, max(d, 0.0)))
        return out


def solve(ranges, guess, iters=8):
    """Gauss-Newton least squares: minimise sum (|p - a_i| - r_i)^2. Returns (p, rms)."""
    p = list(guess)
    for _ in range(iters):
        JTJ = [[0.0] * 3 for _ in range(3)]
        JTr = [0.0] * 3
        for a, r in ranges:
            diff = [p[k] - a["pos"][k] for k in range(3)]
            dist = math.sqrt(sum(c * c for c in diff)) or 1e-6
            J = [c / dist for c in diff]
            res = dist - r
            for i in range(3):
                JTr[i] += J[i] * res
                for j in range(3):
                    JTJ[i][j] += J[i] * J[j]
        dp = _solve3(JTJ, [-v for v in JTr])
        if dp is None:
            return None, math.inf
        p = [p[k] + dp[k] for k in range(3)]
        if math.sqrt(sum(d * d for d in dp)) < 1e-4:
            break
    rms = math.sqrt(sum((math.dist(p, a["pos"]) - r) ** 2 for a, r in ranges) / len(ranges))
    return p, rms


def _solve3(A, b):
    """3x3 linear solve (Cramer's rule)."""
    def det(m):
        return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))
    D = det(A)
    if abs(D) < 1e-9:
        return None
    out = []
    for c in range(3):
        m = [row[:] for row in A]
        for r in range(3):
            m[r][c] = b[r]
        out.append(det(m) / D)
    return out


def trilaterate(ranges, guess, rms_gate):
    """Solve; while the fit is bad and >4 ranges remain, drop the worst range (outlier)."""
    rs = list(ranges)
    while len(rs) >= 4:
        p, rms = solve(rs, guess)
        if p is None:
            return None, math.inf, len(rs)
        if rms <= rms_gate:
            return p, rms, len(rs)
        if len(rs) == 4:            # inconsistent, but no spare range to find the bad one: skip this fix
            return None, rms, len(rs)
        worst = max(rs, key=lambda ar: abs(math.dist(p, ar[0]["pos"]) - ar[1]))
        rs.remove(worst)
    return None, math.inf, len(rs)


# ------------------------------------------------------------------ helpers
def world_origin(world_file):
    """lat/lon/alt of the world (spherical_coordinates), PX4 defaults if missing."""
    lat, lon, alt = 47.397971057728974, 8.546163739800146, 0.0
    try:
        sc = ET.parse(world_file).getroot().find("world/spherical_coordinates")
        lat = float(sc.findtext("latitude_deg", lat))
        lon = float(sc.findtext("longitude_deg", lon))
        alt = float(sc.findtext("elevation", alt))
    except (OSError, ET.ParseError, AttributeError):
        pass
    return lat, lon, alt


# ------------------------------------------------------------------ camera takes over near a board
class VisionTracker(threading.Thread):
    """Near a board, the drone camera becomes the position sensor: each clean detection of the board
    (all 12 bolts, good fit, within `near` m) + the board's surveyed position = absolute drone position,
    accurate to a few cm. Far from every board the camera grabber is paused (no CPU cost)."""

    def __init__(self, world, boards, pad, z0, near, get_pos, clock):
        super().__init__(daemon=True)
        self.world, self.boards, self.pad, self.z0, self.near, self.get_pos = world, boards, pad, z0, near, get_pos
        self.clock = clock
        self.fix, self.n_ok, self.n_rej, self.error = None, 0, 0, None

    def run(self):
        try:
            sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "teleop"))
            import board_align as ba
            from live_view import FrameSource
            from teleop_mav import find_image_topic
        except Exception as err:                                   # noqa: BLE001
            self.error = f"vision disabled: {err}"
            return
        src = None
        while True:
            pos = self.get_pos()                                   # current UWB position (ENU)
            board = None
            if pos is not None:
                near = [(math.hypot(b["center_enu"][0] - pos[0], b["center_enu"][1] - pos[1]), b) for b in self.boards]
                dist, b = min(near, key=lambda x: x[0])
                board = b if dist < 4.0 else None
            if board is None:
                if src:
                    src.paused = True
                time.sleep(0.2)
                continue
            if src is None:
                topic = find_image_topic(self.world)
                if not topic:
                    time.sleep(1.0)
                    continue
                src = FrameSource(topic)
            src.paused = False
            img = src.get()
            if img is None:
                time.sleep(0.01)
                continue
            # when the photo was TAKEN (Gazebo stamp), not when it arrived (~0.3 s later)
            t_cap = self.clock.to_wall(src.stamp) or src.t_recv - 0.3
            det = ba.detect(img)
            if not det or det["distance_m"] > self.near or det["reproj_px"] > 3 \
                    or ba.bolts_in_view(det)["bolts_visible"] != 12:
                time.sleep(0.05)
                continue
            cam, yaw = ba.camera_pose_world(det, board)
            body = ba.drone_from_camera(cam, yaw)
            if math.hypot(body[0] - pos[0], body[1] - pos[1]) > 1.0:   # implausible vs UWB: wrong detection?
                self.n_rej += 1
                continue
            self.fix = (t_cap, body[1] - self.pad[1], body[0] - self.pad[0], -(body[2] - self.z0), board["key"])
            self.n_ok += 1
            time.sleep(0.05)                                       # <= ~10 Hz is plenty


def main():
    ap = argparse.ArgumentParser(description="Virtual UWB positioning for PX4 SITL")
    ap.add_argument("--url", default="udpin:0.0.0.0:14030",
                    help="MAVLink link to PX4. Default: SITL's 3rd MAVLink instance (onboard, remote port 14030), "
                         "so teleop/mission can keep using 14540")
    ap.add_argument("--world", default="factory_v2")
    ap.add_argument("--model", default="x500_mono_cam_0")
    ap.add_argument("--ground-truth", default=None, help="default: ~/capstone_sim/world_gen/<world>_ground_truth.json")
    ap.add_argument("--world-file", default=None, help="default: ~/PX4-Autopilot/Tools/simulation/gz/worlds/<world>.sdf")
    ap.add_argument("--real-errors", nargs="?", const="~/capstone_sim/uwb/uwb_real_errors.csv", default=None,
                    help="replay the range errors measured with the real anchors (optional CSV path)")
    ap.add_argument("--extra-sigma", type=float, default=0.0, help="with --real-errors: extra gaussian range noise (m)")
    ap.add_argument("--extra-nlos", type=float, default=0.0, help="with --real-errors: probability of a 0.3-1.0 m spike")
    ap.add_argument("--extra-drop", type=float, default=0.0, help="with --real-errors: probability of a missing range")
    ap.add_argument("--jump-gate", type=float, default=0.5,
                    help="spike filter: drop a fix whose horizontal position is further than this (m) from the "
                         "median of the last 9 sent fixes; 0 = off")
    ap.add_argument("--baro-replay", nargs="?", const="~/capstone_sim/tools/baro_logs/baro_real_errors.csv",
                    default=None, help="replay the real Pixhawk barometer error (drift + slow wander) into PX4 via "
                                       "SIM_BARO_OFF_P (needs SENS_EN_BAROSIM 1, SIM_GZ_EN_BARO 0)")
    ap.add_argument("--baro-pa-per-m", type=float, default=11.5, help="pressure change per metre (Pa/m)")
    ap.add_argument("--cov-h", type=float, default=0.15, help="UWB horizontal std sent to PX4 (m)")
    ap.add_argument("--cov-v", type=float, default=0.35, help="UWB vertical std sent to PX4 (m)")
    ap.add_argument("--vgate", type=float, default=0.8,
                    help="a fix whose height is further than this (m) from the recent median is sent with a huge "
                         "vertical uncertainty, so PX4 ignores its height")
    ap.add_argument("--vision", action="store_true",
                    help="near a board, the camera replaces UWB for the horizontal position (board = landmark)")
    ap.add_argument("--vision-near", type=float, default=1.6, help="camera takes over within this distance (m)")
    ap.add_argument("--rate", type=float, default=30.0, help="Hz (PX4 wants >= 30)")
    ap.add_argument("--sigma", type=float, default=0.05, help="range noise, m (1 sigma)")
    ap.add_argument("--nlos-prob", type=float, default=0.02)
    ap.add_argument("--drop-prob", type=float, default=0.03)
    ap.add_argument("--rms-gate", type=float, default=0.08, help="m, drop worst range above this fit error")
    ap.add_argument("--seed", type=int, default=None)
    ap.add_argument("--log-dir", default="~/capstone_sim/uwb/logs")
    a = ap.parse_args()
    if a.real_errors and a.rms_gate == 0.08:
        a.rms_gate = 0.5      # real errors are biased: with only 4 anchors there is no spare range to reject
    a.ground_truth = a.ground_truth or f"~/capstone_sim/world_gen/{a.world}_ground_truth.json"
    a.world_file = a.world_file or f"~/PX4-Autopilot/Tools/simulation/gz/worlds/{a.world}.sdf"

    gt = json.loads(Path(a.ground_truth).expanduser().read_text())
    anchors = gt.get("uwb_anchors")
    if not anchors:
        sys.exit("No 'uwb_anchors' in the ground-truth JSON. Re-run gen_factory_v2.py (it adds them).")
    print(f"{len(anchors)} anchors: " + ", ".join(f"{x['name']}{tuple(x['pos'])}" for x in anchors))
    pad_x, pad_y = gt.get("launch_pad_enu", [0.0, 0.0, 0.0])[:2]          # PX4 local origin (ENU)

    truth = TruthReader(a.world, a.model)
    t_wait = time.time() + 15
    while truth.pos is None:
        if time.time() > t_wait:
            sys.exit(f"No pose for '{a.model}' on {truth.topic}. Is the simulation running?")
        time.sleep(0.1)
    z0 = truth.pos[2]
    print(f"Truth OK ({truth.topic}); drone at ENU {tuple(round(v, 2) for v in truth.pos)}, z0 = {z0:.3f}")

    print(f"Connecting to PX4 on {a.url} ...")
    mav = mavutil.mavlink_connection(a.url, source_system=1, source_component=197,   # 197 = VISUALINERTIAL
                                     dialect="common")
    if mav.wait_heartbeat(timeout=30) is None:
        sys.exit("No heartbeat from PX4 on that port.")
    print("PX4 connected")

    lat, lon, alt = world_origin(Path(a.world_file).expanduser())
    model = UwbModel(anchors, a.sigma, a.nlos_prob, a.drop_prob, a.seed, a.real_errors,
                     (a.extra_sigma, a.extra_nlos, a.extra_drop))
    t_boot = time.monotonic()
    t_boot_wall = time.time()
    guess = list(truth.pos)
    log_dir = Path(a.log_dir).expanduser()
    log_dir.mkdir(parents=True, exist_ok=True)
    log_path = log_dir / datetime.now().strftime("uwb_%Y%m%d_%H%M%S.csv")
    origin_sent, last_print, errs = 0, time.time(), []
    recent, rejected, streak = [], 0, 0          # spike filter: last accepted fixes, drops in 5 s, drops in a row
    vspikes = 0                                  # fixes sent with their height marked unreliable (in 5 s)
    baro = None                                  # real barometer error replay (t_s, err_m), 1 s steps
    if a.baro_replay:
        baro = []
        for line in Path(a.baro_replay).expanduser().read_text().splitlines():
            if line and not line.startswith(("#", "t_s")):
                ts, em = line.split(",")
                baro.append(float(em))
        print(f"Barometer: replaying {len(baro)} s of real Pixhawk error (forward/backward loop) via SIM_BARO_OFF_P")
    t_baro, baro_err = 0.0, 0.0
    last_sent, keepalive = None, 0               # (t, n, e, d) of the last real fix; fills sent in 5 s
    tracker, n_vis = None, 0
    link, motion, cam_age = Link(PORT_VEL, PORT_STATUS), Motion(), []
    boards = {b["key"]: b for b in gt["boards"]}
    ev_src, ev_off, t_switch, last_out = "uwb", (0.0, 0.0), 0.0, None   # handover blending between sources
    if a.vision:
        tracker = VisionTracker(a.world, gt["boards"], (pad_x, pad_y), z0, a.vision_near,
                                lambda: guess if guess else None, truth.clock)
        tracker.start()
        print(f"Vision: the camera takes over the horizontal position within {a.vision_near} m of a board")

    def set_baro_offset(pa):
        mav.mav.param_set_send(mav.target_system, mav.target_component, b"SIM_BARO_OFF_P", float(pa),
                               M.MAV_PARAM_TYPE_REAL32)
    with open(log_path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "true_n", "true_e", "true_alt", "uwb_n", "uwb_e", "uwb_alt", "err_m", "ranges_used", "fit_rms",
                    "sent", "src", "out_n", "out_e"])
        src = (f"REAL measured errors from {a.real_errors}"
               + (f" + extra noise sigma {a.extra_sigma} m, spikes {a.extra_nlos:.0%}, dropouts {a.extra_drop:.0%}"
                  if a.extra_sigma or a.extra_nlos or a.extra_drop else "") if a.real_errors else
               f"sigma {a.sigma} m, NLOS {a.nlos_prob:.0%}, dropout {a.drop_prob:.0%}")
        print(f"Streaming UWB position at {a.rate:.0f} Hz ({src}). Ctrl+C to stop. Log: {log_path}")
        try:
            while True:
                t0 = time.time()
                # ---- MAVLink housekeeping: time sync + global origin
                while (m := mav.recv_match(blocking=False)) is not None:
                    if m.get_type() == "TIMESYNC" and m.tc1 == 0:
                        now_ns = int((time.monotonic() - t_boot) * 1e9)
                        mav.mav.timesync_send(now_ns, m.ts1)
                if origin_sent < 5 and int(t0) % 2 == 0:
                    # origin altitude 0 (not the world's 488 m): with UWB as PX4's height reference, a UWB
                    # restart after a gap re-referenced the height and added this altitude (-7 m -> +480 m)
                    mav.mav.set_gps_global_origin_send(mav.target_system, int(lat * 1e7), int(lon * 1e7),
                                                       0, int((time.monotonic() - t_boot) * 1e6))
                    origin_sent += 1
                # ---- real barometer error replay (2 Hz; ping-pong so the loop never jumps)
                if baro and t0 - t_baro >= 0.5:
                    k = (t0 - t_boot_wall) % (2 * len(baro) - 2)
                    x = k if k <= len(baro) - 1 else 2 * len(baro) - 2 - k     # forward, then backward
                    i = min(int(x), len(baro) - 2)
                    baro_err = baro[i] + (baro[i + 1] - baro[i]) * (x - i)
                    set_baro_offset(-a.baro_pa_per_m * baro_err)        # reads e m too high -> lower pressure
                    t_baro = t0
                # ---- camera fix moved forward to now (velocity from the mission); status back to the mission
                for m in link.recv():
                    motion.add(m["t"], m["vn"], m["ve"])
                vf = tracker.fix if tracker else None
                cam = camera_now(vf, motion, t0) if vf else None
                if tracker:
                    dist = None
                    if cam:
                        b = boards[vf[4]]
                        nx, ny = b["outward_normal_enu"][:2]
                        dist = (cam[1] + pad_x - b["center_enu"][0]) * nx + (cam[0] + pad_y - b["center_enu"][1]) * ny - 0.12
                        cam_age.append(cam[3])
                    link.send(t=t0, age=t0 - vf[0] if vf else 99.0, dist=dist)
                # ---- measure + solve
                p_true = truth.pos
                ranges = model.measure(p_true)
                p, rms, used = (None, math.inf, len(ranges))
                if len(ranges) >= 4:
                    p, rms, used = trilaterate(ranges, guess, a.rms_gate)
                sent = p is not None
                if sent and a.jump_gate > 0 and len(recent) >= 5:   # horizontal only: PX4 uses UWB for x/y
                    med = [sorted(q[k] for q in recent)[len(recent) // 2] for k in range(2)]
                    if math.hypot(p[0] - med[0], p[1] - med[1]) > a.jump_gate:
                        if streak < 8:                                  # spike: don't send it to PX4
                            sent, rejected, streak = False, rejected + 1, streak + 1
                        else:                                           # 8 in a row (~0.25 s): the drone really
                            recent = []                                 # moved -> restart the filter from here
                if p is not None and not sent:                              # log the dropped spike too
                    w.writerow([f"{t0:.3f}", f"{p_true[1] - pad_y:.3f}", f"{p_true[0] - pad_x:.3f}", f"{p_true[2] - z0:.3f}",
                                f"{p[1] - pad_y:.3f}", f"{p[0] - pad_x:.3f}", f"{p[2] - z0:.3f}",
                                f"{math.dist(p, p_true):.3f}", used, f"{rms:.3f}", 0, "uwb", "", ""])
                if sent:
                    streak = 0
                    recent = (recent + [p])[-9:]
                    guess = p
                    n, e, d = p[1] - pad_y, p[0] - pad_x, -(p[2] - z0)  # ENU -> NED, origin = pad
                    t_us = int((time.monotonic() - t_boot) * 1e6)
                    zs = sorted(q[2] for q in recent[:-1]) if len(recent) > 5 else None
                    var_v = a.cov_v ** 2
                    if zs and abs(p[2] - zs[len(zs) // 2]) > a.vgate:   # height spike: let PX4 ignore it
                        var_v, vspikes = 100.0, vspikes + 1
                    var_h = a.cov_h ** 2
                    src_now = "uwb"
                    un, ue = n, e                                        # raw UWB (logged as such)
                    if cam:                          # camera sees the board: it takes over
                        n, e = cam[0], cam[1]
                        var_h = cam[2] ** 2                              # older photo -> less certain
                        src_now = "vision"
                        n_vis += 1
                    if src_now != ev_src and last_out:                   # switch: continue from the last output,
                        ev_off = (last_out[0] - n, last_out[1] - e)      # then fade the difference out (1.5 s)
                        ev_src, t_switch = src_now, t0
                    k = math.exp(-(t0 - t_switch) / 1.5)
                    n, e = n + ev_off[0] * k, e + ev_off[1] * k
                    last_out = (n, e)
                    cov = [NAN] * 21                                     # upper triangle of the 6x6 pose covariance
                    cov[0] = cov[6] = var_h                              # x, y
                    cov[11] = var_v                                      # z
                    mav.mav.odometry_send(
                        t_us, M.MAV_FRAME_LOCAL_FRD, M.MAV_FRAME_BODY_FRD, n, e, d,
                        [NAN, NAN, NAN, NAN],                            # no attitude from UWB
                        NAN, NAN, NAN, NAN, NAN, NAN,                    # no velocity / rates
                        cov, [NAN] * 21, 0, M.MAV_ESTIMATOR_TYPE_VISION, 100)
                    err = math.dist(p, p_true)
                    errs.append(err)
                    w.writerow([f"{t0:.3f}", f"{p_true[1] - pad_y:.3f}", f"{p_true[0] - pad_x:.3f}", f"{p_true[2] - z0:.3f}",
                                f"{un:.3f}", f"{ue:.3f}", f"{-d:.3f}", f"{err:.3f}", used, f"{rms:.3f}", 1, src_now,
                                f"{n:.3f}", f"{e:.3f}"])
                # ---- keep-alive: in a gap (spikes dropped, missing ranges, Gazebo stall) re-send the last
                # fix as very uncertain for up to 3 s, so PX4 never times out UWB (a restart resets the height)
                if sent:
                    last_sent = (t0, n, e, d)
                elif last_sent and 0.1 < t0 - last_sent[0] < 3.0:
                    cov_k = [NAN] * 21
                    cov_k[0] = cov_k[6] = 1.0                            # 1 m std horizontally
                    cov_k[11] = 4.0                                      # 2 m std vertically
                    mav.mav.odometry_send(
                        int((time.monotonic() - t_boot) * 1e6), M.MAV_FRAME_LOCAL_FRD, M.MAV_FRAME_BODY_FRD,
                        *last_sent[1:], [NAN, NAN, NAN, NAN], NAN, NAN, NAN, NAN, NAN, NAN,
                        cov_k, [NAN] * 21, 0, M.MAV_ESTIMATOR_TYPE_VISION, 100)
                    keepalive += 1
                if t0 - last_print > 5 and errs:
                    errs.sort()
                    print(f"  UWB error last 5 s: median {errs[len(errs) // 2] * 100:.1f} cm, "
                          f"95% {errs[int(len(errs) * 0.95)] * 100:.1f} cm, max {errs[-1] * 100:.1f} cm "
                          f"({len(errs)} fixes sent, {rejected} spikes dropped, {vspikes} height spikes ignored)"
                          + (f" | baro error {baro_err:+.2f} m" if baro else "")
                          + (f" | {keepalive} gap fills" if keepalive else "")
                          + (f" | camera in charge {n_vis / max(1, len(errs)):.0%}" if tracker else "")
                          + (f", photo age {sum(cam_age) / len(cam_age):.2f} s (max {max(cam_age):.2f})" if cam_age else "")
                          + (f" | {tracker.error}" if tracker and tracker.error else ""), flush=True)
                    errs, last_print, rejected, vspikes, keepalive, n_vis = [], t0, 0, 0, 0, 0
                    cam_age = []
                if time.time() - truth.t > 1.0:
                    print("  !! no fresh Gazebo pose for > 1 s", flush=True)
                time.sleep(max(0.0, 1.0 / a.rate - (time.time() - t0)))
        except KeyboardInterrupt:
            print("\nStopped. PX4 has lost its position source: land first next time.")
        finally:
            if baro:                                                     # leave the barometer clean
                for _ in range(3):
                    set_baro_offset(0.0)
                    time.sleep(0.05)
            truth.close()


if __name__ == "__main__":
    main()
