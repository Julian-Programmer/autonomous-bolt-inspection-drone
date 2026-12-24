#!/usr/bin/env python3
"""
mission_mav.py - autonomous bolt-inspection flight for PX4 SITL over MAVLink.

Mission
  H pad -> climb -> [for each board: transit -> descend -> face board -> settle -> photo]
  -> transit back above H -> descend -> land.

Flight-control principle (same as teleop_mav.py)
  The script streams OFFBOARD *position* setpoints (PX4 local NED: x=North,
  y=East, z=Down) at 20 Hz. To fly a leg it does not jump the setpoint to the
  goal (PX4 would then accelerate to its maximum speed); it moves a "carrot"
  along the straight line at a chosen speed and PX4's position controller
  follows it. A waypoint counts as reached when position error < 0.15 m,
  speed < 0.15 m/s and yaw error < 3 deg for 1.5 s.

Obstacle strategy
  Board-to-board straight lines can hit structure (center->right crosses the
  yellow gantry at 5 m). So every leg is: climb to CRUISE_ALT at the current
  spot, fly horizontally, descend vertically at the target. 7.5 m clears the
  gantry (5.6 m), racks (6.2 m) and office; it stays below pipes (~8.3 m),
  crane (>=8.7 m) and lamps (10.3 m).

Camera (board_align.py, OpenCV)
  Viewpoints are planned for the *camera* (0.12 m fwd, 0.03 m left, 0.242 m up from
  the drone's origin), so the camera, not the drone's centre, sits on the board's axis.
  Every photo is analysed: board found? offset from the image centre, distance, how many
  of the 12 bolts are in view.
  --align  : at each board, correct the position from the camera (solvePnP) until the
             camera is centred and square to the board, then approach for a close-up.
  --closeup: camera-to-board distance of the close-up photo (default 0.60 m, 0 = none; never < 0.35 m for the
             propellers; without --align the close-up is limited to 0.70 m because UWB alone is ~0.4 m off).
             Without --align the close-up is flown blind (position estimate only).

Evaluation
  If Gazebo's pose stream is available, the true camera position at each photo is compared
  with the ideal one; everything goes to results.json in the mission folder.

Altitude reference
  Targets are heights above the floor. The drone's estimated altitude while still on the
  pad is taken as the floor reference (0 m with GPS, ~0.2 m with the UWB set-up).

Run (Mac, simulation running; needs `pip install opencv-python` in PX4's .venv):
  cd ~/PX4-Autopilot && source .venv/bin/activate
  python ~/capstone_sim/teleop/mission_mav.py --dry-run          # show the plan only
  python ~/capstone_sim/teleop/mission_mav.py                    # fly it
  python ~/capstone_sim/teleop/mission_mav.py --align            # with camera centring
Ctrl+C at any time -> the drone lands where it is.
"""
import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import time
from collections import deque
from datetime import datetime
from pathlib import Path

from pymavlink import mavutil

sys.path.insert(0, str(Path(__file__).resolve().parent))
from gz_truth import TruthReader  # noqa: E402

M = mavutil.mavlink
os.environ.setdefault("GZ_IP", "127.0.0.1")      # see teleop_mav.py: gz discovery on localhost
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from vision_link import PORT_STATUS, PORT_VEL, Link   # noqa: E402
import board_align                       # noqa: E402  (camera pose from a detection)
RATE_HZ = 20
TYPE_MASK_POS_YAW = 0b0000_1001_1111_1000          # position + yaw, ignore vel/acc/yaw-rate
POS_TOL, VEL_TOL, YAW_TOL, SETTLE_S = 0.15, 0.15, math.radians(3), 1.5
CAM_FRD = (0.12, -0.03, -0.242)          # camera position in the body frame (fwd, right, down), see board_align.py
CAM_FLU = (0.12, 0.03, 0.242)            # the same in Gazebo's forward-left-up convention
PROP_REACH = 0.30                        # front propeller tips ahead of the drone's centre (x500: rotor ~0.175 m
                                         # + 10" prop radius 0.127 m; estimate)
MIN_CAM_DIST = 0.35                      # never bring the camera closer than this (camera is 0.12 m ahead of the
                                         # centre -> props stay >= ~0.17 m from the board)
CAM_LOST_S = 1.0                         # close-up: no camera fix for this long -> retreat
CRASH_TILT, CRASH_YAW = math.radians(60), math.radians(35)   # never reached in a normal flight
BLIND_MIN_DIST = 0.70                    # without the camera, UWB error (95 % ~0.4 m) decides: props + error + margin
IMG_W, IMG_H = 1280, 960                         # mono_cam image size (px)
PX4_MAIN = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO", 5: "ACRO", 6: "OFFBOARD", 7: "STAB"}
PX4_AUTO = {2: "TAKEOFF", 3: "LOITER", 4: "MISSION", 5: "RTL", 6: "LAND"}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Abort(Exception):
    pass


class BoardLost(Exception):
    """Close to a board and the camera no longer confirms the distance: retreat."""


class Vehicle:
    """MAVLink link + telemetry + setpoint streaming."""

    def __init__(self, url, log_csv):
        print(f"Connecting to PX4 on {url} ...")
        self.mav = mavutil.mavlink_connection(url, source_system=246)
        if self.mav.wait_heartbeat(timeout=30) is None:
            raise SystemExit("No heartbeat from PX4. Is the simulation running (pxh> prompt)?")
        self.t_hb = 0.0
        self.gcs_heartbeat()            # PX4 refuses to arm without a GCS ("No connection to the GCS")
        for msg_id, hz in ((M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20), (M.MAVLINK_MSG_ID_ATTITUDE, 20),
                           (M.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 2)):
            self.cmd(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)
        self.pos, self.vel, self.yaw = None, (0, 0, 0), 0.0
        self.armed, self.mode, self.landed = False, "?", 0
        self.sp = None                  # [n, e, d, yaw] currently streamed
        self.log = csv.writer(log_csv)
        self.log.writerow(["t", "n", "e", "alt", "yaw_deg", "sp_n", "sp_e", "sp_alt", "sp_yaw_deg", "mode", "phase"])
        self.phase = "init"
        self.roll = self.pitch = 0.0
        self.hist = deque(maxlen=600)   # 30 s of (time, pos, yaw, true pos, true yaw): pose at the moment of a photo
        self.truth, self.guard, self.crash_alt, self.n_bad = None, None, None, 0
        self.link = Link(PORT_STATUS, PORT_VEL)
        self.vision = None              # (time received, camera-fix age, distance to the board)
        self.t0 = time.time()

    def gcs_heartbeat(self):
        """Act as the ground station: 1 Hz GCS heartbeat (replaces QGroundControl)."""
        if time.time() - self.t_hb >= 1.0:
            self.mav.mav.heartbeat_send(M.MAV_TYPE_GCS, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
            self.t_hb = time.time()

    def cmd(self, c, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0):
        self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                       c, 0, p1, p2, p3, p4, p5, p6, p7)

    def poll(self):
        while (m := self.mav.recv_match(blocking=False)) is not None:
            t = m.get_type()
            if t == "LOCAL_POSITION_NED":
                self.pos, self.vel = (m.x, m.y, m.z), (m.vx, m.vy, m.vz)
                self.link.send(t=time.time(), vn=m.vx, ve=m.vy)
            elif t == "ATTITUDE":
                self.yaw, self.roll, self.pitch = m.yaw, m.roll, m.pitch
            elif t == "HEARTBEAT" and m.get_srcComponent() == 1 and m.type != M.MAV_TYPE_GCS:
                self.armed = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                main, sub = (m.custom_mode >> 16) & 0xFF, (m.custom_mode >> 24) & 0xFF
                self.mode = PX4_AUTO.get(sub, f"AUTO{sub}") if main == 4 else PX4_MAIN.get(main, str(main))
            elif t == "EXTENDED_SYS_STATE":
                self.landed = m.landed_state
            elif t == "COMMAND_ACK" and m.command != M.MAV_CMD_SET_MESSAGE_INTERVAL:
                res = mavutil.mavlink.enums["MAV_RESULT"][m.result].name.replace("MAV_RESULT_", "")
                print(f"   <- ACK command {m.command}: {res}")
                if m.result not in (M.MAV_RESULT_ACCEPTED, M.MAV_RESULT_IN_PROGRESS):
                    raise Abort(f"PX4 rejected command {m.command} ({res})")
            elif t == "STATUSTEXT":
                print(f"   <- PX4: {m.text}")

    def check_crash(self):
        """Tumbling or spun away from the commanded heading for 0.15 s while flying = we hit something."""
        if self.sp is None or self.mode != "OFFBOARD" or self.crash_alt is None or -self.pos[2] < self.crash_alt:
            self.n_bad = 0
            return
        bad = max(abs(self.roll), abs(self.pitch)) > CRASH_TILT or abs(wrap(self.yaw - self.sp[3])) > CRASH_YAW
        self.n_bad = self.n_bad + 1 if bad else 0
        if self.n_bad >= 3:
            raise Abort(f"collision detected (roll {math.degrees(self.roll):.0f}, pitch {math.degrees(self.pitch):.0f}, "
                        f"yaw {math.degrees(self.yaw):.0f} deg)")

    def pose_at(self, t):
        """Entry of the pose history closest to time t, or None if there is none within 0.2 s."""
        best = min(self.hist, key=lambda h: abs(h[0] - t), default=None)
        return best if best and abs(best[0] - t) < 0.2 else None

    def tick(self):
        """One 20 Hz cycle: read telemetry, stream the setpoint, log."""
        t_start = time.time()
        self.poll()
        self.gcs_heartbeat()
        if self.sp is not None:
            n, e, d, yaw = self.sp
            self.mav.mav.set_position_target_local_ned_send(
                0, self.mav.target_system, self.mav.target_component, M.MAV_FRAME_LOCAL_NED,
                TYPE_MASK_POS_YAW, n, e, d, 0, 0, 0, 0, 0, 0, yaw, 0)
        if self.pos is not None:
            n, e, d = self.pos
            sp = self.sp or [math.nan] * 4
            self.log.writerow([f"{t_start - self.t0:.2f}", f"{n:.3f}", f"{e:.3f}", f"{-d:.3f}",
                               f"{math.degrees(self.yaw):.1f}", f"{sp[0]:.3f}", f"{sp[1]:.3f}",
                               f"{-sp[2]:.3f}", f"{math.degrees(sp[3]):.1f}", self.mode, self.phase])
            tr = self.truth if self.truth and self.truth.fresh() else None
            self.hist.append((time.time(), self.pos, self.yaw, tr and tr.pos, tr and tr.yaw))
            self.check_crash()
        for m in self.link.recv():
            self.vision = (time.time(), m["age"], m["dist"])
        if self.guard:
            self.guard()
        time.sleep(max(0.0, 1.0 / RATE_HZ - (time.time() - t_start)))

    def wait_until(self, cond, timeout, what):
        t_end = time.time() + timeout
        while not cond():
            if time.time() > t_end:
                raise Abort(f"timeout: {what}")
            self.tick()


def body_from_camera(cam_ned, yaw):
    """Drone-origin position (NED) that puts the camera at cam_ned with heading yaw."""
    f, r, d = CAM_FRD
    c, s = math.cos(yaw), math.sin(yaw)
    return (cam_ned[0] - (f * c - r * s), cam_ned[1] - (f * s + r * c), cam_ned[2] - d)


def frd_to_ned(fwd, right, down, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return (fwd * c - right * s, fwd * s + right * c, down)


class Mission:
    def __init__(self, a):
        self.a = a
        gt = json.loads(Path(a.ground_truth).expanduser().read_text())
        boards = {b["key"]: b for b in gt["boards"]}
        self.world = gt.get("world", "factory_v2")
        self.boards = [boards[k] for k in a.order]
        self.out = Path(a.out_dir).expanduser() / datetime.now().strftime("mission_%Y%m%d_%H%M%S")
        self.alt0 = 0.0                       # floor reference, set on the pad
        self.hgt_off = 0.0                    # barometer drift correction (m), reset by the camera at each board
        self.truth = None
        self.far = max(a.approach, a.standoff)  # arrival distance: board seen from here before moving in
        self.results = {"started": datetime.now().isoformat(timespec="seconds"), "tag": a.tag,
                        "align": a.align, "standoff_m": a.standoff, "closeup_m": a.closeup, "approach_m": self.far,
                        "boards": [], "completed": False, "abort": None}
        top = max(-self.viewpoint(b, a.standoff)[2] for b in self.boards)
        if a.cruise_alt < top + 0.5:          # transit must stay above every inspection height
            print(f"!! cruise altitude {a.cruise_alt} m is too low for a board at {top:.2f} m -> using {top + 0.5:.2f} m")
            a.cruise_alt = top + 0.5

    # ---------------- geometry
    @staticmethod
    def viewpoint(board, dist):
        """(n, e, d, yaw) of the drone origin that puts the camera `dist` m in front of the board centre."""
        n, e, d = board["center_ned"]
        nx, ny, _ = board["outward_normal_enu"]
        yaw = board["inspection_viewpoint"]["yaw_ned_rad"]
        cam = (n + ny * dist, e + nx * dist, d)              # ENU -> NED: n = y, e = x
        bn, be, bd = body_from_camera(cam, yaw)
        return bn, be, bd, yaw

    def truth_metrics(self, board, dist, pos, yaw):
        """True camera position vs the ideal one (Gazebo pose at the moment of the photo), or None."""
        if pos is None:
            return None
        x, y, z = pos
        fx, fy, fz = CAM_FLU
        cam = (x + fx * math.cos(yaw) - fy * math.sin(yaw), y + fx * math.sin(yaw) + fy * math.cos(yaw), z + fz)
        cx, cy, cz = board["center_enu"]
        nx, ny, _ = board["outward_normal_enu"]
        ideal = (cx + nx * dist, cy + ny * dist, cz)
        err = [cam[i] - ideal[i] for i in range(3)]
        along = err[0] * nx + err[1] * ny                     # + = too far from the board
        lateral = err[0] * (-ny) + err[1] * nx                # + = to the drone's left
        want_yaw = math.atan2(-ny, -nx)                       # ENU heading looking into the board
        return {"cam_err_m": round(math.sqrt(sum(c * c for c in err)), 4), "along_m": round(along, 4),
                "lateral_m": round(lateral, 4), "vertical_m": round(err[2], 4),
                "yaw_err_deg": round(math.degrees(wrap(yaw - want_yaw)), 2),
                "true_cam_enu": [round(c, 3) for c in cam]}

    # ---------------- plan
    def plan(self):
        """List of (phase, n, e, alt, yaw_rad or None=keep, speed)."""
        a, legs = self.a, []
        legs.append(("climb", 0.0, 0.0, a.cruise_alt, None, a.vz))
        for b in self.boards:
            n, e, d, yaw = self.viewpoint(b, self.far)               # arrive further back, then move in
            legs.append((f"transit to {b['key']}", n, e, a.cruise_alt, yaw, a.speed))
            legs.append((f"descend at {b['key']}", n, e, -d, yaw, a.vz))
            legs.append((f"inspect {b['key']}", n, e, -d, yaw, 0))
            legs.append((f"climb from {b['key']}", n, e, a.cruise_alt, yaw, a.vz))
        legs.append(("transit home", 0.0, 0.0, a.cruise_alt, None, a.speed))
        legs.append(("descend home", 0.0, 0.0, 1.0, None, a.vz))
        return legs

    def print_plan(self, legs):
        a = self.a
        print(f"\nPlan  (cruise {a.cruise_alt} m, {a.speed} m/s horizontal, {a.vz} m/s vertical; arrive "
              f"{self.far} m from each board, photo at {a.standoff} m" + (f", close-up at {a.closeup} m" if a.closeup else "")
              + (", camera centring ON" if a.align else ", camera centring off") + ")")
        print("Positions are the drone's origin; the camera sits 0.24 m higher (heights above the floor).")
        print(f"{'phase':<22}{'n':>8}{'e':>8}{'alt':>7}{'yaw':>7}")
        for ph, n, e, alt, yaw, _ in legs:
            y = "keep" if yaw is None else f"{math.degrees(yaw):.0f}"
            print(f"{ph:<22}{n:8.2f}{e:8.2f}{alt:7.2f}{y:>7}")
        print("land                    (PX4 AUTO.LAND at the H)\n")

    # ---------------- flight primitives
    def floor_alt(self, d):
        """PX4 down coordinate -> height above the floor, with the camera's barometer-drift correction."""
        return -d - self.alt0 + self.hgt_off

    def baro_reset(self, board, det, res):
        """Board centred and cleanly detected -> the camera gives the drone's true height (board height is
        surveyed). Set the barometer drift correction so the estimate matches it: drift back to ~0."""
        if not det or not det.get("ok") or det.get("bolts_visible") != 12 or det.get("reproj_px", 99) > 3 \
                or "R" not in det or det.get("distance_m", 9) > 1.6:
            return
        cam, yaw = board_align.camera_pose_world(det, board)
        true_alt = float(cam[2]) - CAM_FLU[2]                  # drone origin height above the floor
        est_raw = -det["pos_at_photo"][2] - self.alt0          # barometer-based height, uncorrected
        new_off = true_alt - est_raw
        print(f"   baro drift reset at {board['key']}: camera height {true_alt:.2f} m, barometer said "
              f"{est_raw + self.hgt_off:.2f} m -> correction {self.hgt_off:+.2f} -> {new_off:+.2f} m")
        res["baro_reset"] = {"camera_alt_m": round(true_alt, 3), "baro_alt_m": round(est_raw, 3),
                             "drift_before_m": round(est_raw + self.hgt_off - true_alt, 3),
                             "offset_m": round(new_off, 3)}
        self.hgt_off = new_off

    def goto(self, v, phase, n, e, alt, yaw, speed):
        """Move the carrot along a straight line at `speed`, then wait until settled.
        alt is height above the floor; self.alt0 converts it to PX4's altitude."""
        v.phase = phase
        print(f"-> {phase}: n {n:.2f}  e {e:.2f}  alt {alt:.2f}" + ("" if yaw is None else f"  yaw {math.degrees(yaw):.0f}°"))
        sn, se, sd, syaw = v.sp
        gd = -(alt + self.alt0 - self.hgt_off)        # floor height -> PX4 (drift-corrected)
        gyaw = syaw if yaw is None else yaw
        dist = math.dist((sn, se, sd), (n, e, gd))
        steps = max(1, int(dist / max(speed, 1e-3) * RATE_HZ)) if speed > 0 else 1
        dyaw = wrap(gyaw - syaw)
        for i in range(1, steps + 1):
            k = i / steps
            v.sp = [sn + (n - sn) * k, se + (e - se) * k, sd + (gd - sd) * k, wrap(syaw + dyaw * min(1.0, 2 * k))]
            v.tick()
            if v.mode != "OFFBOARD":
                raise Abort(f"left OFFBOARD (mode {v.mode})")
        v.sp = [n, e, gd, gyaw]
        self.settle(v, phase)

    def settle(self, v, what):
        held = [None]

        def ok():
            pn, pe, pd = v.pos
            err = math.dist((pn, pe, pd), v.sp[:3])
            spd = math.sqrt(sum(c * c for c in v.vel))
            yerr = abs(wrap(v.yaw - v.sp[3]))
            if err < POS_TOL and spd < VEL_TOL and yerr < YAW_TOL:
                held[0] = held[0] or time.time()
                return time.time() - held[0] >= SETTLE_S
            held[0] = None
            return False
        v.wait_until(ok, self.a.wp_timeout, f"settle ({what})")

    def hold(self, v, seconds):
        t_end = time.time() + seconds
        while time.time() < t_end:
            v.tick()

    def capture(self, v, board, dist, stem, use_yaw=False):
        """Photo + board detection in a separate process (board_align.py --snap) while setpoints keep
        streaming. Returns the detection result plus estimated and true pose at the photo."""
        p = subprocess.Popen([sys.executable, str(HERE / "board_align.py"), "--snap", self.world, str(stem), str(dist)]
                             + (["yaw"] if use_yaw else []),
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        v.wait_until(lambda: p.poll() is not None, 30, "photo")
        out = (p.stdout.read() or "").strip().splitlines()
        try:
            det = json.loads(out[-1])
        except (IndexError, json.JSONDecodeError):
            det = {"ok": False, "error": "\n".join(out[-5:])}
        # The photo is taken 1-3 s after the process starts: use the pose at the moment it was TAKEN. (Using the
        # pose from before the photo sent the drone 0.2 m too close on 24 Dec and it hit the left board.)
        t_img = self.truth.clock.to_wall(det.get("sim_stamp")) if self.truth else None
        if t_img is None and det.get("photo_time"):
            t_img = datetime.fromisoformat(det["photo_time"]).timestamp() - 0.3
        h = v.pose_at(t_img) if t_img else None
        if h is None:
            if det.get("ok"):
                print("   !! photo time unknown - photo not used for guidance")
                det["ok"] = False
            h = v.hist[-1]
        _, (pn, pe, pd), yaw_at_photo, tpos, tyaw = h
        det["photo_age_s"] = round(time.time() - h[0], 2)
        est = {"n": round(pn, 3), "e": round(pe, 3), "alt": round(self.floor_alt(pd), 3),
               "yaw_deg": round(math.degrees(yaw_at_photo), 1)}
        truth = self.truth_metrics(board, dist, tpos, tyaw)
        det.update({"estimated": est, "truth": truth, "pos_at_photo": (pn, pe, pd), "yaw_at_photo": yaw_at_photo})
        if "align" not in Path(stem).parts:
            print(f"   board photo saved: {Path(str(stem) + '.png')}")
        if det.get("ok"):
            print(f"   board found: distance {det['distance_m']:.3f} m, offset "
                  f"({det['centre_offset_mm'][0]:+.0f}, {det['centre_offset_mm'][1]:+.0f}) mm, yaw {det['yaw_err_deg']:+.1f}°, "
                  f"bolts in view {det['bolts_visible']}/12, head {det['head_px']:.0f} px"
                  + (f" | true camera error {truth['cam_err_m'] * 100:.1f} cm" if truth else ""))
        else:
            print(f"   no board detected ({det.get('snap') or det.get('error', '')})"
                  + (f" | true camera error {truth['cam_err_m'] * 100:.1f} cm" if truth else ""))
        return det

    def close_guard(self, v):
        """Active during the close-up when the camera feeds PX4 (virtual_uwb.py --vision)."""
        if v.vision is None:                                     # camera not feeding PX4: nothing to check
            return
        t, age, dist = v.vision
        age += time.time() - t
        if age > CAM_LOST_S:
            raise BoardLost(f"no camera fix for {age:.1f} s")
        if dist is not None and dist < MIN_CAM_DIST:
            raise BoardLost(f"camera only {dist:.2f} m from the board (limit {MIN_CAM_DIST} m)")

    def retreat(self, v, board, why):
        v.guard = None
        print(f"   !! {why} - retreating")
        pn, pe, _ = v.pos
        v.sp = [pn, pe, v.sp[2], v.sp[3]]                        # stop here, then straight back from the board
        nx, ny, _ = board["outward_normal_enu"]
        self.goto(v, f"retreat {board['key']}", pn + 0.8 * ny, pe + 0.8 * nx, self.floor_alt(v.sp[2]), None, 0.6)

    def good_enough(self, det, dist):
        """Stop aligning once the photo is usable, not when it is perfect:
        all 12 bolts in view, board away from the image edges, position error < max(align_tol,
        align_rel_tol * distance) and (up close) facing the board within 4 deg.
        --align-strict restores the old rule (error < align_tol and no yaw correction)."""
        a = self.a
        if a.align_strict:
            return det["pos_err"] < a.align_tol and det["dyaw"] == 0.0
        xs = [c[0] for c in det["corners_px"]]
        ys = [c[1] for c in det["corners_px"]]
        margin = min(min(xs), IMG_W - max(xs), min(ys), IMG_H - max(ys))
        yaw_ok = dist > 0.6 or abs(det["yaw_err_deg"]) < 4.0
        return (det.get("bolts_visible") == 12 and margin >= 0.08 * IMG_H and yaw_ok
                and det["pos_err"] < max(a.align_tol, a.align_rel_tol * dist))

    def align(self, v, board, dist, tag, max_iter=6):
        """Visual servoing: correct position/heading until the camera is `dist` m straight in front of
        the board centre. Returns (converged, iterations, last detection)."""
        base_n, base_e, base_d, _ = self.viewpoint(board, dist)
        last = None
        for it in range(1, max_iter + 1):
            v.phase = f"align {board['key']} {dist:.2f}m #{it}"
            use_yaw = dist <= 0.6                                   # the board's angle is only reliable up close
            last = self.capture(v, board, dist, self.out / "align" / f"{board['key']}_{tag}_{it}", use_yaw)
            if not last.get("ok"):
                return False, it, last
            if last["distance_m"] < min(dist - 0.20, 0.8 * dist):   # much closer than planned: get away first
                raise BoardLost(f"camera {last['distance_m']:.2f} m from the board, planned {dist:.2f} m")
            if self.good_enough(last, dist):
                return True, it, last
            if it >= 3 and last["pos_err"] > max(0.35, 0.35 * dist):
                print("   !! not getting closer to the target - stopping alignment")
                return False, it, last
            fwd, right, down, dyaw = last["fwd"], last["right"], last["down"], last["dyaw"]
            depth = last["t_cam"][2]
            fwd = min(fwd, depth - MIN_CAM_DIST)                   # never closer than MIN_CAM_DIST
            step = math.sqrt(fwd * fwd + right * right + down * down)
            if step > self.a.align_step:                            # small steps: the board stays in view
                k = self.a.align_step / step
                fwd, right, down = fwd * k, right * k, down * k
            dyaw = max(-math.radians(10), min(math.radians(10), dyaw))
            pn, pe, pd = last["pos_at_photo"]
            dn, de, dd = frd_to_ned(fwd, right, down, last["yaw_at_photo"])
            tn, te, td, tyaw = pn + dn, pe + de, pd + dd, wrap(last["yaw_at_photo"] + dyaw)
            if math.hypot(tn - base_n, te - base_e) > 0.8 or abs(self.floor_alt(td) + base_d) > 0.8:
                print("   !! correction would move > 0.8 m from the planned point - stopping alignment")
                return False, it, last
            print(f"   align #{it}: move fwd {fwd * 100:+.1f} right {right * 100:+.1f} down {down * 100:+.1f} cm, "
                  f"yaw {math.degrees(dyaw):+.1f}°")
            self.goto(v, v.phase, tn, te, self.floor_alt(td), tyaw, 0.3)
            self.hold(v, 0.5)
        return False, max_iter, last

    def keep_or_capture(self, v, board, dist, name, last):
        """Use the last alignment photo as the inspection photo when alignment converged
        (the drone has not moved since), otherwise take a new one."""
        if not last:
            return self.capture(v, board, dist, self.out / name)
        src = Path(last["photo"]) if last.get("photo") else None
        if src and src.exists():
            for suffix in (".png", "_det.png", ".json"):
                f = src.with_name(src.stem + suffix) if suffix != ".png" else src
                if f.exists():
                    shutil.copy(f, self.out / f"{name}{suffix}")
        print(f"   -> photo {name}: aligned view kept")
        return dict(last)

    def acquire(self, v, board):
        """At the arrival point (self.far m from the board): look for the board. If it is not in view,
        search a little (up / down 0.4 m, turn +-12 deg). Returns the detection or None."""
        n, e, d, yaw = self.viewpoint(board, self.far)
        tries = [(0.0, 0.0), (0.4, 0.0), (-0.4, 0.0), (0.0, 12.0), (0.0, -12.0)]   # (alt offset m, yaw deg)
        for i, (dalt, dyaw) in enumerate(tries, 1):
            v.phase = f"search {board['key']} #{i}"
            if i == 1:
                self.hold(v, 1.0)
            else:
                print(f"   board not in view - searching: alt {dalt:+.1f} m, yaw {dyaw:+.0f}°")
                self.goto(v, v.phase, n, e, -d + dalt, wrap(yaw + math.radians(dyaw)), 0.3)
                self.hold(v, 0.5)
            det = self.capture(v, board, self.a.standoff, self.out / "align" / f"{board['key']}_search_{i}")
            if det.get("ok"):
                print(f"   -> board {board['key']} found from {det['distance_m']:.2f} m (try {i})")
                return det
        return None

    def approach(self, v, board, target, det, max_steps=8):
        """Move in towards the board using the CAMERA's distance (not UWB): steps of at most 0.8 m
        forward, re-detecting after each step, until the camera is `target` m away. Returns the number
        of steps, or None if the board was lost / the vision target is implausible (then don't go on)."""
        key = board["key"]
        bn, be, bd, _ = self.viewpoint(board, target)
        for it in range(1, max_steps + 1):
            depth = det["t_cam"][2]
            if depth - target < 0.2:
                return it - 1
            fwd = min(det["fwd"], 0.8, depth - MIN_CAM_DIST - 0.1)
            right = max(-0.5, min(0.5, det["right"]))
            down = max(-0.5, min(0.5, det["down"]))
            pn, pe, pd = det["pos_at_photo"]
            dn, de, dd = frd_to_ned(fwd, right, down, det["yaw_at_photo"])
            tn, te, td = pn + dn, pe + de, pd + dd
            if math.hypot(tn - bn, te - be) > 1.5 or abs(self.floor_alt(td) + bd) > 1.0:
                print("   !! camera target is > 1.5 m from the planned point (wrong detection?) - not moving in")
                return None
            print(f"   approach #{it}: board {depth:.2f} m away -> fwd {fwd * 100:+.0f}  right {right * 100:+.0f}  "
                  f"down {down * 100:+.0f} cm")
            self.goto(v, f"approach {key} #{it}", tn, te, self.floor_alt(td), det["yaw_at_photo"], 0.4)
            self.hold(v, 0.5)
            det = self.capture(v, board, target, self.out / "align" / f"{key}_approach_{it}")
            if not det.get("ok"):                            # lost it: step back once and look again
                print("   !! board lost - stepping back 0.5 m")
                yaw = det.get("yaw_at_photo", v.yaw)
                bdn, bde, _ = frd_to_ned(-0.5, 0, 0, yaw)
                n0, e0, d0 = v.pos
                self.goto(v, f"approach {key} back", n0 + bdn, e0 + bde, self.floor_alt(d0), yaw, 0.3)
                self.hold(v, 0.5)
                det = self.capture(v, board, target, self.out / "align" / f"{key}_approach_{it}b")
                if not det.get("ok"):
                    return None
        return max_steps

    def skip_board(self, v, board, res, why):
        print(f"   !! {why} - skipping board {board['key']} (no blind approach)")
        res["skipped"] = why
        n, e, d, yaw = self.viewpoint(board, self.far)              # back to the arrival point first
        self.goto(v, f"back off {board['key']}", n, e, -d, yaw, 0.3)
        self.results["boards"].append(res)

    def closeup(self, v, board, res):
        """Move in from the overview distance and take the close-up photo."""
        a, key = self.a, board["key"]
        if a.align:
            v.guard = lambda: self.close_guard(v)
        cu = a.closeup                                          # close-up distance actually flown
        if a.align:
            conv, its = False, 0
            for d in (0.6, a.closeup) if a.closeup < 0.55 else (a.closeup,):
                conv, n_it, last = self.align(v, board, d, f"close{round(d * 100)}cm")
                its += n_it
                if not conv and d != a.closeup:
                    break
            res["closeup_align"] = {"converged": conv, "iterations": its}
        else:                                                    # blind: keep the UWB error away from the props
            cu = max(a.closeup, BLIND_MIN_DIST)
            if cu > a.closeup:
                print(f"   blind close-up limited to {cu:.2f} m (no camera guidance, UWB error ~0.4 m)")
            n, e, d, yaw = self.viewpoint(board, cu)
            self.goto(v, f"close-up {key}", n, e, -d, yaw, 0.2)
        v.phase = f"close-up {key}"
        if a.align and conv:
            res["closeup"] = self.keep_or_capture(v, board, a.closeup, f"board_{key}_closeup", last)
        else:
            self.hold(v, 1.0)
            res["closeup"] = self.capture(v, board, cu, self.out / f"board_{key}_closeup")
        res["closeup_dist_m"] = cu

    def inspect(self, v, board):
        a, key = self.a, board["key"]
        res = {"board": key}
        last, conv = None, False
        if a.align:
            det = self.acquire(v, board)
            res["acquire"] = {"found": bool(det), "from_m": round(det["distance_m"], 2) if det else None}
            if not det:
                return self.skip_board(v, board, res, f"board not seen from {self.far} m")
            steps = self.approach(v, board, a.standoff, det)
            if steps is None:
                return self.skip_board(v, board, res, "board lost while moving in")
            res["approach_steps"] = steps
            try:
                conv, its, last = self.align(v, board, a.standoff, "coarse")
            except BoardLost as why:
                self.retreat(v, board, why)
                return self.skip_board(v, board, res, str(why))
            res["coarse_align"] = {"converged": conv, "iterations": its}
        else:
            n, e, d, yaw = self.viewpoint(board, a.standoff)            # blind: UWB position only
            self.goto(v, f"move in {key}", n, e, -d, yaw, 0.4)
        v.phase = f"inspect {key}"
        res["coarse"] = self.keep_or_capture(v, board, a.standoff, f"board_{key}", last if a.align and conv else None)
        if a.align:                                                     # camera: reset the barometer drift
            self.baro_reset(board, res["coarse"], res)
        if a.closeup > 0 and a.align and not conv:                      # never go closer from an unsteady position
            print("   !! close-up skipped: the drone was not steady at the overview distance")
            res["closeup_abort"] = "overview not converged"
            n, e, d, yaw = self.viewpoint(board, self.far)
            self.goto(v, f"back off {key}", n, e, -d, yaw, 0.3)
        elif a.closeup > 0:
            try:
                self.closeup(v, board, res)
            except BoardLost as why:
                res["closeup_abort"] = str(why)
                self.retreat(v, board, why)
            v.guard = None
            n, e, d, yaw = self.viewpoint(board, self.far)               # back off before climbing
            self.goto(v, f"back off {key}", n, e, -d, yaw, 0.3)
        for k in ("coarse", "closeup"):
            if k in res:
                res[k].pop("R", None)
                res[k].pop("rvec", None)
        self.results["boards"].append(res)

    # ---------------- run
    def run(self):
        legs = self.plan()
        self.print_plan(legs)
        if self.a.dry_run:
            return
        self.out.mkdir(parents=True, exist_ok=True)
        if subprocess.run([sys.executable, "-c", "import cv2"], capture_output=True).returncode != 0:
            raise SystemExit("OpenCV is missing in this Python. Run:  pip install opencv-python")
        if not self.a.no_truth:
            self.truth = TruthReader(self.world)
        t0 = time.time()
        try:
            with open(self.out / "flight_log.csv", "w", newline="") as f:
                v = Vehicle(self.a.url, f)
                v.truth = self.truth
                try:
                    self.fly(v, legs)
                    self.results["completed"] = True
                except (Abort, KeyboardInterrupt) as why:
                    self.results["abort"] = str(why) or "Ctrl+C"
                    print(f"\n!! ABORT: {why or 'Ctrl+C'} -> landing here")
                    self.land(v)
        finally:
            self.results["duration_s"] = round(time.time() - t0, 1)
            (self.out / "results.json").write_text(json.dumps(self.results, indent=2, default=str))
            if self.truth:
                self.truth.close()
        print(f"\nMission {'complete' if self.results['completed'] else 'ABORTED'}. "
              f"Photos, results.json and flight_log.csv in {self.out}")
        if not self.results["completed"]:
            raise SystemExit(1)

    def fly(self, v, legs):
        v.wait_until(lambda: v.pos is not None, 15, "first position")
        if v.armed and v.landed != M.MAV_LANDED_STATE_ON_GROUND:
            raise Abort("vehicle already airborne - land it first")
        home_n, home_e, home_d = v.pos
        self.alt0 = -home_d
        v.crash_alt = self.alt0 + 1.0                     # collision check active above 1 m
        print(f"-> on the pad: n {home_n:.2f}  e {home_e:.2f}  estimated altitude {self.alt0:.2f} m (= floor reference)")
        if math.hypot(home_n, home_e) > 2.0:              # results would not be comparable (and paths differ)
            raise SystemExit(f"!! Drone is {math.hypot(home_n, home_e):.1f} m from the H - not taking off. "
                             "Restart the simulation (~/capstone_sim/start_sim_v3.sh) so it starts on the H.")
        if math.hypot(home_n, home_e) > 1.0:
            print(f"!! Note: drone is {math.hypot(home_n, home_e):.1f} m from the H; the mission still uses "
                  "absolute coordinates (n/e from the H).")
        v.sp = [home_n, home_e, home_d - 0.5, v.yaw]       # gentle lift-off target
        v.phase = "arming"
        for _ in range(RATE_HZ):                           # >1 s of setpoints before OFFBOARD
            v.tick()
        v.cmd(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6)
        v.cmd(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        v.wait_until(lambda: v.armed and v.mode == "OFFBOARD", 10, "armed + OFFBOARD")
        print("-> armed, OFFBOARD")
        for ph, n, e, alt, yaw, spd in legs:
            if ph.startswith("inspect"):
                key = ph.split()[-1]
                self.inspect(v, next(b for b in self.boards if b["key"] == key))
                continue
            if ph == "climb":                               # first climb: straight up from where we are
                n, e = home_n, home_e
            self.goto(v, ph, n, e, alt, yaw, spd)
        self.land(v)

    def land(self, v):
        v.phase = "land"
        v.guard = None
        v.sp = None                                         # stop OFFBOARD stream; PX4 takes over
        v.cmd(M.MAV_CMD_NAV_LAND)
        try:
            v.wait_until(lambda: not v.armed, 60, "landed + disarmed")
            print("-> landed, disarmed")
        except Abort as why:
            print(f"!! {why}")


def main():
    ap = argparse.ArgumentParser(description="Autonomous bolt-inspection mission (PX4 SITL, MAVLink)")
    ap.add_argument("--url", default="udpin:0.0.0.0:14540")
    ap.add_argument("--ground-truth", default="~/capstone_sim/world_gen/factory_v2_ground_truth.json")
    ap.add_argument("--order", nargs="+", default=["left", "center", "right"])
    ap.add_argument("--cruise-alt", type=float, default=7.5, help="transit altitude (m)")
    ap.add_argument("--speed", type=float, default=1.5, help="horizontal speed (m/s)")
    ap.add_argument("--vz", type=float, default=0.8, help="vertical speed (m/s)")
    ap.add_argument("--wp-timeout", type=float, default=30, help="max s to settle at a waypoint")
    ap.add_argument("--standoff", type=float, default=1.0, help="camera-to-board distance for the overview photo (m)")
    ap.add_argument("--approach", type=float, default=2.5,
                    help="arrive this far (camera-board, m) and only move in once the camera sees the board "
                         "(with --align); without --align the drone moves in blind, as before")
    ap.add_argument("--closeup", type=float, default=0.60, help="camera-to-board distance of the close-up (m), 0 = none")
    ap.add_argument("--align", action="store_true", help="camera centring at each board")
    ap.add_argument("--align-tol", type=float, default=0.08,
                    help="minimum alignment tolerance (m); below the UWB position noise the drone only hunts")
    ap.add_argument("--align-rel-tol", type=float, default=0.15,
                    help="alignment done when camera error < this x distance (0.15 -> 15 cm at 1 m, 5 cm at 0.35 m)")
    ap.add_argument("--align-strict", action="store_true", help="old rule: error < --align-tol and no yaw correction")
    ap.add_argument("--align-step", type=float, default=0.5, help="max correction per alignment step (m)")
    ap.add_argument("--tag", default="", help="free text stored in results.json (e.g. the UWB settings)")
    ap.add_argument("--no-truth", action="store_true", help="do not read Gazebo's true pose")
    ap.add_argument("--out-dir", default="~/capstone_sim/missions")
    ap.add_argument("--dry-run", action="store_true", help="print the plan, do not fly")
    a = ap.parse_args()
    if a.closeup and a.closeup < MIN_CAM_DIST:
        ap.error(f"--closeup must be >= {MIN_CAM_DIST} m (propeller clearance)")
    Mission(a).run()


if __name__ == "__main__":
    main()
