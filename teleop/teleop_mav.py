#!/usr/bin/env python3
"""
teleop_mav.py - keyboard teleop for PX4 SITL over MAVLink (no ROS needed).

How it flies
  The script streams OFFBOARD *position* setpoints (local NED frame) at 20 Hz.
  Each key press moves the target by a fixed step, so the drone holds its
  position whenever no key is pressed - precise enough for bolt inspection.

  PX4 local NED frame: x = North, y = East, z = Down (altitude = -z).
  Arrow keys move relative to the drone's heading (body frame), the script
  rotates that into NED before sending.

Keys
  t        arm + take off to 1.0 m (offboard)
  arrows   forward / back / left / right   (0.25 m per press)
  w / s    up / down                       (0.20 m per press)
  a / d    yaw left / right                (10 deg per press)
  h        hold: target = current position
  p        save a camera photo (+ pose .json), opens in Preview
  l        land (PX4 AUTO.LAND, disarms by itself)
  x        disarm (only works on the ground)
  q        quit (lands first if airborne)

Run (Mac):
  cd ~/PX4-Autopilot && source .venv/bin/activate
  python ~/capstone_sim/teleop/teleop_mav.py
"""
import argparse
import codecs
import json
import math
import os
import re
import select
import struct
import subprocess
import sys
import termios
import time
import tty
import zlib
from datetime import datetime
from pathlib import Path

from pymavlink import mavutil

M = mavutil.mavlink
# PX4 starts Gazebo bound to localhost. Without this, `gz topic` in another terminal finds
# no topics at all (Gazebo discovery). Inherited by the photo subprocess.
os.environ.setdefault("GZ_IP", "127.0.0.1")
RATE_HZ = 20
STEP_XY, STEP_Z, STEP_YAW = 0.25, 0.20, math.radians(10)
TAKEOFF_ALT = 1.0
MAX_LEAD = 1.5            # m: target never runs further than this ahead of the drone
MIN_ALT, MAX_ALT = 0.3, 10.0
# position + yaw only: ignore velocity (bits 3-5), acceleration (6-8), yaw rate (11)
TYPE_MASK_POS_YAW = 0b0000_1001_1111_1000

PX4_MAIN = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO", 5: "ACRO", 6: "OFFBOARD", 7: "STAB"}
PX4_AUTO = {2: "TAKEOFF", 3: "LOITER", 4: "MISSION", 5: "RTL", 6: "LAND"}


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ------------------------------------------------------------------ camera (from add_teleop_photo.py)
def _png_chunk(kind, data):
    return struct.pack(">I", len(data)) + kind + data + struct.pack(">I", zlib.crc32(kind + data))


def decode_gz_image(message):
    """Turn the text output of `gz topic -e -n 1` for a gz.msgs.Image into PNG bytes."""
    def field(name):
        m = re.search(rb"^" + name + rb":[ \t]*(.+)$", message, re.MULTILINE)
        if not m:
            raise ValueError(f"camera frame is missing {name.decode()}")
        return m.group(1).strip()

    width, height, step = int(field(b"width")), int(field(b"height")), int(field(b"step"))
    fmt = field(b"pixel_format_type")
    formats = {b"L_INT8": (1, 0), b"RGB_INT8": (3, 2), b"BGR_INT8": (3, 2),
               b"RGBA_INT8": (4, 6), b"BGRA_INT8": (4, 6)}
    if fmt not in formats:
        raise ValueError(f"unsupported pixel format {fmt.decode()}")
    ch, color_type = formats[fmt]
    data = field(b"data")
    pixels = codecs.escape_decode(data[1:-1])[0]
    if len(pixels) != step * height:
        raise ValueError("incomplete camera frame")
    rows = bytearray()
    for start in range(0, len(pixels), step):
        row = bytearray(pixels[start:start + width * ch])
        if fmt in (b"BGR_INT8", b"BGRA_INT8"):
            row[0::ch], row[2::ch] = row[2::ch], row[0::ch]
        rows += b"\x00" + row
    hdr = struct.pack(">IIBBBBB", width, height, 8, color_type, 0, 0, 0)
    return (b"\x89PNG\r\n\x1a\n" + _png_chunk(b"IHDR", hdr) + _png_chunk(b"IDAT", zlib.compress(rows))
            + _png_chunk(b"IEND", b"")), (width, height)


def image_stamp(msg):
    """Simulation time at which the image was rendered (s), or None."""
    from gz_truth import image_stamp as f
    return f(msg)


def find_image_topic(world):
    """Camera topic: prefer one in the given world, else any .../image topic
    (PX4 may start the world under another name, e.g. 'default')."""
    try:
        out = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, timeout=10).stdout
    except (OSError, subprocess.TimeoutExpired):
        return None
    topics = [t for t in out.split() if t.endswith("/image")]
    preferred = [t for t in topics if f"/world/{world}/" in t]
    return (preferred or topics or [None])[0]


def snapshot(world, stem, pose_json):
    """Runs in its own process (teleop_mav.py --snap ...). Prints one result line."""
    stem = Path(stem)
    topic = find_image_topic(world)
    if not topic:
        print("Photo failed: no camera topic (gz topic -l shows no .../image). Is gz_x500_mono_cam running?")
        return 1
    try:
        frame = subprocess.check_output(["gz", "topic", "-e", "-n", "1", "-t", topic],
                                        stderr=subprocess.PIPE, timeout=10)
        png, (w, h) = decode_gz_image(frame)
        stem.parent.mkdir(parents=True, exist_ok=True)
        stem.with_suffix(".png").write_bytes(png)
        stem.with_suffix(".json").write_text(json.dumps(
            {"time": datetime.now().isoformat(), "topic": topic, "size": [w, h],
             "sim_stamp": image_stamp(frame), "pose_ned": json.loads(pose_json)}, indent=2))
        print(f"Photo saved: {stem.with_suffix('.png')} ({w}x{h})")
        return 0
    except subprocess.TimeoutExpired:
        print("Photo failed: no camera frame within 10 s")
    except (OSError, ValueError, subprocess.CalledProcessError) as err:
        print(f"Photo failed: {err}")
    return 1


# ------------------------------------------------------------------ teleop
class Teleop:
    def __init__(self, a):
        self.a = a
        self.log_lines = []
        print(f"Connecting to PX4 on {a.url} ...")
        self.mav = mavutil.mavlink_connection(a.url, source_system=245)
        hb = self.mav.wait_heartbeat(timeout=30)
        if hb is None:
            sys.exit("No heartbeat from PX4. Is the simulation running (pxh> prompt)?")
        print(f"Heartbeat from system {self.mav.target_system}, component {self.mav.target_component}")
        for msg_id, hz in ((M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20), (M.MAVLINK_MSG_ID_ATTITUDE, 20),
                           (M.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 2)):
            self.command(M.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz, quiet=True)
        self.pos = None          # (n, e, d)
        self.yaw = 0.0
        self.armed = False
        self.mode = "?"
        self.landed_state = 0
        self.target = None       # [n, e, d, yaw]
        self.streaming = False
        self.snap_proc = None
        self._kbuf = ""

    # ---- helpers
    def log(self, text):
        sys.stdout.write("\r\033[K" + text + "\n")
        sys.stdout.flush()

    def command(self, cmd, p1=0, p2=0, p3=0, p4=0, p5=0, p6=0, p7=0, quiet=False):
        self.mav.mav.command_long_send(self.mav.target_system, self.mav.target_component,
                                       cmd, 0, p1, p2, p3, p4, p5, p6, p7)
        if not quiet:
            self.log(f"-> command {cmd} sent")

    def poll(self):
        while True:
            m = self.mav.recv_match(blocking=False)
            if m is None:
                return
            t = m.get_type()
            if t == "LOCAL_POSITION_NED":
                self.pos = (m.x, m.y, m.z)
            elif t == "ATTITUDE":
                self.yaw = m.yaw
            elif t == "HEARTBEAT" and m.get_srcComponent() == 1 and m.type != M.MAV_TYPE_GCS:
                self.armed = bool(m.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                main, sub = (m.custom_mode >> 16) & 0xFF, (m.custom_mode >> 24) & 0xFF
                self.mode = PX4_AUTO.get(sub, f"AUTO{sub}") if main == 4 else PX4_MAIN.get(main, str(main))
            elif t == "EXTENDED_SYS_STATE":
                self.landed_state = m.landed_state
            elif t == "COMMAND_ACK" and m.command not in (M.MAV_CMD_SET_MESSAGE_INTERVAL,):
                res = mavutil.mavlink.enums["MAV_RESULT"][m.result].name.replace("MAV_RESULT_", "")
                self.log(f"<- ACK command {m.command}: {res}")
            elif t == "STATUSTEXT":
                self.log(f"<- PX4: {m.text}")

    def send_setpoint(self):
        n, e, d, yaw = self.target
        self.mav.mav.set_position_target_local_ned_send(
            0, self.mav.target_system, self.mav.target_component, M.MAV_FRAME_LOCAL_NED,
            TYPE_MASK_POS_YAW, n, e, d, 0, 0, 0, 0, 0, 0, yaw, 0)

    def clamp_target(self):
        """Keep the target within MAX_LEAD of the drone and inside altitude limits."""
        n, e, d, yaw = self.target
        pn, pe, pd = self.pos
        dn, de, dd = n - pn, e - pe, d - pd
        dist = math.sqrt(dn * dn + de * de + dd * dd)
        if dist > MAX_LEAD:
            k = MAX_LEAD / dist
            n, e, d = pn + dn * k, pe + de * k, pd + dd * k
        d = min(-MIN_ALT, max(-MAX_ALT, d))
        self.target = [n, e, d, wrap(yaw)]

    def hold_here(self):
        self.target = [self.pos[0], self.pos[1], self.pos[2], self.yaw]

    # ---- actions
    def takeoff(self):
        if self.pos is None:
            self.log("No position yet - wait a moment and try again.")
            return
        if self.armed and self.landed_state == M.MAV_LANDED_STATE_IN_AIR:
            self.log("Already flying - use w/s to change altitude")
            return
        self.target = [self.pos[0], self.pos[1], self.pos[2] - TAKEOFF_ALT, self.yaw]
        self.streaming = True
        self.log(f"Takeoff: streaming setpoints, target altitude {TAKEOFF_ALT:.1f} m")
        # PX4 only accepts OFFBOARD after it has received setpoints for a while (>2 Hz)
        t_end = time.time() + 1.0
        while time.time() < t_end:
            self.send_setpoint()
            self.poll()
            time.sleep(1.0 / RATE_HZ)
        self.command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, 6)  # 6 = OFFBOARD
        self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        self._loop_mark = time.time()   # setpoints were streamed during the wait: not a stall

    def land(self):
        self.streaming = False
        self.command(M.MAV_CMD_NAV_LAND)
        self.log("Landing (AUTO.LAND) - PX4 disarms after touchdown")

    def photo(self):
        if self.snap_proc is not None:
            self.log("Photo already in progress")
            return
        pose = None
        if self.pos:
            pose = {"n": round(self.pos[0], 3), "e": round(self.pos[1], 3), "alt": round(-self.pos[2], 3),
                    "yaw_deg": round(math.degrees(self.yaw), 1)}
        stem = Path(self.a.photo_dir).expanduser() / f"x500_{datetime.now():%Y%m%d_%H%M%S_%f}"
        # Separate process: the heavy image decoding must never block the 20 Hz setpoint loop
        # (a thread would share Python's GIL with the control loop).
        self.snap_proc = subprocess.Popen(
            [sys.executable, str(Path(__file__).resolve()), "--snap", self.a.world, str(stem), json.dumps(pose)],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, text=True)
        self.log("Photo: capturing ...")

    def check_photo(self):
        if self.snap_proc is None or self.snap_proc.poll() is None:
            return
        out = (self.snap_proc.stdout.read() or "").strip()
        ok = self.snap_proc.returncode == 0
        self.snap_proc = None
        self.log(out or ("Photo done" if ok else "Photo failed"))
        if ok and self.a.open_photos and sys.platform == "darwin":
            png = out.split("Photo saved: ", 1)[-1].split(" (", 1)[0]
            subprocess.Popen(["open", "-g", png])     # -g: show in Preview without stealing keyboard focus

    def nudge(self, fwd=0.0, right=0.0, up=0.0, dyaw=0.0):
        if not self.streaming or self.target is None:
            self.log("Not in offboard flight - press t to take off first")
            return
        n, e, d, yaw = self.target
        c, s = math.cos(yaw), math.sin(yaw)            # body (fwd, right) -> NED (north, east)
        self.target = [n + fwd * c - right * s, e + fwd * s + right * c, d - up, yaw + dyaw]
        self.clamp_target()

    # ---- keyboard
    def read_keys(self):
        """Unbuffered read: returns a list of keys; arrows come as one item 'ESC[A'..'ESC[D'.
        (Buffered sys.stdin.read() swallows the rest of an arrow sequence.)"""
        fd = sys.stdin.fileno()
        if not select.select([fd], [], [], 0)[0]:
            return []
        buf = self._kbuf + os.read(fd, 64).decode(errors="ignore")
        keys, i = [], 0
        while i < len(buf):
            if buf[i] == "\x1b":
                if len(buf) - i < 3:          # incomplete arrow sequence: wait for the rest
                    break
                keys.append(buf[i:i + 3])
                i += 3
            else:
                keys.append(buf[i])
                i += 1
        self._kbuf = buf[i:]
        return keys

    def handle(self, k):
        arrows = {"\x1b[A": (STEP_XY, 0), "\x1b[B": (-STEP_XY, 0),
                  "\x1b[C": (0, STEP_XY), "\x1b[D": (0, -STEP_XY)}
        if k in arrows:
            self.nudge(fwd=arrows[k][0], right=arrows[k][1])
        elif k.lower() == "w":
            self.nudge(up=STEP_Z)
        elif k.lower() == "s":
            self.nudge(up=-STEP_Z)
        elif k.lower() == "a":
            self.nudge(dyaw=-STEP_YAW)
        elif k.lower() == "d":
            self.nudge(dyaw=STEP_YAW)
        elif k.lower() == "t":
            self.takeoff()
        elif k.lower() == "h" and self.pos:
            self.hold_here()
            self.log("Hold: target = current position")
        elif k.lower() == "l":
            self.land()
        elif k.lower() == "x":
            self.command(M.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        elif k.lower() == "p":
            self.photo()
        elif k.lower() == "q" or k == "\x03":
            return False
        return True

    def status(self):
        if self.pos is None:
            s = "waiting for position..."
        else:
            n, e, d = self.pos
            s = (f"N{n:6.2f} E{e:6.2f} alt{-d:5.2f} yaw{math.degrees(self.yaw):5.0f} "
                 f"{'ARMED' if self.armed else 'disarm'} {self.mode}")
            if self.target and self.streaming:
                s += f" tgt{-self.target[2]:5.2f}"
        sys.stdout.write("\r\033[K" + s)
        sys.stdout.flush()

    def run(self):
        print("Keys" + __doc__.split("Keys", 1)[1].split("Run (Mac)")[0])
        old = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        last_status = 0.0
        self._loop_mark = time.time()
        try:
            while True:
                t0 = time.time()
                if t0 - self._loop_mark > 0.2 and self.streaming:
                    self.log(f"WARNING: control loop stalled {1000 * (t0 - self._loop_mark):.0f} ms (setpoints paused)")
                self._loop_mark = t0
                self.poll()
                self.check_photo()
                if not all(self.handle(k) for k in self.read_keys()):
                    break
                if self.streaming and self.target is not None:
                    self.send_setpoint()
                if t0 - last_status > 0.25:
                    self.status()
                    last_status = t0
                time.sleep(max(0.0, 1.0 / RATE_HZ - (time.time() - t0)))
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            if self.armed and self.landed_state != M.MAV_LANDED_STATE_ON_GROUND:
                self.log("Quit while airborne -> landing")
                self.land()
            print()


def main():
    ap = argparse.ArgumentParser(description="PX4 keyboard teleop over MAVLink")
    ap.add_argument("--url", default="udpin:0.0.0.0:14540",
                    help="MAVLink connection (PX4 SITL offboard port 14540)")
    ap.add_argument("--world", default="factory_v2", help="Gazebo world name (for the camera topic)")
    ap.add_argument("--photo-dir", default="~/capstone_sim/photos")
    ap.add_argument("--no-open", dest="open_photos", action="store_false",
                    help="do not open new photos in Preview (macOS)")
    ap.add_argument("--snap", nargs=3, metavar=("WORLD", "STEM", "POSE_JSON"), help=argparse.SUPPRESS)
    a = ap.parse_args()
    if a.snap:
        sys.exit(snapshot(*a.snap))
    Teleop(a).run()


if __name__ == "__main__":
    main()
