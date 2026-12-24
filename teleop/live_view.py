#!/usr/bin/env python3
"""
live_view.py - drone camera view with the OpenCV board detection drawn on top.

Shows the camera of x500_mono_cam with:
  * green outline + cross   = board found by board_align.detect (solvePnP)
  * magenta circles 01-12   = expected bolt positions
  * red dot / green dot     = image centre / board centre; dashed x and y legs + solid offset line (mm, px)
  * top text                = distance / offset / yaw error from solvePnP
  * bottom text             = true position (Gazebo) and latest UWB error (from uwb/logs)

Read-only: it never sends commands, so it can run next to the mission.
Frames: Gazebo's Python bindings if they import (full frame rate), otherwise one long-running
grab of the newest frame at a time via `gz topic -n 1` (~2 fps, but never delayed).

  python ~/capstone_sim/teleop/live_view.py                 # just watch
  python ~/capstone_sim/teleop/live_view.py --record        # also save an .mp4 for the slides
  python ~/capstone_sim/teleop/live_view.py --wait         # started by start_sim_v3.sh: waits for the camera
When the mission saves an inspection photo (board_*.png) a green PHOTO TAKEN banner appears with the
file path, and macOS shows a notification.
Keys (camera window focused): s = save frame, q = quit
"""
import argparse
import glob
import os
import re
import threading
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE))
os.environ.setdefault("GZ_IP", "127.0.0.1")

from board_align import annotate, detect, frame_centre_dot          # noqa: E402
from gz_truth import TruthReader, image_stamp                  # noqa: E402
from teleop_mav import find_image_topic           # noqa: E402


def to_bgr(width, height, step, raw, fmt=""):
    """Raw gz image bytes -> OpenCV BGR array (no PNG round trip)."""
    ch = step // width
    a = np.frombuffer(raw, np.uint8)[: step * height].reshape(height, step)[:, : width * ch]
    a = a.reshape(height, width, ch)
    if ch == 1:
        return cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    if "BGR" in fmt:
        return a[:, :, :3].copy()
    return cv2.cvtColor(a[:, :, :3], cv2.COLOR_RGB2BGR)


class FrameSource:
    """Keeps only the newest camera frame. Tries gz-transport (Python), falls back to `gz topic -e`."""

    def __init__(self, topic):
        self.topic, self.lock, self.latest, self.count, self.stop = topic, threading.Lock(), None, 0, False
        self.stamp, self.t_recv = None, 0.0          # of the frame last returned by get()
        self.backend = self._try_transport() or self._start_cli()

    def _try_transport(self):
        for extra in glob.glob("/opt/homebrew/lib/python3*/site-packages") + glob.glob("/usr/local/lib/python3*/site-packages"):
            if extra not in sys.path:
                sys.path.append(extra)
        try:
            from gz.transport13 import Node
            from gz.msgs10.image_pb2 import Image
        except Exception:                                    # noqa: BLE001 - any import problem -> fallback
            return None
        self.node = Node()

        def cb(msg):
            with self.lock:
                self.latest = (msg.width, msg.height, msg.step, bytes(msg.data), "",
                               msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9, time.time())
                self.count += 1
        if not self.node.subscribe(Image, self.topic, cb):
            return None
        return "gz-transport (Python)"

    def _start_cli(self):
        threading.Thread(target=self._grab_loop, daemon=True).start()
        return "gz topic (newest frame only)"

    def _grab_loop(self):
        """Grab ONE fresh frame at a time (`gz topic -n 1`). A continuous `gz topic -e` stream
        cannot print 1280x960 frames as fast as Gazebo publishes them, so it queues up and the
        picture lags further and further behind. One-at-a-time = lower fps but never stale."""
        num = re.compile(rb"^(width|height|step):\s*(\d+)", re.M)
        fmt_re = re.compile(rb"^pixel_format_type:\s*(\S+)", re.M)
        data_re = re.compile(rb"^data:\s*(.+)$", re.M)
        while not self.stop:
            if getattr(self, "paused", False):                 # vision tracker: nothing to look at
                time.sleep(0.1)
                continue
            try:
                out = subprocess.check_output(["gz", "topic", "-e", "-n", "1", "-t", self.topic],
                                              stderr=subprocess.DEVNULL, timeout=10)
            except (subprocess.SubprocessError, OSError):
                time.sleep(0.5)
                continue
            fields = {k.decode(): int(v) for k, v in num.findall(out)}
            fm, dm = fmt_re.search(out), data_re.search(out)
            if fm and dm and {"width", "height", "step"} <= fields.keys():
                fields["fmt"], fields["data"] = fm.group(1).decode(), dm.group(0)
                fields["stamp"], fields["t_recv"] = image_stamp(out), time.time()
                with self.lock:
                    self.latest = fields
                    self.count += 1

    def get(self):
        """Newest frame as BGR, or None if nothing new since the last call."""
        with self.lock:
            item, self.latest = self.latest, None
        if item is None:
            return None
        if isinstance(item, tuple):
            w, h, step, raw, fmt, self.stamp, self.t_recv = item
        else:
            d = item["data"].strip()
            raw = __import__("codecs").escape_decode(d[d.index(b'"') + 1:d.rindex(b'"')])[0]
            w, h, step, fmt = item["width"], item["height"], item["step"], item["fmt"]
            self.stamp, self.t_recv = item["stamp"], item["t_recv"]
        if len(raw) < step * h:
            return None
        return to_bgr(w, h, step, raw, fmt)

    def close(self):
        self.stop = True


def last_uwb_row(log_dir):
    """Latest line of the newest uwb_*.csv (written by virtual_uwb.py), or None."""
    logs = sorted(log_dir.glob("uwb_*.csv"), key=os.path.getmtime)
    if not logs or time.time() - logs[-1].stat().st_mtime > 10:
        return None
    with open(logs[-1], "rb") as f:
        f.seek(0, 2)
        f.seek(max(0, f.tell() - 400))
        lines = f.read().decode(errors="ignore").strip().splitlines()
    parts = lines[-1].split(",") if lines else []
    return parts if len(parts) >= 10 else None


class PhotoWatcher:
    """Notices new inspection photos (board_*.png, not the _det overlays or align/ steps) under
    ~/capstone_sim/tests and ~/capstone_sim/missions."""

    def __init__(self, roots, show_s=5.0):
        self.roots, self.show_s, self.t_scan = roots, show_s, 0.0
        self.seen = set(self._scan())
        self.banner, self.t_banner = None, 0.0

    def _scan(self):
        for r in self.roots:
            if r.exists():
                for f in r.glob("**/board_*.png"):
                    if not f.stem.endswith("_det") and "align" not in f.parts:
                        yield f

    def poll(self):
        if time.time() - self.t_scan < 1.0:
            return
        self.t_scan = time.time()
        new = sorted(set(self._scan()) - self.seen, key=os.path.getmtime)
        for f in new:
            self.seen.add(f)
            short = str(f).replace(str(Path.home()), "~")
            print(f"PHOTO TAKEN: {short}", flush=True)
            subprocess.Popen(["osascript", "-e", f'display notification "{short}" with title '
                              f'"Drone photo taken: {f.stem}" sound name "Tink"'],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.banner, self.t_banner = (f.stem, short), time.time()

    def draw(self, img):
        if not self.banner or time.time() - self.t_banner > self.show_s:
            return
        name, short = self.banner
        h, w = img.shape[:2]
        cv2.rectangle(img, (0, 0), (w - 1, h - 1), (60, 220, 60), 12)            # green frame = photo
        box_w = min(w - 40, 40 + 13 * max(len(short), 20))
        x0 = (w - box_w) // 2
        cv2.rectangle(img, (x0, 50), (x0 + box_w, 140), (30, 140, 30), -1)
        cv2.putText(img, f"PHOTO TAKEN: {name}", (x0 + 20, 88), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (255, 255, 255), 2)
        cv2.putText(img, short, (x0 + 20, 124), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)


def hud(img, lines, y0):
    for i, (txt, col) in enumerate(lines):
        y = y0 + 26 * i
        cv2.putText(img, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (0, 0, 0), 4)
        cv2.putText(img, txt, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.65, col, 2)


def main():
    ap = argparse.ArgumentParser(description="Live drone camera with board detection overlay")
    ap.add_argument("--world", default="factory_v2")
    ap.add_argument("--model", default="x500_mono_cam_0")
    ap.add_argument("--record", action="store_true", help="save an .mp4 in ~/capstone_sim/videos")
    ap.add_argument("--scale", type=float, default=0.75, help="window size factor")
    ap.add_argument("--wait", action="store_true", help="wait (up to 10 min) for the simulation's camera")
    a = ap.parse_args()

    topic = find_image_topic(a.world)
    t_end = time.time() + 600
    while a.wait and not topic and time.time() < t_end:
        print("waiting for the drone camera ...", flush=True)
        time.sleep(5)
        topic = find_image_topic(a.world)
    if not topic:
        sys.exit("No camera topic. Is the simulation (gz_x500_mono_cam) running?")
    src = FrameSource(topic)
    print(f"Camera: {topic}  via {src.backend}")
    truth = TruthReader(a.world, a.model)
    log_dir = ROOT / "uwb" / "logs"
    writer, t_start, frames = None, time.time(), 0
    rec_fps, next_rec = 10.0, None
    snaps = ROOT / "videos"
    win = "Drone camera (q = quit, s = save)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    photos = PhotoWatcher([ROOT / "tests", ROOT / "missions"])

    while True:
        try:
            img = src.get()
        except (ValueError, IndexError) as err:
            print(f"frame failed: {err}")
            img = None
        if img is None:
            if (cv2.waitKey(10) & 0xFF) == ord("q"):
                break
            continue

        det = detect(img)
        if det is not None:
            img = annotate(img, det)
        else:
            c = (img.shape[1] // 2, img.shape[0] // 2)
            frame_centre_dot(img)
            hud(img, [("no board in view", (0, 200, 255))], 24)

        lines = []
        if truth.fresh():
            x, y, z = truth.pos
            lines.append((f"true  n {y:6.2f}  e {x:6.2f}  alt {z:5.2f} m", (255, 255, 255)))
        row = last_uwb_row(log_dir)
        if row:
            try:
                n, e, alt, err = float(row[4]), float(row[5]), float(row[6]), float(row[7])
                col = (80, 220, 80) if err < 0.15 else (0, 200, 255) if err < 0.30 else (60, 60, 255)
                lines.append((f"UWB   n {n:6.2f}  e {e:6.2f}  alt {alt:5.2f} m   error {err * 100:5.1f} cm", col))
            except ValueError:
                pass
        else:
            lines.append(("UWB: no live log (virtual_uwb.py not running?)", (180, 180, 180)))
        frames += 1
        fps = frames / max(time.time() - t_start, 1e-3)
        lines.append((f"{datetime.now():%H:%M:%S}   {fps:.1f} fps", (180, 180, 180)))
        hud(img, lines, img.shape[0] - 26 * len(lines) - 6)
        photos.poll()
        photos.draw(img)

        if a.record:
            now = time.time()
            if writer is None:
                snaps.mkdir(exist_ok=True)
                path = snaps / datetime.now().strftime("cam_%Y%m%d_%H%M%S.mp4")
                writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), rec_fps,
                                         (img.shape[1], img.shape[0]))
                next_rec = now
                print(f"Recording to {path} (real-time speed)")
            while next_rec <= now:                       # repeat the frame to keep real-time playback
                writer.write(img)
                next_rec += 1.0 / rec_fps

        view = cv2.resize(img, None, fx=a.scale, fy=a.scale) if a.scale != 1 else img
        cv2.imshow(win, view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key == ord("s"):
            snaps.mkdir(exist_ok=True)
            p = snaps / datetime.now().strftime("frame_%Y%m%d_%H%M%S.png")
            cv2.imwrite(str(p), img)
            print(f"saved {p}")

    if writer:
        writer.release()
    truth.close()
    src.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
