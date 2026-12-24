#!/usr/bin/env python3
"""
webcam_align.py - test the drone's OpenCV board detection (teleop/board_align.py) with the Mac camera
and the real test board, moved by hand.

Same detector as the simulation: white plate + yellow bar in the middle (tab on its left) -> solvePnP ->
distance, centre offset, yaw, 12 expected bolt positions. Only the camera model changes.

  python ~/capstone_sim/tools/webcam_align.py
  python ~/capstone_sim/tools/webcam_align.py --camera 1          # other camera (e.g. iPhone Continuity)

Keys (camera window focused):
  c      calibrate: hold the board square to the camera at --cal-dist (default 0.50 m, tape-measured
         from the lens to the plate), then press c. Fixes the focal length -> distances become correct.
         Saved in tools/webcam_cal.json and reused next time.
  + / -  white threshold (raise if the background is detected as plate, lower if the plate is missed)
  m      show the white / bar masks (to tune the threshold)
  d      show / hide the tuning line (white threshold, focal length); hidden by default
  s      save the current frame + overlay in photos/webcam/
  q      quit
Tips: the bar's tab marks the board's left (an upside-down board is recognised too); even, bright light;
a dark background behind the white plate helps.
"""
import argparse
import json
import math
import sys
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT / "teleop"))
import board_align as ba                       # noqa: E402

CAL_FILE = HERE / "webcam_cal.json"


def set_camera(w, h, fx):
    """Point board_align's camera model at the webcam (its functions read these module globals)."""
    ba.W_IMG, ba.H_IMG, ba.FX = w, h, fx
    ba.K = np.array([[fx, 0, (w - 1) / 2], [0, fx, (h - 1) / 2], [0, 0, 1]], dtype=np.float64)


def text(img, s, y, col=(255, 255, 255), scale=0.65):
    ba._label(img, s, (14, y), col, scale)          # text on a dark box: readable in screenshots


def main():
    ap = argparse.ArgumentParser(description="Board detection test with the Mac camera")
    ap.add_argument("--camera", type=int, default=0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    ap.add_argument("--hfov", type=float, default=68.0, help="horizontal FOV guess (deg) until calibrated")
    ap.add_argument("--cal-dist", type=float, default=0.50, help="board distance for calibration (m)")
    ap.add_argument("--white-v", type=int, default=170, help="min brightness of the white plate (sim: 205)")
    a = ap.parse_args()

    cap = cv2.VideoCapture(a.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.height)
    ok, img = cap.read()
    if not ok:
        sys.exit("No camera image. Allow camera access for Terminal (System Settings > Privacy & Security > "
                 "Camera) or try --camera 1.")
    h, w = img.shape[:2]
    fx, src = (w / 2) / math.tan(math.radians(a.hfov) / 2), f"guess (HFOV {a.hfov:.0f} deg)"
    if CAL_FILE.exists():
        cal = json.loads(CAL_FILE.read_text())
        if cal.get("width") == w and cal.get("height") == h:
            fx, src = cal["fx"], f"calibrated {cal.get('date', '')}"
    set_camera(w, h, fx)
    print(f"Camera {a.camera}: {w}x{h}, fx {fx:.0f} px ({src})")

    white_v, show_mask, dist_avg, show_debug = a.white_v, False, None, False
    out_dir = ROOT / "photos" / "webcam"
    win = "Board test - Mac camera (c = calibrate, +/- = white, m = masks, d = info, s = save, q = quit)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    t_msg, msg = 0.0, ""

    while True:
        ok, img = cap.read()
        if not ok:
            time.sleep(0.05)
            continue
        det = ba.detect(img, white_v=white_v)
        view = img.copy()
        if det is not None:
            view = ba.annotate(img, det, header=False)      # own summary lines below
            bolts = ba.bolts_in_view(det)
            d = det["distance_m"]
            dist_avg = d if dist_avg is None else 0.8 * dist_avg + 0.2 * d
            ox, oy = det["centre_offset_mm"]
            centred = math.hypot(ox, oy) < max(20.0, 0.05 * d * 1000) and abs(det["yaw_err_deg"]) < 5
            text(view, f"distance {dist_avg * 100:5.1f} cm   bolts in view {bolts['bolts_visible']}/12   "
                       f"bolt head {bolts['head_px']:.0f} px", 56)
            text(view, "CENTRED" if centred else
                 f"move board: {'left' if ox > 0 else 'right'} {abs(ox):.0f} mm, {'up' if oy > 0 else 'down'} "
                 f"{abs(oy):.0f} mm, turn {det['yaw_err_deg']:+.0f} deg",
                 88, (80, 230, 80) if centred else (0, 200, 255))
        else:
            dist_avg = None
            ba.frame_centre_dot(view)
            text(view, "no board (white plate with the yellow bar)", 30, (0, 200, 255))
        if show_debug:                                  # d = tuning info (hidden for clean screenshots)
            text(view, f"white threshold {white_v}   fx {ba.FX:.0f} px ({src})", h - 16, (200, 200, 200), 0.55)
        if msg and time.time() - t_msg < 3:
            text(view, msg, h - 48, (80, 230, 80))

        if show_mask:
            hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
            white = cv2.inRange(hsv, (0, 0, white_v), (180, 40, 255))
            bar = (cv2.inRange(hsv, (0, 120, 110), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 110), (180, 255, 255))
                   | cv2.inRange(hsv, (15, 120, 110), (35, 255, 255)))
            masks = cv2.merge([np.zeros_like(white), bar, white])      # white plate = red, bar = green
            view = np.hstack([view, masks])
        cv2.imshow(win, view)

        key = cv2.waitKey(1) & 0xFF
        if key == ord("q"):
            break
        if key in (ord("+"), ord("=")):
            white_v = min(250, white_v + 5)
        if key in (ord("-"), ord("_")):
            white_v = max(80, white_v - 5)
        if key == ord("m"):
            show_mask = not show_mask
        if key == ord("d"):
            show_debug = not show_debug
        if key == ord("c"):
            if det is None:
                msg, t_msg = "calibration needs the board in view", time.time()
            else:
                fx = ba.FX * a.cal_dist / dist_avg
                set_camera(w, h, fx)
                src = f"calibrated {datetime.now():%Y-%m-%d}"
                CAL_FILE.write_text(json.dumps({"fx": fx, "width": w, "height": h, "cal_dist_m": a.cal_dist,
                                                "date": f"{datetime.now():%Y-%m-%d}"}, indent=2))
                dist_avg = None
                msg, t_msg = f"calibrated: fx = {fx:.0f} px (HFOV {math.degrees(2 * math.atan(w / 2 / fx)):.0f} deg)", time.time()
                print(msg, "->", CAL_FILE)
        if key == ord("s"):
            out_dir.mkdir(parents=True, exist_ok=True)
            stem = out_dir / datetime.now().strftime("webcam_%Y%m%d_%H%M%S")
            cv2.imwrite(f"{stem}.png", img)
            cv2.imwrite(f"{stem}_det.png", view)
            if det is not None:
                Path(f"{stem}.json").write_text(json.dumps(det, indent=2))
            short = str(stem).replace(str(Path.home()), "~")
            msg, t_msg = f"saved {short}.png", time.time()
            print(msg)

    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
