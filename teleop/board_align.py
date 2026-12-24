#!/usr/bin/env python3
"""
board_align.py - find an inspection board in a camera image and measure where the
camera is relative to it (OpenCV solvePnP).

Board (2026-12-18 layout, real prototype + world_gen/gen_factory_v3.py): white plate 250 x 100 mm,
2 x 6 M12 bolts at 40 mm pitch, and a YELLOW bar (10 mm wide) standing on the plate in the MIDDLE,
between bolt columns 3 and 4, with a short tab on its LEFT side at mid-height. The tab gives the
orientation: the side it points to is the board's left (bolt 01 = top row, left end). An upside-down
board (tab pointing right in the image) is detected and handled.
Older layout (factory_v2): red/yellow bar along the plate's left edge - still recognised.

Camera (PX4 model mono_cam): 1280 x 960 px, horizontal FOV 1.74 rad -> fx = fy ~ 539 px,
mounted 0.12 m forward, 0.03 m left, 0.242 m up from the drone's origin, looking forward.

Frames
  camera optical: x right, y down, z forward (OpenCV)
  board object  : X right (viewer), Y down, Z into the board; origin = plate centre on its face
  body FRD      : forward = cam z, right = cam x, down = cam y

CLI (used by mission_mav.py, runs in its own process):
  python board_align.py --snap WORLD STEM DISTANCE [yaw] capture + detect, print one JSON line
  python board_align.py IMAGE.png [IMAGE2.png ...]       detect in saved photos (testing)
"""
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

W_IMG, H_IMG, HFOV = 1280, 960, 1.74
FX = (W_IMG / 2) / math.tan(HFOV / 2)
K = np.array([[FX, 0, (W_IMG - 1) / 2], [0, FX, (H_IMG - 1) / 2], [0, 0, 1]], dtype=np.float64)
CAM_OFFSET_FRD = (0.12, -0.03, -0.242)          # camera position in the drone body frame (fwd, right, down)

PLATE_W, PLATE_H, BAR_W = 0.250, 0.100, 0.010
NUB_L, NUB_H = 0.012, 0.008                      # tab on the bar's left side (estimated from a photo)
OBJ_FULL = np.array([[-PLATE_W / 2, -PLATE_H / 2, 0], [PLATE_W / 2, -PLATE_H / 2, 0],
                     [PLATE_W / 2, PLATE_H / 2, 0], [-PLATE_W / 2, PLATE_H / 2, 0]], dtype=np.float64)
WHITE_L = -PLATE_W / 2 + BAR_W                   # old layout: the bar covers the left 10 mm
OBJ_LEFTBAR = np.array([[WHITE_L, -PLATE_H / 2, 0], [PLATE_W / 2, -PLATE_H / 2, 0],
                        [PLATE_W / 2, PLATE_H / 2, 0], [WHITE_L, PLATE_H / 2, 0]], dtype=np.float64)
OBJ_CORNERS = OBJ_FULL
BOLT_X = [-0.100, -0.060, -0.020, 0.020, 0.060, 0.100]   # bolts 01..06 left to right (object X = viewer's right)
BOLT_Y = [-0.020, 0.020]                                  # top row, bottom row (object Y = down)
WASHER_R, HEAD_AF = 0.0125, 0.018


def _order(pts):
    """Order 4 points TL, TR, BR, BL."""
    pts = np.asarray(pts, dtype=np.float64).reshape(4, 2)
    s, d = pts.sum(1), np.diff(pts, axis=1).ravel()
    return np.array([pts[np.argmin(s)], pts[np.argmin(d)], pts[np.argmax(s)], pts[np.argmax(d)]])


def _bar_info(cnt):
    """Tall thin yellow/red blob -> bar geometry, or None. The tab makes the blob wider at
    mid-height on one side; its side gives the board's orientation. Works down to a 1-2 px wide bar
    (board ~2.5 m away), so the blob is judged by its pixels, not by its (near-zero) contour area."""
    x, y, w, h = cv2.boundingRect(cnt)
    if h < 12 or h < 2.0 * w:
        return None
    m = np.zeros((h, w), np.uint8)
    cv2.drawContours(m, [cnt - [x, y]], -1, 255, -1)
    cv2.drawContours(m, [cnt - [x, y]], -1, 255, 1)                 # thin bars: keep the outline pixels
    if int((m > 0).sum()) < 0.8 * h:
        return None
    rows = [(r, np.flatnonzero(m[r])) for r in range(h)]
    rows = [(r, c[0], c[-1]) for r, c in rows if len(c)]
    ends = [(l, rr) for r, l, rr in rows if 0.12 * h < r < 0.35 * h or 0.65 * h < r < 0.88 * h]
    mid = [(l, rr) for r, l, rr in rows if 0.38 * h < r < 0.62 * h]
    if len(ends) < 4 or not mid:
        return None
    L0, R0 = np.median([e[0] for e in ends]), np.median([e[1] for e in ends])
    nub_l, nub_r = L0 - min(e[0] for e in mid), max(e[1] for e in mid) - R0
    width = max(R0 - L0 + 1, 1)
    need = max(0.5 * width, 1.5)                                    # tab must stick out >= 1.5 px
    nub = 0 if max(nub_l, nub_r) < need else (-1 if nub_l >= nub_r else 1)   # -1 = tab points left
    return {"box": (x, y, w, h), "left": x + L0, "right": x + R0, "cx": x + (L0 + R0) / 2,
            "top": y, "bottom": y + h, "h": h, "nub": nub, "area": max(cv2.contourArea(cnt), float((m > 0).sum()))}


def _quad(points):
    hull = cv2.convexHull(points)
    approx = cv2.approxPolyDP(hull, 0.03 * cv2.arcLength(hull, True), True)
    return _order(approx) if len(approx) == 4 else None


def _quad_from_mask(white, bars, bar_boxes, min_area=400):
    """Find the plate in a white mask. Returns (area, quad TL/TR/BR/BL, style, flipped) or None.
    style 'center': plate = white halves on both sides of a centred bar (current layout)
    style 'left'  : plate = one white area with the bar along its left edge (old layout)."""
    contours, _ = cv2.findContours(white, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = [c for c in contours if cv2.contourArea(c) >= min_area / 4]
    cands = [([c], None) for c in contours if cv2.contourArea(c) >= min_area]
    for b in bars:                                   # pair the white halves left and right of each bar
        tol = 0.15 * b["h"] + 4
        def side(c, left):
            x, y, w, h = cv2.boundingRect(c)
            edge = x + w if left else x
            overlap = min(y + h, b["bottom"]) - max(y, b["top"])
            return abs(edge - (b["left"] if left else b["right"])) < tol and overlap > 0.5 * b["h"]
        lefts = [c for c in contours if side(c, True)]
        rights = [c for c in contours if side(c, False)]
        if lefts and rights:
            cands.append(([max(lefts, key=cv2.contourArea), max(rights, key=cv2.contourArea)], b))
    best = None
    for cs, pair_bar in cands:
        quad = _quad(np.vstack(cs))
        if quad is None:
            continue
        w_top, w_bot = np.linalg.norm(quad[1] - quad[0]), np.linalg.norm(quad[2] - quad[3])
        h_l, h_r = np.linalg.norm(quad[3] - quad[0]), np.linalg.norm(quad[2] - quad[1])
        w_q, h = (w_top + w_bot) / 2, (h_l + h_r) / 2
        aspect = w_q / max(h, 1e-6)
        area = sum(cv2.contourArea(c) for c in cs) + (pair_bar["area"] if pair_bar else 0)
        if not 1.6 < aspect < 3.4 or area < 0.7 * cv2.contourArea(quad.astype(np.float32)):
            continue
        y_mid = (quad[0][1] + quad[1][1] + quad[2][1] + quad[3][1]) / 4
        x_left, x_right = (quad[0][0] + quad[3][0]) / 2, (quad[1][0] + quad[2][0]) / 2
        style, flipped = None, False
        for b in bars:                               # centred bar, about as tall as the plate
            if (abs(b["cx"] - (x_left + x_right) / 2) < 0.1 * w_q and b["top"] < y_mid < b["bottom"]
                    and 0.7 * h < b["h"] < 1.6 * h):
                style, flipped = "center", b["nub"] == 1
                break
        if style is None and any(abs((bx + bw) - x_left) < 0.25 * h + 3 and by < y_mid < by + bh
                                 and 0.7 * h < bh < 1.6 * h and bw < 0.5 * h for bx, by, bw, bh in bar_boxes):
            style = "left"
        if style and (best is None or area > best[0]):
            best = (area, quad, style, flipped)
    return best


def _grow_from_bar(img, bars, bar_boxes, bar_mask=None):
    """Real cameras: the plate can merge with a bright background (window, blinds) in the global
    white mask. Instead, flood-fill the plate from seeds on both sides of each bar, with the image's
    edges (Canny, slightly thickened) as walls: the fill stays inside the plate's outline.
    Several edge thresholds are tried; a leak fails the 4-corner / bar checks and the next one is used."""
    blur = cv2.GaussianBlur(img, (3, 3), 0)
    gray = cv2.GaussianBlur(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    H, W = img.shape[:2]
    if not bars:
        return None
    for lo, hi in ((20, 60), (30, 90), (10, 30), (50, 150)):
        walls = cv2.dilate(cv2.Canny(gray, lo, hi), np.ones((3, 3), np.uint8))
        if bar_mask is not None:                                 # the bar is a wall too (shaded sides)
            walls |= cv2.dilate(bar_mask, np.ones((5, 5), np.uint8))
        mask = np.zeros((H + 2, W + 2), np.uint8)
        mask[1:-1, 1:-1] = walls > 0
        for b in bars:
            gap = max(3, 0.06 * b["h"])
            bx, by, bw, bh = b["box"]
            for fy in (0.08, 0.5, 0.92):                       # top margin, between the rows, bottom margin
                for sx in (int(bx - gap), int(bx + bw + gap)):  # left half, right half
                    sy = int(by + fy * bh)
                    if not (0 <= sx < W and 0 <= sy < H) or mask[sy + 1, sx + 1]:
                        continue
                    px = blur[sy, sx].astype(int)
                    if px.max() - px.min() > 60 or px.mean() < 70:     # seed must be greyish-white
                        continue
                    saved, before = mask.copy(), int((mask == 255).sum())
                    cv2.floodFill(blur, mask, (sx, sy), 0, (40,) * 3, (40,) * 3,
                                  4 | (255 << 8) | cv2.FLOODFILL_MASK_ONLY)
                    if (mask == 255).sum() - before > 0.4 * H * W:     # leaked into the background: undo
                        mask = saved
        region = (mask[1:-1, 1:-1] == 255).astype(np.uint8) * 255
        region = cv2.morphologyEx(region, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
        q = _quad_from_mask(region, bars, bar_boxes)
        if q:
            return q
    return None


def detect(img, white_v=205, white_s=40):
    """Return dict with corners, pose and errors, or None if no board is found.
    white_v / white_s: min brightness / max saturation of the white plate (lower white_v for a real camera).
    If the global white mask finds nothing, the plate is grown from the bar (see _grow_from_bar)."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    white = cv2.inRange(hsv, (0, 0, white_v), (180, white_s, 255))
    yellow = cv2.inRange(hsv, (15, 120, 110), (35, 255, 255))                    # current bar
    red = cv2.inRange(hsv, (0, 120, 110), (10, 255, 255)) | cv2.inRange(hsv, (170, 120, 110), (180, 255, 255))
    white = cv2.morphologyEx(white, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    # bars: yellow first; red (old sim layout) only if no yellow bar - so red torque marks never compete
    bar, bars, bar_cs = yellow, [], []
    for mask in (yellow, red):
        cs, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        found = [b for b in (_bar_info(c) for c in cs) if b]
        if found:
            bar, bars, bar_cs = mask, found, cs
            break
    if not bars:
        bar_cs = cv2.findContours(yellow | red, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        bar = yellow | red
    bar_boxes = [cv2.boundingRect(c) for c in bar_cs if cv2.contourArea(c) > 15]

    tall = [b for b in bars if b["h"] >= 0.5 * max(b2["h"] for b2 in bars)] if bars else []
    best = _quad_from_mask(white, bars, bar_boxes) or _grow_from_bar(img, tall, bar_boxes, bar)
    if best is None:
        return None
    _, quad, style, flipped = best
    if flipped:                                       # upside down: tab points right in the image
        quad = quad[[2, 3, 0, 1]]
    obj = OBJ_FULL if style == "center" else OBJ_LEFTBAR
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    corners = cv2.cornerSubPix(gray, quad.astype(np.float32).reshape(-1, 1, 2), (5, 5), (-1, -1),
                               (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.01)).reshape(4, 2)
    ok, rvec, tvec = cv2.solvePnP(obj, corners.astype(np.float64), K, None, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        return None
    rvec, tvec = cv2.solvePnPRefineLM(obj, corners.astype(np.float64), K, None, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
    reproj = float(np.sqrt(np.mean(np.sum((proj.reshape(4, 2) - corners) ** 2, axis=1))))
    R, _ = cv2.Rodrigues(rvec)
    t = tvec.ravel()
    centre_px, _ = cv2.projectPoints(np.zeros((1, 3)), rvec, tvec, K, None)
    centre_px = centre_px.ravel()
    return {
        "corners_px": corners.round(1).tolist(), "has_red_bar": True, "bar_layout": style,
        "upside_down": bool(flipped), "reproj_px": round(reproj, 2),
        "t_cam": t.tolist(), "R": R.tolist(), "rvec": rvec.ravel().tolist(),
        "distance_m": float(np.linalg.norm(t)),
        "yaw_err_deg": math.degrees(math.atan2(R[0, 2], R[2, 2])),     # + = board turned; turn right to face it
        "centre_px": centre_px.tolist(),
        "centre_offset_px": [float(centre_px[0] - K[0, 2]), float(centre_px[1] - K[1, 2])],
        "centre_offset_mm": [float(t[0] * 1000), float(t[1] * 1000)],
    }


def camera_pose_world(det, board):
    """Camera position (Gazebo ENU, m) and heading (ENU yaw, rad) from one detection, using the board's
    surveyed position (ground-truth JSON entry: center_enu, outward_normal_enu). The board is the landmark:
    this is an absolute fix, accurate to ~1-2 cm at 1 m (vs 15-40 cm for UWB)."""
    R, t = np.array(det["R"]), np.array(det["t_cam"])
    cam_obj = -R.T @ t                                   # camera in the board frame (X right, Y down, Z into board)
    c = np.array(board["center_enu"], dtype=float)
    n = np.array(board["outward_normal_enu"], dtype=float)
    n[2] = 0.0
    n /= np.linalg.norm(n)
    d = -n                                               # into the board
    up = np.array([0.0, 0.0, 1.0])
    right = np.cross(d, up)                              # viewer's right
    to_world = lambda v: v[0] * right - v[1] * up + v[2] * d
    cam = c + to_world(cam_obj)
    fwd = to_world(R[2, :])                              # camera optical axis in the world
    return cam, math.atan2(fwd[1], fwd[0])


def drone_from_camera(cam_enu, yaw_enu, cam_flu=(0.12, 0.03, 0.242)):
    """Drone origin (ENU) from the camera position, camera offset given in the body (forward, left, up)."""
    f, l, u = cam_flu
    c, s = math.cos(yaw_enu), math.sin(yaw_enu)
    return np.array([cam_enu[0] - f * c + l * s, cam_enu[1] - f * s - l * c, cam_enu[2] - u])


def correction(det, distance, use_yaw=True):
    """Camera move (body FRD, metres) and yaw change (rad, + = clockwise) that put the camera
    `distance` m in front of the board centre.
    use_yaw=False: translation only - bring the board centre onto the optical axis at `distance`.
      Robust at long range, where the board's angle (perspective of a small board) is noisy.
    use_yaw=True : also square up to the board (move onto its normal and turn to face it).
      Use at close range, where the angle is measured well. Turns < 1.5 deg are ignored and larger
      ones damped by 50 % to avoid oscillation."""
    R, t = np.array(det["R"]), np.array(det["t_cam"])
    if not use_yaw:
        e = np.array([t[0], t[1], t[2] - distance])
        dyaw = 0.0
    else:
        cam_in_obj = -R.T @ t
        err_obj = np.array([0.0, 0.0, -distance]) - cam_in_obj
        e = R @ err_obj                                   # same vector in the camera frame
        yaw = det["yaw_err_deg"]
        dyaw = 0.0 if abs(yaw) < 1.5 else math.radians(0.5 * yaw)
    return {"fwd": float(e[2]), "right": float(e[0]), "down": float(e[1]),
            "dyaw": dyaw, "pos_err": float(np.linalg.norm(e)), "used_yaw": use_yaw}


def bolts_in_view(det, margin=4):
    """Project the 12 bolts (washer outline) into the image: are they all inside? And head size in px."""
    rvec, tvec = np.array(det["rvec"]), np.array(det["t_cam"])
    pts = []
    for y in BOLT_Y:
        for x in BOLT_X:
            for dx, dy in ((WASHER_R, 0), (-WASHER_R, 0), (0, WASHER_R), (0, -WASHER_R)):
                pts.append((x + dx, y + dy, -0.005))
    proj, _ = cv2.projectPoints(np.array(pts), rvec, tvec, K, None)
    proj = proj.reshape(-1, 2)
    inside = (proj[:, 0] > margin) & (proj[:, 0] < W_IMG - margin) & (proj[:, 1] > margin) & (proj[:, 1] < H_IMG - margin)
    visible = int(inside.reshape(12, 4).all(axis=1).sum())
    return {"bolts_visible": visible, "head_px": float(HEAD_AF * FX / max(tvec[2], 1e-3))}


def _dashed(img, p0, p1, color, thick=2, dash=12, gap=8):
    """Dashed straight line (OpenCV has none)."""
    p0, p1 = np.array(p0, float), np.array(p1, float)
    n = np.linalg.norm(p1 - p0)
    if n < 1:
        return
    u = (p1 - p0) / n
    for s0 in np.arange(0, n, dash + gap):
        a, b = p0 + u * s0, p0 + u * min(s0 + dash, n)
        cv2.line(img, tuple(int(v) for v in a), tuple(int(v) for v in b), color, thick, cv2.LINE_AA)


def _label(img, text, org, color, scale):
    """Text on a dark semi-transparent box, readable on any background (bolts, plate, dark monitor)."""
    org = (int(org[0]), int(org[1]))
    th = max(1, int(2 * scale))
    (tw, tht), base = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, scale, th)
    pad = max(3, int(6 * scale))
    x0, y0 = max(org[0] - pad, 0), max(org[1] - tht - pad, 0)
    x1, y1 = min(org[0] + tw + pad, img.shape[1]), min(org[1] + base + pad, img.shape[0])
    if x1 > x0 and y1 > y0:
        roi = img[y0:y1, x0:x1]
        cv2.addWeighted(roi, 0.35, np.zeros_like(roi), 0.65, 0, dst=roi)
    cv2.putText(img, text, org, cv2.FONT_HERSHEY_SIMPLEX, scale, color, th, cv2.LINE_AA)


def draw_offset(img, board_px, offset_mm=None):
    """Frame centre (red dot) -> board centre (green dot): solid line = distance, dashed right
    triangle = its x and y parts (Pythagoras). Labels in mm (from solvePnP) and px."""
    h, w = img.shape[:2]
    s = w / 1280                                         # scale marks with the image size
    fc = (int(round(K[0, 2])), int(round(K[1, 2])))
    bc = (int(round(board_px[0])), int(round(board_px[1])))
    corner = (bc[0], fc[1])                              # right angle: level with the frame centre
    dx_px, dy_px = bc[0] - fc[0], bc[1] - fc[1]
    YEL, CYA, WHT = (0, 220, 255), (255, 220, 0), (255, 255, 255)
    _dashed(img, fc, corner, YEL, max(2, int(2 * s)))    # x part
    _dashed(img, corner, bc, CYA, max(2, int(2 * s)))    # y part
    cv2.line(img, fc, bc, WHT, max(2, int(2 * s)), cv2.LINE_AA)
    if abs(dx_px) > 12 and abs(dy_px) > 12:              # right-angle mark
        q = int(10 * s)
        sx, sy = (-1 if dx_px > 0 else 1), (1 if dy_px > 0 else -1)
        cv2.polylines(img, [np.array([(corner[0] + sx * q, corner[1]), (corner[0] + sx * q, corner[1] + sy * q),
                                      (corner[0], corner[1] + sy * q)], np.int32)], False, WHT, 1, cv2.LINE_AA)
    sc = 0.6 * s
    if offset_mm is not None:
        dx, dy = offset_mm
        tx, ty, td = f"x {dx:+.0f} mm ({dx_px:+d} px)", f"y {dy:+.0f} mm ({dy_px:+d} px)", \
            f"{math.hypot(dx, dy):.0f} mm ({math.hypot(dx_px, dy_px):.0f} px)"
    else:
        tx, ty, td = f"x {dx_px:+d} px", f"y {dy_px:+d} px", f"{math.hypot(dx_px, dy_px):.0f} px"
    if math.hypot(dx_px, dy_px) < 220 * s:              # small offset: stack the labels beside the triangle
        x0 = max(fc[0], bc[0]) + 22 * s
        if x0 + 230 * s > w:
            x0 = min(fc[0], bc[0]) - 245 * s
        y0 = min(fc[1], bc[1]) - 4 * s
        for i, (t, col) in enumerate(((tx, YEL), (ty, CYA), (td, WHT))):
            _label(img, t, (x0, y0 + i * 30 * s), col, sc)
    else:
        if abs(dx_px) > 4:
            _label(img, tx, ((fc[0] + corner[0]) / 2 - 70 * s, fc[1] + (-12 if dy_px > 0 else 26) * s), YEL, sc)
        if abs(dy_px) > 4:
            _label(img, ty, (corner[0] + (10 if dx_px >= 0 else -190) * s, (corner[1] + bc[1]) / 2 + 5), CYA, sc)
        _label(img, td, ((fc[0] + bc[0]) / 2 + (-170 if dx_px * dy_px >= 0 else 15) * s,
                         (fc[1] + bc[1]) / 2 + (-10 if dy_px >= 0 else 25) * s), WHT, sc)
    r = max(6, int(8 * s))
    cv2.circle(img, fc, r + 2, (255, 255, 255), -1, cv2.LINE_AA)        # red dot = frame centre
    cv2.circle(img, fc, r, (0, 0, 255), -1, cv2.LINE_AA)
    cv2.circle(img, bc, r + 2, (0, 0, 0), -1, cv2.LINE_AA)              # green dot = board centre
    cv2.circle(img, bc, r, (0, 230, 0), -1, cv2.LINE_AA)


def frame_centre_dot(img):
    """Red frame-centre dot alone (no board in view)."""
    s = img.shape[1] / 1280
    fc = (int(round(K[0, 2])), int(round(K[1, 2])))
    r = max(6, int(8 * s))
    cv2.circle(img, fc, r + 2, (255, 255, 255), -1, cv2.LINE_AA)
    cv2.circle(img, fc, r, (0, 0, 255), -1, cv2.LINE_AA)


def annotate(img, det, header=True):
    """Board outline, bolts 01-12, centre offset triangle; header = one summary line at the top."""
    out = img.copy()
    c = np.array(det["corners_px"], dtype=np.int32)
    cv2.polylines(out, [c], True, (0, 255, 0), 2)
    rvec, tvec = np.array(det["rvec"]), np.array(det["t_cam"])
    k = 0
    for y in BOLT_Y:
        for x in BOLT_X:
            k += 1
            p, _ = cv2.projectPoints(np.array([[x, y, -0.005]]), rvec, tvec, K, None)
            p = tuple(int(v) for v in p.ravel())
            cv2.circle(out, p, max(3, int(WASHER_R * FX / max(tvec[2], 1e-3))), (255, 0, 255), 1)
            cv2.putText(out, f"{k:02d}", (p[0] - 8, p[1] - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.35, (255, 0, 255), 1)
    draw_offset(out, det["centre_px"], det["centre_offset_mm"])
    txt = (f"d={det['distance_m']:.3f}m  off=({det['centre_offset_mm'][0]:+.0f},{det['centre_offset_mm'][1]:+.0f})mm  "
           f"yaw={det['yaw_err_deg']:+.1f}deg  reproj={det['reproj_px']}px")
    if header:
        _label(out, txt, (12, int(30 * out.shape[1] / 1280)), (255, 255, 255), 0.6 * out.shape[1] / 1280)
    return out


def snap_and_detect(world, stem, distance, use_yaw=True):
    """Capture one frame (teleop_mav.snapshot), detect, write <stem>.png/_det.png/.json; return result."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import io
    import contextlib
    from teleop_mav import snapshot                      # noqa: E402  (writes <stem>.png)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        rc = snapshot(world, stem, "null")
    res = {"photo": str(Path(stem).with_suffix(".png")), "snap": buf.getvalue().strip(), "ok": False}
    if rc != 0:
        return res
    try:                                                 # when the photo was really taken (simulation time)
        meta = json.loads(Path(stem).with_suffix(".json").read_text())
        res["sim_stamp"], res["photo_time"] = meta.get("sim_stamp"), meta.get("time")
    except (OSError, ValueError):
        pass
    img = cv2.imread(res["photo"])
    det = detect(img) if img is not None else None
    if det is None:
        return res
    det.update(correction(det, distance, use_yaw))
    det.update(bolts_in_view(det))
    cv2.imwrite(str(Path(stem).with_name(Path(stem).name + "_det.png")), annotate(img, det))
    res.update(det)
    res["ok"] = True
    return res


def main():
    if len(sys.argv) >= 2 and sys.argv[1] == "--snap":
        world, stem, distance = sys.argv[2], sys.argv[3], float(sys.argv[4])
        use_yaw = len(sys.argv) > 5 and sys.argv[5] == "yaw"
        print(json.dumps(snap_and_detect(world, stem, distance, use_yaw)))
        return
    for path in sys.argv[1:]:
        img = cv2.imread(path)
        det = detect(img)
        if det is None:
            print(f"{path}: no board found")
            continue
        det.update(correction(det, 1.0))
        det.update(bolts_in_view(det))
        out = str(Path(path).with_name(Path(path).stem + "_det.png"))
        cv2.imwrite(out, annotate(img, det))
        print(f"{Path(path).name}: distance {det['distance_m']:.3f} m, centre offset "
              f"({det['centre_offset_mm'][0]:+.1f}, {det['centre_offset_mm'][1]:+.1f}) mm = "
              f"({det['centre_offset_px'][0]:+.0f}, {det['centre_offset_px'][1]:+.0f}) px, yaw {det['yaw_err_deg']:+.2f} deg, "
              f"reproj {det['reproj_px']} px, bar layout {det['bar_layout']}{' (upside down)' if det['upside_down'] else ''}, bolts in view {det['bolts_visible']}/12, "
              f"head {det['head_px']:.1f} px -> {out}")


if __name__ == "__main__":
    main()
