#!/usr/bin/env python3
"""
gen_factory_v3.py - build factory_v3.sdf: a smaller, bare version of factory_v2.

Differences from v2 (gen_factory_v2.py is unchanged):
  * hall 36 x 24 x 12 m (v2: 48 x 32 x 12), no machines/racks/tanks/pipes/crane/door
  * Gazebo origin = south-west floor corner, so every position in the hall is positive
    (same convention as the real UWB set-up). Launch pad at ENU (8, 12, 0).
    PX4 NED in the ground-truth JSON stays relative to the pad (PX4 starts there),
    so mission_mav.py works unchanged. Start PX4 with PX4_GZ_MODEL_POSE="8,12,0.2,0,0,0".
  * yellow bar on the boards, beams/columns/mounts in dark navy (high contrast with yellow)
  * 4 UWB anchors on masts 2 m in from each corner, high/low on opposite corners
Board positions, bolts, colours of everything else: same as v2.

--- original v2 description ---
gen_factory_v2.py - build factory_v2.sdf for the bolt-inspection simulation.

* READS factory.sdf (never modifies it): copies <physics>, <spherical_coordinates>,
  gravity, magnetic field, atmosphere and any plugins verbatim, so PX4 sees the
  same simulation settings that already work.
* WRITES a new world file (default: worlds/factory_v2.sdf) plus a ground-truth JSON
  with every board/bolt position in both Gazebo ENU and PX4 NED, and a suggested
  inspection viewpoint per board (input for waypoint navigation later).

Usage:
  python3 gen_factory_v3.py                 # full version
  python3 gen_factory_v2.py --lite          # fewer lights/details (if the VM lags)
  python3 gen_factory_v2.py --layout original   # old board positions, new hall
Launch:
  cd ~/PX4-Autopilot && PX4_GZ_WORLD=factory_v3 PX4_GZ_MODEL_POSE="8,12,0.2,0,0,0" make px4_sitl gz_x500_mono_cam
"""
import argparse
import json
import math
import random
import shutil
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

WORLDS = Path.home() / "PX4-Autopilot/Tools/simulation/gz/worlds"

# ---------------------------------------------------------------- hall geometry (m)
X0, X1 = -8.0, 28.0      # hall interior, built around the pad (shifted by ORIGIN_SHIFT at the end)
Y1 = 12.0                # hall interior y = -Y1 .. +Y1
ORIGIN_SHIFT = (8.0, 12.0)   # added to every Gazebo position: SW floor corner -> (0, 0)
H = 12.0                 # roof height
WALL_T = 0.3

# ---------------------------------------------------------------- board / bolt geometry
# Matches the team's physical test board (measured 2026-12-14 from photo + 250 x 100 mm):
# white plate 250 x 100 mm, 2 rows x 6 M12 bolts at 40 mm pitch (centred). Plate thickness assumed 5 mm.
# 2026-12-18 layout: YELLOW bar standing on the plate in the MIDDLE (between bolt columns 3 and 4) with a
# short tab on its LEFT side at mid-height (viewer's left = board +y) -> tells the board's orientation.
# Numbering: bolt 01 = top row, left end (tab side); 01-06 top row, 07-12 bottom row, left to right.
PANEL = (0.005, 0.250, 0.100)                    # thickness (x), width (y), height (z)
BOLT_Y = [0.100, 0.060, 0.020, -0.020, -0.060, -0.100]   # viewer's left to right
BOLT_Z = [0.020, -0.020]                         # row 1 (bolts 01-06), row 2 (07-12)
WASHER_T, WASHER_R = 0.0025, 0.0125              # M12 washer, OD ~25 mm (measured)
BAR = (0.010, 0.010, 0.112)                      # yellow bar: proud of the plate, width, height
BAR_Y = 0.0                                      # centred on the plate (between bolt columns 3 and 4)
NUB = (0.010, 0.012, 0.008)                      # tab on the bar's left side: proud, length, height (estimated)
NUB_Y = BAR_Y + BAR[1] / 2 + NUB[1] / 2          # sticks out to the viewer's left, at mid-height

# Board presets: key -> (panel model, stripe model, bolt prefix, x, y, z, yaw, mount)
# yaw = 0 means the bolt face points toward -x (toward the launch pad), as before.
LAYOUTS = {
    "showcase": [
        ("center", "inspection_panel", "inspection_stripe_center", "", 16.0, 0.0, 6.0, 0.0, "gantry"),
        ("left", "inspection_left_inspection_panel", "inspection_stripe_left", "inspection_left_", 12.0, 9.0, 5.0, 0.0, "column"),
        ("right", "inspection_right_inspection_panel", "inspection_stripe_right", "inspection_right_", 22.0, -9.0, 7.0, -math.pi / 2, "piperack"),
    ],
    "original": [
        ("center", "inspection_panel", "inspection_stripe_center", "", 8.75, 0.0, 5.0, 0.0, "gantry_wide"),
        ("left", "inspection_left_inspection_panel", "inspection_stripe_left", "inspection_left_", 8.75, 3.0, 5.0, 0.0, "none"),
        ("right", "inspection_right_inspection_panel", "inspection_stripe_right", "inspection_right_", 8.75, -3.0, 5.0, 0.0, "none"),
    ],
}

# Optional "loose bolt" faults for later inspection tests: model name -> (rotation rad, backed-out m)
# The orange torque-stripe on the head rotates with the head, the marks on the board do not,
# so a rotated bolt shows a broken stripe - the same match-mark method used in real plants.
# UWB anchors (Gazebo ENU, m): 4 anchors + 1 tag on the drone.
# On wall columns in the four corners, alternating high and low, so the geometry also constrains height.
# Given in the FINAL world frame (corner origin): on masts 2 m in from each corner,
# high/low on opposite corners so the geometry also constrains height.
UWB_ANCHORS = [
    ("A1", (2.0, 22.0, 10.0)),    # north-west corner, high
    ("A2", (2.0, 2.0, 2.0)),      # south-west corner, low
    ("A3", (34.0, 22.0, 2.0)),    # north-east corner, low
    ("A4", (34.0, 2.0, 10.0)),    # south-east corner, high
]

LOOSE = {
    # "m12_bolt_04": (0.6, 0.004),
}

# ---------------------------------------------------------------- colours (r, g, b)
CONCRETE = (0.47, 0.48, 0.47)
AISLE = (0.60, 0.61, 0.60)
EPOXY_GREEN = (0.20, 0.42, 0.32)
EPOXY_GREY = (0.30, 0.32, 0.35)
SAFETY_YELLOW = (0.97, 0.78, 0.05)
BLACK = (0.04, 0.04, 0.05)
WHITE = (0.95, 0.95, 0.95)
WALL_LOW = (0.33, 0.35, 0.38)
WALL_HIGH = (0.74, 0.77, 0.80)
RIB = (0.60, 0.63, 0.67)
STRUCT_BLUE = (0.05, 0.10, 0.26)   # dark navy: ~11:1 contrast against the yellow bar
STEEL_DARK = (0.22, 0.23, 0.25)
STEEL = (0.62, 0.64, 0.67)
SILVER = (0.78, 0.80, 0.83)
TEAL = (0.00, 0.50, 0.55)
RED = (0.78, 0.08, 0.06)
PAD_RED = (0.85, 0.10, 0.08)
ORANGE = (1.00, 0.45, 0.00)
PIPE_GREEN = (0.10, 0.50, 0.22)
CARDBOARD = (0.70, 0.54, 0.34)
WOOD = (0.58, 0.42, 0.24)
BIN_BLUE = (0.10, 0.30, 0.70)
WRAP = (0.88, 0.90, 0.92)
GLASS = (0.55, 0.70, 0.85)
# inspection board
BOARD_FACE = (0.96, 0.96, 0.94)
BAR_RED = (0.97, 0.78, 0.05)                     # the board's bar: YELLOW (name kept)
BOLT_ZINC = (0.34, 0.35, 0.38)                   # darker steel, so heads stand out on the white plate
WASHER = (0.52, 0.53, 0.56)                      # between board and head: shows the washer ring
GANTRY_GREEN = STRUCT_BLUE                       # gantry beams: same dark navy


def fmt(vals):
    return " ".join(f"{v:.4f}".rstrip("0").rstrip(".") if v != 0 else "0" for v in vals)


def material(rgb, spec=0.1, emissive=None):
    r, g, b = rgb
    s = (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
         f"<specular>{spec} {spec} {spec} 1</specular>")
    if emissive:
        s += f"<emissive>{fmt(emissive)} 1</emissive>"
    return s + "</material>"


class Model:
    """One static model, one link, any number of visuals (+ optional collisions)."""

    def __init__(self, name, pose=(0, 0, 0, 0, 0, 0)):
        self.name, self.pose, self.parts, self.n = name, pose, [], 0

    def _add(self, geom, xyz, rpy, color, collide, spec, emissive, name):
        self.n += 1
        vname = name or f"v{self.n}"
        p = fmt((*xyz, *rpy))
        self.parts.append(f'<visual name="{vname}"><pose>{p}</pose><geometry>{geom}</geometry>'
                          f"{material(color, spec, emissive)}</visual>")
        if collide:
            self.parts.append(f'<collision name="c_{vname}"><pose>{p}</pose><geometry>{geom}</geometry></collision>')
        return self

    def box(self, xyz, size, color, collide=False, rpy=(0, 0, 0), spec=0.1, emissive=None, name=None):
        return self._add(f"<box><size>{fmt(size)}</size></box>", xyz, rpy, color, collide, spec, emissive, name)

    def cyl(self, xyz, r, length, color, axis="z", collide=False, spec=0.1, emissive=None, rpy=None, name=None):
        rot = rpy or {"z": (0, 0, 0), "x": (0, math.pi / 2, 0), "y": (math.pi / 2, 0, 0)}[axis]
        return self._add(f"<cylinder><radius>{r}</radius><length>{length}</length></cylinder>",
                         xyz, rot, color, collide, spec, emissive, name)

    def sphere(self, xyz, r, color, collide=False, spec=0.1):
        return self._add(f"<sphere><radius>{r}</radius></sphere>", xyz, (0, 0, 0), color, collide, spec, None, None)

    def mesh(self, xyz, uri, color, rpy=(0, 0, 0), spec=0.1, name=None):
        return self._add(f"<mesh><uri>{uri}</uri></mesh>", xyz, rpy, color, False, spec, None, name)

    def collision_box(self, xyz, size):
        self.n += 1
        self.parts.append(f'<collision name="c{self.n}"><pose>{fmt((*xyz, 0, 0, 0))}</pose>'
                          f"<geometry><box><size>{fmt(size)}</size></box></geometry></collision>")
        return self

    def xml(self):
        return (f'<model name="{self.name}"><static>true</static><pose>{fmt(self.pose)}</pose>'
                f'<link name="body">{"".join(self.parts)}</link></model>')


def point_light(name, xyz, rng=28.0):
    return (f'<light type="point" name="{name}"><pose>{fmt((*xyz, 0, 0, 0))}</pose>'
            "<diffuse>0.85 0.82 0.76 1</diffuse><specular>0.25 0.25 0.25 1</specular>"
            f"<attenuation><range>{rng}</range><constant>0.5</constant><linear>0.02</linear>"
            "<quadratic>0.001</quadratic></attenuation><cast_shadows>false</cast_shadows></light>")


def spot_light(name, xyz, direction, rng=9.0):
    return (f'<light type="spot" name="{name}"><pose>{fmt((*xyz, 0, 0, 0))}</pose>'
            "<diffuse>1 0.98 0.94 1</diffuse><specular>0.4 0.4 0.4 1</specular>"
            f"<attenuation><range>{rng}</range><constant>0.3</constant><linear>0.05</linear>"
            "<quadratic>0.01</quadratic></attenuation>"
            f"<direction>{fmt(direction)}</direction>"
            "<spot><inner_angle>0.25</inner_angle><outer_angle>0.55</outer_angle><falloff>1.0</falloff></spot>"
            "<cast_shadows>false</cast_shadows></light>")


def dir_light(name, direction, level):
    return (f'<light type="directional" name="{name}"><pose>0 0 {H + 5} 0 0 0</pose>'
            f"<diffuse>{level} {level} {level * 0.96} 1</diffuse><specular>0.15 0.15 0.15 1</specular>"
            f"<direction>{fmt(direction)}</direction><cast_shadows>false</cast_shadows></light>")


# ---------------------------------------------------------------- bolt mesh
def write_hex_head_obj(path, af=0.018, thick=0.0075):
    """M12 hex head (18 mm across flats, 7.5 mm thick) matching factory_m12_head.obj:
    thickness along -x from 0, corners along y, flats along z."""
    R = af / math.sqrt(3)                       # circumradius (across corners / 2)
    xs = (-thick, 0.0)
    ring = [(R * math.cos(math.pi / 3 * i), R * math.sin(math.pi / 3 * i)) for i in range(6)]
    verts = [(x, y, z) for x in xs for (y, z) in ring]   # 0-5 outer cap (x=-thick), 6-11 inner cap (x=0)

    def face(idx, normal):
        a, b, c = (verts[i] for i in idx[:3])
        u = [b[k] - a[k] for k in range(3)]
        v = [c[k] - a[k] for k in range(3)]
        cr = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        if sum(cr[k] * normal[k] for k in range(3)) < 0:   # make winding match the normal
            idx = list(reversed(idx))
        return idx, normal

    faces = [face(list(range(6)), (-1, 0, 0)), face(list(range(6, 12)), (1, 0, 0))]
    for i in range(6):
        j = (i + 1) % 6
        a = math.pi / 3 * i + math.pi / 6
        faces.append(face([i, j, j + 6, i + 6], (0, math.cos(a), math.sin(a))))
    lines = ["# M12 hex bolt head, generated by gen_factory_v2.py", "o m12_head"]
    lines += [f"v {x:.6f} {y:.6f} {z:.6f}" for (x, y, z) in verts]
    lines += [f"vn {n[0]:.6f} {n[1]:.6f} {n[2]:.6f}" for (_, n) in faces]
    for k, (idx, _) in enumerate(faces):
        lines.append("f " + " ".join(f"{i + 1}//{k + 1}" for i in idx))
    path.write_text("\n".join(lines) + "\n")


def obj_bbox(path):
    mn, mx = [math.inf] * 3, [-math.inf] * 3
    with open(path) as f:
        for line in f:
            if line.startswith("v "):
                v = [float(t) for t in line.split()[1:4]]
                for i in range(3):
                    mn[i], mx[i] = min(mn[i], v[i]), max(mx[i], v[i])
    if mn[0] == math.inf:
        sys.exit(f"ERROR: no vertices found in {path}")
    return mn, mx


class Board:
    def __init__(self, key, panel, stripe, prefix, x, y, z, yaw, mount):
        self.key, self.panel, self.stripe, self.prefix = key, panel, stripe, prefix
        self.x, self.y, self.z, self.yaw, self.mount = x, y, z, yaw, mount

    def to_world(self, lx, ly, lz):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (self.x + c * lx - s * ly, self.y + s * lx + c * ly, self.z + lz)

    def rot(self, lx, ly, lz):  # direction only
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        return (c * lx - s * ly, s * lx + c * ly, lz)

    @property
    def pose(self):
        return (self.x, self.y, self.z, 0, 0, self.yaw)


def enu_to_ned(p):
    return [round(p[1], 4), round(p[0], 4), round(-p[2], 4)]


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# ---------------------------------------------------------------- builders
def build_hall(lite):
    ms = []
    xc, L, W = (X0 + X1) / 2, X1 - X0, 2 * Y1
    up_h, up_z = H - 3.0, 3.0 + (H - 3.0) / 2

    walls = Model("hall_walls")
    for (cx, cy, sx, sy) in [(X1 + WALL_T / 2, 0, WALL_T, W + 2 * WALL_T),
                             (X0 - WALL_T / 2, 0, WALL_T, W + 2 * WALL_T),
                             (xc, Y1 + WALL_T / 2, L, WALL_T),
                             (xc, -Y1 - WALL_T / 2, L, WALL_T)]:
        walls.box((cx, cy, 1.5), (sx, sy, 3.0), WALL_LOW, collide=True)
        walls.box((cx, cy, up_z), (sx, sy, up_h), WALL_HIGH, collide=True)
    # yellow accent band between concrete base and cladding
    walls.box((xc, Y1 - 0.01, 3.0), (L, 0.03, 0.15), SAFETY_YELLOW)
    walls.box((xc, -Y1 + 0.01, 3.0), (L, 0.03, 0.15), SAFETY_YELLOW)
    walls.box((X1 - 0.01, 0, 3.0), (0.03, W, 0.15), SAFETY_YELLOW)
    walls.box((X0 + 0.01, 0, 3.0), (0.03, W, 0.15), SAFETY_YELLOW)
    ms.append(walls)

    if not lite:  # vertical ribs = corrugated cladding look
        ribs = Model("wall_ribs")
        x = X0 + 1.0
        while x < X1:
            for sy in (1, -1):
                ribs.box((x, sy * (Y1 - 0.03), up_z), (0.12, 0.06, up_h), RIB)
            x += 2.0
        y = -Y1 + 1.0
        while y < Y1:
            ribs.box((X1 - 0.03, y, up_z), (0.06, 0.12, up_h), RIB)
            if True:  # no roller door in v3
                ribs.box((X0 + 0.03, y, up_z), (0.06, 0.12, up_h), RIB)
            y += 2.0
        ms.append(ribs)

    win = Model("high_windows")
    for x in range(-4, int(X1) - 1, 6):
        for sy in (1, -1):
            yy = sy * (Y1 - 0.05)
            win.box((x, yy, 8.75), (3.2, 0.04, 2.4), GLASS, emissive=(0.45, 0.58, 0.72))
            win.box((x, yy - sy * 0.02, 8.75), (0.08, 0.03, 2.4), STEEL_DARK)
            win.box((x, yy - sy * 0.02, 8.75), (3.2, 0.03, 0.08), STEEL_DARK)
    ms.append(win)

    door = Model("roller_door")       # not added in v3 (bare hall)
    dx = X0 + 0.03
    door.box((dx, 0, 3.0), (0.04, 6.0, 6.0), STEEL)
    for i in range(1, 20 if not lite else 6):
        z = i * (6.0 / (20 if not lite else 6))
        door.box((dx + 0.025, 0, z), (0.02, 6.0, 0.03), STEEL_DARK)
    seg = 0.5
    for i in range(13):  # hazard-striped door posts
        col = SAFETY_YELLOW if i % 2 == 0 else BLACK
        for sy in (1, -1):
            door.box((dx + 0.05, sy * 3.15, seg / 2 + i * seg), (0.06, 0.3, seg), col)
    door.box((dx + 0.05, 0, 6.6), (0.06, 6.6, 0.3), SAFETY_YELLOW)
    door.box((dx + 0.05, 4.2, 6.6), (0.05, 0.7, 0.28), (0.1, 0.7, 0.2), emissive=(0.05, 0.6, 0.15))  # EXIT sign
    # ms.append(door)

    st = Model("steel_structure")
    col_x = [x for x in (-4, 4, 12, 20, 28, 36) if X0 < x < X1 - 1]
    for x in col_x:
        for sy in (1, -1):
            y = sy * (Y1 - 0.25)
            st.box((x, y + 0.185, H / 2), (0.4, 0.03, H), STRUCT_BLUE)
            st.box((x, y - 0.185, H / 2), (0.4, 0.03, H), STRUCT_BLUE)
            st.box((x, y, H / 2), (0.03, 0.34, H), STRUCT_BLUE)
            st.collision_box((x, y, H / 2), (0.4, 0.4, H))
        # roof rafter (I-beam across the hall)
        st.box((x, 0, H - 0.2), (0.3, W, 0.03), STRUCT_BLUE)
        st.box((x, 0, H - 0.8), (0.3, W, 0.03), STRUCT_BLUE)
        st.box((x, 0, H - 0.5), (0.02, W, 0.6), STRUCT_BLUE)
    for y in (-6, 0, 6):  # purlins
        st.box((xc, y, H - 0.12), (L, 0.12, 0.2), STEEL_DARK)
    ms.append(st)

    roof = Model("roof")
    roof.box((xc, 0, H + 0.15), (L + 0.6, W + 0.6, 0.3), (0.27, 0.28, 0.30), collide=True)
    for y in (-8.5, 8.5, 3.0, -3.0) if Y1 > 9 else ():
        roof.box((xc, y, H - 0.005), (L - 4, 1.2, 0.01), (0.85, 0.9, 0.95), emissive=(0.7, 0.75, 0.8))
    ms.append(roof)

    crane = Model("overhead_crane")
    for sy in (1, -1):
        crane.box((xc, sy * (Y1 - 0.6), 8.7), (L - 1, 0.35, 0.5), STEEL_DARK, collide=True)
        for x in col_x:
            crane.box((x, sy * (Y1 - 0.55), 8.3), (0.4, 0.6, 0.4), STRUCT_BLUE)
    cx_ = 28.0
    crane.box((cx_, 0, 9.4), (0.6, W - 1.4, 0.9), SAFETY_YELLOW, collide=True, spec=0.3)
    for sy in (1, -1):
        crane.box((cx_, sy * (Y1 - 0.6), 9.15), (2.0, 0.5, 0.55), SAFETY_YELLOW)
        crane.box((cx_, sy * (Y1 - 1.1), 9.4), (0.62, 0.3, 0.92), BLACK)
    crane.box((cx_, 4.0, 8.65), (0.9, 0.9, 0.6), STEEL_DARK, collide=True)
    crane.cyl((cx_, 4.0, 7.75), 0.02, 1.2, STEEL)
    crane.box((cx_, 4.0, 6.95), (0.35, 0.25, 0.4), SAFETY_YELLOW, collide=True)
    crane.box((cx_, 4.0, 6.70), (0.36, 0.26, 0.1), BLACK)
    # ms.append(crane)                # not added in v3 (bare hall)

    lamps = Model("high_bay_lamps")
    for x in (0, 10, 20):
        for y in (-8, 0, 8):
            lamps.cyl((x, y, 11.15), 0.015, 1.4, STEEL_DARK)
            lamps.cyl((x, y, 10.4), 0.30, 0.25, STEEL_DARK, spec=0.4)
            lamps.cyl((x, y, 10.265), 0.27, 0.02, (1, 0.97, 0.88), emissive=(1, 0.95, 0.82))
    ms.append(lamps)
    return ms


def build_floor(lite):
    ms = []
    g = Model("ground_plane")
    g.parts.append('<collision name="collision"><geometry><plane><normal>0 0 1</normal><size>200 200</size>'
                   "</plane></geometry><surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction>"
                   "</surface></collision>")
    g.parts.append('<visual name="outside"><pose>0 0 -0.05 0 0 0</pose><geometry><plane><normal>0 0 1</normal>'
                   f"<size>200 200</size></plane></geometry>{material((0.38, 0.42, 0.36))}</visual>")
    ms.append(g)

    f = Model("factory_floor")
    xc, L, W = (X0 + X1) / 2, X1 - X0, 2 * Y1
    f.box((xc, 0, -0.009), (L, W, 0.02), CONCRETE)                         # top at z=0.001
    # stacked paint layers, 5 mm apart: closer layers z-fight (flicker) when seen from a distance
    z1, z2, z3, z4, z5 = 0.004, 0.009, 0.014, 0.019, 0.024
    f.box((xc, 0, z1), (L, 6.0, 0.001), AISLE)                             # main aisle
    for y0, y1 in ((-W / 2, -3.0), (3.0, W / 2)):                          # cross aisle
        f.box((20.0, (y0 + y1) / 2, z1), (2.2, y1 - y0, 0.001), AISLE)
    for (cx, cy, sx, sy, col) in [(9.0, -9.25, 12.0, 5.5, EPOXY_GREEN),     # (former machining zone)
                                  (24.0, 10.75, 6.0, 2.5, EPOXY_GREEN)]:    # (former storage zone)
        f.box((cx, cy, z1), (sx, sy, 0.001), col)
    for sy in (1, -1):                                                      # aisle edge lines
        f.box((xc, sy * 3.05, z2), (L - 1.0, 0.1, 0.001), SAFETY_YELLOW)
        f.box((18.85 if sy > 0 else 21.15, 0, z2), (0.1, W - 1.0, 0.001), SAFETY_YELLOW)
    # launch zone: dark square, hazard border, pad with H
    f.box((0, 0, z2), (6.0, 6.0, 0.001), EPOXY_GREY)
    n = 12 if not lite else 1
    seglen = 6.4 / n
    for i in range(n):
        col = SAFETY_YELLOW if (i % 2 == 0 or lite) else BLACK
        c = -3.2 + seglen * (i + 0.5)
        f.box((c, 3.1, z3), (seglen, 0.2, 0.001), col)
        f.box((c, -3.1, z3), (seglen, 0.2, 0.001), col)
        f.box((3.1, c, z4), (0.2, seglen, 0.001), col)       # z4: corners overlap the z3 strips
        f.box((-3.1, c, z4), (0.2, seglen, 0.001), col)
    f.box((0, 0, z3), (1.6, 1.6, 0.001), WHITE)
    f.box((0, 0, z4), (1.45, 1.45, 0.001), PAD_RED)
    f.box((0, -0.3, z5), (0.8, 0.1, 0.001), WHITE)
    f.box((0, 0.3, z5), (0.8, 0.1, 0.001), WHITE)
    f.box((0, 0, z5), (0.1, 0.5, 0.001), WHITE)
    ms.append(f)

    b = Model("launch_bollards")
    for sx in (1, -1):
        for sy in (1, -1):
            b.cyl((sx * 3.5, sy * 3.5, 0.55), 0.1, 1.1, SAFETY_YELLOW, collide=True, spec=0.3)
            b.cyl((sx * 3.5, sy * 3.5, 0.85), 0.102, 0.12, BLACK)
    ms.append(b)
    return ms


def cnc(name, x, y, yaw):
    m = Model(name, (x, y, 0, 0, 0, yaw))
    m.box((0, 0, 0.075), (3.1, 2.1, 0.15), STEEL_DARK)
    m.box((0, 0, 1.175), (3.0, 2.0, 2.05), (0.86, 0.87, 0.88), collide=True, spec=0.3)
    m.box((0, 0, 2.08), (3.02, 2.02, 0.25), TEAL)
    m.box((-0.3, 1.01, 1.35), (1.6, 0.02, 0.9), (0.08, 0.12, 0.16), emissive=(0.03, 0.06, 0.09), spec=0.8)
    m.box((-0.3, 1.02, 0.82), (1.7, 0.03, 0.06), TEAL)
    m.box((1.25, 1.1, 1.45), (0.5, 0.15, 0.7), STEEL_DARK)
    m.box((1.25, 1.18, 1.58), (0.36, 0.02, 0.26), (0.1, 0.4, 0.5), emissive=(0.1, 0.5, 0.6))
    for i, (c, e) in enumerate([(PIPE_GREEN, (0.1, 0.9, 0.2)), (SAFETY_YELLOW, None), (RED, None)]):
        m.cyl((1.3, -0.8, 2.35 + i * 0.12), 0.05, 0.11, c, emissive=e)
    return m


def build_equipment(lite):
    ms = [cnc("cnc_machine_1", 5.0, -11.0, 0.0), cnc("cnc_machine_2", 10.0, -11.0, 0.0),
          cnc("cnc_machine_3", 15.0, -11.0, 0.0)]

    cab = Model("electrical_cabinets")
    for i in range(6):
        x = -6.6 + i * 0.85
        cab.box((x, -15.6, 1.0), (0.8, 0.5, 2.0), (0.70, 0.72, 0.74), collide=True, spec=0.3)
        cab.box((x, -15.34, 1.0), (0.02, 0.02, 1.8), STEEL_DARK)
        cab.box((x + 0.2, -15.34, 1.6), (0.16, 0.02, 0.12), SAFETY_YELLOW)
    ms.append(cab)

    rack = Model("pallet_racks")
    yf, yb = 13.0, 14.3
    xs = [16, 20, 24, 28, 32]
    for x in xs:
        for y in (yf, yb):
            rack.box((x, y, 3.1), (0.1, 0.1, 6.2), BIN_BLUE)
    loads = [CARDBOARD, BIN_BLUE, WRAP, CARDBOARD, RED, WRAP, CARDBOARD]
    k = 0
    for bi in range(4):
        x0 = xs[bi]
        for zl in (2.0, 4.0, 6.0):
            for y in (yf, yb):
                rack.box((x0 + 2.0, y, zl), (3.9, 0.08, 0.14), ORANGE)
        for lvl, zb in enumerate((0.0, 2.07, 4.07)):
            for px in (1.0, 3.0):
                if lite and (k % 2):
                    k += 1
                    continue
                h = (0.9, 1.2, 1.4)[k % 3]
                rack.box((x0 + px, 13.65, zb + 0.075), (1.2, 1.0, 0.15), WOOD)
                rack.box((x0 + px, 13.65, zb + 0.15 + h / 2), (1.1, 0.9, h), loads[k % len(loads)])
                k += 1
    rack.collision_box((24.0, 13.65, 3.1), (16.2, 1.5, 6.2))
    ms.append(rack)

    tanks = Model("storage_tanks")
    for (x, y) in [(34.5, -12.5), (38.0, -12.5), (34.5, -8.8)]:
        tanks.box((x, y, 0.15), (3.4, 3.4, 0.3), CONCRETE, collide=True)
        tanks.cyl((x, y, 3.8), 1.5, 7.0, SILVER, collide=True, spec=0.8)
        tanks.sphere((x, y, 7.3), 1.5, SILVER, spec=0.8)
        for z in (2.0, 4.0, 6.0):
            tanks.cyl((x, y, z), 1.52, 0.08, STEEL)
        tanks.box((x - 1.55, y, 3.5), (0.06, 0.45, 6.4), SAFETY_YELLOW)  # ladder
    ms.append(tanks)

    pipes = Model("process_pipes")
    for z, c in [(5.6, RED), (6.1, PIPE_GREEN), (6.6, SAFETY_YELLOW)]:
        pipes.cyl((18.25, -15.4, z), 0.12, 32.5, c, axis="x", spec=0.4)
        pipes.cyl((34.5, -14.7, z), 0.12, 1.4, c, axis="y", spec=0.4)
    for x in range(4, 34, 4):
        pipes.box((x, -15.55, 6.1), (0.1, 0.5, 1.4), STEEL_DARK)
    ms.append(pipes)

    conv = Model("conveyor_line")
    conv.box((28.0, 5.0, 0.95), (16.0, 0.9, 0.08), (0.12, 0.12, 0.13))
    for sy in (1, -1):
        conv.box((28.0, 5.0 + sy * 0.48, 1.0), (16.0, 0.06, 0.16), STEEL, spec=0.4)
    for x in range(21, 36, 2):
        conv.box((x, 5.0, 0.45), (0.08, 0.8, 0.9), STEEL_DARK)
    for x in (22.0, 25.5, 29.0, 33.0):
        conv.box((x, 5.0, 1.19), (0.6, 0.5, 0.4), CARDBOARD)
    conv.box((36.4, 5.0, 0.7), (0.8, 0.9, 0.7), BIN_BLUE)
    conv.collision_box((28.0, 5.0, 0.6), (16.8, 1.0, 1.2))
    ms.append(conv)

    off = Model("mezzanine_office")
    off.box((-4.6, 12.6, 1.5), (6.2, 6.2, 3.0), (0.88, 0.88, 0.85), collide=True)
    off.box((-1.49, 12.6, 1.7), (0.02, 4.8, 1.0), GLASS, emissive=(0.25, 0.35, 0.45), spec=0.8)
    off.box((-4.6, 9.49, 1.7), (4.0, 0.02, 1.0), GLASS, emissive=(0.25, 0.35, 0.45), spec=0.8)
    off.box((-1.49, 10.4, 1.05), (0.03, 0.9, 2.1), STEEL_DARK)
    off.box((-4.6, 12.6, 3.1), (6.4, 6.4, 0.2), STEEL_DARK, collide=True)
    for (cx, cy, sx, sy) in [(-4.6, 9.45, 6.4, 0.05), (-1.45, 12.6, 0.05, 6.4)]:
        off.box((cx, cy, 4.2), (sx, sy, 0.05), SAFETY_YELLOW)
        off.box((cx, cy, 3.7), (sx, sy, 0.04), SAFETY_YELLOW)
    for i in range(6):
        off.box((-7.6 + i * 1.2, 9.45, 3.7), (0.05, 0.05, 1.0), SAFETY_YELLOW)
        off.box((-1.45, 9.6 + i * 1.2, 3.7), (0.05, 0.05, 1.0), SAFETY_YELLOW)
    ang = math.atan2(3.2, 3.5)
    off.box((-2.75, 9.0, 1.6), (math.hypot(3.5, 3.2), 1.0, 0.1), STEEL_DARK, rpy=(0, ang, 0), collide=True)
    for sy in (1, -1):
        off.box((-2.75, 9.0 + sy * 0.5, 1.7), (math.hypot(3.5, 3.2), 0.05, 0.25), SAFETY_YELLOW, rpy=(0, ang, 0))
    ms.append(off)

    pal = Model("floor_pallets")
    for i, (x, y, h, c) in enumerate([(-6.0, -5.5, 1.1, CARDBOARD), (-6.0, -7.0, 0.8, WRAP),
                                      (-4.6, -5.5, 1.3, BIN_BLUE), (-6.0, 6.0, 1.0, CARDBOARD)]):
        pal.box((x, y, 0.075), (1.2, 1.0, 0.15), WOOD)
        pal.box((x, y, 0.15 + h / 2), (1.1, 0.9, h), c, collide=True)
    ms.append(pal)
    return ms


def build_board(b, bolt_mesh_uri, head_dx, head_outer_x, head_across, rows):
    """Panel, red bar, mount, floor station marker and 12 bolts for one board."""
    ms = []
    p = Model(b.panel, b.pose)
    p.box((0, 0, 0), PANEL, BOARD_FACE, collide=True, spec=0.0)
    ms.append(p)
    s = Model(b.stripe, b.pose)                  # model name kept; now the yellow bar
    s.box((-PANEL[0] / 2 - BAR[0] / 2, BAR_Y, 0), BAR, BAR_RED, collide=True, spec=0.2, name="bar")
    s.box((-PANEL[0] / 2 - NUB[0] / 2, NUB_Y, 0), NUB, BAR_RED, collide=True, spec=0.2, name="bar_tab")
    ms.append(s)

    mnt = Model(f"mount_{b.key}", b.pose)
    floor = -b.z
    bx = PANEL[0] / 2 + 0.2  # mount sits directly behind the panel
    if b.mount in ("gantry", "gantry_wide"):
        half = 3.0 if b.mount == "gantry" else 4.75
        hh = b.z + 0.4
        for sy in (1, -1):
            mnt.box((bx, sy * half, floor + hh / 2), (0.35, 0.35, hh), GANTRY_GREEN, collide=True, spec=0.3)
            for i in range(3):  # hazard bands at the column foot
                mnt.box((bx, sy * half, floor + 0.2 + i * 0.4), (0.36, 0.36, 0.2), BLACK)
            mnt.box((bx, sy * half, floor + 0.01), (0.6, 0.6, 0.02), STEEL_DARK)
        mnt.box((bx, 0, 0), (0.4, 2 * half + 0.35, 0.45), GANTRY_GREEN, collide=True, spec=0.3)
    elif b.mount == "column":
        hh = H
        cz = floor + hh / 2
        mnt.box((0.04, 0, cz), (0.03, 0.4, hh), STRUCT_BLUE)
        mnt.box((0.41, 0, cz), (0.03, 0.4, hh), STRUCT_BLUE)
        mnt.box((bx, 0, cz), (0.37, 0.03, hh), STRUCT_BLUE)
        mnt.collision_box((bx, 0, cz), (0.4, 0.4, hh))
        mnt.box((0.03, 0, 0), (0.02, 0.30, 0.14), STEEL_DARK)              # bracket plate
    elif b.mount == "piperack":
        hh = b.z + 2.2
        for sy in (1, -1):
            mnt.box((0.3, sy * 1.6, floor + hh / 2), (0.3, 0.3, hh), STRUCT_BLUE, collide=True)
        mnt.box((bx, 0, 0), (0.4, 3.5, 0.35), STRUCT_BLUE, collide=True)
        mnt.box((0.3, 0, 2.0), (0.4, 3.5, 0.3), STRUCT_BLUE, collide=True)
        pass                         # v3: no pipes on the rack
    if mnt.parts:
        ms.append(mnt)

    st = Model(f"inspection_station_{b.key}", b.pose)
    st.box((-rows["standoff"], 0, floor + 0.014), (1.2, 1.2, 0.001), ORANGE)
    st.box((-rows["standoff"], 0, floor + 0.019), (1.0, 1.0, 0.001), EPOXY_GREY)
    ms.append(st)

    truth_bolts = []
    for r, lz in enumerate(BOLT_Z):
        for c, ly in enumerate(BOLT_Y):
            idx = r * 6 + c + 1
            name = f"{b.prefix}m12_bolt_{idx:02d}"
            ang, out = LOOSE.get(name, (0.0, 0.0))
            if rows["random_heads"]:   # optional: heads at random angles like a real tightened board (hex: 60 deg)
                ang += random.Random(name).uniform(0, math.pi / 3)
            origin = b.to_world(-PANEL[0] / 2, ly, lz)            # bolt origin = board front face
            m = Model(name, (*origin, 0, 0, b.yaw))
            m.cyl((-WASHER_T / 2, 0, 0), WASHER_R, WASHER_T, WASHER, axis="x", spec=0.9, name="washer")
            m.mesh((head_dx - out, 0, 0), bolt_mesh_uri, BOLT_ZINC, rpy=(ang, 0, 0), spec=0.6, name="hex_head")
            m.cyl((0.015, 0, 0), 0.006, 0.030, BOLT_ZINC, axis="x", name="shaft")
            if rows["torque_marks"]:   # optional torque-seal match marks (not on the physical board)
                m.box((head_outer_x - out - 0.0004, 0, 0), (0.0008, 0.004, head_across * 0.92), ORANGE,
                      rpy=(ang, 0, 0), emissive=(0.35, 0.14, 0.0), name="torque_mark_head")
                for sz in (1, -1):
                    m.box((-0.0004, 0, sz * (WASHER_R + 0.004)), (0.0008, 0.004, 0.006), ORANGE,
                          emissive=(0.35, 0.14, 0.0), name=f"torque_mark_board_{'top' if sz > 0 else 'bot'}")
            ms.append(m)
            head_c = b.to_world(-PANEL[0] / 2 + head_dx + rows["head_center_x"] - out, ly, lz)
            truth_bolts.append({"name": name, "row": r + 1, "col": c + 1,
                                "head_center_enu": [round(v, 4) for v in head_c],
                                "head_center_ned": enu_to_ned(head_c),
                                "loose": name in LOOSE})
    return ms, truth_bolts


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", type=Path, default=None,
                    help="world to copy physics/GPS settings from (default: factory.sdf, else default.sdf)")
    ap.add_argument("--mesh", type=Path, default=WORLDS / "factory_m12_head.obj")
    ap.add_argument("--name", default="factory_v3")
    ap.add_argument("--out-dir", type=Path, default=WORLDS)
    ap.add_argument("--layout", choices=LAYOUTS, default="showcase")
    ap.add_argument("--lite", action="store_true", help="fewer lights and details for slow VMs")
    ap.add_argument("--no-board-lights", action="store_true", help="no spotlights on the boards")
    ap.add_argument("--standoff", type=float, default=1.0, help="inspection distance from board (m)")
    ap.add_argument("--torque-marks", action="store_true", help="add orange torque-seal marks to the bolts")
    ap.add_argument("--no-anchors", action="store_true", help="do not draw the UWB anchors")
    ap.add_argument("--random-heads", action="store_true", help="rotate each bolt head to a random angle "
                    "(default: all heads aligned, flats horizontal)")
    a = ap.parse_args()

    if a.src is None:
        a.src = WORLDS / "factory.sdf"
        if not a.src.is_file():
            a.src = WORLDS / "default.sdf"
            print(f"factory.sdf not found - copying physics/GPS settings from {a.src.name}")
    out = (a.out_dir / f"{a.name}.sdf").resolve()
    if out == a.src.resolve():
        sys.exit("ERROR: refusing to overwrite the source world.")
    if not a.src.is_file():
        sys.exit(f"ERROR: not found: {a.src}")
    if not a.mesh.is_file():
        write_hex_head_obj(a.mesh)
        print(f"bolt mesh not found - generated {a.mesh}")

    # ---- settings copied verbatim from the working world
    src_root = ET.parse(a.src).getroot()
    src_world = src_root.find("world")
    keep, dropped = [], []
    for child in src_world:
        (dropped if child.tag in ("model", "light", "scene", "include") else keep).append(child)
    heading = src_world.findtext("spherical_coordinates/heading_deg")

    # ---- bolt head mesh: seat it on the washer whatever its origin is
    mn, mx = obj_bbox(a.mesh)
    ext = [mx[i] - mn[i] for i in range(3)]
    print(f"bolt mesh bbox  min={fmt(mn)}  max={fmt(mx)}  size={fmt(ext)}")
    if ext[0] <= min(ext[1], ext[2]) and max(ext) < 0.1:
        head_dx = -WASHER_T - mx[0]            # back face of head touches washer
        head_outer_x = head_dx + mn[0]
        head_across = max(ext[1], ext[2])
        head_center_x = (mn[0] + mx[0]) / 2
    else:
        print("WARNING: mesh thickness is not along x or units look wrong - using original placement")
        head_dx, head_outer_x, head_across, head_center_x = -WASHER_T, -WASHER_T - 0.008, 0.019, -0.004
    mesh_uri = "file://" + str(a.mesh.resolve())

    # ---- build
    models = build_floor(a.lite) + build_hall(a.lite)          # v3: no build_equipment()
    if not a.no_anchors:
        anc = Model("uwb_anchors")
        for name, (x, y, z) in UWB_ANCHORS:
            x, y = x - ORIGIN_SHIFT[0], y - ORIGIN_SHIFT[1]          # final frame -> build frame
            side = 0
            anc.box((x, y, z), (0.10, 0.06, 0.14), (0.15, 0.15, 0.17), name=f"{name}_box")
            anc.box((x, y - side * 0.032, z + 0.03), (0.06, 0.004, 0.02), (1.0, 0.45, 0.0),
                    emissive=(0.9, 0.35, 0.0), name=f"{name}_led")             # orange status LED
            anc.cyl((x, y, z + 0.11), 0.006, 0.08, (0.15, 0.15, 0.17), name=f"{name}_antenna")
            anc.cyl((x, y, (z - 0.07) / 2), 0.03, z - 0.07, STEEL, collide=True, name=f"{name}_mast")
        models.append(anc)
    lights = [dir_light("hall_fill", (0.25, 0.15, -1.0), 0.55 if not a.lite else 0.7)]
    SX, SY = ORIGIN_SHIFT
    sh = lambda p: (p[0] + SX, p[1] + SY, *p[2:])                  # build frame -> final (corner) frame
    if not a.lite:
        for x in (0.0, 13.0, 26.0):
            for y in (-7.0, 7.0):
                lights.append(point_light(f"bay_light_{int(x)}_{'n' if y > 0 else 's'}", sh((x, y, 9.8))))

    boards, truth_boards = [Board(*t) for t in LAYOUTS[a.layout]], []
    for b in boards:
        ms, bolts = build_board(b, mesh_uri, head_dx, head_outer_x, head_across, {"head_center_x": head_center_x,
                                                                            "standoff": a.standoff,
                                                                            "torque_marks": a.torque_marks,
                                                                            "random_heads": a.random_heads})
        models += ms
        if not a.no_board_lights:
            lp = b.to_world(-2.2, 0.0, 1.3)
            d = [b.x - lp[0], b.y - lp[1], b.z - lp[2]]
            n = math.sqrt(sum(v * v for v in d))
            lights.append(spot_light(f"board_light_{b.key}", sh(lp), [v / n for v in d]))
        normal = b.rot(-1, 0, 0)                       # outward face normal
        vp = b.to_world(-a.standoff, 0, 0)             # hover point in front of the board
        truth_boards.append({
            "key": b.key, "panel_model": b.panel, "mount": b.mount,
            "board_size_m": {"width": PANEL[1], "height": PANEL[2], "thickness": PANEL[0]},
            "bolt_numbering": "01-06 top row, 07-12 bottom row, left to right; left = the side the bar's tab points to (yellow bar in the middle)",
            "center_enu": [round(v, 4) for v in sh((b.x, b.y, b.z))],
            "center_ned": enu_to_ned((b.x, b.y, b.z)),
            "yaw_enu_rad": round(b.yaw, 4),
            "outward_normal_enu": [round(v, 4) for v in normal],
            "inspection_viewpoint": {
                "standoff_m": a.standoff,
                "position_enu": [round(v, 4) for v in sh(vp)],
                "position_ned": enu_to_ned(vp),
                "heading_enu_rad": round(wrap(b.yaw), 4),     # face into the board
                "yaw_ned_rad": round(wrap(math.pi / 2 - b.yaw), 4),
            },
            "bolts": [dict(bt, head_center_enu=[round(v, 4) for v in sh(bt["head_center_enu"])]) for bt in bolts],
        })
    for m in models:                                                 # shift the whole world
        if m.name != "ground_plane":
            m.pose = sh(tuple(m.pose))

    names = [m.name for m in models]
    dup = {n for n in names if names.count(n) > 1}
    if dup:
        sys.exit(f"ERROR: duplicate model names: {dup}")

    amb = 0.62 if a.lite else 0.48
    scene = (f"<scene><ambient>{amb} {amb} {amb} 1</ambient><background>0.72 0.77 0.82 1</background>"
             "<shadows>false</shadows><grid>false</grid></scene>")
    body = "".join(ET.tostring(e, encoding="unicode") for e in keep)
    xml = (f'<sdf version="{src_root.get("version", "1.9")}"><world name="{a.name}">'
           f"{body}{scene}{''.join(lights)}{''.join(m.xml() for m in models)}</world></sdf>")

    root = ET.fromstring(xml)            # well-formedness check
    ET.indent(root, space="  ")
    if out.exists():
        bak = out.with_name(f"{out.stem}-{time.strftime('%Y%m%d-%H%M%S')}.sdf.bak")
        shutil.copy2(out, bak)
        print(f"previous {out.name} backed up to {bak.name}")
    out.write_text('<?xml version="1.0"?>\n' + ET.tostring(root, encoding="unicode") + "\n")

    truth = {
        "world": a.name, "layout": a.layout, "generated": time.strftime("%Y-%m-%d %H:%M:%S"),
        "frames": "ENU = Gazebo world, origin = SW floor corner (x fwd toward the boards, y left, z up); "
                  "the hall is x 0..36, y 0..24. NED = PX4 local, origin = launch pad: "
                  "N = y_enu - 12, E = x_enu - 8, D = -z_enu. Start PX4 with PX4_GZ_MODEL_POSE=\"8,12,0.2,0,0,0\".",
        "hall_enu": {"x": [0.0, 36.0], "y": [0.0, 24.0], "z": [0.0, H]},
        "spherical_heading_deg": heading,
        "launch_pad_enu": [SX, SY, 0.0],
        "boards": truth_boards,
        "uwb_anchors": [{"name": n, "pos": list(p)} for n, p in UWB_ANCHORS],
        "uwb_anchors_frame": "Gazebo ENU, origin = SW floor corner (all positive), metres",
    }
    truth_path = Path(__file__).resolve().parent / f"{a.name}_ground_truth.json"
    truth_path.write_text(json.dumps(truth, indent=2))

    n_vis = xml.count("<visual ")
    print(f"copied from {a.src.name}: {[e.tag for e in keep]}")
    print(f"replaced: {len(dropped)} models/lights/scene from the old world")
    if heading not in (None, "0", "0.0"):
        print(f"WARNING: spherical_coordinates heading_deg = {heading}; the ENU->NED mapping in the JSON assumes 0")
    print(f"models: {len(models)}  visuals: {n_vis}  lights: {len(lights)}  layout: {a.layout}"
          f"{'  (lite)' if a.lite else ''}")
    for tb in truth_boards:
        print(f"  board {tb['key']:<6} ENU {tb['center_enu']}  NED {tb['center_ned']}  "
              f"viewpoint NED {tb['inspection_viewpoint']['position_ned']}  "
              f"yaw_ned {tb['inspection_viewpoint']['yaw_ned_rad']}")
    print(f"wrote {out}")
    print(f"wrote {truth_path}")


if __name__ == "__main__":
    main()
