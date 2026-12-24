# Autonomous drone bolt inspection: simulation

PX4 SITL + Gazebo Harmonic simulation of an X500 quadcopter with a camera that
inspects M12 bolts on three boards in a factory hall. Flight control runs over
MAVLink (pymavlink), with no ROS needed.

## Demo

Simulation in PX4 + Gazebo (sped up). The drone visits three boards using simulated UWB positioning, photographs them and lands. OpenCV detects the board in the camera view; it is not steering the drone in this recording.

https://github.com/user-attachments/assets/e99e300f-35e3-44fd-81cd-20aa5e6f4b8c

## Board detection

![OpenCV finding the real test board: outline, 12 bolts, distance and centre offset](docs/images/board_detection.jpg)

The same OpenCV detector the simulated drone uses, tested here on the real board with a hand-held setup
(`tools/webcam_align.py`). Green outline = detected board, magenta circles = expected positions of the 12 bolts,
red dot = image centre, green dot = board centre. The offset between the two dots tells the drone how to move.

## Contents

| Path | What it does |
|---|---|
| `world_gen/gen_factory_v2.py` | Builds the factory world `factory_v2.sdf` (48 × 32 m hall, 3 inspection boards) and a ground-truth JSON |
| `world_gen/factory_v2_ground_truth.json` | Every board and bolt position in Gazebo ENU and PX4 NED, plus one inspection viewpoint per board |
| `teleop/teleop_mav.py` | Keyboard teleop (OFFBOARD position setpoints at 20 Hz) with a camera photo key |
| `teleop/mission_mav.py` | Autonomous mission: visit all boards, take a photo at each, return and land |
| `uwb/virtual_uwb.py` | Simulated UWB positioning (4 anchors, 1 tag) replacing GPS: see `uwb/README.md` |

### Inspection boards
White plate 250 × 100 mm, 2 × 6 M12 bolts at 40 mm pitch, yellow bar in the middle with a short tab
pointing to the board's left. Bolts are numbered 01–06 (top row) and 07–12 (bottom row), left to right.

| Board | Gazebo ENU (x, y, z) | Faces |
|---|---|---|
| Left | (12, 9, 5.0) | back toward the launch pad (−x) |
| Center | (16, 0, 6.0) | back toward the launch pad (−x) |
| Right | (22, −9, 7.0) | +y |

## Requirements
- PX4-Autopilot (tested on `main`, Nov 2026) with Gazebo Harmonic. On macOS (Apple Silicon): `./Tools/setup/macos.sh --sim-tools`
- Python packages: `pip install -r requirements.txt`

## Quick start (macOS)
```bash
# terminal 1: build the world and start the simulation
cd ~/PX4-Autopilot && source .venv/bin/activate
python <repo>/world_gen/gen_factory_v2.py            # writes Tools/simulation/gz/worlds/factory_v2.sdf
PX4_GZ_WORLD=factory_v2 make px4_sitl gz_x500_mono_cam

# terminal 2: fly
cd ~/PX4-Autopilot && source .venv/bin/activate
python <repo>/teleop/teleop_mav.py                    # keyboard control
python <repo>/teleop/mission_mav.py --dry-run         # show the mission plan
python <repo>/teleop/mission_mav.py                   # fly it autonomously
```
Generator options: `--lite` (fewer lights), `--layout original`, `--random-heads`, `--torque-marks`, `--standoff 1.0`.

### Teleop keys
`t` take off (1 m) · arrows move 0.25 m (relative to the drone's heading) · `w`/`s` up/down 0.2 m ·
`a`/`d` yaw ±10° · `h` hold · `p` photo · `l` land · `q` quit

## Coordinate frames
- **Gazebo (ENU):** x = east (forward from the launch pad toward the boards), y = north (left), z = up.
- **PX4 local (NED):** n = north (left), e = east (forward), d = down (altitude = −d).
  The origin is the H launch pad (where PX4 starts).
- **Yaw (PX4):** 0° = north (left), +90° = east (forward), ±180° = south (right), −90° = west (back).

## Notes
- PX4 binds Gazebo to localhost. `gz` commands in another terminal need `export GZ_IP=127.0.0.1` (the scripts set it themselves).
- The mission transits at a safe altitude (default 7.5 m, raised automatically if a board is higher) to clear the gantry.
- Generated files (`factory_v2.sdf`, photos, mission logs) are not tracked; regenerate them with the scripts.

## Roadmap
1. ~~Virtual UWB anchors replacing GPS~~ (done: `uwb/`); compare against the GPS reference run
2. Camera-based alignment in front of each board (board detection + `solvePnP`)
3. Bolt detection and loose-bolt classification
4. Hardware-in-the-loop with the Pixhawk 6C Mini
