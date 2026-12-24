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

## Simulated flight: photos at 1 m

| Left | Center | Right |
|---|---|---|
| ![Left board](docs/images/sim_board_left.png) | ![Center board](docs/images/sim_board_center.png) | ![Right board](docs/images/sim_board_right.png) |
| 8.3 cm | 13.6 cm | 3.0 cm |

Taken autonomously in one simulated flight (24 Dec 2026): PX4 flies on simulated UWB with real measured errors, and
OpenCV guides the approach to each board. The last row is the camera's true position error; all 12 bolts were in view each time.

## Contents

| Path | What it does |
|---|---|
| `start_sim_v3.sh` | Starts PX4, the Gazebo window and the drone camera view |
| `teleop/run_tests.py` | Main entry point: simulated UWB + mission + results page for each flight |
| `teleop/mission_mav.py` | Autonomous mission: find each board, move in with the camera, photo, back off, return and land |
| `teleop/board_align.py` | OpenCV board detection (`solvePnP`): distance, offset and the 12 bolt positions |
| `teleop/live_view.py` | Drone camera window with the detection drawn on top |
| `teleop/teleop_mav.py` | Keyboard control with a photo key |
| `uwb/virtual_uwb.py` | Simulated UWB positioning (4 anchors, 1 tag) replacing GPS: see `uwb/README.md` |
| `world_gen/gen_factory_v3.py` | Builds the hall `factory_v3.sdf` and a ground-truth JSON with every board and bolt position |
| `tools/` | Results page, webcam test with the real board, Pixhawk barometer tools |

### Inspection boards
White plate 250 × 100 mm, 2 × 6 M12 bolts at 40 mm pitch, yellow bar in the middle with a short tab
pointing to the board's left. Bolts are numbered 01–06 (top row) and 07–12 (bottom row), left to right.

| Board | Gazebo ENU (x, y, z) | Faces |
|---|---|---|
| Left | (20, 21, 5.0) | back toward the launch pad (−x) |
| Center | (24, 12, 6.0) | back toward the launch pad (−x) |
| Right | (30, 3, 7.0) | +y |

## Requirements
- PX4-Autopilot (tested on `main`, Nov 2026) with Gazebo Harmonic. On macOS (Apple Silicon): `./Tools/setup/macos.sh --sim-tools`
- Python packages: `pip install -r requirements.txt`

## Quick start (macOS)
Clone the repository to `~/capstone_sim` (the scripts use that path).
```bash
# first time only: build the world
cd ~/PX4-Autopilot && source .venv/bin/activate
python ~/capstone_sim/world_gen/gen_factory_v3.py

# terminal 1: start the simulation
~/capstone_sim/start_sim_v3.sh

# terminal 2: fly the three boards with replayed real UWB and barometer errors
cd ~/PX4-Autopilot && source .venv/bin/activate
python ~/capstone_sim/teleop/run_tests.py --real-errors --extra-noise --real-baro --height baro+camera --only on
```
The PX4 parameters must be set once: see `uwb/README.md`. Overview photos only: add `--mission-args "--closeup 0"`.

### Teleop keys
`t` take off (1 m) · arrows move 0.25 m (relative to the drone's heading) · `w`/`s` up/down 0.2 m ·
`a`/`d` yaw ±10° · `h` hold · `p` photo · `l` land · `q` quit

## Coordinate frames
- **Gazebo (ENU):** origin at the south-west floor corner; x = east (toward the boards), y = north (left), z = up.
- **PX4 local (NED):** n = north (left), e = east (forward), d = down (altitude = −d).
  The origin is the H launch pad, at ENU (8, 12) (where PX4 starts).
- **Yaw (PX4):** 0° = north (left), +90° = east (forward), ±180° = south (right), −90° = west (back).

## Notes
- PX4 binds Gazebo to localhost. `gz` commands in another terminal need `export GZ_IP=127.0.0.1` (the scripts set it themselves).
- The mission transits at a safe altitude (default 7.5 m, raised automatically if a board is higher) to clear the gantry.
- Generated files (`factory_v3.sdf`, photos, mission logs) are not tracked; regenerate them with the scripts.

## Roadmap
1. ~~Virtual UWB anchors replacing GPS~~ (done: `uwb/`)
2. ~~Camera-guided approach to each board~~ (done: left board flown; all three with the current version pending)
3. Faster camera pipeline
4. Bolt detection and loose-bolt classification
5. Hardware-in-the-loop with the Pixhawk 6C Mini
