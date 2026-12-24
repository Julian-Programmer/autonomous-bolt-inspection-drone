# Virtual UWB (GPS-denied flight in the simulation)

`virtual_uwb.py` replaces GPS with simulated UWB positioning:

```
Gazebo true position -> ranges to 4 anchors (+ noise, NLOS outliers, dropouts)
 -> trilateration (least squares, outlier rejection) -> PX4 EKF2 (MAVLink ODOMETRY, 30 Hz)
```

- **Anchors:** A1–A4 (4 anchors, 1 tag on the drone) in `world_gen/factory_v2_ground_truth.json` (`uwb_anchors`, Gazebo ENU), drawn in the world as small boxes with an orange LED.
- **Error model (defaults):** σ = 5 cm per range, 2 % NLOS (+0.3…1.0 m), 3 % dropouts.
- **Offline accuracy of the solver** (anchor layout as above): horizontal median ≈ 4.5 cm, 95 % ≈ 11–12 cm; vertical 95 % ≈ 12–31 cm. That's why PX4 uses UWB **horizontally only** and the **barometer for height**.
- **Log:** `uwb/logs/uwb_<time>.csv` with true and UWB position and error, 30 Hz.

## PX4 settings (one time, in the `pxh>` console)

```
param set EKF2_GPS_CTRL 0       # don't fuse GPS
param set EKF2_EV_CTRL 1        # external vision: horizontal position only
param set EKF2_HGT_REF 0        # height reference: barometer
param set EKF2_EV_NOISE_MD 1    # use the noise parameter below
param set EKF2_EVP_NOISE 0.1    # assumed UWB position noise (m)
param set EKF2_EV_DELAY 30      # ms
param set COM_ARM_WO_GPS 1      # allow arming without GPS
param save
```
**Variant: height from barometer + UWB** (UWB Z fused with the baro, baro stays the reference):
```
param set EKF2_EV_CTRL 3        # external vision: horizontal + vertical position
param set EKF2_EVP_NOISE 0.15   # for sigma = 10 cm ranges
param save
```
Back to baro-only height: `param set EKF2_EV_CTRL 1`. Label the run with `run_tests.py --height baro+uwb`.

Then restart the simulation. Back to GPS: stop the simulation and delete the saved parameters
(`rm ~/PX4-Autopilot/build/px4_sitl_default/rootfs/parameters*.bson`), then start again.

## Run

```
# tab 1
PX4_GZ_WORLD=factory_v2 make px4_sitl gz_x500_mono_cam
# tab 2: UWB (leave running)
python ~/capstone_sim/uwb/virtual_uwb.py
# tab 3: fly
python ~/capstone_sim/teleop/mission_mav.py      # or teleop_mav.py
```

The UWB script uses PX4's third MAVLink link (port 14030), so teleop and mission keep using 14540.
Options: `--sigma`, `--nlos-prob`, `--drop-prob`, `--rate`, `--rms-gate`, `--seed`.

## Real measured errors + factory_v3 (Dec 17)

`uwb_real_errors.csv` holds every range error (measured − true distance) recorded with the real
ESP32 + DWM3000 anchors in the three Dec 8 tests (1,083 values, per anchor, in time order).
`--real-errors` replays them instead of the synthetic noise (each test ~30 s, looped; ~3 Hz per anchor, held in between).

```
~/capstone_sim/start_sim_v3.sh                                               # tab 1: smaller world, corner origin
python ~/capstone_sim/uwb/virtual_uwb.py --world factory_v3 --real-errors    # tab 2
python ~/capstone_sim/teleop/mission_mav.py --ground-truth ~/capstone_sim/world_gen/factory_v3_ground_truth.json   # tab 3
# or all flights automatically:
python ~/capstone_sim/teleop/run_tests.py --world factory_v3 --real-errors
```
factory_v3 (`world_gen/gen_factory_v3.py`): hall 36 × 24 × 12 m, origin = SW floor corner (all positive),
launch pad at ENU (8, 12), anchors A1 (2,22,10), A2 (2,2,2), A3 (34,22,2), A4 (34,2,10). PX4 NED stays pad-relative.
Backups of the files changed for this: `virtual_uwb.before_v3.py`, `teleop/run_tests.before_v3.py`.
