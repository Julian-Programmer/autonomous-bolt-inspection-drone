#!/bin/bash
# start_sim_v3.sh - start the smaller factory_v3 world (corner origin) and open the Gazebo window following the drone.
# Usage (Mac Terminal):  ~/capstone_sim/start_sim_v3.sh
# The drone spawns on the H pad at ENU (8, 12); PX4's local origin is the pad, as in factory_v2.
cd ~/PX4-Autopilot || exit 1
# Fresh start every time: Ctrl+C stops PX4 but Gazebo's world keeps running in the background, and a new
# start re-attaches to it (the drone then starts where it last landed). Stop any leftover simulation first.
pkill -f "gz sim" 2>/dev/null
pkill -f "px4_sitl_default/bin/px4" 2>/dev/null
pkill -f "capstone_sim/teleop/live_view.py" 2>/dev/null
pkill -f "capstone_sim/tools/gz_gui.py" 2>/dev/null
pkill -f "capstone_sim/uwb/virtual_uwb.py" 2>/dev/null
sleep 2
source .venv/bin/activate
export GZ_IP=127.0.0.1
python ~/capstone_sim/tools/gz_gui.py --world factory_v3 > /tmp/capstone_gz_gui.log 2>&1 &
# live drone camera + OpenCV board detection + "photo taken" banner, in its own Terminal window
osascript -e 'tell application "Terminal" to do script "cd ~/PX4-Autopilot && source .venv/bin/activate && python ~/capstone_sim/teleop/live_view.py --world factory_v3 --wait"' >/dev/null
# PX4 does not start its simulated barometer (sensor_baro_sim) in Gazebo runs: start it once PX4 is up,
# if SENS_EN_BAROSIM = 1 (used to replay the real Pixhawk barometer error). Log: /tmp/capstone_barosim.log
(
  BIN=~/PX4-Autopilot/build/px4_sitl_default/bin
  for i in $(seq 1 90); do
    sleep 2
    "$BIN/px4-param" compare SENS_EN_BAROSIM 1 >/dev/null 2>&1 || continue   # PX4 not up yet, or disabled
    "$BIN/px4-sensor_baro_sim" start && echo "sensor_baro_sim started" ; break
  done
) > /tmp/capstone_barosim.log 2>&1 &
HEADLESS=1 PX4_GZ_WORLD=factory_v3 PX4_GZ_MODEL_POSE="8,12,0.2,0,0,0" make px4_sitl gz_x500_mono_cam
