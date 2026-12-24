#!/bin/bash
# start_sim.sh - start the factory simulation and open the Gazebo window following the drone.
# Usage (Mac Terminal):  ~/capstone_sim/start_sim.sh
# The pxh> console stays in this tab. Close the Gazebo window yourself when done.
cd ~/PX4-Autopilot || exit 1
source .venv/bin/activate
export GZ_IP=127.0.0.1
python ~/capstone_sim/tools/gz_gui.py > /tmp/capstone_gz_gui.log 2>&1 &
HEADLESS=1 PX4_GZ_WORLD=factory_v2 make px4_sitl gz_x500_mono_cam
