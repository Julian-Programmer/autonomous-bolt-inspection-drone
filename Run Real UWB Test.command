#!/bin/bash
# Double-click: factory_v3 world + replayed real UWB range errors, 2 flights (centring off / on).
# Opens the simulation in its own Terminal window, sets the GPS-off UWB parameters, then runs run_tests.py.
cd "$HOME/capstone_sim" || exit 1
export GZ_IP=127.0.0.1
PY="$HOME/PX4-Autopilot/.venv/bin/python"
"$PY" -c "import pymavlink" 2>/dev/null || { echo "pymavlink missing in PX4 .venv"; read -n1 -p "Press any key..."; exit 1; }

if pgrep -f "bin/px4" >/dev/null || pgrep -f "gz sim" >/dev/null; then
  echo "A simulation is already running. Stop it (Ctrl+C in its window) and double-click this again."
  read -n1 -p "Press any key to close..."; exit 1
fi

echo "== 1/3 Starting PX4 + Gazebo (factory_v3) in a new window..."
osascript -e 'tell application "Terminal" to do script "~/capstone_sim/start_sim_v3.sh"' >/dev/null

echo "== 2/3 Waiting for PX4, then setting UWB parameters (GPS off, baro + UWB height)..."
"$PY" - <<'PYEOF' || { read -n1 -p "Press any key to close..."; exit 1; }
import time, sys
from pymavlink import mavutil
m = mavutil.mavlink_connection("udpin:0.0.0.0:14540")
if m.wait_heartbeat(timeout=240) is None:
    sys.exit("No heartbeat from PX4 after 4 min - check the simulation window.")
time.sleep(8)
want = {"EKF2_GPS_CTRL": 0, "EKF2_EV_CTRL": 3, "EKF2_HGT_REF": 0, "EKF2_EV_NOISE_MD": 1,
        "EKF2_EVP_NOISE": 0.15, "EKF2_EV_DELAY": 30, "COM_ARM_WO_GPS": 1}
ints = {"EKF2_GPS_CTRL", "EKF2_EV_CTRL", "EKF2_HGT_REF", "EKF2_EV_NOISE_MD", "COM_ARM_WO_GPS"}
import struct
enc = lambda v: struct.unpack("<f", struct.pack("<i", int(v)))[0]   # PX4 uses bytewise int encoding
dec = lambda f: struct.unpack("<i", struct.pack("<f", f))[0]
for name, val in want.items():
    isint = name in ints
    t = mavutil.mavlink.MAV_PARAM_TYPE_INT32 if isint else mavutil.mavlink.MAV_PARAM_TYPE_REAL32
    ok = False
    for _ in range(5):
        m.param_set_send(name, enc(val) if isint else val, t)
        end = time.time() + 2
        while time.time() < end:
            r = m.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
            if r and r.param_id == name:
                got = dec(r.param_value) if isint else r.param_value
                ok = abs(got - val) < 1e-3
                break
        if ok:
            print(f"   {name} = {val}"); break
    if not ok:
        sys.exit(f"Could not set {name}")
m.close()
PYEOF

echo "== 3/3 Flying the test series (real UWB errors, centring off + on, ~6-8 min)..."
"$PY" teleop/run_tests.py --world factory_v3 --real-errors --height baro+uwb
echo
echo "Done. Results are in ~/capstone_sim/tests/ (newest folder, summary.csv)."
read -n1 -p "Press any key to close..."
