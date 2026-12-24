#!/usr/bin/env python3
"""
gz_gui.py - open the Gazebo window for the running simulation and follow the drone.

Started in the background by start_sim_v3.sh. It
  1. waits until the drone exists in Gazebo (PX4 may still be building),
  2. opens `gz sim -g` with tools/gui_drone.config (3D view + "Drone camera" panel),
     falling back to Gazebo's default layout if that config fails,
  3. tells the 3D view to follow the drone (/gui/follow) from behind and above.
Log: /tmp/capstone_gz_gui.log
"""
import argparse
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "teleop"))
os.environ.setdefault("GZ_IP", "127.0.0.1")
from gz_truth import TruthReader          # noqa: E402


def gz_service(service, reqtype, reptype, req):
    try:
        out = subprocess.run(["gz", "service", "-s", service, "--reqtype", reqtype, "--reptype", reptype,
                              "--timeout", "2000", "--req", req], capture_output=True, text=True, timeout=10)
        return "true" in out.stdout
    except (OSError, subprocess.TimeoutExpired):
        return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--world", default="factory_v3")
    ap.add_argument("--model", default="x500_mono_cam_0")
    ap.add_argument("--offset", type=float, nargs=3, default=[-2.5, 0.0, 1.2], help="follow offset x y z (m)")
    ap.add_argument("--wait", type=float, default=600, help="max s to wait for the simulation")
    a = ap.parse_args()

    print("waiting for the drone in Gazebo ...", flush=True)
    truth, t_end = None, time.time() + a.wait
    while time.time() < t_end:
        truth = TruthReader(a.world, a.model)
        t_try = time.time() + 10
        while truth.pos is None and time.time() < t_try:
            time.sleep(0.5)
        if truth.pos is not None:
            break
        truth.close()
    else:
        sys.exit("simulation did not start")
    truth.close()

    topic = f"/world/{a.world}/model/{a.model}/link/camera_link/sensor/camera/image"
    cfg = Path(tempfile.gettempdir()) / "capstone_gui_drone.config"
    cfg.write_text((HERE / "gui_drone.config").read_text().replace("@CAMERA_TOPIC@", topic))
    log = open(os.path.join(tempfile.gettempdir(), "capstone_gz_gui_window.log"), "w")
    gui = subprocess.Popen(["gz", "sim", "-g", "--gui-config", str(cfg)], stdout=log, stderr=log,
                           start_new_session=True)
    time.sleep(12)
    if gui.poll() is not None:
        print("custom layout failed - opening Gazebo's default window", flush=True)
        gui = subprocess.Popen(["gz", "sim", "-g"], stdout=log, stderr=log, start_new_session=True)

    x, y, z = a.offset
    t_end = time.time() + 60
    while time.time() < t_end:
        if gz_service("/gui/follow", "gz.msgs.StringMsg", "gz.msgs.Boolean", f'data: "{a.model}"'):
            gz_service("/gui/follow/offset", "gz.msgs.Vector3d", "gz.msgs.Boolean", f"x: {x} y: {y} z: {z}")
            print("camera follows the drone", flush=True)
            return
        time.sleep(2)
    print("could not set camera follow (right-click the drone in Gazebo -> Follow)", flush=True)


if __name__ == "__main__":
    main()
