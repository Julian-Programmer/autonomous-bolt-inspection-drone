#!/usr/bin/env python3
"""
run_tests.py - test series: UWB error level x camera centring off/on.

For every configuration it
  1. starts uwb/virtual_uwb.py with that noise level (fixed seed -> repeatable),
  2. waits for PX4's estimate to settle on the pad,
  3. flies mission_mav.py (with or without --align),
  4. stops the UWB script and reads results.json + the UWB log,
and writes one summary row per flight to tests/test_<time>/summary.csv
(same columns as the "Pruebas" sheet).

Needs: PX4 SITL + Gazebo running (factory_v2), the UWB EKF parameters set (see uwb/README.md),
nothing else talking to port 14030 or 14540 (no teleop, no other virtual_uwb.py).

  python teleop/run_tests.py                       # all 8 flights (~20-25 min)
  python teleop/run_tests.py --levels 1 4          # only test levels 1 and 4
  python teleop/run_tests.py --only on             # centring on only
  python teleop/run_tests.py --dry-run             # print what it would do
"""
import argparse, csv, json, math, os, signal, statistics, subprocess, sys, time
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
REAL_BARO = False
LEVELS = {1: (0.05, 0.02), 2: (0.10, 0.05), 3: (0.20, 0.10), 4: (0.30, 0.15)}   # sigma m, NLOS prob


def uwb_stats(log):
    """Median / 95 % horizontal error and 95 % vertical error of the UWB fixes in one log (cm)."""
    errs, verr = [], []
    with open(log) as f:
        for r in csv.DictReader(f):
            try:
                errs.append(math.hypot(float(r["uwb_n"]) - float(r["true_n"]), float(r["uwb_e"]) - float(r["true_e"])))
                verr.append(abs(float(r["uwb_alt"]) - float(r["true_alt"])))
            except (ValueError, KeyError):
                pass
    if not errs:
        return None, None, 0, None
    errs.sort()
    verr.sort()
    return (100 * statistics.median(errs), 100 * errs[int(0.95 * (len(errs) - 1))], len(errs),
            100 * verr[int(0.95 * (len(verr) - 1))])


def summarise(level, sigma, nlos, align, res, uwb, height):
    rows = res.get("boards", [])
    coarse = [b["coarse"] for b in rows if "coarse" in b]
    close = [b["closeup"] for b in rows if "closeup" in b]
    def mean(vals):
        vals = [x for x in vals if x is not None]
        return round(statistics.mean(vals), 1) if vals else ""
    truth = lambda ph, k: [p["truth"][k] * 100 for p in ph if p.get("truth")]
    offs_px = lambda ph: [math.hypot(*p["centre_offset_px"]) for p in ph if p.get("ok")]
    offs_mm = lambda ph: [math.hypot(*p["centre_offset_mm"]) for p in ph if p.get("ok")]
    photos = coarse + close
    all12 = bool(photos) and all(p.get("ok") and p.get("bolts_visible") == 12 for p in photos)
    found = sum(1 for p in photos if p.get("ok"))
    return {
        "Prueba": level, "Ruido UWB σ (cm)": round(sigma * 100), "Reflexiones NLOS (%)": round(nlos * 100),
        "Centrado por cámara": "Encendido" if align else "Apagado",
        "Altura": height + (" (baro real)" if REAL_BARO else ""),
        "Error medio de posición (cm)": mean(truth(coarse, "cam_err_m")),
        "Desplazamiento en la foto (px)": mean(offs_px(coarse)),
        "Desplazamiento en la foto (mm)": mean(offs_mm(coarse)),
        "Error vertical en la foto (cm)": mean([abs(v) for v in truth(coarse, "vertical_m")]),
        "Error close-up (cm)": mean(truth(close, "cam_err_m")),
        "Desplazamiento close-up (mm)": mean(offs_mm(close)),
        "12 tornillos visibles": "Sí" if all12 else "No",
        "Resultado": "Completada" if res.get("completed") else f"Abortada: {res.get('abort')}",
        "Fotos con tablero detectado": f"{found}/{len(photos)}",
        "UWB mediana horiz. (cm)": "" if uwb[0] is None else round(uwb[0], 1),
        "UWB 95 % horiz. (cm)": "" if uwb[1] is None else round(uwb[1], 1),
        "UWB 95 % vert. (cm)": "" if uwb[3] is None else round(uwb[3], 1),
        "Duración (s)": res.get("duration_s", ""),
        "Carpeta": res.get("_dir", ""),
    }


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--levels", type=int, nargs="+", default=[1, 2, 3, 4], choices=sorted(LEVELS))
    ap.add_argument("--only", choices=["off", "on"], help="run only centring off or on")
    ap.add_argument("--seed", type=int, default=1, help="UWB noise seed (same seed = same noise)")
    ap.add_argument("--settle", type=float, default=8, help="s to let the EKF settle on UWB before take-off")
    ap.add_argument("--mission-args", default="", help="extra arguments for mission_mav.py, in quotes")
    ap.add_argument("--sigma", type=float, help="custom UWB range noise (m); runs one custom level 0 instead of --levels")
    ap.add_argument("--nlos", type=float, default=0.01, help="NLOS probability for --sigma")
    ap.add_argument("--camera-hold", action="store_true",
                    help="EXPERIMENTAL, crashed twice on 24 Dec: the camera replaces UWB in PX4 near the boards. Default: "
                         "PX4 always flies on UWB and the camera only decides the next move (mission_mav.py)")
    ap.add_argument("--no-camera-hold", action="store_true",
                    help="now the default; kept so older commands still work")
    ap.add_argument("--real-baro", action="store_true",
                    help="replay the real Pixhawk barometer error (tools/baro_logs/baro_real_errors.csv) into PX4")
    ap.add_argument("--height", default="baro", choices=["baro", "baro+uwb", "uwb+baro", "baro+camera"],
                    help="label only: must match EKF2_EV_CTRL in PX4 (1 = baro, 3 = baro+uwb)")
    ap.add_argument("--world", default="factory_v2", help="world name (factory_v2 or factory_v3)")
    ap.add_argument("--real-errors", action="store_true",
                    help="replay the range errors measured with the real anchors (uwb/uwb_real_errors.csv) "
                         "instead of the synthetic noise levels; runs one level 0")
    ap.add_argument("--extra-noise", action="store_true",
                    help="with --real-errors: add +5 cm jitter, 3 %% multipath spikes (0.3-1 m), 5 %% dropouts")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    global REAL_BARO
    REAL_BARO = a.real_baro

    EXTRA = (0.05, 0.03, 0.05) if a.extra_noise else (0.0, 0.0, 0.0)   # sigma m, spike prob, dropout prob
    if a.real_errors:
        LEVELS[0] = EXTRA[:2]                     # label: extra noise on top of the real errors
        a.levels = [0]
    if a.sigma is not None:
        LEVELS[0] = (a.sigma, a.nlos)
        a.levels = [0]
    plan = [(lv, al) for lv in a.levels for al in (False, True) if a.only is None or al == (a.only == "on")]
    out = ROOT / "tests" / datetime.now().strftime("test_%Y%m%d_%H%M%S")
    print(f"{len(plan)} flights -> {out}   (height: {a.height})")
    for lv, al in plan:
        s, n = LEVELS[lv]
        print(f"  test {lv}: sigma {s * 100:.0f} cm, NLOS {n * 100:.0f} %, centring {'ON' if al else 'off'}")
    if a.dry_run:
        return
    out.mkdir(parents=True)
    summary = out / "summary.csv"
    log_dir = ROOT / "uwb" / "logs"
    writer = None
    with open(summary, "w", newline="") as fs:
        for i, (lv, al) in enumerate(plan, 1):
            sigma, nlos = LEVELS[lv]
            tag = f"{('realx' if a.extra_noise else 'real') if a.real_errors else f'test{lv}'}_{'on' if al else 'off'}"
            print(f"\n===== flight {i}/{len(plan)}: {tag}  (sigma {sigma * 100:.0f} cm, NLOS {nlos * 100:.0f} %) =====")
            before = set(log_dir.glob("uwb_*.csv")) if log_dir.exists() else set()
            gate = max(0.08, 1.6 * sigma)            # outlier gate must grow with the noise, else no fixes
            uwb_args = (["--real-errors", "--extra-sigma", str(EXTRA[0]), "--extra-nlos", str(EXTRA[1]),
                         "--extra-drop", str(EXTRA[2])] if a.real_errors else
                        ["--sigma", str(sigma), "--nlos-prob", str(nlos), "--rms-gate", f"{gate:.3f}"])
            if a.real_baro:
                uwb_args += ["--baro-replay"]
            if al and a.camera_hold and not a.no_camera_hold:  # experimental: camera replaces UWB near the boards
                uwb_args += ["--vision"]
            uwb = subprocess.Popen([sys.executable, str(ROOT / "uwb" / "virtual_uwb.py"), "--world", a.world,
                                    *uwb_args, "--seed", str(a.seed)],
                                   stdout=open(out / f"{tag}_uwb.txt", "w"), stderr=subprocess.STDOUT,
                                   start_new_session=True)       # Ctrl+C must not stop it before the drone has landed
            time.sleep(a.settle)
            if uwb.poll() is not None:
                print("!! virtual_uwb.py stopped - see", out / f"{tag}_uwb.txt")
                break
            cmd = [sys.executable, "-u", str(HERE / "mission_mav.py"), "--out-dir", str(out), "--tag", tag,
                   "--ground-truth", str(ROOT / "world_gen" / f"{a.world}_ground_truth.json")] \
                + (["--align"] if al else []) + a.mission_args.split()
            with open(out / f"{tag}_mission.txt", "w") as fm:
                p = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
                stopped = False
                while True:
                    try:
                        line = p.stdout.readline()
                        if not line:
                            break
                        fm.write(line)
                        fm.flush()
                        if line.startswith(("->", "   board", "   no board", "   align", "   ->", "!!", "Mission",
                                            "   approach", "   baro", "   blind", "   !!")):
                            print(line, end="", flush=True)
                    except KeyboardInterrupt:                  # the mission gets the Ctrl+C too and lands
                        if stopped:
                            p.terminate()
                        stopped = True
                        print("\nCtrl+C: landing first (UWB keeps running). Ctrl+C again = stop now.", flush=True)
                p.wait()
            uwb.send_signal(signal.SIGINT)
            try:
                uwb.wait(5)
            except subprocess.TimeoutExpired:
                uwb.kill()
            if stopped:
                print("Stopped by the user.")
                break
            new_logs = sorted(set(log_dir.glob("uwb_*.csv")) - before)
            stats = uwb_stats(new_logs[-1]) if new_logs else (None, None, 0, None)
            mdir = sorted(out.glob("mission_*"), key=os.path.getmtime)
            res = {}
            if mdir and (mdir[-1] / "results.json").exists():
                res = json.loads((mdir[-1] / "results.json").read_text())
                res["_dir"] = mdir[-1].name
                mdir[-1].rename(out / f"{tag}")              # readable folder names
                res["_dir"] = tag
            row = summarise(lv, sigma, nlos, al, res, stats, a.height)
            if writer is None:
                writer = csv.DictWriter(fs, fieldnames=list(row))
                writer.writeheader()
            writer.writerow(row)
            fs.flush()
            print(f"   => position error {row['Error medio de posición (cm)']} cm, vertical {row['Error vertical en la foto (cm)']} cm, "
                  f"close-up {row['Error close-up (cm)']} cm, "
                  f"12 bolts: {row['12 tornillos visibles']}, {row['Resultado']}")
            if not res.get("completed"):
                print("!! flight did not complete - check the drone in Gazebo before continuing.")
                if input("Continue with the next flight? [y/N] ").strip().lower() != "y":
                    break
            time.sleep(5)                                      # let PX4 finish disarming
    print(f"\nSummary: {summary}")
    # results page (charts + photos) -> <test folder>/report.html, opens in the browser
    subprocess.run([sys.executable, str(ROOT / "tools" / "report_results.py"), str(out)])


if __name__ == "__main__":
    main()
