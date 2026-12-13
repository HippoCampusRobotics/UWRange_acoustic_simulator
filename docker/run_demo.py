#!/usr/bin/env python3
"""Headless demo of the UWRange acoustic simulator.

The upstream code reads its configuration from <package>/config/*.json and appends its logs to
<package>/src/acoustic_sim/Data/test1.csv, i.e. inside the source tree. To leave the installed
package untouched, every part of the demo runs on a staged copy of the package in a scratch
directory with its own config files. The generated ROS messages (acoustic_sim.msg) are linked in
from the catkin devel space.

Parts (DEMO_PARTS, comma separated, default "offline,ros"):
  offline  paper circle scenario through acoustic simulation + UKF without ROS ("RosRun": false)
  ros      upstream ROS node fed by circle_feeder.py ("RosRun": true)
"""

import csv
import json
import os
import runpy
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

PKG = os.environ.get("ACOUSTIC_SIM_PKG", "/ws/src/acoustic_sim")
DEVEL_MSG = os.environ.get(
    "ACOUSTIC_SIM_MSG", "/ws/devel/lib/python3/dist-packages/acoustic_sim/msg")
HERE = os.path.dirname(os.path.abspath(__file__))
PAPER_CFG = "src/acoustic_sim/Data/broadcast/config_100Hz_circle_20m_02513ms_broadcast_PRR985_STD66_meas.txt"
PAPER_MEAS = "src/acoustic_sim/Data/broadcast/100Hz_circle_20m_02513ms_broadcast_PRR985_STD66_meas.csv"


def stage(out_dir, name, acoustic_cfg, filter_cfg):
    """Copy the package to out_dir/name and write the given config files into the copy."""
    dst = os.path.join(out_dir, name)
    shutil.copytree(PKG, dst, ignore=shutil.ignore_patterns(".git", "__pycache__", "docker"))
    for fname, cfg in (("acoustic_config.json", acoustic_cfg), ("filter_config.json", filter_cfg)):
        with open(os.path.join(dst, "config", fname), "w") as f:
            json.dump(cfg, f, indent=2)
    os.symlink(DEVEL_MSG, os.path.join(dst, "src", "acoustic_sim", "msg"))
    return dst


def load_json(path):
    with open(path) as f:
        return json.load(f)


def range_stats(rows):
    """rows: list of (t, dist, realDist, id, error)."""
    a = np.array(rows, dtype=float)
    ids, counts = np.unique(a[:, 3].astype(int), return_counts=True)
    return {
        "n": len(a),
        "per_anchor": dict(zip(ids.tolist(), counts.tolist())),
        "err_mean": float(a[:, 4].mean()),
        "err_std": float(a[:, 4].std()),
    }


def run_offline(out_dir):
    print("[demo] === part 1: offline paper scenario (RosRun=false) ===", flush=True)
    acoustic = load_json(os.path.join(PKG, PAPER_CFG))
    acoustic["config"][0]["RosRun"] = False
    filt = load_json(os.path.join(PKG, "config", "filter_config.json"))
    # Start the filter at the trajectory start instead of the Gazebo spawn point of the default config.
    for i in (1, 2):
        filt["config"][i]["settings"]["InitState"] = [25.0, 45.0, -1.0]
    pkg = stage(out_dir, "offline", acoustic, filt)
    sys.path.insert(0, os.path.join(pkg, "src"))

    np.random.seed(int(os.environ.get("DEMO_SEED", "0")))
    mod = runpy.run_path(os.path.join(pkg, "nodes", "simulation_class.py"), run_name="uwrange_demo")
    simu = mod["simulation"]()

    steps = int(os.environ.get("DEMO_STEPS", "0"))
    if steps > 0:
        loader = simu.dataloader
        full = loader.inputClearedData

        def truncated():
            data = full()
            return tuple(d[:steps] if isinstance(d, list) else d for d in data)
        loader.inputClearedData = truncated

    t0 = time.time()
    simu.run()
    wall = time.time() - t0

    p = simu.plot1
    gps = np.array([p.GPSx, p.GPSy]).T
    est = np.array([p.Filterx, p.Filtery]).T
    t = np.array(p.timeGPS)
    # dataLoader.inputClearedData leaves the time of the last sample at 0 (its loop fills
    # time_gps[0..n-2]), so the final step runs with a negative dt; leave that sample out.
    if len(t) > 1 and t[-1] < t[-2]:
        gps, est, t = gps[:-1], est[:-1], t[:-1]
    err = np.linalg.norm(gps - est, axis=1)
    settled = t > 30.0
    rmse_all = float(np.sqrt(np.mean(err ** 2)))
    rmse_settled = float(np.sqrt(np.mean(err[settled] ** 2))) if settled.any() else float("nan")

    sim_rows = []
    for aid in (1, 2, 3, 4):
        times = getattr(p, "time%d" % aid)
        dists = getattr(p, "sim_Meas%d" % aid)
        errs = getattr(p, "Err%d" % aid)
        sim_rows += [(tt, d, d - e, aid, e) for tt, d, e in zip(times, dists, errs)]
    sim = range_stats(sim_rows)
    with open(os.path.join(PKG, PAPER_MEAS)) as f:
        ref_rows = [r for r in csv.reader(f) if r]
    ref_rows = [r for r in ref_rows if float(r[0]) <= t[-1]]
    ref = range_stats(ref_rows)

    with open(os.path.join(out_dir, "offline_meas.csv"), "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "dist", "realDist", "anchor", "error"])
        w.writerows(sorted(sim_rows))
    np.savetxt(os.path.join(out_dir, "offline_track.csv"), np.column_stack([t, gps, est]),
               delimiter=",", header="t,gps_x,gps_y,ukf_x,ukf_y", comments="")
    import matplotlib.pyplot as plt
    for num in plt.get_fignums():
        plt.figure(num).savefig(os.path.join(out_dir, "offline_fig%d.png" % num), dpi=80)
    plt.close("all")

    print("[demo] offline: %d steps (%.1f s simulated) in %.1f s wall" % (len(t), t[-1], wall))
    print("[demo] offline ranges simulated : n=%d per anchor %s, range error mean %.3f m std %.3f m"
          % (sim["n"], sim["per_anchor"], sim["err_mean"], sim["err_std"]))
    print("[demo] offline ranges authors'  : n=%d per anchor %s, range error mean %.3f m std %.3f m"
          % (ref["n"], ref["per_anchor"], ref["err_mean"], ref["err_std"]))
    print("[demo] offline UKF vs ground truth: horizontal RMSE %.3f m (all), %.3f m (t>30 s), max %.3f m"
          % (rmse_all, rmse_settled, float(err.max())))

    ok = (sim["n"] > 0
          and len(sim["per_anchor"]) == 4
          and abs(sim["n"] - ref["n"]) <= 0.1 * ref["n"]
          and 0.5 * ref["err_std"] <= sim["err_std"] <= 2.0 * ref["err_std"]
          and rmse_settled < 1.0)
    print("[demo] offline check: %s" % ("PASS" if ok else "FAIL"), flush=True)
    return ok


def run_ros(out_dir):
    print("[demo] === part 2: ROS node (RosRun=true) fed by circle_feeder.py ===", flush=True)
    acoustic = load_json(os.path.join(PKG, "config", "acoustic_config.json"))
    acoustic["config"][0]["RosRun"] = True
    acoustic["config"][0]["SimulationPath"] = False   # subscribe to ground_truth/state, not /bluero/...
    filt = load_json(os.path.join(PKG, "config", "filter_config.json"))
    pkg = stage(out_dir, "ros", acoustic, filt)
    seconds = float(os.environ.get("DEMO_ROS_SECONDS", "40"))

    env = dict(os.environ)
    env["PYTHONPATH"] = os.path.join(pkg, "src") + os.pathsep + env.get("PYTHONPATH", "")
    env.setdefault("ROS_MASTER_URI", "http://localhost:11311")
    env["ROS_HOME"] = os.path.join(out_dir, "ros_home")
    logs = {n: open(os.path.join(out_dir, n + ".log"), "w") for n in ("roscore", "simulation")}
    procs = []
    try:
        procs.append(subprocess.Popen(["roscore"], stdout=logs["roscore"], stderr=subprocess.STDOUT,
                                      env=env, start_new_session=True))
        time.sleep(4)
        # Simulated time from /clock (published by the feeder from 0 s), as under Gazebo.
        subprocess.run(["rosparam", "set", "/use_sim_time", "true"], env=env, check=True)
        procs.append(subprocess.Popen([sys.executable, os.path.join(pkg, "nodes", "simulation_class.py")],
                                      stdout=logs["simulation"], stderr=subprocess.STDOUT, env=env,
                                      start_new_session=True))
        feeder = subprocess.run(
            [sys.executable, os.path.join(HERE, "circle_feeder.py"), "--seconds", str(seconds),
             "--out", os.path.join(out_dir, "ros_result.json")],
            env=env, check=False)
    finally:
        for p in reversed(procs):
            if p.poll() is None:
                os.killpg(p.pid, signal.SIGINT)
                try:
                    p.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
        for f in logs.values():
            f.close()
    if feeder.returncode != 0:
        print("[demo] ros check: FAIL (feeder exit code %d)" % feeder.returncode)
        with open(os.path.join(out_dir, "simulation.log")) as f:
            print(f.read()[-3000:])
        return False
    res = load_json(os.path.join(out_dir, "ros_result.json"))
    print("[demo] ros: %.0f s, ModemOut messages per anchor %s, predict_state msgs %d"
          % (seconds, res["modem_counts"], res["n_predict"]))
    print("[demo] ros: range error (AcouERR: simulated - true range) mean %.3f m, |max| %.3f m"
          % (res["range_err_mean"], res["range_err_absmax"]))
    print("[demo] ros: predict_state vs ground truth horizontal RMSE %.3f m (last half of run)"
          % res["rmse_last_half"])
    ok = (all(res["modem_counts"].get(str(i), 0) > 0 for i in (1, 2, 3, 4))
          and res["n_predict"] > 0 and res["rmse_last_half"] < 1.0)
    print("[demo] ros check: %s" % ("PASS" if ok else "FAIL"), flush=True)
    return ok


def main():
    out_dir = os.environ.get("DEMO_OUT") or tempfile.mkdtemp(prefix="uwrange_demo_")
    os.makedirs(out_dir, exist_ok=True)
    parts = [s.strip() for s in os.environ.get("DEMO_PARTS", "offline,ros").split(",") if s.strip()]
    print("[demo] output directory: %s" % out_dir, flush=True)
    results = {}
    for part in parts:
        runner = {"offline": run_offline, "ros": run_ros}[part]
        part_dir = os.path.join(out_dir, part + "_run")
        os.makedirs(part_dir, exist_ok=True)
        results[part] = runner(part_dir)
    ok = bool(results) and all(results.values())
    print("[demo] summary: %s" % ", ".join("%s=%s" % (k, "PASS" if v else "FAIL") for k, v in results.items()))
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"), flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
