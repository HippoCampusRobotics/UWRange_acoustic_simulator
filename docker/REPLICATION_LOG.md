---
venue: IROS
year: 2022
repo: HippoCampusRobotics__UWRange_acoustic_simulator
url: https://github.com/HippoCampusRobotics/UWRange_acoustic_simulator
commit: fc501a8
paper: "UWRange: An Open ROS Framework for Simulating Acoustic Ranging and Localization for Underwater Robots under Realistic Conditions"
languages: Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/run_demo.py, docker/circle_feeder.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: bundled
demo: "offline paper circle scenario (20 m, 0.2513 m/s, 4 anchors, broadcast TWR, PRR 98.5 %, 6.6 cm noise) through acoustic sim + UKF, compared with the authors' bundled output; plus the upstream ROS node fed by a synthetic ground-truth/clock publisher"
run_command: docker build -t osrr/hippocampusrobotics__uwrange_acoustic_simulator:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=41 osrr/hippocampusrobotics__uwrange_acoustic_simulator:demo
result: partial
result_detail: "offline 500 s circle: 646 ranges (authors' file 644), range-error std 0.230 m (authors' 0.223 m), UKF horizontal RMSE 0.237 m; ROS node 40 s: 53 ranges from all 4 anchors, predict_state RMSE 0.179 m; RESULT: PASS"
fixes: staged package copy with own config files (code reads configs from and writes logs into its source tree); ROS mode needs sim time from 0 (UKF clock starts at 0) so the feeder publishes /clock with use_sim_time; last offline sample has time 0 (dataloader bug) and is dropped from metrics
image_size: 2.58 GB
build_minutes: 1
work_minutes: 45
date: "2026-12-13"
---

## Summary

UWRange is a pure-Python ROS 1 package (`acoustic_sim`) that simulates two-way-ranging acoustic modems
(sound propagation while the vehicle moves, anchor reply delays, broadcast/alternating MAC, packet loss, range
noise) and feeds the ranges into a UKF/EKF. I containerized it on ROS Noetic and ran a headless demo with
two parts. First, the paper's circle scenario, using the authors' bundled config and trajectory, with no ROS. Its
range statistics match the authors' bundled simulated output: 646 against 644 ranges, and a range-error
std of 0.230 m against 0.223 m. The UKF tracks the circle with 0.24 m horizontal RMSE. Second, the upstream ROS
node ran live, fed by a small ground-truth publisher that stands in for Gazebo. All runs used `--cpus=3`.
Result: partial (see the reviewer note at the end).

**How the paper was identified.** The index had no title. The README's heading is "An Open ROS Simulation Framework
for TWR-Based Acoustic Localization of Underwater Robots: Design and Experimental Validation" by Steinmetz,
Duecker, Sichert, Busse, Kreuzer, Renner. A web search for that title and author list returned the IROS 2022 paper
by the same six authors, "UWRange: An Open ROS Framework for Simulating Acoustic Ranging and Localization for
Underwater Robots under Realistic Conditions" (pp. 8442-8449, DOI 10.1109/IROS47612.2022.9981364, researchr.org
SteinmetzDSBKR22). The repository name (UWRange), the organisation (HippoCampusRobotics, TUHH) and the content
(TWR acoustic ranging simulation, ROS) all match. I conclude that the README title is the working title of this
paper. I did not read the paper's PDF, so I did not compare against its figures.

## Repository

- Single commit fc501a8 (2022-10-28, "Update readme.md"). ROS package `acoustic_sim`: `nodes/simulation_class.py`
  (entry point; "RosRun" switches between the ROS node and an offline CSV run), `src/acoustic_sim/*`
  (modem/sound-wave simulation, UKF/EKF), `config/*.json`, `launch/*.launch` (Gazebo BlueROV path following,
  which needs the HippoCampus packages, PX4 and QGroundControl), `src/acoustic_sim/Data/` (input trajectories and the
  authors' simulated outputs with their configs). Tracked `__pycache__` leftovers. No Dockerfile, no tests.

## Steps

1. Read the README, the sources and the configs. Every class reads `../../config/*.json` relative to its own file,
   and `datawriter` appends to `src/acoustic_sim/Data/test1.csv`. So the demo stages a copy of the installed
   package in a scratch dir (`DEMO_OUT` or a tempfile dir), writes the config files into the copy and symlinks
   the generated `acoustic_sim.msg` from the catkin devel space. Tracked files are never edited.
2. Dockerfile: `ros:noetic-ros-base-focal` plus python3-numpy/scipy/matplotlib/tqdm/pyproj, then `catkin_make`
   and non-root user `sim`. The build succeeded on the first try in under 1 minute.
3. Offline part: loads the bundled `config_100Hz_circle_20m_02513ms_broadcast_PRR985_STD66_meas.txt` with
   `RosRun` set to false, and the default filter config with the init state at the trajectory start (25, 45, -1).
   It runs `simulation_class.simulation` through `runpy`. A 5000-step test passed: 66 ranges against the authors' 65.
4. The first full run crashed in my metrics code because the last `time_gps` value is 0.
   `dataLoader.inputClearedData` fills only `time_gps[0..n-2]`. This also gives the UKF a negative final dt
   (ComplexWarning). Fix: drop that final sample from the metrics.
5. ROS part: roscore, then the upstream node (`RosRun` true, `SimulationPath` false, so it subscribes to
   `ground_truth/state` and `depth`), then `docker/circle_feeder.py` (2 m circle as in `circle_radius2.yaml`,
   0.25 m/s, 100 Hz). In the first try the ranges were fine (AcouERR mean -0.02 m) but `predict_state` jumped
   between about (+-10, +-12) m, with RMSE 15.9 m. Cause: `UKF.time` starts at 0 and the node uses
   `rospy.get_time()`, so with wall time the first predict step has dt of about 1.7e9 s. Under Gazebo, sim time
   starts at 0. Fix (in the demo only): set `/use_sim_time` to true and have the feeder publish `/clock` from 0
   at the real-time rate. After that the RMSE was 0.16 to 0.18 m.
6. Full default run with `--cpus=3`, about 69 s wall time. PASS.

## Result

```
[demo] output directory: /out
[demo] === part 1: offline paper scenario (RosRun=false) ===
[demo] offline ranges simulated : n=646 per anchor {1: 160, 2: 163, 3: 158, 4: 165}, range error mean 0.003 m std 0.230 m
[demo] offline ranges authors'  : n=644 per anchor {1: 163, 2: 160, 3: 161, 4: 160}, range error mean 0.003 m std 0.223 m
[demo] offline UKF vs ground truth: horizontal RMSE 0.237 m (all), 0.236 m (t>30 s), max 0.392 m
[demo] offline check: PASS
[demo] === part 2: ROS node (RosRun=true) fed by circle_feeder.py ===
[demo] ros: 40 s, ModemOut messages per anchor {'1': 14, '2': 13, '3': 13, '4': 13}, predict_state msgs 2027
[demo] ros: range error (AcouERR: simulated - true range) mean -0.018 m, |max| 0.893 m
[demo] ros: predict_state vs ground truth horizontal RMSE 0.179 m (last half of run)
[demo] ros check: PASS
[demo] summary: offline=PASS, ros=PASS
[demo] RESULT: PASS
```

Pass criteria: offline: all 4 anchors produce ranges, the range count is within 10 % of the authors' file, the
range-error std is within 0.5x to 2x of the authors' value, and the UKF RMSE after 30 s is under 1 m. ROS: all 4
anchors produce ModemOut messages and the predict_state RMSE over the last half of the run is under 1 m. The
offline run also saves the upstream plots (path GPS against filter, per-anchor range errors, error over time) as
PNG files, plus CSVs.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/HippoCampusRobotics__UWRange_acoustic_simulator.git
cd HippoCampusRobotics__UWRange_acoustic_simulator
docker build -t uwrange .
docker run --rm --cpus=3 uwrange          # add -e NVIDIA_VISIBLE_DEVICES=void on hosts whose default runtime is nvidia
# keep plots/CSVs: mkdir -m 777 out && docker run --rm -e DEMO_OUT=/out -v $PWD/out:/out uwrange
# options: -e DEMO_PARTS=offline|ros  -e DEMO_ROS_SECONDS=40  -e DEMO_STEPS=5000  -e DEMO_SEED=0
```

## Limitations / notes

- The Gazebo/BlueROV launch files (`launch/simulation_path.launch`, `simulation.launch`) were not run. They need
  about 8 other HippoCampus repos, a PX4 fork and QGroundControl. The ROS node itself was run with a synthetic
  ground-truth publisher in place of Gazebo.
- The comparison is against the authors' bundled simulated outputs, not against the paper's real-world
  experiment (that data is not in the repo except `Finkenwerder_*` outputs and the GPS track without config for
  a full rerun). I did not compare against the paper's figures (PDF not read).
- Range noise and packet loss are random. The demo seeds numpy (`DEMO_SEED`), but the ROS part depends on timing.
- Upstream quirks: the ROS node needs simulated time starting at 0. The last offline sample has time 0. The
  colour bar of the path plot is mislabelled. Configs and logs live in the source tree.
- No GPU needed. CPU only.

**Result note (reviewer):** recorded as *partial*, not *success*: the offline simulator and the ROS node reproduce the authors' bundled simulated output closely (range-error std 0.230 vs 0.223 m, 646 vs 644 ranges), but the paper's own figures were not compared, and the Gazebo/BlueROV experiments (which need about 8 other HippoCampus repositories plus PX4 and QGroundControl) and any real-world data were not run.
