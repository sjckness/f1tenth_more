<p align="center"><img src="docs/readme/img/cover.jpg" alt="f1tenth_more: the simulated F1TENTH car in Isaac Sim" width="100%"></p>

<p align="center">Ubuntu 24.04 &nbsp;|&nbsp; ROS 2 Jazzy &nbsp;|&nbsp; Jetson AGX Orin &nbsp;|&nbsp; Isaac Sim 5.1 &nbsp;|&nbsp; <a href="LICENSE">Apache 2.0</a></p>

# f1tenth_more

ROS 2 Jazzy software for a 1/10-scale F1TENTH car that drives scripted
missions indoors ("go straight 2 m, turn left at the wall, stop 1 m before the
person"). It covers sensor bringup, localization, camera and LiDAR perception, a
corridor MPC that plans around walls and obstacles, a behavior tree that runs
JSON missions, layered safety stops, and the tools around them (process manager,
phone app, Telegram bot, mission logger, replay and analysis). The same stack
runs on the car (NVIDIA Jetson AGX Orin, in a Docker image) and against a
simulated car in NVIDIA Isaac Sim.

![The stack driving the Isaac Sim car past moving obstacles](docs/readme/img/hero_isaac_dodge.png)

*The stack driving the simulated car through a room with moving obstacles: six
frames of Isaac Sim run D03, seen from a spectator camera. From
[mpc-control/2026-11-18_mpc-dodge](docs/analysis/mpc-control/2026-11-18_mpc-dodge/report.md).*

```
sensors      Hokuyo LiDAR /scan        ZED 2 RGB + depth          VESC odometry + IMU
                  │                          │                          │
perception   slam_toolbox (map)         YOLO26 segmentation,        robot_localization EKF
             LiDAR wall tracker         2D -> 3D with depth,        (odom -> base_link)
             corridor extraction        front clearance
                  └────────────┬─────────────┘
                     f1tenth_costmap: occupancy + semantic objects + boundaries
                               │
decision     behavior_executor: py_trees BT, JSON missions  <── f1tenth_ctl, phone app, LLM planner
                               │ /mpc/goal_*, /mpc/hold
control      planner_controller_mode: mpc_corr (corridor MPC, default) | corridor_rrt | p2p_geometric
                               │ /drive (priority 10)
arbitration  ackermann_mux  <── /teleop (100): joystick, phone app
                            <── /safety_stop (200): BT emergency stops, hard_stop_node
                               │
actuation    ackermann_to_vesc -> VESC
```

The behavior tree (BT) does not steer. It picks what the car does next (a
mission move, a stop, a reverse) and hands the goal to the planner-controller,
by default `mpc_corr`, which plans around walls and objects and publishes the
drive command. Everything that stops the car publishes on the highest-priority
lane of the multiplexer (`ackermann_mux`).

**Contents:** [Status](#status-2026-12-10) ·
[Choose your path](#choose-your-path) · [Prerequisites](#prerequisites) ·
[Path A: PC only](#path-a-build-and-test-on-a-pc-no-hardware) ·
[Path B: Isaac Sim](#path-b-isaac-sim) · [Path C: the car](#path-c-the-real-car) ·
[Your first mission](#your-first-mission) · [Foxglove](#foxglove) ·
[Troubleshooting](#troubleshooting) · [Glossary](#glossary) ·
[Reference](#reference) · [Repository map](#repository-map-and-documentation)

## Status (2026-12-10)

What works, what is experimental, and what is off unless you turn it on. Each
line comes from a report in [docs/analysis/](docs/analysis/README.md).

**Tested on the real car**

| What | Evidence |
|---|---|
| The whole stack boots on the Orin: natively (ROS 2 Humble, the first test campaign, September and October 2026) and in the Jazzy container (63 nodes, idle live test on 2026-10-26) | [field-tests](docs/analysis/field-tests/README.md), [platform/2026-10-24_orin-container](docs/analysis/platform/2026-10-24_orin-container/report.md) |
| Corridor MPC with static scenes: 1285 of 1285 solves succeeded, solve p95 20.4 ms in a 100 ms period | [mpc-control](docs/analysis/mpc-control/README.md) |
| Missions with distance, turn and wall stops (campaign missions M01-M05). Known limits: below 0.12-0.14 m/s the car does not move; the camera's wall guard once took a person for the wall | [field-tests](docs/analysis/field-tests/README.md) |
| The separate reverse manoeuvre: 12 of 13 runs completed | [mpc-control](docs/analysis/mpc-control/README.md) |

**Experimental: simulation or recorded data only**

| What | State |
|---|---|
| Moving obstacles (MPC with predicted discs) | Isaac only: 12-13 of 18 runs pass, 0 collisions. Nothing from November 2026 has run on the car |
| Planner modes `corridor_rrt` and `p2p_geometric` | Isaac and HIL only. In the unattended office batch of 2026-11-23, 5 of 315 runs succeeded for all three modes alike; the failures sit below the planners (PhysX at spawn, the `enter_door` verdict) |
| Doors (detection, `enter_door` missions) | Never validated on real data |
| LLM mission planner | 18 of 20 live commands right on the `go_to` set; 17 of 50 in the dry-run campaign |
| Rust ports of the hot paths | Bit-identical to Python on x86; on the Orin (aarch64) the tolerance analysis is open, so the car runs Python |
| Phone app and Telegram bot | Tested on linus only (the app against a pretend car, the bot against the sim), never on the car |
| Isaac end-to-end test | 7 of 9 checks pass on linus on 2026-12-10 (9 of 9 in October 2026); the two failures are in [B4](#b4-the-end-to-end-test) |

**Off by default** (`src/f1tenth_params/config/stack_params.yaml`)

| Switch | Default | Note |
|---|---|---|
| `enable_intelligence` (LLM planner, `llama-server`) | `false` | The car's launch profile turns it on (`src/f1tenth_ctl/config/ctl_container.env`) |
| `enable_llm2` (second LLM that proposes MPC parameters) | `false` | Exists only as a mock |
| `planner_controller_mode` | `corridor_mpc` | `corridor_rrt`, `p2p_geometric` are opt-in |
| `*_impl`, `impl`, `guard` (Rust ports) | `py`, `py`, `off` | See [docs/setup/rust.md](docs/setup/rust.md) |
| `enable_comms` (car-to-base link monitor) | `false` | |
| `lidar_front_wall_door_detection_enabled` | `false` | One door detector, `door_source: freespace`, does run by default, perception only: nothing drives to a door unless a mission asks for it with `enter_door` |
| `enable_camera_obstacle_stop` | `false` | The LiDAR stops are always on |
| `enable_nav2` | `false` | `true` replaces the planner-controller with Nav2 |

## Choose your path

| | A: PC only | B: Isaac Sim | C: the real car |
|---|---|---|---|
| You get | A built workspace, the test suite, the static checks, offline mission checks | The full stack driving a simulated car, Foxglove, a first mission | The stack on the car, joystick driving, a 2 m mission |
| You need | Ubuntu 24.04 PC (x86_64), about 10 GB free | Path A, plus an NVIDIA GPU (linus runs it on an RTX 3080, 10 GB), at least 25 GB free on `/`, and access to the **private** `isaac_ws` repo | Path A on your laptop, plus access to the car, someone who knows it, and the RC transmitter or physical switch |
| Time | About 30 min (build 4 min, tests 12 min on an 8-core PC) | | |

Start with A in every case: B and C assume the workspace builds.

## Prerequisites

| What | Version | Where it is pinned |
|---|---|---|
| Ubuntu | 24.04 LTS (noble), x86_64 | |
| ROS 2 | Jazzy. The lab machines and the car's image take `ros-jazzy-*` from the ROS apt snapshot of **2026-09-11**; a current Jazzy from packages.ros.org should work but is not what was tested | `tools/linus/ros_snapshot_move.sh`, `docker/orin/Dockerfile` |
| Python | 3.12 (Ubuntu's `/usr/bin/python3`) | |
| pip packages | osqp 1.1.3, pyarrow 25.0.1, ultralytics 8.4.90, torch 2.8.0, torchvision 0.23.0, opencv-python 4.11.0.86; with numpy<2 and scipy<1.18 (numpy and scipy come from apt) | `docker/orin/Dockerfile`, `docker/orin/constraints.txt` |
| Rust (optional) | rustc 1.99.1 stable via rustup; `rclrs =0.8.0`, needs `ros-jazzy-rosidl-generator-rs` **0.5.0**; colcon-cargo 0.2.0, colcon-ros-cargo 0.2.0, cargo-ament-build 0.1.11 | [docs/setup/rust.md](docs/setup/rust.md) |
| Foxglove | The Foxglove desktop app or web app (WebSocket connection) | |

`tools/requirements.txt` (numpy, matplotlib) is only for the offline analysis
tool `tools/mpc_model_check.py`; no node needs it.

## Path A: build and test on a PC (no hardware)

Every "Expected output" block below is real output, captured on 2026-12-10 on
linus (Ubuntu 24.04.4, 8 cores) from a fresh clone in a clean shell, shortened
with `...`; where a step has no output block, the text says why.
Paths are shown as `~/f1tenth_more`. Your times will differ.

### A1. Install ROS 2 Jazzy

Follow the official guide for Ubuntu (deb packages):
<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>. Install
`ros-jazzy-ros-base` and `ros-dev-tools` (colcon, rosdep), then
`sudo rosdep init` (once per machine) and `rosdep update`.

To get exactly the package set the car runs (optional, needs sudo), there is
`tools/linus/ros_snapshot_move.sh`, written for the lab's PC: it pins
`ros-jazzy-*` to the 2026-09-11 snapshot. Look at what it would change with
`--dry-run` (no root, changes nothing), then run it with `sudo ... --apply`,
before your first build (after it, every CMake package needs a clean rebuild:
CLAUDE.md, "Rebuild policy").

### A2. Clone, with the submodules

```bash
cd ~
git clone --recurse-submodules https://github.com/sjckness/f1tenth_more.git
cd f1tenth_more
```

Expected output (35 s, 684 MB):

```
Cloning into 'f1tenth_more'...
Submodule 'ackermann_mux' (https://github.com/sjckness/ackermann_mux.git) registered for path 'src/f1tenth_external/ackermann_mux'
Submodule 'teleop_tools' (https://github.com/f1tenth/teleop_tools.git) registered for path 'src/f1tenth_external/teleop_tools'
...
Submodule path 'src/f1tenth_external/zed_ros2_wrapper': checked out '86171bccda22de6e83ccc69b3c0e67af99dece7c'
Submodule path 'src/f1tenth_hardware/vesc': checked out '0e74a60090eb084822c7a90e61450fdd5a840a21'
```

- If instead `src/f1tenth_external/*` or `src/f1tenth_hardware/vesc` are empty
  (you cloned without `--recurse-submodules`): `git submodule update --init --recursive`.

### A3. System dependencies (rosdep)

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

This asks for your sudo password and installs the missing `ros-jazzy-*` and
Python apt packages.

(Output not captured for this README: it needs sudo on a clean machine. It
ends with `#All required rosdeps installed successfully`.)

Check afterwards with `rosdep check --from-paths src --ignore-src -r`. Every
Python package of the repo prints one harmless error, because their
`package.xml` names `ament_python`, which is not a rosdep key (`-r` carries on):

```
ERROR[f1tenth_control]: Cannot locate rosdep definition for [ament_python]
...                          (17 of these, one per Python package)
```

- If instead the check ends with `System dependencies have not been satisfied:`
  and a list, those packages are still missing: run the `rosdep install` above
  again and read its errors. On linus on 2026-12-10 the list was
  `ros-jazzy-nmea-msgs python3-ruamel.yaml ros-jazzy-urg-node
  ros-jazzy-rosbridge-server ros-jazzy-v4l2-camera ros-jazzy-zed-description`;
  the build and the tests ran without them, but the car's LiDAR driver
  (`urg_node`) and the camera fallback need them at run time.

### A4. Python packages (pip)

rosdep does not cover the pip-only dependencies of the MPC (osqp), YOLO
(ultralytics, torch) and the logger (pyarrow). Put them in a venv that sees the
system packages, and add its `site-packages` to `PYTHONPATH` instead of
activating it: the nodes start with `/usr/bin/python3`.

```bash
python3 -m venv --system-site-packages ~/f1tenth_venv
~/f1tenth_venv/bin/pip install -c docker/orin/constraints.txt \
    osqp==1.1.3 pyarrow==25.0.1 ultralytics==8.4.90 \
    torch==2.8.0 torchvision==0.23.0 opencv-python==4.11.0.86
export PYTHONPATH=~/f1tenth_venv/lib/python3.12/site-packages:$PYTHONPATH   # add this line to ~/.bashrc
```

The install downloads about 4 GB (torch and its CUDA libraries). Check:

```bash
python3 -c "import osqp, ultralytics, torch, pyarrow; print('osqp', osqp.__version__, '| ultralytics', ultralytics.__version__, '| torch', torch.__version__, '| pyarrow', pyarrow.__version__)"
```

Expected output (captured with the lab PC's venv, which holds these versions):

```
osqp 1.1.3 | ultralytics 8.4.90 | torch 2.8.0+cu128 | pyarrow 25.0.1
```

- If instead `ModuleNotFoundError`: the venv is not on `PYTHONPATH` in this
  shell (`echo $PYTHONPATH`).
- If pip wants to install numpy 2.x: you left out `-c docker/orin/constraints.txt`.
  numpy must stay at Ubuntu's 1.26 for `cv_bridge`.

### A5. Rust toolchain (optional)

The five Rust packages in `src/rust` are faster ports of hot paths. Every
switch defaults to Python, so the stack runs without them. To build them, in
user space:

```bash
curl https://sh.rustup.rs -sSf | sh -s -- -y && source ~/.cargo/env
pip install --user --break-system-packages colcon-cargo colcon-ros-cargo
cargo install --locked cargo-ament-build --version 0.1.11
```

Check:

```bash
rustc --version; cargo install --list | grep ament; dpkg-query -W ros-jazzy-rosidl-generator-rs
```

Expected output:

```
rustc 1.99.1 (58cf8f9c3 2026-10-13)
cargo-ament-build v0.1.11:
ros-jazzy-rosidl-generator-rs	0.5.0-1noble.20260813.022251
```

- If instead the generator is not 0.5.0, the rclrs packages will not build
  (they pin `rclrs =0.8.0`): use the 2026-09-11 snapshot (A1), or skip Rust.
- **Skipping Rust:** add `f1tenth_mpc_core f1tenth_wall_tracker_core
  f1tenth_hard_stop_rs f1tenth_costmap_boundary_rs f1tenth_proximity_guard` to
  every `--packages-ignore` below and leave out `source src/rust/build_env.sh`.

### A6. Build

```bash
source /opt/ros/jazzy/setup.bash
source src/rust/build_env.sh        # Rust only: OSQP's QDLDL from third_party, no network
colcon build --symlink-install --packages-ignore $(cat output/jazzy_port/linus_skip.txt)
```

`output/jazzy_port/linus_skip.txt` leaves out the ZED wrapper (needs the ZED
SDK) and the VESC driver (needs the car's serial device): `zed_components
zed_wrapper zed_debug zed_ros2 vesc_driver vesc`. Pass the same
`--packages-ignore` to every later build, including `--packages-select` builds.

Expected output (4 min 11 s; the three rclrs packages take about 1.5 min each):

```
Starting >>> f1tenth_messages
Starting >>> f1tenth_params
Starting >>> corridor_perception
...
Finished <<< f1tenth_costmap_boundary_rs [1min 34s]
Finished <<< f1tenth_hard_stop_rs [1min 34s]
Finished <<< f1tenth_proximity_guard [1min 30s]

Summary: 38 packages finished [4min 11s]
  4 packages had stderr output: joy_teleop key_teleop mouse_teleop vesc_ackermann
```

The four stderr outputs are warnings from the upstream submodules
(setuptools `script-dir` deprecation, an `ament_auto_package` note). Harmless.

- If instead `build_env.sh: rustc not found on PATH`: install Rust (A5) or skip
  it.
- If instead a package fails with `Failed to find ... package.sh` for
  `zed_wrapper` or `vesc_driver`: you forgot `--packages-ignore $(cat output/jazzy_port/linus_skip.txt)`.
- If instead a Rust package fails while another colcon build runs in the same
  workspace: never run two builds at once (both rewrite `.cargo/config.toml`).
  Wait, then build again.

### A7. Every new shell: `scripts/env/jazzy.sh`

```bash
source scripts/env/jazzy.sh          # instead of /opt/ros/jazzy/setup.bash; bash or zsh
ros2 pkg prefix f1tenth_bringup
echo $ROS_DISCOVERY_SERVER $ROS_DOMAIN_ID $RMW_IMPLEMENTATION
```

It sources ROS and this workspace, loads the Fast DDS profile and points the
shell at the stack's Discovery Server. Expected output (the `source` prints
nothing):

```
~/f1tenth_more/install/f1tenth_bringup
127.0.0.1:11811 0 rmw_fastrtps_cpp
```

Put `source ~/f1tenth_more/scripts/env/jazzy.sh` (and the `PYTHONPATH` line of
A4) in your `~/.bashrc` or `~/.zshrc`.

### A8. Run the tests once

```bash
# Keep test nodes off any live stack: no Discovery Server, own domain, localhost only
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT FASTRTPS_DEFAULT_PROFILES_FILE
export ROS_DOMAIN_ID=93 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST   # any domain nobody else uses

colcon test --packages-ignore $(cat output/jazzy_port/linus_skip.txt)
colcon test-result | tail -1
```

Expected output (11 min 39 s):

```
...
Summary: 38 packages finished [11min 39s]
  13 packages had stderr output: ackermann_mux f1tenth_behavior ...
  12 packages had test failures: ackermann_mux f1tenth_behavior f1tenth_bringup f1tenth_ctl f1tenth_diagnostics f1tenth_logger f1tenth_perception joy_teleop llm mpc_controller vesc_ackermann zed_msgs

Summary: 6587 tests, 7 errors, 140 failures, 169 skipped
```

**Yes, there are failures on `main` today.** They are known: tests that pin
older behaviour or stub out code that has since grown (for example
`AttributeError: '_FakeMPC' object has no attribute 'steering_model_diag_enabled'`,
`KeyError: 'go_to_object'`), lint in a few packages and in the upstream
submodules. What matters is whether you see **new** ones. Compare against the
list recorded on 2026-12-10:

```bash
python3 tools/r3_failing_ids.py build docs/readme/test_failing_ids_2026-12-10.txt
```

Expected output (the last lines; the table above them lists every package):

```
| mpc_controller | 1784 | 1734 | 35 | 7 | 8 |
| vesc_tuning | 16 | 16 | 0 | 0 | 0 |

failures+errors: 90; NEW (not in baseline): 0
baseline failures of these packages that now pass: 0
```

- If instead `NEW (not in baseline): N` with N > 0: those `NEW` lines are what
  changed with your code or your machine. One test measures time
  (`test_wall_rectangle::...within_budget`) and can fail on a slow or busy PC.
- The older baseline `output/jazzy_main/test_failing_ids.txt` (2026-10-23)
  reports 54 NEW on today's `main`; it predates the merge of the car's line.
- If a package reports `Ran 0 tests ... OK`, its `setup.py` lacks
  `extras_require={'test': ['pytest']}` and nothing ran (CLAUDE.md, "Testing").

### A9. Static checks (no build needed)

```bash
python3 -I output/consolidation/static_checks.py
```

Python 3.12 syntax, launch files, YAML/JSON/XML parsing, `stack_params.yaml`
keys, entry points. Expected output (8 s):

```
static_checks: HEAD 401004a1, 9558 tracked files (830 .py, 205 .yaml/.yml), base main
note: [params] src/f1tenth_control/mpc_controller/test/test_corridor_width.py:96: 'corr_half_width_end_m' is not a key of stack_params.yaml (test file)
FAIL [json] docs/analysis/platform/2026-10-12_phase5d-orin-jazzy-image/data/spike/yolo_host_torch211_a.json: Expecting value: line 1 column 1 (char 0)
...
FAIL [json] output/rust/isaac_smoke/r_b2_shadow_rust/mission.json: Expecting value: line 1 column 2 (char 1)
FAIL [entry] src/f1tenth_control/mpc_controller/setup.py: model_log -> mpc_controller.model_log:main: main not defined in src/f1tenth_control/mpc_controller/mpc_controller/model_log.py
result: 12 FAIL
```

Those 12 are known: 11 recorded data files that are logs saved with a `.json`
name, and one console script (`model_log`) without a `main`. Anything else is
new.

### A10. Look around without hardware

```bash
ros2 launch f1tenth_bringup supervisor_bringup.launch.py --show-args   # every top-level argument
```

Expected output (27 arguments, starting with):

```
Arguments (pass arguments as '<name>:=<value>'):

    'discovery_server_address':
        Fast-DDS Discovery Server listen/connect address. ...
        (default: '127.0.0.1')
...
    'planner_controller_mode':
        Which planner + controller turns mission moves into /drive (enable_nav2 false). 'corridor_mpc': mpc_corr, ...
        (default: 'corridor_mpc')
```

Check a mission file offline, with the same parser the robot uses:

```bash
python3 -c "
from f1tenth_behavior.mission.mission_config import load_mission_file
m = load_mission_file('src/f1tenth_behavior/missions/drive_test_straight_2m.json')
print(m.mission_id, '-', len(m.moves), 'move(s):', [mv.id for mv in m.moves])"
```

Expected output:

```
drive_test_straight_2m - 1 move(s): ['move_0_straight']
```

A broken file raises `MissionConfigError` with the move and field at fault.
(`missions/test_01.json` does today: `stop_condition.type=' '`.)

**Replaying recorded runs** needs data that is not in git (bags, ZED `.svo2`
clips): each report under `docs/analysis/` names its raw data in the
`raw_data` field. Ask for a run, then see `tools/replay_raw.launch.py`,
`scripts/replay_bag_through_mpc.sh` and the `f1tenth_logger` CLIs
(`mission_extract`, `mission_render`, `runs`).

## Path B: Isaac Sim

`sim:=isaac` runs the same bringup as the car: the VESC, LiDAR and ZED drivers
are replaced by Isaac Sim, every node runs on `/clock`, and
`f1tenth_bringup/config/sim/isaac.yaml` is loaded after the normal parameters.

You need Path A, an NVIDIA GPU, at least 25 GB free on `/` (the script refuses
below that) and the Isaac workspace: the
[isaac_ws](https://github.com/sjckness/isaac_ws) repo, branch `mpc-tuning`,
at `~/isaac_ws`. **`isaac_ws` is a private repo**: you cannot clone it without
an invitation from the team. Without it, path B stops here.

```bash
git clone -b mpc-tuning https://github.com/sjckness/isaac_ws.git ~/isaac_ws
```

- It must be at `~/isaac_ws` (a symlink there works). `ISAAC_WS` alone is not
  enough: the container mounts `~/isaac_ws` whatever `ISAAC_WS` says.
- `mpc-tuning` is the branch linus runs (74b07dd, the outputs below). Older
  docs and `sim_isaac.sh --help` name a branch `f1tenth`: it exists only on
  linus, not on GitHub, and `mpc-tuning` contains it.

### B1. Start Isaac and the stack on one machine

```bash
scripts/sim/sim_isaac.sh all --scene base_room          # add --gui to see the Isaac window
```

`all` starts Isaac in the background, waits up to 300 s for `/clock`, then
launches the stack. On linus `/clock` came after 30 s to 4 min (2026-12-10).
Ctrl+C stops both.

Expected output (2026-12-10, linus):

```
[sim_isaac 14:14:21] disk: 21 GB free on /
[sim_isaac 14:14:21] GPU: NVIDIA GeForce RTX 3080, 1328 MiB, 10240 MiB (used, total)
[sim_isaac 14:14:23] Discovery Server 127.0.0.1:11811 (pid 739899)
== Isaac Sim (background; log /tmp/sim_isaac.7X99Zv/isaac.log) ==
...
[sim_isaac 14:14:23] waiting up to 300s for /clock (domain 42, Discovery Server 127.0.0.1:11811) ...
[sim_isaac 14:18:20] /clock received:  sec: 0
...
[component_supervisor_node-2] [INFO] [...] [component_supervisor_node]: [component_supervisor] planner_controller_mode: corridor_mpc
...
[component_supervisor_node-2] [INFO] [...] [component_supervisor_node]: [component_supervisor] Started 'behavior': ros2 launch f1tenth_bringup sim_component.launch.py ...
[component_supervisor_node-2] [INFO] [...] [component_supervisor_node]: [component_supervisor] Started 'hardware': ros2 launch f1tenth_bringup sim_component.launch.py ...
```

The components log to their own files (`~/.ros/log/`), so the terminal goes
quiet after the `Started` lines: that is the stack running. On Ctrl+C,
`fastdds_discovery_server` prints a `KeyboardInterrupt` traceback and the
supervisor is escalated to SIGTERM after 5 s; both are normal, and the script
ends with `stopping Isaac Sim (docker stop f1t_isaac)`.

![The base_room scene, campaign layout](docs/readme/img/isaac_base_room.jpg)

*The `base_room` scene (6 x 6 m) with the `campaign` layout: the car at its
start pose, the plant and the person. A spectator camera above the corner
(`--set scene.spectator.enabled=true`); with `--gui` you get the same scene in
the Isaac window.*

- If instead `sim_isaac.sh` stops on free disk space: free space on `/` or set
  `F1T_SIM_MIN_FREE_GB` (Isaac really needs the room).
- If instead you see `/bin/bash: /home/isaac_ws/launch.sh: No such file or
  directory`: `isaac_ws` is not at `~/isaac_ws`. Docker has then created an
  empty, root-owned `~/isaac_ws` (and `~/dev_ws/f1tenth_more`): remove them
  with `sudo rmdir`, then clone or symlink `isaac_ws` there.
- Scenes, layouts, the two-machine setup: `scripts/sim/sim_isaac.sh --help`.

### B2. A shell that sees the simulated stack

```bash
scripts/sim/sim_isaac.sh shell
ros2 topic list | head
```

Expected output (2026-12-10, linus; 169 topics in all):

```
== ROS env (net local, domain 42, Discovery Server 127.0.0.1:11811, super client) ==
FASTRTPS_DEFAULT_PROFILES_FILE=~/f1tenth_more/src/f1tenth_bringup/config/sim/dds/local.xml
...
/ackermann_drive
/bond
/bt/allow_reverse
/calibration_drive
/camera/camera_info
/camera/detection_masks
/camera/detections
/camera/detections_3d
/camera/image_annotated
/camera/image_raw
```

A plain shell does not see the sim's graph (it uses its own domain and DDS
profile); `shell` gives you one that does.

### B3. Foxglove and a first mission

Connect Foxglove to `ws://localhost:8765` ([Foxglove](#foxglove)), then run
[your first mission](#your-first-mission) from the `sim_isaac.sh shell`.

With the layout `docs/readme/foxglove_layout.json` you should see, during the
mission: the scan, the map and the corridor in 3D, the annotated camera image,
the costmap, and `/mission/status` at `RUNNING`.

### B4. The end-to-end test

```bash
tools/e2e_test.sh
```

It starts Isaac and the stack, checks graph, topic rates, TF, perception
against ground truth, a 2 m mission, a reset and a go-to-person mission, then
stops everything and writes `output/jazzy_port/e2e/summary.md`. Exit code 0
means every step passed. It needs the pip packages of A4 on `PYTHONPATH`, like
every stack run. It took 3.5 min on linus. The default output folder also holds
the October 2026 results, tracked in git: afterwards, `git checkout --
output/jazzy_port/e2e` puts them back (or pass `--out` another folder).

Expected output (2026-12-10, linus, the code of `main` 401004a1, `isaac_ws`
`mpc-tuning` 74b07dd; exit code 1):

```
[e2e 14:30:41] starting: scripts/sim/sim_isaac.sh all --scene base_room  (log ~/f1tenth_more/output/jazzy_port/e2e/sim_isaac.log)
[e2e 14:31:08] stack launched (/clock at 14:31:05); waiting for /odometry/filtered and detector warm-up
[e2e 14:31:45] step 1_up: PASS
[e2e 14:31:54] step 2_graph: FAIL
[e2e 14:32:15] step 3_hz: PASS
[e2e 14:32:26] step 4_tf: PASS
[e2e 14:32:42] step 5_perception: PASS
[e2e 14:33:09] step 6_mission: FAIL
[e2e 14:33:24] step 7_reset: PASS
[e2e 14:33:33] step 8_person: PASS
[e2e 14:33:55] step 9_perf: PASS
[e2e 14:33:55] stopping sim_isaac.sh (SIGTERM -> its cleanup stops the stack, Isaac, the Discovery Server)
[e2e 14:34:05] clean: no Isaac container, no ROS process left
...
```

7 of 9 on 2026-12-10 (9 of 9 in October 2026, see
[simulation](docs/analysis/simulation/README.md)). The two failures are known
and are not your machine; each step's details are in
`output/jazzy_port/e2e/results.jsonl`:

- `2_graph`: the topics `/sim/scenario` and `/sim/scenario_go` have no
  publisher. Isaac's `mpc-tuning` branch subscribes to them for the MPC tuning
  harness (`scripts/sim/isaac_tuning/`), which is not running here; the
  check's list of allowed missing topics predates them.
- `6_mission`: the 2 m mission completes (2.03 m by ground truth, the
  tolerance is 0.25 m), but the check also wants `/slam/pose` updates during
  the drive and gets none.

- If instead `5_perception` and `8_person` fail too, and
  `output/jazzy_port/e2e/results.jsonl` shows `person_2d` with `n: 0`: YOLO is
  not running. Without the A4 packages on `PYTHONPATH` the detector starts
  anyway, logs `Failed to import Ultralytics/torch: No module named
  'ultralytics' — falling back to passthrough mode` (in
  `~/.ros/log/python3_<pid>_*.log`) and publishes empty detections. Seen on
  2026-12-10 from a shell without the venv: 4 of 9.

## Path C: the real car

### Safety first

Read this before the car is powered.

- **Hold the RC transmitter or the physical switch in your hand whenever the
  car can move.** That is the primary emergency stop.
- **The phone app's emergency button is not the primary e-stop.** It goes
  through Wi-Fi, Tailscale and the gateway, any of which can drop.
- The multiplexer forwards the highest-priority lane that is publishing:
  `/safety_stop` (200: BT emergency stops, `hard_stop_node`) beats `/teleop`
  (100: joystick, phone) beats `/drive` (10: the planner). A joystick command
  overrides a mission; a safety stop overrides both.
- The joystick can command up to about 5 m/s at full stick
  (`joy_teleop.yaml`: speed scale 5.0; the VESC limit is about 5.1 m/s). Push
  it gently.
- Never run a first mission with less than 3 m of free floor in front of the
  car, and never with people in its path.
- **The Orin is read-only.** Never edit files on it. Changes go through linus
  and `tools/f1t` (CLAUDE.md, "Orin Docker").

### C1. Which image is on the car (from linus)

```bash
tools/f1t orin status
```

It prints the image, its commit, the module versions, the uptime, the distance
from `main` and any file changed by hand. Deploying a new image is
`tools/f1t build` then `tools/f1t deploy`
([tools/core/README.md](tools/core/README.md)): leave that to the people who
run the car until you have done it with them.

### C2. On the Orin: preflight, container, stack

Over ssh, from the repo checkout the lab uses on the Orin:

```bash
scripts/orin/preflight.sh         # ZED on USB3, LiDAR link up, VESC enumerated. Read-only
scripts/orin/container_up.sh      # native -> container; runs preflight first, starts no stack
scripts/orin/stack_live.sh        # the full stack, live sensors, foxglove_bridge on 8765. Moves nothing
```

`stack_live.sh` waits until `f1tenth_ctl status` reports ready (about 15 s on
2026-10-26), prints the Foxglove URLs (LAN and Tailscale) and checks the
battery against `min_battery_voltage` (10.8 V).

(Output not captured for this README: it needs the car. What to look for:
`preflight.sh` prints one `PASS` or `FAIL` line each for the ZED, the LiDAR
and the VESC, and a `FAIL` line says what to check; `container_up.sh` ends with
`Container is up, stack NOT started (autostart=none)`; `stack_live.sh` ends
with the battery reading, and prints `>>> BELOW min_battery_voltage ... <<<`
if the pack is low.)

- If instead `preflight.sh` fails on the ZED: it is missing or on a USB2 port
  (480M). Plug it into a USB3 port; the SDK misbehaves silently on USB2.
- If instead the battery line is under 10.8 V: charge before driving. The BT
  stops the car on low battery anyway.

### C3. Foxglove

Open the URL that `stack_live.sh` printed (port 8765) from your laptop, with
the layout `docs/readme/foxglove_layout.json` ([Foxglove](#foxglove)).

You should see the real scan in 3D, the ZED image annotated by YOLO,
`/mission/status` at `IDLE` and the battery above 11 V.

### C4. Drive with the joystick

Hold the deadman button (button 4, LB on a Logitech F710) while you drive, and
use axis 1 for speed and axis 2 for steering
(`src/f1tenth_bringup/config/joy_teleop.yaml`). The joystick lane (priority
100) overrides a running mission while it publishes.

### C5. The 2 m mission

With the car on the floor, 3 m free in front, transmitter in hand, run
[your first mission](#your-first-mission) inside the container:

```bash
scripts/orin/container_shell.sh   # a shell in the running container, ROS sourced
```

### C6. Stop

```bash
scripts/orin/stack_stop.sh        # stops the stack (SIGINT, like Ctrl-C); container stays up
scripts/orin/container_down.sh    # container -> native, verified
```

(Output not captured for this README: it needs the car. Both scripts end with
a status section, `== status ==` and `== status (verify) ==`: read it to
confirm that the stack, then the container, are down.)

More on the container, `f1tenth_ctl`, the phone app and the LLM planner on the
car: [docs/setup/orin_container.md](docs/setup/orin_container.md).

## Your first mission

A mission is a JSON list of moves; each move ends on a stop condition. This is
`src/f1tenth_behavior/missions/drive_test_straight_2m.json`, line by line
(JSON has no comments: the `//` notes are for reading only):

```jsonc
{
  "mission_id": "drive_test_straight_2m",   // a name, for logs and reports only
  "schema_version": "3.0",                  // 3.0 adds "drive" moves and requires "terminal" on the last move
  "moves": [                                // executed in order
    {
      "id": "move_0_straight",              // unique within the mission
      "drive": {                            // an open-ended goal: a driving mode, not a target
        "mode": "straight",                 // hold this move's start heading ("wall_turn" turns off it)
        "speed": 0.4                        // m/s for this move (0 = the controller's own speed)
      },
      "stop_condition": {                   // the only thing that ends a "drive" move
        "type": "distance_reached",         // straight-line distance since the move started...
        "distance": 2.0                     // ...reaches 2.0 m
      },
      "timeout_sec": 20,                    // safety net: give up after 20 s
      "on_timeout": "abort",                // and abort the whole mission ("skip", "stop" also exist)
      "terminal": true                      // when the stop fires, the mission is COMPLETE and the car holds at 0
    }
  ]
}
```

The full schema (goal shapes, every stop condition, reactions to detected
objects): [src/f1tenth_behavior/README.md](src/f1tenth_behavior/README.md).

Loading a mission does not move the car; starting it does. With the stack
running, in a shell that sees it (`sim_isaac.sh shell` in the sim,
`container_shell.sh` on the car):

```bash
M=$(ros2 pkg prefix f1tenth_behavior)/share/f1tenth_behavior/missions/drive_test_straight_2m.json
ros2 service call /mission/load_mission f1tenth_messages/srv/LoadMission "{path: '$M'}"
ros2 service call /mission/start_mission std_srvs/srv/Trigger      # the car moves now
ros2 service call /mission/abort_mission std_srvs/srv/Trigger      # stop it early
ros2 topic echo /mission/status
```

`/mission/status` (`f1tenth_messages/MissionStatus`, latched: you get the
current value as soon as you subscribe) carries `state`, `json_path` and
`emergency_stop_active`. `state` goes `IDLE` -> `LOADED` (after load) ->
`RUNNING` (after start; `HOLDING` while the car waits) -> `COMPLETE` (2 m
reached) or `ABORTED` (timeout or abort). Per-move results (distance commanded
vs actual, duration, stop reason) come on `/mission/move_outcome`.

Expected output, in the sim (2026-12-10, linus). The two `echo` commands ran
in other shells, started before `start_mission`:

```
$ ros2 service call /mission/load_mission f1tenth_messages/srv/LoadMission "{path: '$M'}"
requester: making request: f1tenth_messages.srv.LoadMission_Request(path='~/f1tenth_more/install/f1tenth_behavior/share/f1tenth_behavior/missions/drive_test_straight_2m.json')

response:
f1tenth_messages.srv.LoadMission_Response(success=True, message="loaded 'drive_test_straight_2m', 1 moves")

$ ros2 service call /mission/start_mission std_srvs/srv/Trigger
requester: making request: std_srvs.srv.Trigger_Request()

response:
std_srvs.srv.Trigger_Response(success=True, message="started 'drive_test_straight_2m'")

$ ros2 topic echo /mission/status --field state
COMPLETE
---
LOADED
---
RUNNING
---
COMPLETE
---

$ ros2 topic echo /mission/move_outcome
header:
  stamp:
    sec: 241
    nanosec: 600000000
  frame_id: ''
mission_id: drive_test_straight_2m
move_id: move_0_straight
move_type: drive
stop_reason: stop_condition:distance_reached
...
duration_s: 5.511969566345215
commanded: .nan
actual: .nan
...
note: drive moves are not scored this pass -- see module docstring
---
```

This was the second mission of the session (after a reset), so the status
echo first prints the latched `COMPLETE` of the one before; on a fresh stack
the first value is `IDLE`. `/mission/move_outcome` is published once, when a
move ends, and is not latched: subscribe before you start the mission. `drive` moves are not scored
yet, hence the `.nan`.

- If instead `ros2 topic echo /mission/status` prints `does not appear to be
  published yet` and `Could not determine the type`: the shell has not
  discovered the topic yet (seen right after `sim_isaac.sh shell` started).
  Wait a few seconds and run it again, or name the type and the QoS:
  `ros2 topic echo --qos-durability transient_local --qos-reliability reliable /mission/status f1tenth_messages/msg/MissionStatus`.
- A second mission starts from wherever the car stopped. In the sim, put the
  car back first: `scripts/sim/sim_isaac.sh reset`
  (`reset #1: car and person at start poses`).

- If instead `start_mission` refuses: the BT's preflight checks that the nodes
  a mission needs are up, including the node of the selected
  `planner_controller_mode`. Read the service's message; restart the stack if a
  node is missing.
- If instead nothing is printed by `ros2 topic echo` although the stack runs:
  see [Troubleshooting](#troubleshooting), "topic echo sees nothing".
- With the LLM planner on: `f1tenth_ctl start planner`, then
  `f1tenth_ctl send planner "go ahead 2 meters"`
  ([src/f1tenth_intelligence/llm/README.md](src/f1tenth_intelligence/llm/README.md)).

## Foxglove

`foxglove_bridge` starts with the stack (`enable_foxglove: true`) and listens on
port **8765**. In Foxglove: *Open connection* -> *Foxglove WebSocket* ->
`ws://<host>:8765`.

| Where the stack runs | URL |
|---|---|
| Your own PC (sim) | `ws://localhost:8765` |
| The car, same LAN or Tailscale | the URL `stack_live.sh` prints |
| The car, through ssh only | `ssh -L 8765:localhost:8765 <user>@<car>`, then `ws://localhost:8765` |

Import the layout: *Layouts* -> *Import from file* ->
[docs/readme/foxglove_layout.json](docs/readme/foxglove_layout.json). It was
written from the stack's topic names, not exported from a live session: if a
panel stays empty, check the topic name in the panel settings.

| Panel | Topics |
|---|---|
| 3D, centred on `base_link` | `/viz/scan`, `/slam/map`, `/viz/mpc/corridor_markers` (the MPC's corridor), `/costmap/semantic_markers` (tracked objects), `/perception/walls/markers`, `/robot_description` |
| Image | `/viz/camera/image_annotated/compressed` (YOLO detections) |
| Image | `/viz/costmap/visualization/compressed` (the costmap rendered as PNG) |
| Raw messages | `/mission/status`, `/mission/move_outcome` |
| Plot | battery: `/viz/sensors/core.state.voltage_input` (VESC input voltage) |
| Plot | `/viz/drive.drive.speed`, `/viz/drive.drive.steering_angle` |

The bridge only advertises an allowlist (`foxglove_topic_whitelist` in
`stack_params.yaml`): rate-limited copies under `/viz/` plus TF, the map, the
mission and safety topics. Anything else (the MPC's predicted horizon, the
`/planner/*` topics of `corridor_rrt` and `p2p_geometric`) is not on the bridge.
`foxglove_raw_debug:=true` opens everything (and costs CPU), but it is an
argument of `f1tenth_bringup/launch/foxglove_bridge.launch.py` only:
`supervisor_bringup.launch.py` does not declare it, so passing it there does
nothing.

## Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| `ros2 topic list` shows only `/parameter_events` and `/rosout`, or nothing, while the stack runs | A Discovery Server client only learns the endpoints it matches; or this shell is not set up for the stack | `source scripts/env/jazzy.sh`, then use `ros2cli topic list` (a function from that file that runs one command as a super client). In the sim: `scripts/sim/sim_isaac.sh shell` |
| `ros2 topic echo` / `hz` sees nothing although the stack runs | Same: plain client, or a `ros2` daemon started with an older environment | `ros2cli topic echo <topic>`; after changing the environment, `ros2 daemon stop` |
| No topic at all, from any shell | The stack (and with it the Discovery Server it starts) is not running, or crashed | Start the stack; check `f1tenth_ctl status` on the car |
| A node dies at startup with `symbol lookup error: undefined symbol` after an apt upgrade | A `ros-jazzy-*` upgrade changed an ABI; make thinks the old objects are fine | Clean-rebuild every CMake package and scan for unresolved symbols: commands in CLAUDE.md, "Rebuild policy" |
| A Rust package fails to build or link at random | Two colcon builds ran in the same workspace (both rewrite `.cargo/config.toml`) | One build at a time; build again |
| `build_env.sh: rustc not found on PATH` | No Rust toolchain in this shell | Install it (A5), `source ~/.cargo/env`, or skip Rust |
| `--packages-select X` fails on `zed_wrapper` / `vesc_driver` | The skip list is not applied | Always add `--packages-ignore $(cat output/jazzy_port/linus_skip.txt)` |
| A package reports `Ran 0 tests ... OK` | Its `setup.py` lacks `extras_require={'test': ['pytest']}`: nothing ran | Add it (CLAUDE.md, "Testing") |
| `collected 0 items / 1 skipped` for a whole test directory | A module-level `pytest.importorskip` skips the directory | Call `importorskip` inside the test or a fixture |
| `NEW (not in baseline)` in the test comparison | A new failure, or a timing test on a busy PC | Read the `NEW` lines (A8) |
| ZED errors, or camera at a low rate | ZED on a USB2 port | `scripts/orin/preflight.sh`; move it to USB3 |
| `camera_source:=webcam` (or `localization_source`, `use_behavior_tree`, `enable_nav2`) on the command line changes nothing | These four are read from `stack_params.yaml` when the launch files are parsed and have no launch argument | Edit `src/f1tenth_params/config/stack_params.yaml` |
| `costmap_boundary_impl:=rust` or `proximity_guard:=shadow` on `supervisor_bringup` changes nothing | The top-level names are `impl` and `guard` | `impl:=rust guard:=shadow` ([docs/setup/rust.md](docs/setup/rust.md)) |
| A node refuses a string parameter set to `on` / `off` / `yes` / `no` | YAML turns them into booleans | Use other words (`enforce`, `disabled`, ...) |
| "package not found" at run time after a build that reported success | A literal `--` inside a `package.xml` comment silently turned it into a plain `python` package | Use a single hyphen in the comment, rebuild |
| A hand-started process still shows up 20 s after it died; a restarted stack misses some endpoints | That process did not load the Fast DDS profile (5 s lease) | Start it from a shell with `scripts/env/jazzy.sh` sourced |
| SIGINT to `ros2 run` leaves the node running | `ros2 run` does not forward SIGINT | Signal the process group (`os.killpg(pgid, SIGINT)`), as Ctrl-C does |
| `docker build` on the Orin fails with `network bridge not found`; a container has no network | The Orin's kernel has no bridge network | `--network=host` / `--network host` always (CLAUDE.md, "Orin Docker") |
| `sequence size exceeds remaining buffer`, or `load_mission` ENOENT, with the LLM planner on the car | `llm_planner_node` run from the host instead of the container | `scripts/orin/container_shell.sh llm "..."` |
| `rosdep`: `Cannot locate rosdep definition for [ament_python]` | `ament_python` is not a rosdep key | Harmless with `-r` |
| The camera image has no boxes; no person is ever detected; `/camera/detections_3d` stays at 0 Hz | The pip packages of A4 are not on `PYTHONPATH`: `yolo_detector_node` logs `No module named 'ultralytics' — falling back to passthrough mode` and keeps running | Export the venv's `site-packages` in `PYTHONPATH` (A4), restart the stack |
| `/bin/bash: /home/isaac_ws/launch.sh: No such file or directory` when Isaac starts | `isaac_ws` is not at `~/isaac_ws` (`ISAAC_WS` alone is not enough); docker created an empty root-owned `~/isaac_ws` | `sudo rmdir ~/isaac_ws`, then clone or symlink `isaac_ws` there (Path B) |
| `ros2 topic echo /mission/status`: `Could not determine the type for the passed topic` | The shell has not discovered the topic yet | Wait a few seconds and retry, or give the type: `ros2 topic echo --qos-durability transient_local --qos-reliability reliable /mission/status f1tenth_messages/msg/MissionStatus` |

CLAUDE.md holds the long form of most of these, with the incidents behind them.

## Glossary

| Term | Meaning here |
|---|---|
| **BT** | Behavior tree (`py_trees`), in `f1tenth_behavior`: runs the mission, the safety checks and the stop lanes. It decides, it does not steer |
| **Mission** | A JSON file of moves, each with a goal and a stop condition (`src/f1tenth_behavior/missions/`) |
| **Move** | One step of a mission: a distance, a pose, a turn, a drive mode, a go-to-object or an enter-door goal |
| **Corridor** | The free strip ahead of the car, built from the LiDAR (walls on both sides, a centerline). The MPC treats it as its reference |
| **MPC / RTI** | Model predictive control: `mpc_corr` solves a small quadratic program (OSQP) every cycle to choose speed and steering over a short horizon. RTI (real-time iteration) means one QP per cycle instead of iterating to convergence |
| **Planner-controller mode** | `planner_controller_mode`: which node turns moves into `/drive`. `corridor_mpc` (`mpc_corr`, default), `corridor_rrt` (RRT* in the corridor + pure pursuit), `p2p_geometric` (Dubins path + pure pursuit) |
| **Mux lane** | One input topic of `ackermann_mux` with a priority: `/safety_stop` 200, `/teleop` 100, `/calibration_drive` 50, `/drive` 10. The highest one publishing wins |
| **Component** | A group of nodes that `component_supervisor_node` starts as one `ros2 launch` process and restarts on crash (`hardware`, `perception`, `control`, ...; `f1tenth_bringup/config/components.yaml`) |
| **Profile** | The set of launch arguments the stack starts with in a given setting, e.g. the car profile in `src/f1tenth_ctl/config/ctl_container.env` plus `~/.config/f1tenth_car/stack_args` on the car |
| **Module** | A ROS package of this repo, with its own SemVer in `package.xml` and a `CHANGELOG.md` ([docs/modules/README.md](docs/modules/README.md)) |
| **Discovery Server** | The Fast DDS server the stack starts on `127.0.0.1:11811`; every node finds the others through it instead of multicast |
| **Super client** | A Discovery Server client that receives the whole graph (`ROS_SUPER_CLIENT=TRUE`); `ros2cli` in `scripts/env/jazzy.sh` runs one command as one |
| **HIL** | Hardware in the loop: Isaac Sim on a PC, the stack on the real Orin |
| **`/viz/*`** | Rate-limited copies of topics for Foxglove (`f1tenth_bringup/config/viz_relays.yaml`) |

## Reference

### Packages

**Core stack**

| Package | What it does |
|---|---|
| `f1tenth_params` | Every launch default and its description, in `config/stack_params.yaml` (about 790 keys). A dependency-free leaf package that every launch file reads from. |
| `f1tenth_messages` | Custom messages and services (the only `ament_cmake` interface package). |
| `f1tenth_bringup` | The two top-level launch files, `component_supervisor_node`, the Fast DDS Discovery Server and profile, Foxglove bridge, the boot-time steering sweep, the shared hardware config (`vesc.yaml`, `ekf.yaml`, `mux.yaml`, `components.yaml`) and the sim overlays (`config/sim/`). |
| `f1tenth_hardware` | The VESC chain: battery pre-flight gate, `ackermann_to_vesc`, VESC odometry, the driver (submodule `vesc`), covariance calibration. |
| `f1tenth_description` | URDF/xacro, meshes, `robot_state_publisher` and the static sensor TFs. |
| `f1tenth_localization` | `robot_localization` EKF over wheel odometry and the VESC IMU, or raw odometry (`localization_source`). |
| `f1tenth_perception` | ZED 2 or webcam, the LiDAR, YOLO detection and segmentation, depth fusion to 3D, front clearance, the LiDAR front-wall tracker and scene labels. |
| `corridor_perception` | Corridor structure from the 2D LiDAR: line extraction, corridor axis, surface classes. The core is numpy only and runs without ROS. `corridor_perception_c` is a C port of the extractor, loaded through ctypes. |
| `f1tenth_costmap` | Occupancy from slam_toolbox plus a semantic layer of tracked objects, the boundary constraints for the MPC, the door detectors, a PNG render for Foxglove. |
| `f1tenth_navigation` | `map_server`, slam_toolbox (mapping mode), Nav2 (off by default, `enable_nav2`), and the selection of the planner-controller (`planner_controller_mode`). |
| `f1tenth_control` + `mpc_controller` | The mux wiring, `hard_stop_node` (the last-resort LiDAR stop) and `mpc_corr`, the corridor MPC that drives the car by default. |
| `f1tenth_planners` | The two alternative planner-controllers, `corridor_rrt` and `p2p_geometric`: same goal topics and feedback as `mpc_corr`, so missions run unchanged ([README](src/f1tenth_control/f1tenth_planners/README.md)). |
| `f1tenth_behavior` | The behavior tree, the mission loader and the example missions in `missions/`. |
| `f1tenth_diagnostics` | Calibration tools (gyro bias, covariance, steering), `system_observer_node` (CPU, GPU, temperatures), `diagnostics_server_node` (battery). |
| `f1tenth_logger` | Per-mission rosbag2 recording (sqlite3), a SQLite index of the runs, replay and report tools. |
| `llm` (`f1tenth_intelligence/llm`) | `llama-server` bringup, the natural-language mission planner and the LLM2 MPC-parameter node. Both off by default. |
| `f1tenth_more` | Metapackage over every first-party package. |
| `f1tenth_sim` | The old Gazebo simulation. Carries `COLCON_IGNORE`: not built (the Gazebo Harmonic port is deferred). |

**Operating the car** (these run beside the stack, not inside it)

| Package | What it does |
|---|---|
| `f1tenth_ctl` | CLI on the car: starts and stops the stack, planner and logger (systemd user units natively, runner processes in the container), reports READY, triggers the e-stop, kills every ROS process. JSON output ([README](src/f1tenth_ctl/README.md)). |
| `f1tenth_gateway` | Backend of the phone app: REST and a WebSocket, teleop with a 250 ms watchdog, e-stop, missions, the run archive. Runs on the car behind `tailscale serve`. |
| `apps/pwa` | **F1Tenth Lab Control**, the phone app (Vite, TypeScript). |
| `f1tenth_telegram` | Telegram control panel. Runs on a lab PC and reaches the car only over ssh and `f1tenth_ctl`. |
| `f1tenth_comms` | Car-to-base link monitor (heartbeat, hotspot reconnect) and Wi-Fi coverage maps. Off by default (`enable_comms`). |

<p>
<img src="docs/readme/img/app_cockpit_ready.png" alt="Phone app, cockpit, READY" width="240">
<img src="docs/readme/img/app_mission_running.png" alt="Phone app, mission running" width="240">
</p>

*The phone app (F1Tenth Lab Control): the cockpit with the car READY, and a
mission running. Screens rendered against the gateway's pretend car
(`--mock`), not the real one. From
[hardware-comms/2026-10-20_pwa-lab-control](docs/analysis/hardware-comms/2026-10-20_pwa-lab-control/report.md).*

**Rust ports** (`src/rust`, build type `ament_cargo`): `f1tenth_mpc_core`,
`f1tenth_wall_tracker_core`, `f1tenth_hard_stop_rs`,
`f1tenth_costmap_boundary_rs`, `f1tenth_proximity_guard`. Switches, numbers and
toolchain: [docs/setup/rust.md](docs/setup/rust.md).

**Submodules** (not first-party): `vesc` (fork, branch `jazzy`), `ackermann_mux`
(fork), `teleop_tools`, `zed_ros2_wrapper` (v5.4.1), `zed-ros2-interfaces`.

### Running the stack

```bash
ros2 launch f1tenth_bringup supervisor_bringup.launch.py
ros2 launch f1tenth_bringup supervisor_bringup.launch.py planner_controller_mode:=corridor_rrt
```

`supervisor_bringup.launch.py` starts the Discovery Server and one node,
`component_supervisor_node`. It launches each component from
`f1tenth_bringup/config/components.yaml` as its own `ros2 launch` process:
`hardware`, `localization`, `perception`, `lidar_front_wall`, `control`,
`navigation`, `slam`, `behavior`, `diagnostics`, `dev_tools`,
`startup_sequence`, and the optional ones (`intelligence`, `comms`,
`calibrate_hardware`, ...). A watchdog restarts a crashed component, at most
`max_auto_restarts` times within `restart_budget_window_sec`. This is what
`f1tenth_ctl start stack` runs. On a PC without the car's hardware the
`hardware` component cannot start: use the sim (path B).

```bash
# Restart one component
ros2 service call /restart_component f1tenth_messages/srv/RestartComponent \
    "{component_name: 'perception'}"

# SHUTDOWN=0 (stays down), START=1, RESTART=2
ros2 service call /component_supervisor_node/control_component \
    f1tenth_messages/srv/ComponentControl "{component_name: 'perception', action: 0}"
```

`stack_bringup.launch.py` is the single-process alternative: one launch tree,
no per-component restart. A new top-level launch file must set
`ROS_DISCOVERY_SERVER` and `FASTRTPS_DEFAULT_PROFILES_FILE` the same way these
two do.

Changing `planner_controller_mode` is not a runtime switch: restart
`navigation` and `behavior` (or the stack).

### Configuration

`src/f1tenth_params/config/stack_params.yaml` holds the default and the
description of every launch parameter. Override one on the command line
(`key:=value`), or change the default in that file.

Four stack-wide values are read from the file when the launch files are parsed
and have **no launch argument**: `camera_source`, `localization_source`,
`use_behavior_tree` and `enable_nav2`. Passing them on the command line is
silently ignored; edit the file.

| Key | Default | Meaning |
|---|---|---|
| `camera_source` | `zed` | `zed` or `webcam` |
| `localization_source` | `ekf` | `ekf` or `raw_odom` |
| `use_behavior_tree` | `true` | Run the behavior tree |
| `enable_nav2` | `false` | `false`: the planner-controller drives. `true`: bring up Nav2 |
| `planner_controller_mode` | `corridor_mpc` | `corridor_mpc`, `corridor_rrt` or `p2p_geometric` |
| `enable_slam` | `true` | slam_toolbox mapping, the occupancy layer of the costmap |
| `enable_mission_logger` | `true` | Record a rosbag2 per mission |
| `yolo_model` | `yolo26s-seg.pt` | YOLO weights; `yolo_backend: engine` uses a TensorRT engine (`scripts/export_yolo_engine.sh`) |
| `yolo_gpu_pipeline` | `false` | Pre- and post-processing on the GPU. `false` is what the car runs (it was `true` from 2026-10-22 to 2026-10-26) |
| `enable_intelligence` | `false` | `llama-server` and the LLM mission planner |
| `enable_llm2` | `false` | Second LLM that proposes MPC parameters |
| `enable_comms` | `false` | Car-to-base link monitor |
| `enable_swept_clearance` | `true` | Start `swept_clearance` with the stack instead of on demand |
| `door_source` | `freespace` | Which door detector runs (perception only) |
| `lidar_front_wall_door_detection_enabled` | `false` | Door detection in the LiDAR wall tracker |
| `*_impl` | `py` | The Rust switches ([docs/setup/rust.md](docs/setup/rust.md)) |
| `enable_foxglove` | `true` | `foxglove_bridge` on port 8765 |
| `min_battery_voltage` | `10.8` | The BT stops the car below this |

A test that asserts a default is coupled to this file: change both in the same
commit. Launch writes parameters through YAML, so a string parameter never
takes `on`, `off`, `yes` or `no` as a value (YAML makes them booleans).

### Safety layers

`ackermann_mux` (`f1tenth_bringup/config/mux.yaml`) forwards the
highest-priority lane that is publishing:

| Lane | Topic | Priority | Who publishes |
|---|---|---|---|
| `safety_stop` | `/safety_stop` | 200 | BT emergency lane, BT obstacle lane, `hard_stop_node` |
| `joystick` | `/teleop` | 100 | Joystick, phone app |
| `calibration` | `/calibration_drive` | 50 | Steering calibration |
| `navigation` | `/drive` | 10 | The planner-controller (`mpc_corr` by default, or Nav2) |

- **BT emergency lane:** low battery, the operator e-stop
  (`/mission/emergency_stop`, latched), overheating (with `enable_sys_obs`)
  and a raw-sensor proximity check on the ZED depth and `/scan`, independent of
  YOLO.
- **BT obstacle lane:** a stop on camera detections, off by default
  (`enable_camera_obstacle_stop`).
- **`hard_stop_node`:** a stop on the raw `/scan`, every scan, outside the BT.
  It keeps working if the BT is down.

Each stop sets its own `header.frame_id` (`base_link/emergency`,
`base_link/obstacle`, `base_link/hard_stop`). The mux forwards the message
unchanged, so a bag shows which layer stopped the car.

![Real runs of the car, seen from above](docs/readme/img/car_runs_topview_m04.png)

*Ten real runs of campaign mission M04 (approach a person), from above: the
corridor the MPC saw at each step (blue) and the car's paths, coloured by
clearance to the corridor boundary. From
[field-tests/2026-10-08_first-test-campaign-analysis](docs/analysis/field-tests/2026-10-08_first-test-campaign-analysis/report.md).*

![MPC with predicted obstacle discs](docs/readme/img/mpc_predicted_obstacle.png)

*Why the MPC now predicts moving obstacles: a cylinder crossing 2.5 m ahead.
Left, the static MPC of before (contact); centre and right, with predicted
discs (0.32-0.33 m margin). Closed-loop rig, from
[mpc-control/2026-11-18_mpc-dodge](docs/analysis/mpc-control/2026-11-18_mpc-dodge/report.md).*

## Repository map and documentation

```
src/                  ROS 2 packages; submodules in src/f1tenth_external/ and src/f1tenth_hardware/vesc
src/rust/             the Rust ports: Cargo workspace, build_env.sh, third_party/ (QDLDL, for an offline OSQP build)
apps/pwa/             the phone app
docker/orin/          the car's Jazzy image (docker/README.md: the other Dockerfiles are legacy Humble)
scripts/env/jazzy.sh  the shell environment for every hand-started ROS command
scripts/sim/          Isaac Sim: sim_isaac.sh, sim_stack.sh, llm.sh
scripts/orin/         on the car: preflight, container up/down, stack live/stop, container shell
scripts/docker_orin.sh, scripts/orin_stack_guard.sh   run the car's container; keep one stack at a time
scripts/              other operational scripts: stackctl.py, kill_ros2.py, YOLO engine export, base/, jazzy_parity/
tools/f1t             one command for the lab's tooling (build and deploy the car's image, HIL, analyses, releases)
tools/                offline replay and analysis, tools/sim/ (e2e checks), tools/e2e_test.sh,
                      tools/car_sync/ (capture what the car runs), tools/rust_parity/ (Python vs Rust)
docs/analysis/        the analysis database: one folder per test or analysis, with report, figures, data
docs/modules/         the module (package) versions and the rules for changing them
docs/setup/           setup pages: the car's container, Rust, the lab's machines
docs/readme/          what this README uses: images, the Foxglove layout, the test baseline
first_test_campaign/  missions M01-M05 and the results of the first test campaign
output/               reports and evidence from work sessions before 2026-11-18 (new ones go to docs/analysis/)
CLAUDE.md             build, test, DDS and Docker gotchas that have already cost debugging time
```

**`tools/f1t`.** `tools/f1t help` lists every command; each accepts `-h`. The
ones you will meet first: `f1t orin status` (what runs on the car),
`f1t whatis <pkg> [version]` (what a module version contains), `f1t exp new
<area> <slug>` and `f1t exp index` (analyses). The build, deploy and HIL
commands drive the car and the lab's machines: [tools/core/README.md](tools/core/README.md).

**Modules and changelogs.** Every package has one SemVer version in
`package.xml` and a `CHANGELOG.md`. A change to a package bumps the version and
adds a changelog entry in the same commit; a release is tagged
`<package>/vX.Y.Z`. The table of current versions and the rules:
[docs/modules/README.md](docs/modules/README.md).

**The analysis database.** Every test or analysis is a folder
`docs/analysis/<area>/<date>_<slug>/` with a `report.md` (front matter: module
versions tested, commit, hypothesis, result, decision, where the raw data is),
`figures/` and `data/`. Each area's README says what is known today:
[docs/analysis/README.md](docs/analysis/README.md).

**Branches.** Use `main` (development) and `campaign-final` (frozen: the code
of the first test campaign; never commit to it). Every other branch on
`origin` is work in progress: do not use it unless its owner points you to it.
What each one holds: [docs/branches.md](docs/branches.md).

| Topic | Where |
|---|---|
| The car's Jazzy container, `f1tenth_ctl`, phone, Telegram, LLM on the car | [docs/setup/orin_container.md](docs/setup/orin_container.md) |
| Rust ports: switches, measurements, toolchain | [docs/setup/rust.md](docs/setup/rust.md) |
| The lab's machines, the two-machine Isaac sim, HIL | [docs/setup/lab_machines.md](docs/setup/lab_machines.md) |
| Package by package (nodes, topics, parameters) | [src/f1tenth_more/README.md](src/f1tenth_more/README.md) |
| Mission JSON schema | [src/f1tenth_behavior/README.md](src/f1tenth_behavior/README.md) |
| Planner-controller modes | [src/f1tenth_control/f1tenth_planners/README.md](src/f1tenth_control/f1tenth_planners/README.md) |
| Perception (YOLO, depth, walls) | [src/f1tenth_perception/README.md](src/f1tenth_perception/README.md) |
| Calibration tools | [src/f1tenth_diagnostics/README.md](src/f1tenth_diagnostics/README.md) |
| MPC model-validation logging | [docs/DIAGNOSTICS.md](docs/DIAGNOSTICS.md) |
| Phone app spec | [docs/pwa/SPEC.md](docs/pwa/SPEC.md) |
| Comms link setup | [src/f1tenth_comms/README.md](src/f1tenth_comms/README.md) |
| Container checks | [docker/orin/checks/README.md](docker/orin/checks/README.md) |
| The Jazzy port: decisions, per-package results, Isaac sim mode | [platform/2026-10-16_jazzy-campaign-port](docs/analysis/platform/2026-10-16_jazzy-campaign-port/report.md) |
| `main-jazzy` build and test results (2026-10-23) | [platform/2026-10-23_main-jazzy-phase1](docs/analysis/platform/2026-10-23_main-jazzy-phase1/report.md) |
| What the Humble `main` was made of, the bug backlog | [output/consolidation/report.md](output/consolidation/report.md), [known_bugs.md](output/consolidation/known_bugs.md) |
| Where this README's images come from | [docs/readme/README.md](docs/readme/README.md) |
| Project log | [docs/history/LOG.md](docs/history/LOG.md) |
| Workspace gotchas (DDS, rebuilds, Docker on the Orin) | [CLAUDE.md](CLAUDE.md) |

## License

Apache 2.0, see [LICENSE](LICENSE). The code this repository started from
(F1TENTH Autonomous Racing Community) is MIT: its notice is in [NOTICE](NOTICE).
