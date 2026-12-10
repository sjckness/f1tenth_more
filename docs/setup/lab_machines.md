# The lab's machines

Moved out of the root README on 2026-12-10. This page is about the specific
machines of the lab that develops the car. A newcomer does not need any of them
to build and test the stack: the root README's path A runs on any Ubuntu 24.04
PC.

Host names, users, IP addresses and paths that `tools/f1t` uses are in one file,
[tools/core/config.env](../../tools/core/config.env) (per machine overrides in
`~/.config/f1t/config.env`).

## Machines

| Machine | Role |
|---|---|
| Orin (`jetson-orin`) | The car: NVIDIA Jetson AGX Orin, JetPack 6. Runs the stack in the Jazzy Docker image ([orin_container.md](orin_container.md)). **Read-only**: every change goes through linus and `tools/f1t` (CLAUDE.md, "Orin Docker"). |
| Thor (`jetson-thor`) | Jetson AGX Thor, Ubuntu 24.04 and Jazzy: the stack host for the two-machine Isaac sim. |
| linus | x86_64 workstation, Ubuntu 24.04 and Jazzy, RTX 3080 (10 GB): Isaac Sim, builds and test runs, the Telegram bot, the HIL sim host. |
| work | Windows machine with Isaac Sim 5.1 native, the other HIL sim host (`tools/f1t hil ... -disp work`, `tools/core/hosts/work.env`). |

The Jazzy machines and the car's image install `ros-jazzy-*` from the same ROS
apt snapshot (2026-09-11; `tools/linus/ros_snapshot_move.sh`).

## The car's hardware

| Part | What |
|---|---|
| Drive | VESC motor controller: speed, steering servo, wheel odometry and IMU |
| LiDAR | Hokuyo 2D LiDAR on Ethernet (`urg_node`, `/scan` at 40 Hz) |
| Camera | Stereolabs ZED 2, RGB and depth. A USB webcam is the fallback (`camera_source`) |
| Computer | NVIDIA Jetson AGX Orin (JetPack 6). Native Humble, and Jazzy in a container |

## linus

- No ZED SDK, no VESC: the build leaves out the packages in
  `output/jazzy_port/linus_skip.txt` (`zed_*`, `vesc_driver`, `vesc`).
- The pip-only dependencies (osqp, pyarrow, ultralytics, torch) live in a venv
  that is put on `PYTHONPATH` rather than activated, because the nodes' shebang
  is `/usr/bin/python3`. On linus: `~/code/ws/f1tenth/jc_venv` (osqp 1.1.3,
  pyarrow 25.0.1, ultralytics 8.4.90, torch 2.8.0+cu128).
- `rosdep check --from-paths src --ignore-src -r` on 2026-12-10 lists six apt
  packages not installed on linus (installing them needs sudo):
  `ros-jazzy-nmea-msgs`, `python3-ruamel.yaml`, `ros-jazzy-urg-node`,
  `ros-jazzy-rosbridge-server`, `ros-jazzy-v4l2-camera`,
  `ros-jazzy-zed-description`. The build and the tests run without them.
- `jc_deps_ws` and `rust_underlay` (user-space builds of slam_toolbox,
  py_trees_ros, topic_tools, test_msgs) were built against the apt set before
  the snapshot move: never source them again
  ([rust-ports-parity/setup.md](../analysis/platform/2026-10-18_rust-ports-parity/setup.md)).
- `scripts/sim/sim_isaac.sh` sources `F1TENTH_EXTRA_SETUP` (default
  `~/dev_ws/jc_env.sh`, skipped if absent) and applies the overlay
  `config/sim/hosts/linus.yaml` on a host with fewer than 12 CPUs.

## Thor: a second checkout needs a clean shell

The Thor's `~/.bashrc` sources the main checkout's `scripts/env/jazzy.sh`. Build
and run a second checkout from a clean shell (CLAUDE.md, "Thor").

## Isaac Sim

The Isaac side is the [isaac_ws](https://github.com/sjckness/isaac_ws) repo,
branch `mpc-tuning`, checked out at `~/isaac_ws` (a symlink there works;
`ISAAC_WS` alone does not, because `.devcontainer/docker-compose.yaml` mounts
`~/isaac_ws`). **The repo is private**: ask for an invitation. On linus the
checkout is `~/code/ws/isaac`: link it with `ln -s ~/code/ws/isaac ~/isaac_ws`.
The `f1tenth` branch that `sim_isaac.sh --help` names exists only on linus;
`mpc-tuning` contains it. `sim_isaac.sh` refuses to start Isaac
with less than 25 GB free on `/` (`F1T_SIM_MIN_FREE_GB`).

```bash
# Everything on one machine (linus); Ctrl+C stops both
scripts/sim/sim_isaac.sh all --scene base_room

# Two machines on the direct Ethernet link, Discovery Server on the Thor
scripts/sim/sim_isaac.sh isaac --net eth --scene base_room    # linus
scripts/sim/sim_stack.sh                                      # Thor
scripts/sim/llm.sh "go to the person"                         # Thor: one planner command

scripts/sim/sim_isaac.sh shell        # a shell that sees the whole graph
scripts/sim/sim_isaac.sh reset        # /sim/reset

# End-to-end test: Isaac + stack up, graph, rates, TF, perception, a 2 m mission
tools/e2e_test.sh
```

Scenes, layouts and the two-machine variables: `scripts/sim/sim_isaac.sh --help`.

## Hardware in the loop (Isaac on linus or work, stack on the Orin)

`tools/f1t hil precheck|run|down -disp <linus|work>` (skills `hil-up`, `hil-down`;
[tools/core/README.md](../../tools/core/README.md)). Results so far:
[docs/analysis/simulation/](../analysis/simulation/README.md).

## The old Humble development images

`docker/Dockerfile.cpu`, `Dockerfile.gpu`, `Dockerfile.jetson-thor` and
`.devcontainer/` are Ubuntu 22.04 + Humble: legacy, see
[docker/README.md](../../docker/README.md).
