# The car's Jazzy container (Orin)

Moved out of the root README on 2026-12-10, unchanged in substance. The text
describes the container as built and tested in October 2026 (image
`f1tenth:jazzy-orin-e257b03`, live test of 2026-10-26).

Since then the way an image reaches the car is `tools/f1t`, run **from linus**:
the Orin is read-only, and every change goes linus -> commit -> `tools/f1t build`
-> `tools/f1t deploy` (CLAUDE.md, "Orin Docker"; [tools/core/README.md](../../tools/core/README.md)).
`tools/f1t orin status` says which image and which module versions run on the
car.

Full detail: [platform/2026-10-24_orin-container/report.md](../analysis/platform/2026-10-24_orin-container/report.md)
(status) and [design.md](../analysis/platform/2026-10-24_orin-container/design.md)
(design and decisions); the container checks are in
[docker/orin/checks/README.md](../../docker/orin/checks/README.md).

## Status (2026-10-25)

| Step | State |
|---|---|
| The car's image | `f1tenth:jazzy-orin-e257b03` built on the Orin; runtime checks pass without actuation |
| Open (then) | The Thor; container parity with camera and LiDAR; wheels-up and floor tests; the cutover |

## Overview

The car keeps its native Humble stack and gains a Jazzy container beside it;
exactly one of the two runs at a time.

**Image.** Built on the Orin itself (JetPack 6, L4T r36.5: the build links the
host's L4T libraries) from one commit, tagged `f1tenth:jazzy-orin-<sha>`.
Uncommitted edits never reach the image. Inside: Ubuntu 24.04 and Jazzy from
the 2026-09-11 snapshot, ZED SDK 5.4, CUDA 12.9, TensorRT 10.3, torch 2.8, the
stack, the Discovery Server, `f1tenth_ctl`, the gateway, llama.cpp and the Rust
packages. The pip set is pinned in `docker/orin/Dockerfile`: torch 2.8.0 /
torchvision 0.23.0 (jetson-ai-lab jp6/cu129), osqp 1.1.3, pyarrow 25.0.1,
ultralytics 8.4.90, opencv-python 4.11.0.86, with the constraints of
`docker/orin/constraints.txt` (numpy<2, scipy<1.18).

```bash
docker/orin/build.sh [commit]       # on the Orin; ~50-70 min cold, ~10 min when only sources changed
                                    # refuses while any stack runs; ORIN_RUST=skip builds without Rust
```

**Host side**, once: `docker/orin/host/install.sh` (no sudo) creates the state
directories and links `stack_mode`, `docker_orin` and the user units.

```bash
docker_orin pin f1tenth:jazzy-orin-<sha>   # the image `up` runs
stack_mode container                       # stop the native stack, start the container
stack_mode native                          # back to native Humble
stack_mode status
docker_orin status | shell | logs -f | engine | report
```

- **Host networking only**, for every `docker build` and `docker run`: the
  Orin's kernel has no bridge network (CLAUDE.md, "Orin Docker").
- `docker_orin exec` keeps stdin open: inside a script, give every call
  `</dev/null`, or it swallows the rest of the script.
- Base load on the Orin, same conditions: 24.8 % total CPU native Humble, 17.5 %
  in the container, mostly because Humble's Discovery Server burns 72 % of a core.

## A live run with Foxglove (`scripts/orin/`)

Each script wraps the tools above (`stack_mode.sh` / `docker_orin.sh`) and runs
`preflight.sh` first: ZED on USB3, the lidar's Ethernet link, the VESC
enumerated over USB.

```bash
scripts/orin/container_up.sh      # native -> container, autostart=none
scripts/orin/stack_live.sh        # the full stack, live ZED+lidar+VESC, foxglove_bridge:8765
#   --trt              yolo_backend:=engine instead of the default .pt
#   --rust <list|all>  corridor,hard_stop,mpc_solver,wall_tracker -> that *_impl switch to 'rust'
scripts/orin/stack_stop.sh        # f1tenth_ctl stop stack; container stays up
scripts/orin/container_down.sh    # container -> native, verified
scripts/orin/container_shell.sh   # a shell in the running container, ROS sourced
scripts/orin/container_shell.sh llm "vai dritto 2m"   # one-shot: ros2 run llm llm_planner_node "..."
```

`container_shell.sh`'s `llm` shortcut exists because running it by hand
from a bare host shell (`ros2 run llm llm_planner_node "..."`) uses
whatever workspace happens to be on that shell's `PATH`/`AMENT_PREFIX_PATH`,
not the container's, so the message definitions can disagree with the
running stack ("sequence size exceeds remaining buffer"), and
`load_mission`/`start_mission` hand off through a file
(`install/share/.../missions/llm_generated/<id>.json`) whose only
bind-mounted copy is the container's (`compose.yaml`); a native
`llm_planner_node` writes its own install's copy, which `mission_manager`
inside the container never sees (ENOENT). The shortcut runs through the
same `docker exec` path every other `container_shell.sh` command takes, so
it shares the live stack's install and `ROS_DISCOVERY_SERVER`/
`ROS_DOMAIN_ID` by construction.

For `test_campaign_logger` (an LLM-driven test campaign's recorder,
`src/f1tenth_logger/TEST_CAMPAIGN.md`), run it natively instead: its
output, `<f1tenth_more checkout>/first_test_campaign`, is git-tracked and
has no bind mount into this container, so a `docker exec` run would write
into the container's ephemeral layer and lose the campaign on the next
`down`:

```bash
source scripts/env/jazzy.sh && ros2 launch f1tenth_logger test_campaign_logger.launch.py
```

It reaches the same live stack either way (same `ROS_DISCOVERY_SERVER`/
`ROS_DOMAIN_ID`, host networking).

No script sends a motion command: `stack_live.sh` only starts the stack
idle (perception, control, the BT) and prints the Foxglove WebSocket URL(s)
(LAN and Tailscale) to open from a laptop; driving needs a joystick or a
mission, same as native. `stack_live.sh` also samples
`/diagnostics/battery_status` once the stack is ready and flags a reading
under `min_battery_voltage`: advisory, the same node that backs the BT's
own runtime cutout (`f1tenth_diagnostics/battery_voltage_check_node.py`).

Tested live on the Orin, 2026-10-26, Python/.pt defaults: ready in ~15 s;
`/scan` ~16 Hz, `/camera/image_raw` ~11 Hz, `/camera/detections` ~5 Hz all
publishing; `foxglove_bridge` listening on `0.0.0.0:8765`; battery
11.77-11.78 V (min 10.80 V). Two things the scripts work around: `f1tenth_ctl`
has no console-script on the container's PATH (only `ros2 run` indexes
`install/lib/f1tenth_ctl/f1tenth_ctl`, so the scripts call that path
directly), and plain `ros2 topic echo` / `hz` do not see this Fast DDS
Discovery Server's publishers (CLAUDE.md): the battery and topic-rate
checks go through `rclpy` directly instead.

## `f1tenth_ctl` (inside the container, or natively)

Use `f1tenth_ctl` rather than starting launch files by hand
([src/f1tenth_ctl/README.md](../../src/f1tenth_ctl/README.md)):

```bash
f1tenth_ctl start stack        # also: planner, logger
f1tenth_ctl status             # processes and READY
f1tenth_ctl estop              # e-stop service + zero drive; never kills a process
f1tenth_ctl estop-reset
f1tenth_ctl stop stack
f1tenth_ctl killall            # every ROS 2 process of this user
```

- **Phone:** the F1Tenth Lab Control app talks to `f1tenth_gateway` over
  Tailscale ([src/f1tenth_gateway/README.md](../../src/f1tenth_gateway/README.md)).
  **The app's emergency button is not the primary e-stop**: it goes through
  Wi-Fi, Tailscale and the gateway. Whenever the car can move, hold the RC
  transmitter or the physical switch.
- **Telegram:** [src/f1tenth_telegram/README.md](../../src/f1tenth_telegram/README.md).
- **LLM planner:** `enable_intelligence:=true` starts `llama-server`; then
  `f1tenth_ctl start planner` and `f1tenth_ctl send planner "go ahead 2 meters"`
  ([src/f1tenth_intelligence/llm/README.md](../../src/f1tenth_intelligence/llm/README.md)).
