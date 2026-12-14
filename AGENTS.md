# AGENTS.md

Working notes for this workspace. Not a full conventions document yet — seeded
with the gotchas that have already cost real debugging time. Add to it when
something bites.

## Testing

### `colcon test` runs nothing unless `setup.py` declares a `test` extra

colcon's `ament_python` test step only invokes pytest for a package whose
`setup.py` declares:

```python
extras_require={
    'test': ['pytest'],
},
```

Without it, colcon falls back to `setup.py test`, whose unittest discovery
finds no pytest-style tests and prints:

```
Ran 0 tests in 0.000s

OK
```

That is a **green result that executed nothing**. Until 2026-09-03 only
`mpc_controller` and `llm` had the extra, so every other package's test suite
had never run — 628 tests across 17 packages were dead weight. Fixed workspace-wide
in `aaae377`.

`tests_require=['pytest']` is **not** the same thing and does nothing: modern
setuptools does not recognize it, warns `UserWarning: Unknown distribution
option: 'tests_require'` on every build, and ignores it. Removed in `626fb7b`.

**When adding a new ament_python package, declare the `test` extra.** If a
package reports suspiciously few tests, check its `setup.py` before believing it.

### A test that never runs will contradict the code and nobody notices

`f1tenth_perception/test/test_detection_launch_config.py` asserted that
`yolo_model` defaulted to `yolo26s.engine`. The same commit (`96c6bbc`) changed
that default to `yolo26s-seg.pt`. The test was wrong from the moment it was
written and survived two days of live runs on the new default, because colcon
never executed the file (see above). It surfaced the instant real test discovery
was switched on.

Two habits that would have caught it:

- **Name a test after what it asserts.** The stale one was called
  `test_default_launch_stays_on_tensorrt_box_detector_unchanged` while the
  deployed default had moved to segmentation — the name actively argued for
  the wrong behaviour.
- **When a test encodes a config default, it is a coupling.** Changing the
  default in `stack_params.yaml` means updating the test in the same commit.

## Packaging

### Never put a literal `--` inside a `package.xml` XML comment

`--` is illegal inside an XML comment body. colcon does not fail loudly; it
silently downgrades the package type to plain `python`, which then shows up as
a runtime-only "package not found" crash long after the build reported success.
Use a single hyphen in comment prose.

## DDS / discovery

### Every participant loads `config/fastdds_profile.xml` (5 s lease)

`src/f1tenth_bringup/config/fastdds_profile.xml` sets a 5 s participant lease
(Fast DDS default 20 s). A participant that dies without disposing is dropped
from the Discovery Server within 5 s; with 20 s, a stack started inside that
window intermittently never matched some endpoints (backlog H1: 8 of 30
bringups, slam_toolbox never activating; 0 of 90 with the profile, fix batches
4 and 5).

The lease is announced by **each participant itself** — the server and the
other side cannot impose it (measured: profile on the server only, a killed
node still stays 19.4 s). So it must reach every process:

- the stack: `supervisor_bringup.launch.py` / `stack_bringup.launch.py` set
  `FASTRTPS_DEFAULT_PROFILES_FILE` (launch argument `fastdds_profile`). A new
  top-level launch entry point must set it the same way, next to
  `ROS_DISCOVERY_SERVER`;
- everything started by hand, the Phase S sim host included:
  `source scripts/env/jazzy.sh` (bash or zsh). After changing it, `ros2 daemon
  stop`;
- the car's Docker image runs the launch files, so it is covered.

Never add a second profile file or an `is_default_profile` elsewhere: Fast DDS
loads one default profile.

### Launch parameters: never `on` / `off` / `yes` / `no` as string values

Launch writes parameters through a YAML file, and YAML turns `on`/`off`
into booleans: a string parameter declared with default `'on'` received
`True` and the node refused to start (fix batch 5, `health_watchdog`). Use
words YAML leaves alone (`enforce`, `alert`, `disabled`).

## Harness gotchas

- `phase5_bringup.sh` refuses to start a run while **any** ROS process is up
  (its precheck). A probe or talker started "on the side" during a batch
  aborts the batch and contaminates its traffic numbers. Run nothing ROS while
  a batch runs.
- `pkill -f PATTERN` / `pgrep -f` inside a Bash tool call match the calling
  shell's own command line, which contains PATTERN: `pkill -f` then kills the
  call itself. Kill by PID, or by exact process name (`pkill -x`).
- **Never `rm -rf` a path built from a variable** unless the variable is
  expanded as `${VAR:?}` (an unset or empty variable aborts instead of
  expanding to nothing) **and** the resolved path is checked to be under an
  expected prefix (`/scratch/fabiocar/`, `~/p5d_*`, `~/jazzy_orin/`, the repo)
  before deleting. On every machine. Phase 5d: a broken SSH here-doc ran
  `rm -rf $VAL` with `VAL=$OUT/pydeps_validated` and `$OUT` empty, i.e. `rm -rf /pydeps_validated` on
  the Thor. The path did not exist; the same slip with another name wipes a
  directory tree.
- **Remote work goes through a script, not a here-doc typed into `ssh '…'`.**
  Write the script locally with `set -euo pipefail` (`set +u` only around
  sourcing ROS setup files, which read unset variables), then
  `ssh andre@jetson-thor bash -s < script.sh`, or `scp` it and run it. Nested
  quoting of a multi-line here-doc inside `ssh '…'` breaks silently and runs
  the rest of the text as shell commands.

## Rebuild policy

### After any `ros-jazzy-*` apt upgrade, clean-rebuild every CMake package

An apt upgrade can change a library's ABI inside a distro. `diagnostic_updater`
4.2.6 → 4.2.7 added a parameter to `Updater`'s constructor; the workspace's
`ackermann_mux` (and `zed_components`, `zed_debug`), built the day before the
2026-10-01 upgrade, then died at startup with `symbol lookup error: undefined
symbol: _ZN18diagnostic_updater7UpdaterC1E...` and the supervisor's `control`
component crash-looped. Nothing failed at build time, and no unit test runs the
binary. Found in Phase 5, only by running the full stack.

A plain rebuild is **not** enough: dpkg installs headers with their original
mtimes (months old), so make considers the old object files up to date and the
link fails again. After every `ros-jazzy-*` upgrade:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --cmake-clean-first \
  --packages-select $(colcon list -t | awk '$3=="(ros.ament_cmake)"{print $1}')
```

then scan the install space for unresolved symbols —
it must print nothing:

```bash
source install/setup.bash
find install -path '*/lib/*' \( -type f -o -type l \) | while read f; do
  file -L "$f" | grep -q ELF || continue
  ldd -r "$f" 2>&1 | grep 'undefined symbol' | grep -v '__rosidl_\|__msg__\|__srv__\|__action__' \
    | sed "s|^|$f: |"
done
```

(The message-type symbols filtered out are resolved at load time through the
generated typesupport libraries and are reported by `ldd -r` on those libraries
alone.)

The workspace is built with `--symlink-install`; keep it that way when
rebuilding single packages.

### Build through `scripts/colcon_build.sh`, never bare `colcon build`

colcon runs every python package through `python setup.py develop ...` using its
own `sys.executable` (`colcon_core/task/python/build.py:28-34,222-227`), and
setuptools >= 80 dropped `develop --uninstall/--editable/--build-directory`. A
`pip --user` upgrade left 84.2.1 in `~/.local/lib/python3.12/site-packages`,
shadowing the distro's 68.1.2, so bare `colcon build` failed for all 19 python
packages here with `error: option --uninstall not recognized` (raised from
`_undo_develop()`), and copy mode was the only way through.

`scripts/colcon_build.sh` wraps it: a `--system-site-packages` venv at
`.venv-build/` (created on first use, needs no pip — `python3.12-venv` is not
installed) plus `PYTHONNOUSERSITE=1`, so `setup.py` sees the distro setuptools
while colcon and rclpy still come from `/usr/lib/python3/dist-packages`. It also
generates `$venv/bin/colcon` (the stock `/usr/bin/colcon` has a hardcoded
`/usr/bin/python3` shebang, which would defeat the whole thing), asserts the
setuptools version before building, scrubs a `PYTHONPATH`/`AMENT_PREFIX_PATH`
inherited from some *other* sourced workspace, and appends `--symlink-install` to
`build`. Pass colcon args through it verbatim:

```bash
scripts/colcon_build.sh                                   # whole workspace
scripts/colcon_build.sh build --packages-select llm       # one package
scripts/colcon_build.sh test --packages-select llm        # tests too
```

This confines the fix to the build; setuptools 84.2.1 is still what editors, IDEs
and `pip` see. Removing `~/.local/lib/python3.12/site-packages/setuptools*` fixes
the root cause and makes the wrapper unnecessary (but changes every python tool on
the machine, so it is a deliberate choice).

**Docker:** the image for the car must build the workspace against the same apt
snapshot it runs. Never copy an `install/` built against a different set of
`ros-jazzy-*` packages into it.

## Orin Docker

### Host networking only: every build, every container

The Orin's custom kernel (5.15.185-tegra) and its `/lib/modules` come from
different builds (`CONFIG_MODVERSIONS=y`): `ipv6.ko` fails on
`__skb_flow_dissect`, `nf_tables.ko` on `__skb_get_hash`, so `bridge.ko` cannot
load, `xt_connmark` is missing, and there is no IPv6 or nftables. `dockerd`
failed at boot until `/etc/docker/daemon.json` got `"bridge": "none"`,
`"iptables": false`, `"ip6tables": false` (2026-10-07; the original is
`daemon.json.pre-5d`). Backlog M21/M22.

There is no `bridge` network, so:

- `docker build` without `--network=host` fails at its first `RUN` with
  `network bridge not found`;
- `docker run` without `--network host` starts **silently** with only `lo`
  and no DNS (a `WARNING: IPv4 forwarding is disabled` is all you get).

Always `docker build --network=host` and `docker run --network host`; in
compose, `network_mode: host` **and** `build: {network: host}`.
`docker/orin/spike/spike.sh` does this; the Phase 5d D2 helper (a
`docker_orin.sh` wrapper that is still unwritten) must too. The stack wants host
networking anyway (lidar on Ethernet, Discovery
Server on 127.0.0.1:11811, linus over Tailscale).

## Thor

### `~/.colcon/defaults.yaml` skips `f1tenth_sim` and `f1tenth_more`

Thor runs the stack, not the simulator (`ros_gz` and `gz_ros2_control` are
not installed here; the sim host is the TPad / linus), so `f1tenth_sim` is
skipped for build and test.
The `f1tenth_more` metapackage `exec_depend`s on `f1tenth_sim`, and a
dependency that is in the workspace but skipped fails the dependent's build
(`Failed to find ... f1tenth_sim/package.sh`), so it is skipped too. Nothing
depends on the metapackage. This is machine config, not repo config: the
metapackage keeps its dependency, and the sim host builds both.

```yaml
build:
  packages-skip: [f1tenth_sim, f1tenth_more]
test:
  packages-skip: [f1tenth_sim, f1tenth_more]
```
## Session bookkeeping

The full protocol is `.clinerules`, loaded via `opencode.json`'s `instructions`
array. This is the checklist every implementation session ends with:

- `llm_analytics/planner_log.md` — append a dated entry: what changed, why, the evidence, the
  commit sha. **Append only, never rewrite.**
- `llm_analytics/benchmarks.md` — only if a run or measurement happened.
- `changelog.md` — one dated line.
- `memory-bank/progress.md` — one bullet, newest first.
- `memory-bank/active-task.md` — next steps, or `Status: Idle. Awaiting new START command.`
- `memory-bank/01-index.md` — if new files or directories appeared.
- `src/f1tenth_intelligence/llm/memory.md` — if topology, params or hardcoded values changed.

Commit code first, then a bookkeeping commit that names the code sha (the
`71571f4e` pattern). `llm_analytics/planner_log.md` and `llm_analytics/benchmarks.md` are exempt from the
`progress.md` pruning rule.