# Rust ports: switches, toolchain, numbers

Moved out of the root README on 2026-12-10. Measurements and status are those of
the run of 2026-10-23/25 unless a line says otherwise; nothing here changed
since. Full detail:

- phases, gates, measurements: [platform/2026-10-23_main-jazzy-rust/report.md](../analysis/platform/2026-10-23_main-jazzy-rust/report.md)
- toolchain, versions, build internals (rclrs, ros-env, OSQP offline): [platform/2026-10-18_rust-ports-parity/setup.md](../analysis/platform/2026-10-18_rust-ports-parity/setup.md)

## What the ports are

Five packages in `src/rust` (build type `ament_cargo`). Each one replaces one hot
path of the Python stack and is selected per launch with a switch. **Every switch
defaults to the Python implementation**: with no switch set, the stack runs no
Rust code at all, and no Python package declares a dependency on a Rust one
(see the comments in `mpc_controller`, `f1tenth_perception` and
`f1tenth_control`'s `package.xml`).

| Package | What it does | Switch |
|---|---|---|
| `f1tenth_mpc_core` | `mpc_corr`'s corridor geometry and RTI solver core (OSQP C 1.0 linked in). A ROS-free C-ABI library that `mpc_controller` loads with ctypes | `corridor_impl`, `mpc_solver_impl` |
| `f1tenth_wall_tracker_core` | The multi-wall tracker and per-cycle wall fusion of `lidar_front_wall_node`, a ROS-free C-ABI library | `wall_tracker_impl` |
| `f1tenth_hard_stop_rs` | `hard_stop_node` in Rust (rclrs): same topics, parameters and decisions | `hard_stop_impl` |
| `f1tenth_costmap_boundary_rs` | `costmap_boundary_node` in Rust (rclrs) | `costmap_boundary_impl` (top-level launch: `impl`) |
| `f1tenth_proximity_guard` | The front check of `IsProximityTooClose` as its own node (rclrs) | `proximity_guard` (top-level launch: `guard`) |

## Status (2026-10-25)

| Step | State |
|---|---|
| Rust ports R0-R4, R6 | Done and gated on linus: bit-identical to Python on x86, every test gives the same result with either implementation ([report](../analysis/platform/2026-10-23_main-jazzy-rust/report.md)) |
| R5, depth ingest | Not finished, parked on branch `r5-depth-ingest-wip` |
| Rust on aarch64 | Corridor and hard stop bit-exact; MPC and wall tracker within about 1e-6, because numpy's aarch64 kernels differ from x86. Tolerance analysis and bag replays on the Orin are open, so every switch stays `py` on the car |

## Switching a port on

A switch whose library or binary is missing refuses to start; it never falls
back to Python silently.

```bash
ros2 launch f1tenth_bringup supervisor_bringup.launch.py \
    corridor_impl:=rust mpc_solver_impl:=rust wall_tracker_impl:=rust \
    hard_stop_impl:=rust impl:=rust guard:=shadow
```

On the two top-level launch files (`supervisor_bringup.launch.py`,
`stack_bringup.launch.py`) the costmap boundary switch is called `impl` and the
proximity guard `guard`; they forward them to `costmap.launch.py`
(`costmap_boundary_impl`) and `behavior_bringup.launch.py` (`proximity_guard`).
The README before 2026-12-10 passed `costmap_boundary_impl:=rust
proximity_guard:=shadow` to `supervisor_bringup.launch.py`, which declares
neither, so those two had no effect there (`--show-args` lists the real names).

| Switch (top-level name) | Values | Measured (Python -> Rust) |
|---|---|---|
| `mpc_solver_impl` | `py`, `rust` | MPC solve p95 10.4 -> 2.0 ms on linus, 24.4 -> 4.2 ms on the Orin |
| `corridor_impl` | `py`, `rust` | Bit-identical for every finite input |
| `wall_tracker_impl` | `py`, `rust` | Tracker p95 12.8 -> 4.5 ms on the worst bag |
| `costmap_boundary_impl` (`impl`) | `py`, `rust` | Tick p50 4.95 ms -> 92 µs |
| `hard_stop_impl` | `py`, `rust` | 1.13 M replayed operations, 0 differences; same trigger and release live |
| `proximity_guard` (`guard`) | `off`, `shadow`, `active` | 0.61 -> 0.25 ms CPU per scan |

Defaults flip to `rust` only in separate commits, after evidence from the car.
The rclrs nodes end on SIGINT with exit -2, which launch logs as "process has
died": harmless.

In the Isaac sim, `scripts/sim/sim_isaac.sh` exposes two of them as
`guard:=off|shadow|active` and `impl:=py|rust` (see its `--help`). On the car,
`scripts/orin/stack_live.sh --rust <list|all>` sets the `*_impl` switches
([orin_container.md](orin_container.md)).

## Toolchain

User space, no sudo:

```bash
curl https://sh.rustup.rs -sSf | sh -s -- -y
pip install --user --break-system-packages colcon-cargo colcon-ros-cargo
cargo install --locked cargo-ament-build --version 0.1.11
dpkg -l ros-jazzy-rosidl-generator-rs      # must be 0.5.0 (ROS snapshot 2026-09-11)
```

| Component | Version |
|---|---|
| rustc / cargo | 1.99.1 stable on linus (rustup) |
| rclrs | `=0.8.0` (pinned exactly) |
| ros-env | `=0.3.0` (pinned exactly) |
| rosidl_generator_rs | 0.5.0, apt `ros-jazzy-rosidl-generator-rs` from the 2026-09-11 snapshot |
| colcon-cargo / colcon-ros-cargo | 0.2.0 / 0.2.0, pip `--user` (not pipx: colcon must see them in its own interpreter) |
| cargo-ament-build | 0.1.11 |
| osqp-sys (`f1tenth_mpc_core`) | `=1.0.1` (OSQP C 1.0.0), QDLDL v0.1.8 vendored in `src/rust/third_party` |

The rclrs nodes pin `rclrs =0.8.0`, which needs exactly generator 0.5.0.

Before any build that includes the Rust packages, in the same shell:

```bash
source /opt/ros/jazzy/setup.bash
source src/rust/build_env.sh      # OSQP's QDLDL from third_party: no network needed
```

`build_env.sh` prints `rustc not found on PATH` and returns 1 if the toolchain
is missing.

- **Never run two colcon builds of the Rust packages at once**: both rewrite
  `.cargo/config.toml` in the workspace root.
- A first build of an rclrs package takes about 2 minutes: ros-env compiles
  every message package on `AMENT_PREFIX_PATH`.
- Building one Rust package alone: `--packages-select <pkg> --packages-ignore $(cat output/jazzy_port/linus_skip.txt)`.
- Without a Rust toolchain, leave the five packages out of the build
  (`--packages-ignore` them too). The default stack (every switch `py`) does not
  need them.

## Gates

From `src/rust`, after a colcon build (so the workspace's `f1tenth_messages` is
on `AMENT_PREFIX_PATH` for ros-env):

```bash
cargo fmt --all --check
cargo clippy --workspace --all-targets -- -D warnings
cargo test --workspace
```

`tools/rust_parity/<component>/` replays recorded inputs through both
implementations and compares every output; run it again on a new machine or
architecture before trusting a switch there.
