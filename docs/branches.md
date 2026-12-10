# Branches

State of `origin` on 2026-12-10 (after `git fetch --prune`). Description only:
nothing was deleted or merged for this page. "Ahead / behind" count commits
against `origin/main` (401004a1).

## Use these

| Branch | What it is |
|---|---|
| **`main`** | The development line: ROS 2 Jazzy, Ubuntu 24.04, the Rust ports behind switches, the car's Docker image. Since 2026-11-18 it also contains the car's line (`orin/mpc-dodge-car`, merged in). Branch new work from here. |
| **`campaign-final`** | **Frozen.** The ROS 2 Humble code the first test campaign ran on (tip `c5a64177`, 2026-10-28). Never commit to it, merge into it or rebase it. |

Every other branch is **work in progress: do not use it** unless its owner
points you to it. The list below says what each one holds, so that you can
recognise it.

## Work in progress (do not use)

| Branch | Last commit | Ahead / behind main | What it holds |
|---|---|---|---|
| `campaign3-rrt` | 2026-11-24 | +21 / -0 | main plus `stack_info_node` (`/viz/stack_info` for Foxglove), new missions, `mpc_avoidance_mode`, the launch profiles `test_orin_mpc` / `test_orin_p2p`. Fast-forward onto main is possible (main has nothing it lacks). |
| `hil-office-batch` | 2026-11-23 | +31 / -1 | Unattended HIL batches in the Isaac `office` world (`hil_office_batch`), drift probe, door missions. |
| `work/office-feasible-tests` | 2026-11-23 | +1 / -1 | The feasible start poses of the `office` world, recovered from the work machine. |
| `LLM_analytics` | 2026-12-01 | +167 / -536 | LLM analytics tooling, thesis benchmark log, a 50-command sweep. Based on the old `jazzy` line, not on main. |
| `planner-modes` | 2026-11-18 | +31 / -172 | Where `f1tenth_planners` and `planner_controller_mode` were written; the modes are in main, `scripts/sim/planner_compare` is not (18 patches not in main). |
| `hil-isaac` | 2026-11-18 | +16 / -172 | HIL link workstation <-> Orin container, the Isaac worlds in the repo, freespace doors. |
| `hil-hydra-integration` | 2026-11-18 | +28 / -172 | `hil-isaac` plus Hydra (scene graphs) as pinned submodules. |
| `hydra-hil` | 2026-11-18 | +22 / -172 | Hydra steps 5-8: cost analyzer, scene-graph logging, keyboard teleop in Isaac. |
| `perf/baseline` | 2026-11-18 | +31 / -172 | Performance baseline: micro-benchmarks, whole-stack replay against a bag. |
| `jazzy-doors` | 2026-11-18 | +14 / -172 | Freespace door detection from the scan. |
| `jazzy-doors-llm` | 2026-11-18 | +19 / -172 | `jazzy-doors` plus the LLM planning a door (mission schema 6.1). |
| `doors-enter` | 2026-11-18 | +15 / -273 | The `enter_door` goal (schema 6.0), semantic doors on by default. |
| `mpc-centerline-target` | 2026-11-17 | +3 / -77 | MPC target on the centerline, obstacles moved into the solver, closed-loop tests. |
| `orin-perf-mode` | 2026-11-18 | +2 / -241 | `f1tenth-perf.service`: MAXN + `jetson_clocks` while the stack runs. |
| `r5-depth-ingest-wip` | 2026-11-18 | +2 / -171 | Rust port R5 (depth ingest), unbuilt and untested. |
| `stack-campaign-final-2026-10-22` | 2026-11-03 | +12 / -273 | Snapshot of the campaign-final stack of 2026-10-22, plus analysis_v2 sources. |
| `jazzy` | 2026-11-18 | +167 / -536 | The old Jazzy port line (before main became Jazzy). |

Branches of the local clones (worktrees, archived branches, the `archive/*`
tags) are inventoried in [docs/analysis/_branches.md](analysis/_branches.md)
(2026-11-18).

## History of the lines

Until 2026-11-18 there were three lines, each containing the one above it:

| Branch (then) | ROS 2 | What it held |
|---|---|---|
| `main` | Humble, Ubuntu 22.04 | The consolidated stack: `campaign-final` plus the LLM2 parameter node, the YOLO GPU pipeline, the comms link and the fixes made on the car (car-sync). |
| `main-jazzy` | Jazzy, Ubuntu 24.04 | `main` ported to Jazzy, plus the Isaac Sim mode. |
| `main-jazzy-rust` | Jazzy, Ubuntu 24.04 | `main-jazzy` plus Rust ports of the hot paths (every switch defaults to Python) and the Docker image for the car. |

`main` was merged into `main-jazzy`, and `main-jazzy` into `main-jazzy-rust`.
`main-jazzy` and `main-jazzy-rust` no longer exist on `origin`: today's `main` is
the Jazzy + Rust line.

What the Jazzy line changed with respect to the Humble `main`:

| Area | Humble | Jazzy (today's `main`) |
|---|---|---|
| ZED wrapper | humble-v4.2.5 | v5.4.1, topic remaps for v5 |
| VESC serial library | `transport_drivers` submodule | `serial_driver` from apt |
| DDS | Discovery Server | Discovery Server, and every participant loads `f1tenth_bringup/config/fastdds_profile.xml` (5 s lease). Hand-started processes get it from `scripts/env/jazzy.sh` |
| Simulation | `f1tenth_sim` (Gazebo Fortress), separate bringup | `supervisor_bringup.launch.py sim:=isaac` against Isaac Sim. `f1tenth_sim` has a `COLCON_IGNORE` (Gazebo Harmonic port deferred) |
| Defaults | - | `detection_3d` and `obstacle_projector` read TF from `/tf_static` only; `swept_clearance` starts only on demand (`enable_swept_clearance: false`) |
| Static checks | Python 3.10 (the car) | Python 3.12 |
| Car tooling | - | `f1tenth_ctl` profiles for the container and the Isaac sim; the car's Docker image |
| Rust | - | Five Rust packages behind launch switches, all defaulting to Python |

## Archive: the inventory of 2026-10-14

Kept as it was written. Most branches it names no longer exist on `origin`
(merged, archived as `archive/*` tags, or deleted); `main`, `campaign-final`
and `jazzy` do, with the roles described above.

State as of 2026-10-14 (after `git fetch --prune`). It lists every branch on
`origin` and on this machine (linus), what each one is for, and what should
happen to it during the cleanup. Nothing has been deleted yet: the
**Cleanup** column is a proposal.

### How they relate

Every branch starts at `main` (`e47e646`, 2026-09-30, ROS 2 Humble).
`test-logging` adds a single commit to it, `573f313` ("m01 with obstacle
done"). That commit is the common base of all the campaign work.

```
main e47e646  (Humble)            = llm = scene-graph = sick
 └─ test-logging 573f313          (M01 campaign data)
     ├─ campaign-final            Humble, campaign rebuilt cleanly on 573f313  ← current car work
     ├─ campaign-dirty-evidence   573f313 + the car's dirty stack_params.yaml
     ├─ refactor/mpc-corridor-split   1d00853 + 3 unmerged mpc_controller commits
     ├─ test-campaign             M02 campaign fixes (Part A), Humble
     │   └─ orin-snapshot-20261013    Orin working tree + orin_check_report.md
     └─ jazzy                     ROS 2 Jazzy port, test-campaign merged in (6af1ddf)
         └─ snapshot/pre-campaign-final-20261012   jazzy 49de45d + 1 snapshot commit
```

### Summary

| Branch | Tip (origin) | Last commit | Ahead of main | What it is | Cleanup |
|---|---|---|---|---|---|
| `main` | `e47e646` | 2026-09-30 | – | Humble baseline, last merged state | **Keep.** It is stale; campaign-final should land here |
| `campaign-final` | `3ffe245` | 2026-10-13 | 25 | Campaign rebuilt on 573f313 (Parts B–F, calibration, measured sensor frames, scene labels). What the Orin builds | **Keep.** Active |
| `jazzy` | `3dbe37f` | 2026-10-13 | 160 | ROS 2 Jazzy port (Ubuntu 24.04, sim, Thor and Orin Jazzy docker) | **Keep.** Active, long-lived |
| `orin-snapshot-20261013` | `8c9e29b` | 2026-10-13 | 32 | The Orin's working tree on 2026-10-13 plus `output/orin_check_report.md` | Keep until the report has been copied onto campaign-final, then delete |
| `test-campaign` | `349c881` | 2026-10-12 | 29 | M02 campaign fixes (Part A, review items, B8). Superseded by campaign-final and merged into jazzy | Delete (after the `_tc` worktree goes) |
| `test-logging` | `573f313` | 2026-09-30 | 1 | M01 campaign data. The base of all campaign work | Merge into main (fast-forward), then delete |
| `snapshot/pre-campaign-final-20261012` | `8f345dd` | 2026-10-12 | 153 | Safety snapshot of jazzy's dirty tree taken before campaign-final started | Keep as a **tag**, delete the branch |
| `campaign-dirty-evidence` | `7e5910e` | 2026-10-12 | 2 | Evidence: `stack_params.yaml` as it was on the car during P004-R012..R019 | Keep as a **tag**, delete the branch |
| `refactor/mpc-corridor-split` | `a3ea50d` | 2026-10-09 | 5 | mpc_controller refactor: corridor moved into its own module, `andre_mpc_node` dropped, golden-replay test | **Decide.** 3 commits that are not on any other branch |
| `llm` | `e47e646` | 2026-09-30 | 0 | Old feature branch, identical to main | Delete from origin |
| `scene-graph` | `e47e646` | 2026-09-30 | 0 | Old feature branch, identical to main | Delete from origin |
| `sick` | `e47e646` | 2026-09-30 | 0 | Old feature branch, identical to main | Delete from origin |
| `sync/m02-into-jazzy` (local only) | `49de45d` | 2026-10-12 | – | Temporary branch for merging M02 into jazzy (`_sync` worktree) | Delete with its worktree. Its work is in jazzy |

### Each branch

#### `main`
The Humble workspace for the physical car, as described in the README. It
has not moved since 2026-09-30 and every other branch is ahead of it. There
is no local `main` on linus. **Purpose:** the last stable integration point.
**Open point:** once the campaign finishes, fast-forward or merge
`campaign-final` into it so main reflects what actually drives the car.

#### `campaign-final`
The campaign done again cleanly on top of `573f313`, without the
`test-campaign` history:
- Part D: trapezoid corridor;
- Part B: record from LOADED with a 15 s pre-roll;
- Part E: `base_front` frame;
- Part C: debug image and MP4 renderer;
- Part F: MPC step 0.2 s, N = 20.

On 2026-10-13 the Orin added:
- the campaign calibration, LLM wall-guard default and bring-up;
- measured sensor positions (wheelbase 0.305) and the beside-the-car clearance fix;
- the ZED 2i launch;
- scene labelling and the virtual wall.

**Used for:** what the Orin (Humble) builds and drives. The rule is to push
after every part and never force-push.
**Note:** local `campaign-final` is 16 commits behind origin. Pull before
working on it.

#### `jazzy`
The ROS 2 Jazzy port: `output/jazzy_migration_analysis.md`, gz sim
(`test_room_6x6`, camera pan), and the Phase 5D Orin Jazzy docker and Thor
images. On 2026-10-12, `test-campaign` was merged in (`6af1ddf`) so the
M02 fixes run in sim. On 2026-10-12/13 it gained a test-parity run with
campaign-final's ideas (corridor funnel, `base_front`, camera pan off).
**Used for:** sim on linus and the Jazzy targets.
**Note:** local `jazzy` is 8 commits behind origin. Parts of campaign-final
now exist on both branches as separate implementations, so expect
conflicts when they are reconciled.

#### `orin-snapshot-20261013`
The Orin's working tree on `test-campaign 6ebbc8a`, committed on 2026-10-13,
plus `output/orin_check_report.md`. The report contains:
- rosbag2 0.15.16, which confirms Part B works as written;
- measured geometry;
- a CONDITIONAL GO, pending the LiDAR checks.

**Used for:** delivering the Orin report. That report was the input Part B
was waiting for.

#### `test-campaign`
The M02 campaign fixes on Humble: the Part A fixes A1–A5, review items 1–7,
B8, and the backlog B9/B10. It is the "wrong base" that `campaign-final`
deliberately does not build on. All of its commits are already in `jazzy`.
The last one, `349c881`, went in as `da79f37` (same subject, adapted
patch). Its worktree is `~/dev_ws/f1tenth_more_tc`.
**Used for:** nothing new. It is history.

#### `test-logging`
`main` plus `573f313` (the M01 campaign data). Every campaign branch
contains it. Once it is merged into main, the branch is redundant.

#### `snapshot/pre-campaign-final-20261012`
`jazzy 49de45d` plus one commit that captured the dirty tree on linus
(25 files, sim and controller edits) before the campaign-final work
started. It has no successors. It exists only so that work can be
recovered. A tag is the right container for that.

#### `campaign-dirty-evidence`
`573f313` plus `7e5910e`. It records the `stack_params.yaml` that was
actually on the car during P004-R012..R019. That file is evidence for the
run analysis; see `params-snapshot-not-launch-proof` in memory for why it
matters. It has no successors, so it should be a tag.

#### `refactor/mpc-corridor-split`
Based on `1d00853` ("7/10 tests"). It adds three commits that exist on no
other branch:
- `1e23f6a`: map→odom age guard, golden-replay of the control loop;
- `ddd0235`: drops `andre_mpc_node`;
- `a3ea50d`: splits the corridor out of `MPC_corr`.

campaign-final and jazzy have both reworked `mpc_corr` since then, so
rebasing it will not be trivial. **Decision needed:** port it onto
campaign-final or jazzy, or archive it as a tag and drop it.

#### `llm`, `scene-graph`, `sick`
Old feature branches. All three point at exactly `main` and contain
nothing of their own, so they are safe to delete.

### Worktrees on linus

| Path | Checkout | State | Cleanup |
|---|---|---|---|
| `~/dev_ws/f1tenth_more` | `jazzy` | Submodules out of sync with the branch | Main checkout |
| `~/dev_ws/f1tenth_more_tc` | `test-campaign` | clean, has build/install | Remove with `test-campaign` |
| `~/dev_ws/f1tenth_more_sync` | `sync/m02-into-jazzy` | Uninitialised submodules only, has build/install | Remove |
| `~/dev_ws/f1tenth_more_base` | detached `5c82958` (jazzy, 2026-10-12) | Uninitialised submodules only, has build/install | Remove; it looks like a scratch baseline build |

### Proposed cleanup order

1. Copy `output/orin_check_report.md` onto `campaign-final`, if it should
   live there.
2. Turn `snapshot/pre-campaign-final-20261012` and
   `campaign-dirty-evidence` into tags and push the tags. Then delete the
   branches locally and on origin.
3. Delete `llm`, `scene-graph` and `sick` on origin.
4. Remove the `_tc`, `_sync` and `_base` worktrees. Then delete
   `test-campaign` and `sync/m02-into-jazzy`.
5. Fast-forward `main` to `test-logging` (or later to `campaign-final`).
   Then delete `test-logging`.
6. Decide on `refactor/mpc-corridor-split`.
7. Delete `orin-snapshot-20261013` once step 1 is done.

The branches left are `main`, `campaign-final` and `jazzy`.
