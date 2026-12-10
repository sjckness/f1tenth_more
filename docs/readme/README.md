# Assets of the root README

What the root [README.md](../../README.md) shows and where each piece comes
from. Every image is either a render made for the README (the command is
below) or a copy of a figure that already exists in `docs/analysis/`
(copied and resized; the original stays where it is).

## Images (`img/`)

| File | What | Source |
|---|---|---|
| `cover.jpg` | The cover: the simulated car in Isaac Sim, darkened room, title | Isaac Sim spectator render, 2026-12-10, composed by [make_cover.py](make_cover.py) (the render command is in its docstring) |
| `isaac_base_room.jpg` | The `base_room` scene, `campaign` layout (car, plant, person) | Isaac Sim spectator render, 2026-12-10: `scripts/sim/sim_isaac.sh isaac --scene base_room --set scene.spectator.enabled=true --set "scene.spectator.eye=[-0.6, -0.4, 4.6]" --set "scene.spectator.target=[3.3, 3.2, 0.0]" --set scene.spectator.focal_mm=14 --set scene.lighting.shadows=true`, resized to 1280 x 720 |
| `hero_isaac_dodge.png` | Six frames of the dodge run D03 | [mpc-control/2026-11-18_mpc-dodge](../analysis/mpc-control/2026-11-18_mpc-dodge/report.md), `figures/screen_dodge_D03_baseline.jpg` |
| `mpc_predicted_obstacle.png` | Static vs predicted-obstacle MPC on the crossing rig | [mpc-control/2026-11-18_mpc-dodge](../analysis/mpc-control/2026-11-18_mpc-dodge/report.md), `figures/rig_attraversamento.png` |
| `car_runs_topview_m04.png` | Ten real runs of mission M04, from above | [field-tests/2026-10-08_first-test-campaign-analysis](../analysis/field-tests/2026-10-08_first-test-campaign-analysis/report.md), `figures/overview_map_M04_person.png` |
| `app_cockpit_ready.png`, `app_mission_running.png` | The phone app against the gateway's `--mock` car | [hardware-comms/2026-10-20_pwa-lab-control](../analysis/hardware-comms/2026-10-20_pwa-lab-control/report.md), `figures/pwa_screens/app_02_cockpit_ready.png` and `app_06_missione_in_corso.png` |

The spectator camera is off by default; `scene.spectator.*` in
`$ISAAC_WS/config/scenes/base_room.yaml` documents its keys. Frames go to
`$ISAAC_WS/output/spectator/` (or `out_dir`), one every `period_s` of sim time.

Images stay under 300 KB.

## Foxglove layout

[foxglove_layout.json](foxglove_layout.json) is written by hand from the real
topics (the bridge whitelist `foxglove_topic_whitelist` in `stack_params.yaml`,
the relays in `src/f1tenth_bringup/config/viz_relays.yaml`), not exported from
Foxglove, and has not been imported into Foxglove yet. If a panel stays empty
or Foxglove refuses the file, export a working layout and replace it.

Two gaps, both in the bridge whitelist (a code change, outside the README work):

- The MPC's predicted horizon does not reach the bridge as a path: it is in
  `/mpc/solver_status` (`MpcSolverStatus`, not whitelisted) and in
  `/mpc/status` (JSON). The layout shows only the corridor
  (`/viz/mpc/corridor_markers`).
- `/planner/path`, `/planner/markers` and `/planner/status`
  (`f1tenth_planners`) are not whitelisted, so with
  `planner_controller_mode:=corridor_rrt` or `p2p_geometric` they do not show
  in Foxglove. `foxglove_raw_debug:=true` would open them, but only
  `foxglove_bridge.launch.py` declares it: `supervisor_bringup.launch.py` does
  not, and the supervisor forwards to its components only the arguments of
  `components.yaml`.

## Outputs not captured

Every output block in the README is real. These steps have none, and the
README says so where they appear:

- Path A, `rosdep install`: needs sudo on a clean machine (`rosdep check` of
  2026-12-10 on linus lists 6 missing apt packages, see
  [docs/setup/lab_machines.md](../setup/lab_machines.md)).
- Path C, `scripts/orin/preflight.sh`, `container_up.sh`, `stack_live.sh`,
  `stack_stop.sh`, `container_down.sh`: need the car.

## Test baseline

[test_failing_ids_2026-12-10.txt](test_failing_ids_2026-12-10.txt): the tests
that fail on `main` on 2026-12-10 (`colcon test` on a fresh clone, linus: 7
errors, 83 failures, 121 skipped ids), the baseline for
`tools/r3_failing_ids.py` in Path A.
