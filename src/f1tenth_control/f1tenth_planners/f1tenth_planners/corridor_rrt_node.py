"""corridor_rrt: mpc_corr's corridor, with RRT* in the MPC's place.

planner_controller_mode 'corridor_rrt'. The corridor is built with the same
geometry module mpc_corr uses (f1tenth_params.corridor_geometry), from the car
to the move's target, every replan:

* a target with an end heading (goal_distance's line end, a turn's synthetic
  pose, a drive move's rolling point): corridor_curves_to_pose(), the
  boundary-value corridor that ends on the pose;
* a target without one (goal_pose, the object's standoff point): the same,
  ending on the car-to-target bearing.

Half-widths are mpc_corr's: corr_half_width_start_m at the car, times
CORRIDOR_WIDTH_RATIO at the far end. The RRT* (rrt.py) then samples inside
that corridor, keeps the car (inflated by car_radius + obstacle_safety_margin_m)
clear of the live obstacle circles and the LiDAR wall tracks, and returns a
shortcut path that pure pursuit tracks. Where mpc_corr bends a soft reference
around an obstacle with a cost, this plans an explicit detour inside the same
corridor; where the corridor is blocked from wall to wall, no path exists and
the car stops and replans until one does.

A ROLLING target (a drive move's point rrt_corridor_length_drive_m ahead) is
the exception: when RRT* cannot reach it, the goal retreats to the furthest
point the car can reach along the corridor's centreline and the car drives
there. That point is the planner's own invention, so a wall closer than the
horizon is no reason to stop -- without the retreat a wall_turn parked the car
~2.45 m from the wall, short of its 1.65 m trigger, and never turned (campaign3,
2026-11-24). rrt_target_retreat (default false) extends the same retreat to
terminal targets, whose own point never moves, so refusing to plan into them
stays the default. See the parameter's description in stack_params.yaml.
"""

import math

from f1tenth_description.vehicle_frames import base_front_x
from f1tenth_params.corridor_geometry import corridor_curves_to_pose, CORRIDOR_WIDTH_RATIO
from f1tenth_params.param_defaults import get_value
from f1tenth_planners.base_node import PlannerControllerNode, relaxed_obstacles, run_node
from f1tenth_planners.geometry import corridor_polygon, Obstacles, PreparedPolygon
from f1tenth_planners.moves import PlanTarget
from f1tenth_planners.rrt import corridor_sampler, rrt_star, RRTConfig
import numpy as np
from visualization_msgs.msg import Marker

#: Points this close to the car or to the target count as inside the
#: corridor: its start edge passes through the car and its end edge through
#: the target, and a polygon test calls a point on an edge ambiguous.
_END_SLACK_M = 0.3
#: Spacing [m] of the containment samples along an edge.
_EDGE_SAMPLE_M = 0.1
#: Below this distance to the target no corridor is built: a straight leg.
_MIN_CORRIDOR_M = 0.35
#: Corridor samples (mpc_corr uses 120 for drawing; 60 is plenty to sample in).
_CORRIDOR_SAMPLES = 60


def build_corridor(pose, target: PlanTarget, half_width_start: float, r_min: float):
    """Build the corridor (corridor_geometry keys) from the car to ``target``, or None."""
    x, y, yaw = pose
    dist = math.hypot(target.x - x, target.y - y)
    if dist < _MIN_CORRIDOR_M:
        return None
    psi_end = target.yaw if target.yaw is not None else math.atan2(target.y - y, target.x - x)
    return corridor_curves_to_pose(
        x, y, yaw, target.x, target.y, psi_end, _CORRIDOR_SAMPLES,
        w0=half_width_start, w1=half_width_start * CORRIDOR_WIDTH_RATIO, r_min=r_min)


def plan_in_corridor(pose, target: PlanTarget, obstacles: Obstacles, corridor,
                     config: RRTConfig, goal=None):
    """RRT* from the car to the target inside ``corridor``; returns (RRTResult, polygon).

    ``goal`` overrides the point to reach (rrt_target_retreat). The corridor
    stays the one built to ``target``: only the goal inside it moves, so the
    geometry mpc_corr and corridor_rrt share is not rebuilt for a retry.
    """
    start = np.array(pose[:2], dtype=float)
    goal = (np.array([target.x, target.y], dtype=float) if goal is None
            else np.asarray(goal, dtype=float))
    relaxed = relaxed_obstacles(obstacles, [start, goal])
    polygon = corridor_polygon(corridor)
    prepared = PreparedPolygon(polygon)

    def inside(xs, ys):
        xs = np.atleast_1d(xs)
        ys = np.atleast_1d(ys)
        near_ends = ((np.hypot(xs - start[0], ys - start[1]) <= _END_SLACK_M)
                     | (np.hypot(xs - goal[0], ys - goal[1]) <= _END_SLACK_M))
        return near_ends | prepared.contains(xs, ys)

    def point_free(px, py):
        return bool(inside(px, py)[0]) and relaxed.point_free(px, py)

    def segment_free(a, b):
        length = math.hypot(b[0] - a[0], b[1] - a[1])
        k = max(int(math.ceil(length / _EDGE_SAMPLE_M)), 1)
        t = np.linspace(0.0, 1.0, k + 1)[1:]
        if not np.all(inside(a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))):
            return False
        return relaxed.segment_free(a, b)

    result = rrt_star(start, pose[2], goal, corridor_sampler(corridor), point_free,
                      segment_free, config)
    return result, polygon


def retreat_goal(corridor, obstacles: Obstacles, pose, min_distance: float,
                 lead: float = 0.0):
    """Return the furthest point reachable along the centreline, or None (the retreat).

    Walks the centreline FROM THE CAR outwards and stops at the first sample
    that is blocked, or that the step from the previous sample is blocked to.
    Walking outwards, not back from the far end, is what keeps the goal on the
    car's side of a wall: a rolling target that has passed THROUGH a wall is
    free again behind it (a wall track is a segment with a clearance, not a
    solid), and a walk from the far end returned that point, which RRT* cannot
    reach either (a car 2.0 m from the wall never moved). The goal is then
    pulled back ``lead`` metres along the centreline: the clearance is checked
    at base_link, and the bumper is base_front_x ahead of it, so without the
    lead a drive straight at a wall would park its bumper on the wall. The
    centreline is inside the corridor by construction, so no polygon test is
    needed. Returns None when the goal is nearer than ``min_distance``: there
    is no useful goal left to drive to.
    """
    start = np.array(pose[:2], dtype=float)
    relaxed = relaxed_obstacles(obstacles, [start])
    xc = np.asarray(corridor['xc'], dtype=float)
    yc = np.asarray(corridor['yc'], dtype=float)
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(xc), np.diff(yc)))])
    last = 0
    for i in range(1, len(xc)):
        cur = (float(xc[i]), float(yc[i]))
        if not (relaxed.point_free(*cur)
                and relaxed.segment_free((float(xc[i - 1]), float(yc[i - 1])), cur)):
            break
        last = i
    if last < len(xc) - 1:  # blocked: keep the bumper clear of the block too
        last = int(np.searchsorted(s, s[last] - max(lead, 0.0), side='right')) - 1
    if last <= 0:
        return None
    goal = np.array([xc[last], yc[last]], dtype=float)
    if math.hypot(goal[0] - start[0], goal[1] - start[1]) < min_distance:
        return None
    return goal


class CorridorRrtNode(PlannerControllerNode):
    """The corridor_rrt planner-controller node."""

    def __init__(self, **node_kwargs):
        super().__init__('corridor_rrt', **node_kwargs)

        def p(name, key=None):
            return self.declare_parameter(name, get_value(key or name)).value

        seed = int(p('rrt_seed'))
        self.rrt_config = RRTConfig(
            max_iterations=int(p('rrt_max_iterations')),
            time_budget_s=float(p('rrt_time_budget_s')),
            step=float(p('rrt_step_m')),
            goal_bias=float(p('rrt_goal_bias')),
            rewire_radius=float(p('rrt_rewire_radius_m')),
            root_cone=math.radians(float(p('rrt_root_cone_deg'))),
            seed=None if seed < 0 else seed)
        self.half_width_start = float(p('corr_half_width_start_m'))
        self.drive_length = float(p('rrt_corridor_length_drive_m'))
        # Terminal targets only: a rolling (drive) target always retreats.
        self.target_retreat = bool(p('rrt_target_retreat'))
        # Half the shortest corridor: below this the retreated goal is so close
        # that pure pursuit has nothing to track, so stopping is the honest answer.
        self.retreat_min = 0.5 * float(p('rrt_corridor_length_min_m'))
        self.bumper_lead = float(base_front_x())
        self.corridor = None
        self.polygon = None
        self.last_result = None
        self.get_logger().info(
            f'corridor_rrt | corridor half-width {self.half_width_start:.2f} -> '
            f'{self.half_width_start * CORRIDOR_WIDTH_RATIO:.2f} m, RRT* step '
            f'{self.rrt_config.step:.2f} m, budget {self.rrt_config.time_budget_s * 1e3:.0f} ms')

    def drive_horizon(self) -> float:
        """Return an open-ended drive's corridor length (rrt_corridor_length_drive_m)."""
        return self.drive_length

    def plan(self, pose, target, obstacles):
        """Corridor from the car to the target, then RRT* inside it."""
        corridor = build_corridor(pose, target, self.half_width_start, self.r_min)
        if corridor is None:
            self.corridor, self.polygon, self.last_result = None, None, None
            return np.array([pose[:2], [target.x, target.y]], dtype=float)
        result, polygon = plan_in_corridor(pose, target, obstacles, corridor, self.rrt_config)
        self.corridor, self.polygon, self.last_result = corridor, polygon, result
        if not result.solved and (self.target_retreat or not target.terminal):
            retreat = retreat_goal(corridor, obstacles, pose, self.retreat_min,
                                   lead=self.bumper_lead)
            if retreat is not None:
                retried, polygon = plan_in_corridor(pose, target, obstacles, corridor,
                                                    self.rrt_config, goal=retreat)
                if retried.solved:
                    self.polygon, self.last_result = polygon, retried
                    self.get_logger().info(
                        'RRT* | target retreated to '
                        f'{math.hypot(retreat[0] - pose[0], retreat[1] - pose[1]):.2f} m '
                        f'(corridor end blocked): path {retried.cost:.2f} m, '
                        f'{retried.iterations} iterations', throttle_duration_sec=0.5)
                    return retried.path
        if not result.solved:
            self.get_logger().warn(
                f'RRT* | no path in the corridor after {result.iterations} iterations, '
                f'{len(result.nodes)} nodes', throttle_duration_sec=1.0)
            return None
        self.get_logger().info(
            f'RRT* | {"direct" if result.direct else "tree"} path {result.cost:.2f} m, '
            f'{len(result.path)} vertices, {result.iterations} iterations, '
            f'corridor {corridor["length"]:.2f} m', throttle_duration_sec=0.5)
        return result.path

    def extra_markers(self, stamp):
        """Corridor walls, centreline and the RRT* tree."""
        out = []
        c = self.corridor
        if c is not None:
            out.append(self.line_marker(1, 'corridor_left', np.column_stack([c['xL'], c['yL']]),
                                        stamp, (0.2, 0.5, 1.0, 0.9), 0.03))
            out.append(self.line_marker(2, 'corridor_right', np.column_stack([c['xR'], c['yR']]),
                                        stamp, (0.2, 0.5, 1.0, 0.9), 0.03))
            out.append(self.line_marker(3, 'corridor_centre', np.column_stack([c['xc'], c['yc']]),
                                        stamp, (0.6, 0.6, 0.6, 0.6), 0.015))
        r = self.last_result
        if r is not None and not r.direct:
            edges = r.tree_edges()[:800]
            pts = edges.reshape(-1, 2)
            out.append(self.line_marker(4, 'rrt_tree', pts, stamp, (1.0, 0.6, 0.1, 0.35),
                                        0.01, kind=Marker.LINE_LIST))
        return out


def main(args=None):
    """Spin corridor_rrt."""
    run_node(CorridorRrtNode, args)
