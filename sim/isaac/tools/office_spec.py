#!/usr/bin/env python3
"""Mission feasibility on a LAYOUT SPEC (layout.yaml), before any world exists.

    sim/isaac/tools/office_missions.py --spec LAYOUT.yaml --missions MISSIONS.yaml --json DIR

office_missions.py answers "can this world run this mission?" from the SDF of a world that is
already built. This module answers it from the spec the world WILL be generated from, so layout
and prompts are designed together. It reuses that tool's Grid (rays, swept strips, height-aware
sight lines) and its doorway finder, and adds what the 2026-11-13 version did not model:

* the CURRENT stack's numbers (object gaps 0.6 / 1.1 m, no door sector on `main`);
* `turn` as it really works: a wall_turn commits only when a wall is ahead and close enough, so
  "turn left" in front of an opening keeps driving (wall_turn_distance.py);
* `enter_door` as the stack's own Dubins planner sees it (f1tenth_behavior/behaviours/dubins.py is
  imported, not copied), plus which door `side` would resolve to given every door seen so far;
* YOLO range per class, and the nearest-of-class rule of go_to;
* several scenarios per mission (planner trigger, stop overshoot, odometry scale): a mission that
  passes only with perfect numbers is reported as fragile.

A mission step is one LLM intent phase, so a chain has as many steps as the command has moves.
"""
from __future__ import annotations

import copy
import importlib.util
import json
import math
import os

import numpy as np
import yaml

import office_missions as om

# ------------------------------------------------------------------ the stack's numbers (main 5388fe89)
P = {
    'front_x': 0.405, 'rear_x': -0.10, 'half_w': 0.186,
    'turn_len': 2.2,            # k_safety 1.5 * R_min * pi/2 (2.17 left, 2.25 right)
    'turn_min_wall': 1.60,      # bumper-to-wall below which the 90 deg arc does not fit
    'turn_max_drive': 12.0,     # 27 s move timeout at 0.45 m/s: how far a turn waits for its wall
    'gap': {'person': 1.1},     # object_geometry.gap_min, rounded up to 0.1
    'gap_default': 0.6,
    'yolo_range': {'person': 10.0, 'chair': 7.0, 'couch': 4.0},   # data/yolo_thumb.json
    'cam_half_fov': 48.0,
    'light_max': 5.0,
    'door_range': 8.0, 'door_lidar_fov': 135.0, 'door_max_incidence': 75.0,
    'door_min_spread': 1.0,
    'door_rho': 1.05, 'door_entry': 0.5, 'door_exit': 0.8, 'door_end': 0.7,
    'door_path_margin': 0.05, 'door_max_ratio': 3.0,
    'v': 0.43, 't_turn': 7.4, 't_stop': 1.5, 't_acquire': 1.5,
}
PERSON_NEED = om.PERSON_KEEP + om.HALF_W          # 1.18 m

# trigger = wall distance [m] a wall_turn commits at; late = metres driven straight after the commit
# (1 Hz rebuild, stack_params corr_wall_turn_commit_lead_m); over = wall-guard overshoot; odo =
# distance scale. `rrt` is corridor_rrt as on campaign3-rrt: not main's default, so not counted.
SCENARIOS = {
    'nominale':    {'trigger': 3.3, 'late': 0.0, 'over': 0.3, 'odo': 1.00},
    'svolta_tardi': {'trigger': 3.3, 'late': 0.45, 'over': 0.3, 'odo': 1.00},
    'odo_corta':   {'trigger': 3.3, 'late': 0.0, 'over': 0.1, 'odo': 0.95},
    'odo_lunga':   {'trigger': 3.3, 'late': 0.0, 'over': 0.4, 'odo': 1.05},
    'rrt':         {'trigger': 1.65, 'late': 0.0, 'over': 0.3, 'odo': 1.00},
}
COUNTED = ('nominale', 'svolta_tardi', 'odo_corta', 'odo_lunga')


def _dubins():
    """The stack's own Dubins module, by path: pure python, no ROS needed."""
    here = os.path.dirname(os.path.abspath(__file__))
    path = os.path.normpath(os.path.join(
        here, '..', '..', '..', 'src', 'f1tenth_behavior', 'f1tenth_behavior', 'behaviours', 'dubins.py'))
    spec = importlib.util.spec_from_file_location('stack_dubins', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


dubins = _dubins()


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class SpecGrid(om.Grid):
    """om.Grid's rasters filled from layout.yaml instead of from an SDF."""

    def __init__(self, spec: dict, res: float) -> None:
        self.spec, self.res = spec, res
        t = spec['wall_thickness'] / 2.0
        segs = [w['seg'] for w in spec['walls']]
        xs = [v for s in segs for v in (s[0], s[2])]
        ys = [v for s in segs for v in (s[1], s[3])]
        self.origin = np.array([min(xs) - 0.4, min(ys) - 0.4])
        self.shape = (int((max(xs) + 0.4 - self.origin[0]) / res) + 1,
                      int((max(ys) + 0.4 - self.origin[1]) / res) + 1)
        self.wall = np.zeros(self.shape, bool)
        self.obst = np.zeros(self.shape, bool)
        self.room = np.zeros(self.shape, np.int16)
        self.hmax = np.zeros(self.shape, float)
        self.room_names, self.objects = {}, []
        for i, (rid, r) in enumerate(spec['rooms'].items(), 1):
            self.room_names[i] = r['label']
            x0, y0, x1, y1 = r['rect']
            self._fill(self.room, x0, y0, x1, y1, i)
        walls = {w['id']: w for w in spec['walls']}
        gaps = {}
        for g in spec['doors'] + spec['passages']:
            gaps.setdefault(g['wall'], []).append((g['at'] - g['width'] / 2, g['at'] + g['width'] / 2))
        self.wall_pieces = []
        for wid, w in walls.items():
            x0, y0, x1, y1 = w['seg']
            horiz = y0 == y1
            a, b = (x0, x1) if horiz else (y0, y1)
            cur = a
            for g0, g1 in sorted(gaps.get(wid, [])) + [(b, b)]:
                # Only the ends of the WALL are padded (they close corners): a jamb must stay exact.
                lo = cur - (t if cur == a else 0.0)
                hi = g0 + (t if g0 == b else 0.0)
                if g0 - cur > 1e-6:
                    box = (lo, y0 - t, hi, y0 + t) if horiz else (x0 - t, lo, x0 + t, hi)
                    self.wall_pieces.append([round(float(v), 3) for v in box])
                cur = g1
        for x0, y0, x1, y1 in self.wall_pieces:
            for f in (self.wall, self.obst):
                self._fill(f, x0, y0, x1, y1, True)
            self._fill(self.hmax, x0, y0, x1, y1, spec['wall_height'])
        for o in spec['objects']:
            (x, y), (sx, sy, sz) = o['at'], o['size']
            x0, y0, x1, y1 = x - sx / 2, y - sy / 2, x + sx / 2, y + sy / 2
            self._fill(self.obst, x0, y0, x1, y1, True)
            self._fill(self.hmax, x0, y0, x1, y1, sz)
            self.objects.append({'name': o['id'], 'short': o['id'], 'cls': o['cls'],
                                 'lo': [x0, y0, 0.0], 'hi': [x1, y1, sz], 'c': [x, y],
                                 'room': int(self.room_at(x, y)), 'landmark': bool(o.get('landmark'))})
        self.inside = self.room > 0
        self.clear_obst = om.edt(self.obst, res)
        self.doors = []
        for d in spec['doors']:
            x0, y0, x1, y1 = walls[d['wall']]['seg']
            horiz = y0 == y1
            self.doors.append({'id': d['id'], 'x': d['at'] if horiz else x0, 'y': y0 if horiz else d['at'],
                               'w': d['width'], 'n': (0.0, 1.0) if horiz else (1.0, 0.0),
                               'rooms': d['rooms']})
        h, w = self.shape[1], self.shape[0]
        self.occ = dubins.OccGrid((self.obst.T * 100).reshape(h, w), res,
                                  float(self.origin[0]), float(self.origin[1]))

    def _fill(self, field, x0, y0, x1, y1, value):
        """Cells whose CENTRE is inside the box (a 1.10 m gap stays 1.10 m, within one cell)."""
        o, r = self.origin, self.res
        i0, i1 = math.ceil((x0 - o[0]) / r - 0.5), math.floor((x1 - o[0]) / r - 0.5)
        j0, j1 = math.ceil((y0 - o[1]) / r - 0.5), math.floor((y1 - o[1]) / r - 0.5)
        i0, j0 = max(i0, 0), max(j0, 0)
        if i1 >= i0 and j1 >= j0:
            field[i0:i1 + 1, j0:j1 + 1] = value


# ------------------------------------------------------------------ one mission, one scenario
class Chain:
    def __init__(self, grid: SpecGrid, mission: dict, scen: dict) -> None:
        # A person the command names is also an obstacle: "go to the person, then go on" must fail.
        grid = copy.copy(grid)
        grid.obst = grid.obst.copy()
        for p in mission.get('people', []):
            if p.get('role') == 'target':
                px, py = p['at']
                grid._fill(grid.obst, px - .25, py - .25, px + .25, py + .25, True)
        self.g, self.m, self.s = grid, mission, scen
        x, y, yaw = mission['start']
        self.x, self.y, self.yaw = float(x), float(y), math.radians(yaw)
        self.path = [(self.x, self.y, self.yaw)]
        self.doors_seen = {d['id']: {'poses': [], 'side': None} for d in grid.doors}
        self.objs = [dict(o) for o in grid.objects if o['landmark']]
        for i, p in enumerate(mission.get('people', [])):
            px, py = p['at']
            self.objs.append({'short': p.get('id', f'person_{i + 1}'), 'cls': 'person', 'c': [px, py],
                              'lo': [px - .25, py - .25, 0.0], 'hi': [px + .25, py + .25, 1.7]})
        self.seen = set()
        self.length = 0.0
        self.min_clear = 9.9
        self._observe()

    # ---- moving
    def _observe(self):
        g = self.g
        for d in g.doors:
            dx, dy = d['x'] - self.x, d['y'] - self.y
            r = math.hypot(dx, dy)
            if not 0.3 < r <= P['door_range']:
                continue
            if abs(math.degrees(wrap(math.atan2(dy, dx) - self.yaw))) > P['door_lidar_fov']:
                continue
            along = dx * d['n'][0] + dy * d['n'][1]
            if math.degrees(math.acos(min(1.0, abs(along) / r))) > P['door_max_incidence']:
                continue
            if not g.visible_from(self.x, self.y, d['x'], d['y']):
                continue
            rec = self.doors_seen[d['id']]
            if rec['side'] is None:
                rec['side'] = 1 if along > 0 else -1      # +1: first seen from the -n side
            rec['poses'].append((self.x, self.y))
        for o in self.objs:
            if o['short'] in self.seen:
                continue
            if self._visible(o):
                self.seen.add(o['short'])

    def _visible(self, o):
        dx, dy = o['c'][0] - self.x, o['c'][1] - self.y
        if (math.hypot(dx, dy) > P['yolo_range'].get(o['cls'], 0.0)
                or abs(math.degrees(wrap(math.atan2(dy, dx) - self.yaw))) > P['cam_half_fov']):
            return False
        r, b, blk = self.g.sees(self.x, self.y, self.yaw, o['c'][0], o['c'][1], min(1.0, o['hi'][2]))
        return (0.3 < r <= P['yolo_range'].get(o['cls'], 0.0) and abs(b) <= P['cam_half_fov'] and blk is None)

    def _to(self, x, y, yaw):
        self.length += math.hypot(x - self.x, y - self.y)
        self.x, self.y, self.yaw = x, y, wrap(yaw)
        self.path.append((x, y, self.yaw))
        c, s = math.cos(yaw), math.sin(yaw)
        for r in (0.0, 0.2, 0.4):
            self.min_clear = min(self.min_clear,
                                 float(self.g.at(self.g.clear_obst, x + r * c, y + r * s)) - 0.136)
        self._observe()

    def _forward(self, dist):
        n = max(1, int(math.ceil(dist / 0.1)))
        x0, y0 = self.x, self.y
        for k in range(1, n + 1):
            f = dist * k / n
            self._to(x0 + f * math.cos(self.yaw), y0 + f * math.sin(self.yaw), self.yaw)

    def _strip(self, dist):
        return self.g.strip_free(self.x, self.y, self.yaw, dist + P['front_x'] - P['rear_x'],
                                 half=P['half_w'], from_x=P['rear_x'])

    # ---- the phases
    def straight(self, guard, n):
        g = self.g
        if guard == 'distance':
            dist = n * self.s['odo']
            msg = f'dritto {n:g} m'
        else:
            d = g.ray(g.wall, self.x, self.y, self.yaw)
            dist = d - n + self.s['over']
            msg = f'dritto fino a {n:g} m dal muro: muro a {d:.2f} m, si guida {dist:.2f} m'
            if not math.isfinite(d) or dist < 0.2:
                return False, msg + ' (nessun muro utile davanti)'
        if not self._strip(dist):
            d = g.ray(g.obst, self.x, self.y, self.yaw)
            return False, msg + f', ostacolo a {d:.2f} m sulla traiettoria'
        self._forward(dist)
        return True, msg

    def turn(self, side):
        g = self.g
        d = g.ray(g.wall, self.x, self.y, self.yaw)
        if not math.isfinite(d):
            return False, 'svolta: nessun muro davanti, la svolta non parte'
        wait = max(0.0, d - self.s['trigger']) + self.s['late']
        msg = f'svolta {side}: muro a {d:.2f} m'
        if wait > P['turn_max_drive']:
            return False, msg + ', oltre il tempo limite'
        if wait > 0.05:
            if not self._strip(wait):
                return False, msg + f', si aspetta il muro per {wait:.2f} m ma la via e\' occupata'
            msg += f', parte dopo {wait:.2f} m'
            self._forward(wait)
            d -= wait
        if d < P['turn_min_wall']:
            return False, msg + f', troppo vicino ({d:.2f} < {P["turn_min_wall"]} m): il muso tocca'
        sign = 1 if side == 'left' else -1
        yaw0, n, length = self.yaw, 40, P['turn_len']
        x, y = self.x, self.y
        for k in range(1, n + 1):
            u = k / n
            th = yaw0 + sign * math.pi / 2 * (3 * u * u - 2 * u ** 3)
            x += length / n * math.cos(th)
            y += length / n * math.sin(th)
            c, s = math.cos(th), math.sin(th)
            for r in np.linspace(P['rear_x'], P['front_x'], 6):
                for o in np.linspace(-P['half_w'], P['half_w'], 5):
                    if g.at(g.obst, x + r * c - o * s, y + r * s + o * c):
                        return False, msg + f', l\'arco tocca a ({x:.2f}, {y:.2f})'
            self._to(x, y, th)
        # wall_turn closes on the wall's normal: snap the residual of the numeric integration.
        self.yaw = wrap(yaw0 + sign * math.pi / 2)
        return True, msg

    def go_to(self, cls, want, thresh=None):
        g = self.g
        gap = max(thresh or 0.0, P['gap'].get(cls, P['gap_default']))
        drove = 0.0
        while not any(o['cls'] == cls and self._visible(o) for o in self.objs):
            if not self._strip(0.1) or drove > 20.0:
                return False, f'go_to {cls}: mai visto (cercato per {drove:.1f} m)'
            self._forward(0.1)
            drove += 0.1
        cand = [o for o in self.objs if o['cls'] == cls and o['short'] in self.seen]
        cand.sort(key=lambda o: math.hypot(o['c'][0] - self.x, o['c'][1] - self.y))
        t = cand[0]
        rng = math.hypot(t['c'][0] - self.x, t['c'][1] - self.y)
        msg = (f'go_to {cls}: visto dopo {drove:.1f} m, aggancia {t["short"]} a {rng:.2f} m'
               + (f' (ne vede {len(cand)})' if len(cand) > 1 else ''))
        if want and t['short'] != want:
            return False, msg + f', ma la destinazione e\' {want}'
        light = min(math.hypot(t['c'][0] - a, t['c'][1] - b) for a, b in g.spec['lights']['at'])
        if light > P['light_max']:
            return False, msg + f', luce piu\' vicina a {light:.1f} m'
        self.yaw = math.atan2(t['c'][1] - self.y, t['c'][0] - self.x)
        edge = rng - abs(_half_extent(t, self.yaw))
        travel = edge - gap - P['front_x']
        if travel < -0.3:
            return False, msg + f', gia\' piu\' vicino di {gap:g} m'
        travel = max(0.0, travel)
        if not self._strip(travel):
            return False, msg + ', avvicinamento occupato'
        self._forward(travel)
        return True, msg + f', si ferma a {gap:g} m'

    def enter_door(self, side, want):
        g = self.g
        strong = []
        for d in g.doors:
            rec = self.doors_seen[d['id']]
            ps = rec['poses']
            if len(ps) < 3:
                continue
            spread = max(math.hypot(p[0] - ps[0][0], p[1] - ps[0][1]) for p in ps)
            if spread < P['door_min_spread']:
                continue
            b = math.degrees(wrap(math.atan2(d['y'] - self.y, d['x'] - self.x) - self.yaw))
            if side == 'left' and b <= 0 or side == 'right' and b > 0:
                continue
            strong.append((math.hypot(d['x'] - self.x, d['y'] - self.y), b, d, rec))
        tag = f'porta {side or "piu\' vicina"}'
        if not strong:
            return False, f'{tag}: nessuna porta confermata (no_strong_door)'
        strong.sort(key=lambda r: r[0])
        dist, b, d, rec = strong[0]
        msg = f'{tag}: prende {d["id"]} a {dist:.2f} m, {b:+.0f} deg'
        if want and d['id'] != want:
            return False, msg + f', ma la porta voluta e\' {want}'
        s = rec['side']
        nx, ny = d['n'][0] * s, d['n'][1] * s
        here = (d['x'] - self.x) * nx + (d['y'] - self.y) * ny
        if here < 0:
            return False, msg + ', ma la normale e\' fissata dal lato opposto'
        yaw = math.atan2(ny, nx)
        entry = (d['x'] - nx * P['door_entry'], d['y'] - ny * P['door_entry'], yaw)
        q0 = (self.x, self.y, self.yaw)
        # All six words: the stack takes the shortest, so only that one counts.
        path = dubins.shortest_path(q0, entry, P['door_rho'])
        direct = math.hypot(entry[0] - self.x, entry[1] - self.y)
        poses = path.sample(0.05)
        x1, y1 = d['x'] + nx * P['door_exit'], d['y'] + ny * P['door_exit']
        poses += [(entry[0] + (x1 - entry[0]) * k / 26, entry[1] + (y1 - entry[1]) * k / 26, yaw)
                  for k in range(1, 27)]
        hit = self._first_hit(poses)
        msg += f', Dubins {path.word} {path.length:.2f} m'
        if hit is not None:
            return False, msg + f', tocca a ({hit[0]:.2f}, {hit[1]:.2f}): door_needs_steered_reverse'
        if direct > 0.3 and path.length > P['door_max_ratio'] * direct:
            return False, msg + f', oltre {P["door_max_ratio"]:g} volte la distanza diretta'
        for p in poses:
            if (p[0] - d['x']) * nx + (p[1] - d['y']) * ny > P['door_end']:
                break
            self._to(*p)
        return True, msg

    def _first_hit(self, poses):
        g = self.g
        m = P['door_path_margin']
        for (x, y, th) in poses:
            c, s = math.cos(th), math.sin(th)
            for r in np.linspace(P['rear_x'] - m, P['front_x'] + m, 9):
                for o in np.linspace(-0.136 - m, 0.136 + m, 5):
                    if g.at(g.obst, x + r * c - o * s, y + r * s + o * c):
                        return x, y
        return None


def _half_extent(o, yaw):
    """Half size of the object's box along the approach heading."""
    sx, sy = (o['hi'][0] - o['lo'][0]) / 2, (o['hi'][1] - o['lo'][1]) / 2
    c, s = abs(math.cos(yaw)), abs(math.sin(yaw))
    return min(sx / c if c > 1e-6 else 1e9, sy / s if s > 1e-6 else 1e9)


def intent_of(step):
    """The step as the LLM's intent phase (schemas/intent_v1.json, doors as on the archive line)."""
    k = step[0]
    if k == 'dist':
        return {'mode': 'straight', 'guard': 'distance', 'thresh': float(step[1])}
    if k == 'wall':
        return {'mode': 'straight', 'guard': 'wall', 'thresh': float(step[1])}
    if k == 'turn':
        return {'mode': 'turn', 'dir': step[1]}
    if k == 'go_to':
        out = {'mode': 'go_to', 'target': step[1]}
        if len(step) > 3:
            out['thresh'] = float(step[3])
        return out
    if k == 'door':
        return {'mode': 'enter_door', **({'side': step[1]} if step[1] else {})}
    if k == 'unsupported':
        return {'mode': 'UNSUPPORTED', 'why': step[1]}
    raise ValueError(step)


def run_chain(grid, mission, scen):
    c = Chain(grid, mission, scen)
    steps, ok = [], True
    for step in mission['steps']:
        k, l0, i0 = step[0], c.length, len(c.path)
        if k == 'dist':
            good, msg = c.straight('distance', step[1])
        elif k == 'wall':
            good, msg = c.straight('wall', step[1])
        elif k == 'turn':
            good, msg = c.turn(step[1])
            if good and len(step) > 2:          # the room the turn was MEANT to happen in
                rid = list(grid.spec['rooms']).index(step[2]) + 1
                if grid.room_at(c.x, c.y) != rid:
                    good, msg = False, msg + (f', ma finisce in "{grid.room_names.get(grid.room_at(c.x, c.y), "?")}" '
                                              f'invece che in "{grid.room_names[rid]}"')
        elif k == 'unsupported':
            good, msg = False, step[1]
        elif k == 'go_to':
            good, msg = c.go_to(step[1], step[2], step[3] if len(step) > 3 else None)
        else:
            good, msg = c.enter_door(step[1], step[2])
        drove = c.length - l0
        if k == 'turn':
            secs = P['t_turn'] + max(0.0, drove - P['turn_len']) / P['v']
        else:
            secs = drove / P['v'] + (P['t_stop'] if k in ('go_to', 'door') else 0.0)
            secs += P['t_acquire'] if k == 'go_to' else 0.0
        steps.append({'kind': k, 'ok': good, 'msg': msg, 'm': round(drove, 2), 's': round(secs, 1),
                      'pose': [round(c.x, 2), round(c.y, 2), round(math.degrees(c.yaw))],
                      'i': [i0, len(c.path)]})
        if not good:
            ok = False
            break
    res = {'ok': ok, 'steps': steps, 'length_m': round(c.length, 1),
           'seconds': round(sum(s['s'] for s in steps) + P['t_stop'], 0),
           'min_clear_m': round(c.min_clear, 2),
           'path': [[round(a, 2), round(b, 2)] for a, b, _ in c.path]}
    # unnamed people: is there room to pass, and is the person on the path at all?
    res['people_on_path'] = []
    for p in mission.get('people', []):
        if p.get('role') not in ('static', 'walking'):
            continue
        spots = [p['at']] if p['role'] == 'static' else [
            [p['at'][0] + (p['to'][0] - p['at'][0]) * f, p['at'][1] + (p['to'][1] - p['at'][1]) * f]
            for f in np.linspace(0, 1, 5)]
        worst = None
        for sx, sy in spots:
            j = min(range(len(c.path)), key=lambda k: math.hypot(c.path[k][0] - sx, c.path[k][1] - sy))
            near = math.hypot(c.path[j][0] - sx, c.path[j][1] - sy)
            yaw = c.path[j][2]
            left = (-math.sin(yaw), math.cos(yaw))
            dl = grid.free_run(sx, sy, *left)
            dr = grid.free_run(sx, sy, -left[0], -left[1])
            room = max(dl, dr) - PERSON_NEED
            if worst is None or room < worst['spare_m']:
                worst = {'at': [round(sx, 2), round(sy, 2)], 'from_path_m': round(near, 2),
                         'left_m': dl, 'right_m': dr, 'spare_m': round(room, 2)}
        worst['passes'] = bool(worst['spare_m'] >= 0)
        res['people_on_path'].append(worst)
        if not worst['passes']:
            res['ok'] = False
    return res


def check_layout(grid, out=print):
    """Layout self-checks: spawns fit, every declared door is found, nothing else looks like one."""
    rows = {'spawns': {}, 'doors': [], 'false_doors': [], 'dark': []}
    for name, (x, y, yaw) in grid.spec['spawns'].items():
        c = float(grid.at(grid.clear_obst, x, y))
        rows['spawns'][name] = {'clear_m': round(c, 2), 'ok': bool(c >= 0.6 and grid.at(grid.inside, x, y))}
    # Same finder as the SDF path, but obstacles included: a chair 1 m off a wall IS a door gap to
    # the LiDAR (the freespace detector sees ranges, not labels).
    saved, grid.wall = grid.wall, grid.obst
    found = om.openings(grid, (0.5, 1.6))
    grid.wall = saved
    for d in grid.doors:
        hit = [o for o in found if math.hypot(o['x'] - d['x'], o['y'] - d['y']) < 0.4]
        rows['doors'].append({'id': d['id'], 'spec_w': d['w'], 'found_w': hit[0]['w'] if hit else None})
    for o in found:
        if min(math.hypot(o['x'] - d['x'], o['y'] - d['y']) for d in grid.doors) >= 0.6 and o['detectable']:
            rows['false_doors'].append({k: o[k] for k in ('x', 'y', 'w', 'through')})
    free = np.argwhere(grid.inside & ~grid.obst)[::40]
    for i, j in free:
        x, y = grid.xy(i, j)
        r = min(math.hypot(x - a, y - b) for a, b in grid.spec['lights']['at'])
        if r > P['light_max']:
            rows['dark'].append([round(x, 1), round(y, 1), round(r, 1)])
    bad = [k for k, v in rows['spawns'].items() if not v['ok']]
    out(f"layout: {float((grid.inside & ~grid.obst).sum()) * grid.res ** 2:.0f} m2 liberi, "
        f"spawn non validi {bad or 'nessuno'}, porte trovate "
        f"{sum(1 for d in rows['doors'] if d['found_w'])}/{len(grid.doors)}, "
        f"falsi varchi {len(rows['false_doors'])}, punti bui {len(rows['dark'])}")
    for o in rows['false_doors']:
        out(f"   falso varco ({o['x']}, {o['y']}) largo {o['w']} m, passaggio lungo {o['through']}")
    return rows


def main(args) -> int:
    with open(args.spec) as f:
        spec = yaml.safe_load(f)
    grid = SpecGrid(spec, args.grid)
    layout = check_layout(grid)
    with open(args.missions) as f:
        missions = yaml.safe_load(f)['missions']
    want = {s.strip() for s in args.only.split(',') if s.strip()}
    results = []
    for m in missions:
        if want and m['id'] not in want:
            continue
        if isinstance(m['start'], str):
            m['start'] = spec['spawns'][m['start']]
        runs = {k: run_chain(grid, m, s) for k, s in SCENARIOS.items()}
        nom = runs['nominale']
        robust = sum(runs[k]['ok'] for k in COUNTED)
        print(f"\n### {m['id']} [{len(m['steps'])} mosse] {'OK' if nom['ok'] else 'NO'} "
              f"(scenari {robust}/{len(COUNTED)}: {', '.join(k for k, r in runs.items() if not r['ok']) or 'tutti'}) "
              f"{nom['length_m']} m, {nom['seconds']:.0f} s, franco minimo {nom['min_clear_m']} m")
        print(f"    \"{m['prompt']}\"")
        for i, st in enumerate(nom['steps'], 1):
            print(f"  {i:2d} {'ok ' if st['ok'] else 'NO '} {st['msg']}  [{st['m']} m, {st['s']} s] -> {st['pose']}")
        for k, r in runs.items():
            if not r['ok'] and k != 'nominale':
                i = len(r['steps'])
                print(f"     scenario {k}: mossa {i}: {r['steps'][-1]['msg']}")
        for p in nom['people_on_path']:
            print(f"     persona a {p['at']}, {p['from_path_m']} m dalla traiettoria: "
                  f"sinistra {p['left_m']} / destra {p['right_m']} m -> "
                  f"{'si passa' if p['passes'] else 'BLOCCA'} ({p['spare_m']:+.2f} m)")
        results.append({'id': m['id'], 'level': m['level'], 'prompt': m['prompt'], 'start': m['start'],
                        'n_moves': len(m['steps']), 'tags': m.get('tags', []), 'risk': m.get('risk', ''),
                        'people': m.get('people', []),
                        'expected': [intent_of(s) for s in m['steps']],
                        'robust': f'{robust}/{len(COUNTED)}',
                        'fails_in': [k for k, r in runs.items() if not r['ok']], **nom,
                        'scenarios': {k: {'ok': r['ok'], 'moves_ok': sum(s['ok'] for s in r['steps']),
                                          'last': r['steps'][-1]['msg']} for k, r in runs.items()}})
    if args.json:
        os.makedirs(args.json, exist_ok=True)
        with open(os.path.join(args.json, 'verdicts.json'), 'w') as f:
            json.dump({'params': P, 'scenarios': SCENARIOS, 'layout': layout, 'missions': results}, f,
                      indent=1, ensure_ascii=False)
        geo = {'bounds': [float(grid.origin[0]), float(grid.origin[1]),
                          float(grid.origin[0] + grid.shape[0] * grid.res),
                          float(grid.origin[1] + grid.shape[1] * grid.res)],
               'rooms': spec['rooms'], 'walls': grid.wall_pieces, 'doors': grid.doors,
               'passages': spec['passages'], 'objects': spec['objects'], 'lights': spec['lights'],
               'spawns': spec['spawns']}
        with open(os.path.join(args.json, 'map_geo.json'), 'w') as f:
            json.dump(geo, f, separators=(',', ':'), ensure_ascii=False)
        print(f'\nscritti verdicts.json e map_geo.json in {args.json}')
    return 0
