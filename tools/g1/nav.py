"""Navigation layer for the walking G1: height map from the scene's colliders, A* path, path following.

Runner action "nav_goal" = [dx, dy, dyaw] (same frame and semantics as base_goal: relative to the pelvis when the
action arrives). The runner builds a 2.5D map of the scene, plans a path that keeps the pelvis away from obstacles,
walks it with a pure-pursuit follower (forward walking + in-place turns: what SONIC does well) and hands the last
FINAL_HANDOVER metres to BaseGoal for the final position and heading.

Map (MapBuilder -> Grid), 5 cm cells:
  every collider is sampled as triangles (meshes as they are, primitives / dynamic bodies as their bounding box);
  samples between Z_LO and Z_HI count. A sample on a face flatter than MAX_SLOPE is walkable surface and sets the
  cell's height ("top"); a steeper face is an obstacle. A cell is blocked when it has a steep sample or rises more
  than STEP_H above a neighbour (edges of tables, counters, platforms). So floors, sills < Z_LO and ramps up to
  MAX_SLOPE are walkable, everything else is not.
  Layers: static colliders are sampled once per process (the store shell mesh, ~2.4 M samples); dynamic rigid bodies
  (carts) at their current physics pose and kinematic ones (scripted people) at their USD pose are re-sampled on
  every update. Ground truth from the simulator, i.e. perfect perception.
Navigator: replans when the remap shows the path ahead blocked (REMAP_S), waits up to WAIT_S when no path exists for
  now, stops while a moving obstacle is within R_STOP in front (people), reports goal_blocked when it gives up.
"""
import heapq
import math

import numpy as np

from tools.g1.base_goal import BaseGoal, compose, rel, wrap

RES = 0.05                    # m per cell
Z_LO, Z_HI = 0.05, 1.75       # height band (m) the robot can collide with; below Z_LO is floor (sills <= 4 cm: bench)
STEP_H = 0.06                 # m: a neighbour higher than this is an edge (not walkable across)
MAX_SLOPE = math.radians(10)  # steeper surfaces are obstacles (bench: 5 / 8 deg ramps fine, 12 deg too slow)
R_BLOCK = 0.36                # pelvis never closer than this to an obstacle: shoulder / hand half width ~0.25 + walking
                              # sway ~0.1 (bench: 0.7 m corridors scraped the hands, 0.8 m doors passed). 0.27 let a path
                              # squeeze past the K03 cart and the robot hit the island and fell (kosmo_nav1)
ESCAPE = 0.6                  # cells closer than R_BLOCK are usable only this close to the start / goal (to get out of /
                              # into a stand point next to furniture), never in between
R_SOFT = 0.65                 # extra cost inside this distance: paths keep to the middle of aisles / doors
W_SOFT = 1.0                  # cost weight of the soft band (8 made a 5 m long 0.8 m corridor cost more than a 9 m
                              # detour; 1 still centres the path in aisles and doors)
R_NEW = 0.26                  # path_clear: only cells this close to an obstacle (a real new obstacle, not the sway of
                              # the robot off the centre line) invalidate the current path
R_TOUCH = 0.12                # start / goal closer than this are inside an obstacle: no path
LOOKAHEAD = 0.45              # m, pure pursuit
V_NAV, W_NAV = 0.35, 0.5
V_NARROW = 0.28               # m/s where the path clearance is below NARROW: less sway (bench 0.8 m corridor: 0.35 -> hands
                              # scraped, sway 0.16 m; 0.22 -> no contact but SONIC barely walks, ~0.1 m/s)
NARROW = 0.48
TURN_ENTER, TURN_EXIT = math.radians(40), math.radians(12)
FINAL_HANDOVER = 0.35         # m of path left -> BaseGoal takes the final position + heading (inside the straight
                              # APPROACH segment, so BaseGoal walks straight in instead of turning at the furniture)
STUCK_S, STUCK_DIST, MAX_REPLANS = 4.0, 0.03, 2
REMAP_S = 0.5                 # s between map updates while navigating (dynamic layer)
WAIT_S = 8.0                  # s to wait for a path to open up (people passing) before goal_blocked
R_STOP = 0.75                 # m: a moving obstacle this close in front -> stop and wait
MIN_DYN_EXTENT = 0.25         # m: dynamic bodies smaller than this (bottles, held objects) are not in the map
R_SWING = 0.45                # m: an in-place turn closer than this to furniture sweeps the hands into it (store BMK:
                              # leaving the bakery stand point and turning at the checkout touched both). Leaving such a
                              # spot, first shift along the heading (forward / back, what SONIC can do) to the point with
                              # the most clearance; arriving, come in straight along the final heading (APPROACH)
SHIFT_MAX, SHIFT_S = 0.3, 4.0
R_STAND, STAND_MOVE_MAX = 0.36, 0.25  # a stand point closer than R_STAND to furniture is moved forward along its heading
                                       # to the nearest point with R_SWING clearance, at most STAND_MOVE_MAX (store
                                       # BMK: the bakery stand point sat 0.30 m from the island behind it, the aisle
                                       # centre 0.25 m further forward has 0.55 m; turning there hit the island)
APPROACH = 0.45               # m: the path ends with a straight approach of this length along the final heading
HANDOVER_DIST = 0.0           # m straight-line to the goal: BaseGoal takes over whatever the path says (0 = off:
                              # at 0.5 m BaseGoal stepped sideways / back into a shelf, tilt 36 deg: store BMK v6)
PIN_S, PIN_DIST = 3.0, 0.02   # final approach: translating for PIN_S without moving PIN_DIST -> blocked (stop instead
                              # of pushing into furniture)
APPROACH_DETOUR = 0.3         # m: ... unless that makes the path longer than this compared with going straight there
NAV_MARGIN = 6.0              # m around start and goal covered by the runner's map
ACC, WACC = 0.5, 1.0


class Grid:
    def __init__(self, x0, y0, nx, ny, occ, top=None, dyn=None):
        from scipy.ndimage import distance_transform_edt
        self.x0, self.y0, self.nx, self.ny = x0, y0, nx, ny
        self.occ = occ
        self.top = top if top is not None else np.zeros((nx, ny))
        self.dyn = dyn if dyn is not None else np.zeros((0, 2))      # xy samples of moving bodies (safety stop)
        self.dist = distance_transform_edt(~occ) * RES        # m to the nearest blocked cell centre

    @classmethod
    def from_footprints(cls, polys, bounds=None, margin=1.5, points=None):
        """Flat obstacles only (tests): polys = convex xy polygons, points = (n, 2) blocked samples."""
        if bounds is None:
            parts = list(polys) + ([points] if points is not None and len(points) else [])
            pts = np.concatenate(parts) if parts else np.zeros((1, 2))
            bounds = (pts[:, 0].min() - margin, pts[:, 1].min() - margin, pts[:, 0].max() + margin,
                      pts[:, 1].max() + margin)
        x0, y0, nx, ny = _frame(bounds)
        occ = np.zeros((nx, ny), bool)
        for P in polys:
            occ |= _poly_mask(np.asarray(P, float), x0, y0, nx, ny)
        if points is not None and len(points):
            ij, ok = _cells(np.asarray(points, float), x0, y0, nx, ny)
            occ[ij[ok, 0], ij[ok, 1]] = True
        return cls(x0, y0, nx, ny, occ)

    @classmethod
    def from_samples(cls, S, bounds, dyn_xy=None):
        """S: (n, 4) samples x, y, z, steep (1 / 0) already inside the height band."""
        x0, y0, nx, ny = _frame(bounds)
        steepz, top = cells_from_samples(S, x0, y0, nx, ny)
        return cls(x0, y0, nx, ny, blocked_cells(steepz, top), top, dyn_xy)

    def cell(self, x, y):
        return (int(round((x - self.x0) / RES)), int(round((y - self.y0) / RES)))

    def xy(self, i, j):
        return (self.x0 + i * RES, self.y0 + j * RES)

    def inside(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny

    def clearance(self, x, y):
        i, j = self.cell(x, y)
        return float(self.dist[i, j]) if self.inside(i, j) else 0.0

    def _cost_matrix(self, s, g):
        d = self.dist
        cost = np.where(d < R_SOFT, 1.0 + W_SOFT * ((R_SOFT - d) / (R_SOFT - R_BLOCK)) ** 2, 1.0)
        cost = np.where(d < R_BLOCK, 60.0, cost)
        cost = np.where(d < R_TOUCH, np.inf, cost)
        I, J = np.meshgrid(np.arange(self.nx), np.arange(self.ny), indexing="ij")
        near = (np.hypot(I - s[0], J - s[1]) * RES <= ESCAPE) | (np.hypot(I - g[0], J - g[1]) * RES <= ESCAPE)
        cost[(d < R_BLOCK) & ~near] = np.inf
        return cost

    def plan(self, start, goal):
        """start, goal: (x, y). Returns a list of (x, y) waypoints (start .. goal) or None."""
        s, g = self.cell(*start), self.cell(*goal)
        if not (self.inside(*s) and self.inside(*g)):
            return None
        if self.dist[s] < R_TOUCH or self.dist[g] < R_TOUCH:
            return None
        cost = self._cost_matrix(s, g)
        nbr = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
               (1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (-1, -1, math.sqrt(2))]
        gscore = np.full((self.nx, self.ny), math.inf)
        came = {}
        gscore[s] = 0.0
        h = lambda c: math.hypot(c[0] - g[0], c[1] - g[1]) * RES
        openq = [(h(s), 0.0, s)]
        while openq:
            _, gs, c = heapq.heappop(openq)
            if c == g:
                break
            if gs > gscore[c]:
                continue
            for di, dj, w in nbr:
                n = (c[0] + di, c[1] + dj)
                if not self.inside(*n):
                    continue
                cn = cost[n]
                if math.isinf(cn):
                    continue
                if di and dj and (math.isinf(cost[c[0] + di, c[1]]) or math.isinf(cost[c[0], c[1] + dj])):
                    continue                          # no corner cutting through blocked cells
                ng = gs + w * RES * 0.5 * (cost[c] + cn)
                if ng < gscore[n]:
                    gscore[n] = ng
                    came[n] = c
                    heapq.heappush(openq, (ng + h(n), ng, n))
        if g not in came and g != s:
            return None
        path = [g]
        while path[-1] != s:
            path.append(came[path[-1]])
        cells = path[::-1]
        self._costm = cost
        return self.simplify([self.xy(*c) for c in cells], start, goal)

    def _free_line(self, a, b, need, cost=None):
        """straight a -> b keeps clearance >= need and never enters a cell the planner may not use"""
        cost = self._costm if cost is None else cost
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (RES / 2)) + 1)
        for t in np.linspace(0.0, 1.0, n):
            x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
            i, j = self.cell(x, y)
            if not self.inside(i, j) or math.isinf(cost[i, j]) or self.clearance(x, y) < need - 1e-6:
                return False
        return True

    def path_clear(self, pts, start, goal):
        """the polyline pts is still usable on this map (no blocked cell, R_BLOCK kept outside the escape zones)"""
        if not pts:
            return False
        cost = self._cost_matrix(self.cell(*start), self.cell(*goal))
        cost = np.where(np.isinf(cost) & (self.dist >= R_NEW), 1.0, cost)
        return all(self._free_line(a, b, 0.0, cost) for a, b in zip(pts, pts[1:]))

    def simplify(self, pts, start, goal):
        """Shortcut the cell path: keep a point only where a straight line would lose clearance."""
        pts = [tuple(start)] + pts[1:-1] + [tuple(goal)]
        out, i = [pts[0]], 0
        while i < len(pts) - 1:
            j = len(pts) - 1
            while j > i + 1:
                # a shortcut may not come closer to obstacles than the cell path does there (or R_SOFT)
                need = min(R_SOFT, min(self.clearance(*p) for p in pts[i:j + 1]))
                if self._free_line(pts[i], pts[j], need):
                    break
                j -= 1
            out.append(pts[j])
            i = j
        return out


def _frame(bounds):
    x0, y0 = bounds[0], bounds[1]
    nx = int(math.ceil((bounds[2] - x0) / RES)) + 1
    ny = int(math.ceil((bounds[3] - y0) / RES)) + 1
    return x0, y0, nx, ny


def _cells(xy, x0, y0, nx, ny):
    ij = np.round((xy - (x0, y0)) / RES).astype(int)
    ok = (ij[:, 0] >= 0) & (ij[:, 0] < nx) & (ij[:, 1] >= 0) & (ij[:, 1] < ny)
    return ij, ok


def _poly_mask(P, x0, y0, nx, ny):
    occ = np.zeros((nx, ny), bool)
    i0, j0 = np.floor((P.min(0) - (x0, y0)) / RES).astype(int)
    i1, j1 = np.ceil((P.max(0) - (x0, y0)) / RES).astype(int)
    i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, nx - 1), min(j1, ny - 1)
    if i1 < i0 or j1 < j0:
        return occ
    X, Y = np.meshgrid(x0 + np.arange(i0, i1 + 1) * RES, y0 + np.arange(j0, j1 + 1) * RES, indexing="ij")
    area = sum(P[m][0] * P[(m + 1) % len(P)][1] - P[(m + 1) % len(P)][0] * P[m][1] for m in range(len(P)))
    sign = 1.0 if area >= 0 else -1.0
    inside = np.ones(X.shape, bool)
    for k in range(len(P)):
        (ax, ay), (bx, by) = P[k], P[(k + 1) % len(P)]
        inside &= sign * ((bx - ax) * (Y - ay) - (by - ay) * (X - ax)) >= -1e-9
    if not inside.any():
        c = np.clip(np.round((P.mean(0) - (x0, y0)) / RES).astype(int), 0, [nx - 1, ny - 1])
        occ[c[0], c[1]] = True
    occ[i0:i1 + 1, j0:j1 + 1] |= inside
    return occ


def cells_from_samples(S, x0, y0, nx, ny):
    """-> steepz (highest steep-face sample per cell, -inf none), top (highest walkable surface, 0 = floor)"""
    steepz, top = np.full((nx, ny), -np.inf), np.zeros((nx, ny))
    if len(S):
        ij, ok = _cells(S[:, :2], x0, y0, nx, ny)
        st = ok & (S[:, 3] > 0.5)
        np.maximum.at(steepz, (ij[st, 0], ij[st, 1]), S[st, 2])
        up = ok & (S[:, 3] <= 0.5)
        np.maximum.at(top, (ij[up, 0], ij[up, 1]), S[up, 2])
    return steepz, top


def blocked_cells(steepz, top):
    """a steep face reaching more than STEP_H above the cell's walkable surface (walls, cabinet fronts; not the
    vertical face under a ramp's end or a table's legs), and cells more than STEP_H above a neighbour (edges of
    tables, counters, platforms: the robot cannot step up there)"""
    occ = steepz > top + STEP_H
    for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nb = np.roll(top, (di, dj), axis=(0, 1))
        occ |= top - nb > STEP_H
    return occ


def path_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


class Navigator:
    """Follows a planned path, then BaseGoal for the final pose. Same interface as BaseGoal for the runner.
    remap: callable () -> Grid with the current dynamic layer (None: the map never changes)."""

    def __init__(self, lim_lo, lim_hi):
        self.lo, self.hi = np.asarray(lim_lo, float), np.asarray(lim_hi, float)
        self.final = BaseGoal(lim_lo, lim_hi)
        self.final.check_stuck = False   # the last FINAL_HANDOVER m are slow small steps, not a blocked path
        self.final.final_check = True    # settle + re-check the heading before done (stepped alignment)
        self.anchor, self.goal, self.active, self.done, self.blocked = None, None, False, False, False
        self.cmd = np.zeros(3)
        self.mode, self.err = "idle", [0.0, 0.0, 0.0]
        self.path, self.grid, self.state = [], None, "idle"  # follow | final | wait | stop | done | no_path | blocked
        self.replans, self.t, self.prog = 0, 0.0, []
        self.remap, self.t_map, self.t_wait, self.events = None, 0.0, 0.0, []

    def start(self, pose):
        if self.anchor is None:
            self.anchor = tuple(pose)

    def odom(self, pose):
        return rel(self.anchor, pose) if self.anchor is not None else [0.0, 0.0, 0.0]

    def cancel(self):
        self.active = False
        self.final.cancel()

    def set(self, pose, delta, grid, remap=None):
        d = list(np.asarray(delta, dtype=float).reshape(-1, 3)[-1])
        self.anchor = tuple(pose)
        self.goal = compose(self.anchor, d)
        self.grid, self.remap, self.replans, self.events = grid, remap, 0, []
        if grid is not None and grid.clearance(*self.goal[:2]) < R_STAND:
            gx, gy, gyaw = self.goal
            c0 = grid.clearance(gx, gy)
            best = None
            # forward only (towards what the robot will face): furniture right in front of a stand point is meant
            # to be reached (K01 counter stand points); only a crowded back / side is moved away from
            for b in np.arange(0.01, STAND_MOVE_MAX + 1e-9, 0.01):
                c = grid.clearance(gx + b * math.cos(gyaw), gy + b * math.sin(gyaw))
                if c >= R_SWING:
                    best = (c, float(b))
                    break
                if c > c0 + 0.02 and (best is None or c > best[0] + 0.02):
                    best = (c, float(b))
            if best is not None:
                c, b = best
                self.goal = (gx + b * math.cos(gyaw), gy + b * math.sin(gyaw), gyaw)
                self.events.append(f"stand point {c0:.2f} m from furniture: moved {b:+.2f} m along its heading "
                                   f"(now {c:.2f} m)")
        self.active, self.done, self.blocked = True, False, False
        self.cmd = np.zeros(3)
        self.t_map = self.t_wait = 0.0
        self._plan(pose, first=True)

    def _plan(self, pose, first=False):
        self.t, self.prog = 0.0, []
        p = None
        if self.grid is not None:
            gx, gy, gyaw = self.goal
            P = (gx - APPROACH * math.cos(gyaw), gy - APPROACH * math.sin(gyaw))
            far = math.hypot(pose[0] - gx, pose[1] - gy) > APPROACH + 0.2
            # the approach start P is where the robot turns to the final heading: it needs R_SWING (store BMK: P at
            # the island corner -> the turn put the right hand and knee into the shelf)
            if far and self.grid.clearance(*P) >= R_SWING and \
                    min(self.grid.clearance(P[0] + u * (gx - P[0]), P[1] + u * (gy - P[1]))
                        for u in np.linspace(0, 1, 10)) >= R_TOUCH:
                q = self.grid.plan(pose[:2], P)
                if q is not None:
                    p = q + [(gx, gy)]
            direct = self.grid.plan(pose[:2], self.goal[:2])
            # the straight approach only when P is on the way: coming in from the side it walked past the goal and
            # turned around in a gap between two shelves to reach P (store BMK leg 1: hand and knee on the shelf)
            if p is not None and direct is not None and path_length(p) > path_length(direct) + APPROACH_DETOUR:
                p = None
            if p is None:
                p = direct
        if p is None:
            if first or self.remap is None:
                self.state, self.path, self.active, self.blocked = "no_path", [], False, True
            else:                     # a moving obstacle may be in the way: wait for it
                self.state, self.path = "wait", []
            return
        self.path = p
        self.state, self.mode = "follow", "walk"
        if path_length(p) <= FINAL_HANDOVER:
            self._handover(pose)
        elif first and self.grid.clearance(*pose[:2]) < R_SWING:
            d = self._best_shift(pose)
            if d:
                self.state, self.t_back = "shift", 0.0
                self.shift = BaseGoal(self.lo, self.hi)
                self.shift.set(pose, [d, 0.0, 0.0])
                self.events.append(f"close to furniture: shift {d:+.2f} m before turning")

    def _handover(self, pose):
        self.state, self.pin = "final", []
        self.final.set(pose, rel(pose, self.goal))
        self.final.cmd = self.cmd.copy()

    def remaining(self, pose):
        """path length left from the closest point of the path"""
        if not self.path:
            return 0.0
        best, k_best, proj = math.inf, 0, self.path[0]
        for k, (a, b) in enumerate(zip(self.path, self.path[1:])):
            ax, ay, bx, by = a[0], a[1], b[0], b[1]
            L2 = (bx - ax) ** 2 + (by - ay) ** 2
            u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((pose[0] - ax) * (bx - ax) + (pose[1] - ay) * (by - ay)) / L2))
            q = (ax + u * (bx - ax), ay + u * (by - ay))
            dd = math.hypot(pose[0] - q[0], pose[1] - q[1])
            if dd < best:
                best, k_best, proj = dd, k, q
        self._k, self._proj = k_best, proj
        return math.hypot(self.path[k_best + 1][0] - proj[0], self.path[k_best + 1][1] - proj[1]) + \
            path_length(self.path[k_best + 1:])

    def _lookahead(self):
        """point LOOKAHEAD along the path from the projection (set by remaining())"""
        left, p = LOOKAHEAD, self._proj
        for b in self.path[self._k + 1:]:
            seg = math.hypot(b[0] - p[0], b[1] - p[1])
            if seg >= left:
                return (p[0] + (b[0] - p[0]) * left / seg, p[1] + (b[1] - p[1]) * left / seg)
            left -= seg
            p = b
        return self.path[-1]

    def _best_shift(self, pose):
        """offset along the heading (m, within +-SHIFT_MAX) with the most clearance, 0 if nothing better"""
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        here = self.grid.clearance(*pose[:2])
        best, best_d = here + 0.04, 0.0
        for d in np.arange(-SHIFT_MAX, SHIFT_MAX + 1e-9, 0.05):
            if abs(d) < 0.04:
                continue
            q = (pose[0] + d * c, pose[1] + d * s_)
            # the straight line there must not get closer to obstacles than here
            line = [self.grid.clearance(pose[0] + u * d * c, pose[1] + u * d * s_) for u in np.linspace(0, 1, 6)]
            v = self.grid.clearance(*q)
            if min(line) >= min(here, v) - 1e-6 and v > best + (0.02 if abs(d) > abs(best_d) else 0.0):
                best, best_d = v, float(d)
        return best_d

    def _mover_ahead(self, pose):
        """a moving obstacle sample within R_STOP in front (+-100 deg) of the pelvis"""
        D = self.grid.dyn if self.grid is not None else np.zeros((0, 2))
        if not len(D):
            return False
        v = D - np.array(pose[:2])
        d = np.hypot(v[:, 0], v[:, 1])
        b = np.abs(np.vectorize(wrap)(np.arctan2(v[:, 1], v[:, 0]) - pose[2])) if len(D) < 4000 else \
            np.abs((np.arctan2(v[:, 1], v[:, 0]) - pose[2] + np.pi) % (2 * np.pi) - np.pi)
        return bool(((d < R_STOP) & (b < math.radians(100))).any())

    def _update_map(self, pose, dt):
        """every REMAP_S: new dynamic layer; replan when the path ahead is no longer clear"""
        if self.remap is None:
            return
        self.t_map += dt
        if self.t_map < REMAP_S:
            return
        self.t_map = 0.0
        self.grid = self.remap()
        if self.state == "wait":
            self._plan(pose)
            if self.state != "wait":
                self.events.append("path reopened")
            return
        if self.state == "follow":
            ahead = [tuple(pose[:2])] + self.path[self._k + 1:] if hasattr(self, "_k") else self.path
            if not self.grid.path_clear(ahead, pose[:2], self.goal[:2]):
                self.events.append("path blocked by a change in the map: replan")
                self._plan(pose)

    def _stop(self):
        self.cmd = np.zeros(3)
        return self.cmd.copy()

    def step(self, pose, dt):
        self.err = rel(pose, self.goal)
        if not self.active:
            return self._stop()
        self._update_map(pose, dt)
        if self.state == "wait":
            self.t_wait += dt
            if self.t_wait > WAIT_S:
                self.state, self.active, self.blocked = "blocked", False, True
            return self._stop()
        self.t_wait = 0.0
        if self.state == "shift":
            self.t_back += dt
            c = self.shift.step(pose, dt)
            if self.shift.done or self.shift.blocked or self.t_back > SHIFT_S:
                self.events.append(f"shifted, clearance {self.grid.clearance(*pose[:2]):.2f} m: replan")
                self._plan(pose)
            else:
                self.cmd = c
                return self.cmd.copy()
        if self.state in ("follow", "final", "stop"):
            if self._mover_ahead(pose):
                if self.state != "stop":
                    self.events.append("moving obstacle ahead: stop")
                    self._resume = self.state
                self.state = "stop"
                self.t_wait += dt
                return self._stop()
            if self.state == "stop":
                self.state = self._resume
                self.events.append("clear: resume")
                if self.state == "follow":
                    self._plan(pose)
        if self.state == "final":
            c = self.final.step(pose, dt)
            self.t += dt
            if float(np.abs(c[:2]).max()) > 0.08:
                self.pin.append((self.t, pose[0], pose[1]))
                while self.pin and self.pin[0][0] < self.t - PIN_S - 1e-9:
                    self.pin.pop(0)
                if self.t - self.pin[0][0] >= PIN_S - 0.05 and max(
                        math.hypot(x - self.pin[0][1], y - self.pin[0][2]) for _, x, y in self.pin) < PIN_DIST:
                    self.events.append("final approach pinned (not moving): stop")
                    self.state, self.active, self.blocked = "blocked", False, True
                    return self._stop()
            else:
                self.pin = []
            self.cmd, self.mode = c, "final:" + self.final.mode
            self.done = self.final.done
            if self.final.blocked:
                self.state, self.active, self.blocked = "blocked", False, True
                return self._stop()
            if self.done:
                self.state = "done"
            return self.cmd.copy()
        if self.state == "done":           # arrived: stand still (holding with BaseGoal turned a robot standing at a
            self.done = True               # counter back and forth +-15 deg, tilt growing: K01 nav test B)
            return self._stop()
        self.t += dt
        rem = self.remaining(pose)
        # also hand over when the goal itself is close: a robot that overshot the path end turned ~120 deg on the spot
        # between two shelves to face the look-ahead point behind it (store BMK leg 1: hand and knee on the shelf);
        # BaseGoal steps back / sideways there instead of turning
        if rem <= FINAL_HANDOVER or math.hypot(pose[0] - self.goal[0], pose[1] - self.goal[1]) < HANDOVER_DIST:
            self._handover(pose)
            return self.step(pose, 0.0)
        # blocked / lost: no progress along the path for STUCK_S while walking -> replan from here (MAX_REPLANS)
        if self.mode != "walk":       # turning on the spot does not shorten the path: not a lack of progress
            self.prog = []
        self.prog.append((self.t, rem))
        while self.prog and self.prog[0][0] < self.t - STUCK_S - 1e-9:
            self.prog.pop(0)
        if self.t - self.prog[0][0] >= STUCK_S - 0.05 and self.prog[0][1] - rem < STUCK_DIST:
            if self.replans < MAX_REPLANS:
                self.replans += 1
                self.events.append("no progress: replan")
                self._plan(pose)
                if self.state != "follow":
                    return self._stop()
            else:
                self.state, self.active, self.blocked = "blocked", False, True
                return self._stop()
        la = self._lookahead()
        e = wrap(math.atan2(la[1] - pose[1], la[0] - pose[0]) - pose[2])
        if self.mode == "walk" and abs(e) > TURN_ENTER:
            self.mode = "spot"
        elif self.mode == "spot" and abs(e) < TURN_EXIT:
            self.mode = "walk"
        if self.mode == "spot":
            want = np.array([0.0, 0.0, math.copysign(W_NAV, e)])
        else:
            vmax = V_NARROW if self.grid.clearance(*la) < NARROW or self.grid.clearance(*pose[:2]) < NARROW else V_NAV
            want = np.array([vmax * max(0.4, math.cos(e)), 0.0, float(np.clip(1.5 * e, -W_NAV, W_NAV))])
        lim = np.array([ACC, ACC, WACC]) * dt
        self.cmd = np.clip(self.cmd + np.clip(want - self.cmd, -lim, lim), self.lo, self.hi)
        return self.cmd.copy()


# ---------------------------------------------------------------- sampling triangles
def box_triangles(lo, hi):
    """12 triangles (vertex coordinates, local frame) of an axis-aligned box"""
    c = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])], float)
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6),
         (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c[np.array(f)]


def sample_triangles(T, z_lo=Z_LO, z_hi=Z_HI, step=RES / 2):
    """T: (m, 3, 3) world triangles -> (n, 4) samples x, y, z, steep inside the height band.
    Edges are sampled densely (vertical faces project onto them); faces with an xy area are filled."""
    if not len(T):
        return np.zeros((0, 4))
    zmin, zmax = T[:, :, 2].min(1), T[:, :, 2].max(1)
    T = T[(zmax >= z_lo) & (zmin <= z_hi)]
    if not len(T):
        return np.zeros((0, 4))
    nrm = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    ln = np.linalg.norm(nrm, axis=1)
    keep = ln > 1e-12
    T, nrm, ln = T[keep], nrm[keep], ln[keep]
    steep = (np.abs(nrm[:, 2]) / ln) < math.cos(MAX_SLOPE)
    out = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        A, B = T[:, a], T[:, b]
        L = np.maximum(np.linalg.norm(B[:, :2] - A[:, :2], axis=1), np.abs(B[:, 2] - A[:, 2]))
        n = np.maximum(2, np.ceil(L / step).astype(int) + 1)
        rep = np.repeat(np.arange(len(T)), n)
        u = (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)) / np.repeat(n - 1, n)
        P = A[rep] + (B - A)[rep] * u[:, None]
        out.append(np.column_stack([P, steep[rep].astype(float)]))
    A, B, C = T[:, 0], T[:, 1], T[:, 2]
    area = 0.5 * np.abs((B[:, 0] - A[:, 0]) * (C[:, 1] - A[:, 1]) - (C[:, 0] - A[:, 0]) * (B[:, 1] - A[:, 1]))
    for k in np.nonzero(area > step * step)[0]:
        lo = np.minimum(np.minimum(A[k, :2], B[k, :2]), C[k, :2])
        hi = np.maximum(np.maximum(A[k, :2], B[k, :2]), C[k, :2])
        X, Y = np.meshgrid(np.arange(lo[0], hi[0] + step, step), np.arange(lo[1], hi[1] + step, step), indexing="ij")
        Q = np.stack([X.ravel(), Y.ravel()], 1)
        v0, v1, v2 = C[k, :2] - A[k, :2], B[k, :2] - A[k, :2], Q - A[k, :2]
        d00, d01, d11 = v0 @ v0, v0 @ v1, v1 @ v1
        den = d00 * d11 - d01 * d01
        if abs(den) < 1e-12:
            continue
        d20, d21 = v2 @ v0, v2 @ v1
        u = (d11 * d20 - d01 * d21) / den
        v = (d00 * d21 - d01 * d20) / den
        m = (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6)
        z = A[k, 2] + u[m] * (C[k, 2] - A[k, 2]) + v[m] * (B[k, 2] - A[k, 2])
        out.append(np.column_stack([Q[m], z, np.full(m.sum(), float(steep[k]))]))
    S = np.concatenate(out)
    return S[(S[:, 2] >= z_lo) & (S[:, 2] <= z_hi)]


def fan_triangles(counts, idx):
    """faceVertexCounts / faceVertexIndices -> (m, 3) triangle vertex indices (fan triangulation)"""
    tris = []
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    tri3 = counts == 3
    if tri3.any():
        s3 = starts[tri3]
        tris.append(np.stack([idx[s3], idx[s3 + 1], idx[s3 + 2]], 1))
    for s, c in zip(starts[~tri3], counts[~tri3]):
        for k in range(1, c - 1):
            tris.append(np.array([[idx[s], idx[s + k], idx[s + k + 1]]]))
    return np.concatenate(tris) if tris else np.zeros((0, 3), int)


# ---------------------------------------------------------------- Isaac: map from the stage
V_MOVER = 0.08                 # m/s: a body moving faster than this counts as a mover (safety stop)
_STATIC_CACHE = {}             # (stage id, skip) -> static samples, sampled once per process


class MapBuilder:
    """Collects the scene's colliders once; grid(bounds) = static samples (cached) + dynamic bodies now."""

    def __init__(self, stage, skip_prefixes=("/World/Robot",), z_lo=Z_LO, z_hi=Z_HI):
        from pxr import UsdPhysics
        self.stage, self.skip, self.z_lo, self.z_hi = stage, tuple(skip_prefixes), z_lo, z_hi
        self.static_prims, self.moving = [], []      # moving: (prim, body prim, kind "dynamic" | "kinematic")
        for prim in stage.Traverse():
            path = str(prim.GetPath())
            if any(path.startswith(s) for s in self.skip) or not prim.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get() is False:
                continue
            body, kind = _owning_body(prim)
            if body is None:
                self.static_prims.append(prim)
            else:
                self.moving.append((prim, body, kind))
        key = (id(stage), self.skip, z_lo, z_hi)
        if key not in _STATIC_CACHE:
            _STATIC_CACHE[key] = self._sample(self.static_prims, moving=False)
        self.static = _STATIC_CACHE[key]
        self._static_cells = {}

    def _sample(self, prims, moving, per_body=None):
        from pxr import Usd, UsdGeom
        cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                           UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
        xc = UsdGeom.XformCache(Usd.TimeCode.Default())
        out, fixes = [], {}
        for item in prims:
            prim, body, kind = item if moving else (item, None, None)
            Mw = np.array(xc.GetLocalToWorldTransform(prim), float)            # row vectors: p_w = p @ M[:3,:3] + M[3,:3]
            if kind == "dynamic":
                key = str(body.GetPath())
                if key not in fixes:
                    fixes[key] = _physics_fix(body, xc)
                if fixes[key] is not None:
                    Mw = Mw @ fixes[key]
            T = None
            if not moving and prim.IsA(UsdGeom.Mesh):
                mesh = UsdGeom.Mesh(prim)
                P = np.array(mesh.GetPointsAttr().Get() or [], float)
                if len(P):
                    tri = fan_triangles(np.array(mesh.GetFaceVertexCountsAttr().Get(), int),
                                        np.array(mesh.GetFaceVertexIndicesAttr().Get(), int))
                    T = P[tri]
            if T is None:
                bb = cache.ComputeUntransformedBound(prim)
                rng = bb.GetRange()
                if rng.IsEmpty():
                    continue
                lo, hi = np.array(rng.GetMin()), np.array(rng.GetMax())
                if moving and max(hi[0] - lo[0], hi[1] - lo[1]) < MIN_DYN_EXTENT and \
                        _body_extent(body, cache) < MIN_DYN_EXTENT:
                    continue
                T = box_triangles(lo, hi)
                Mb = np.array(bb.GetMatrix(), float)
                T = T @ Mb[:3, :3] + Mb[3, :3]
            Tw = T @ Mw[:3, :3] + Mw[3, :3]
            S = sample_triangles(Tw, self.z_lo, self.z_hi)
            out.append(S)
            if per_body is not None and len(S):
                per_body.setdefault(str(body.GetPath()), []).append(S[:, :2])
        return np.concatenate(out) if out else np.zeros((0, 4))

    def _static_window(self, bounds):
        """static cells of the requested window, cut out of one scene-wide grid built on the first call (the store
        BMK spent 5-8 s per nav_goal re-binning ~12 M static samples for every new window)"""
        if not hasattr(self, "_G"):
            S = self.static
            if len(S):
                lo = np.floor(S[:, :2].min(0) / RES) * RES - 1.0
                hi = S[:, :2].max(0) + 1.0
            else:
                lo, hi = np.array([-1.0, -1.0]), np.array([1.0, 1.0])
            gx0, gy0, gnx, gny = _frame((lo[0], lo[1], hi[0], hi[1]))
            self._G = (gx0, gy0, gnx, gny) + cells_from_samples(S, gx0, gy0, gnx, gny)
        gx0, gy0, gnx, gny, gsteep, gtop = self._G
        i0 = int(round((bounds[0] - gx0) / RES))          # window snapped to the scene grid's lattice
        j0 = int(round((bounds[1] - gy0) / RES))
        x0, y0 = gx0 + i0 * RES, gy0 + j0 * RES
        nx = int(math.ceil((bounds[2] - x0) / RES)) + 1
        ny = int(math.ceil((bounds[3] - y0) / RES)) + 1
        steepz, top = np.full((nx, ny), -np.inf), np.zeros((nx, ny))
        a0, a1 = max(i0, 0), min(i0 + nx, gnx)
        b0, b1 = max(j0, 0), min(j0 + ny, gny)
        if a1 > a0 and b1 > b0:
            steepz[a0 - i0:a1 - i0, b0 - j0:b1 - j0] = gsteep[a0:a1, b0:b1]
            top[a0 - i0:a1 - i0, b0 - j0:b1 - j0] = gtop[a0:a1, b0:b1]
        return x0, y0, nx, ny, steepz, top

    def grid(self, bounds, t=None):
        """t: simulation time (s) for the movers' speed (None: no movers)"""
        x0, y0, nx, ny, steepz, top = self._static_window(bounds)
        per_body = {}
        dyn = self._sample(self.moving, moving=True, per_body=per_body)
        if len(dyn):
            ds, dt_ = cells_from_samples(dyn, x0, y0, nx, ny)
            steepz = np.maximum(steepz, ds)
            top = np.maximum(top, dt_)
        movers = []
        if not hasattr(self, "_prev"):
            self._prev = {}
        for b, parts in per_body.items():
            xy = np.concatenate(parts)
            c = xy.mean(0)
            if t is not None and b in self._prev and t > self._prev[b][0] + 1e-6:
                v = np.linalg.norm(c - self._prev[b][1]) / (t - self._prev[b][0])
                if v > V_MOVER:
                    movers.append(xy)
            if t is not None:
                self._prev[b] = (t, c)
        g = Grid(x0, y0, nx, ny, blocked_cells(steepz, top), top, np.concatenate(movers) if movers else None)
        g.n_static, g.n_dyn, g.n_movers = len(self.static), len(dyn), len(movers)
        return g


def _owning_body(prim):
    """(rigid body prim, "dynamic" | "kinematic") the collider moves with, or (None, None) for static colliders"""
    from pxr import UsdPhysics
    p = prim
    while p and p.IsValid() and str(p.GetPath()) != "/":
        if p.HasAPI(UsdPhysics.RigidBodyAPI):
            api = UsdPhysics.RigidBodyAPI(p)
            if api.GetRigidBodyEnabledAttr().Get() is False:
                return None, None
            return p, ("kinematic" if api.GetKinematicEnabledAttr().Get() else "dynamic")
        p = p.GetParent()
    return None, None


def _body_extent(body, cache):
    r = cache.ComputeWorldBound(body).ComputeAlignedRange()
    if r.IsEmpty():
        return 0.0
    return max(r.GetMax()[0] - r.GetMin()[0], r.GetMax()[1] - r.GetMin()[1])


def _physics_fix(body, xc):
    """4x4 (row vectors) taking the body's USD world pose to its current physics pose, or None"""
    from pxr import Gf
    try:
        from omni.physx import get_physx_interface
        tr = get_physx_interface().get_rigidbody_transformation(str(body.GetPath()))
    except Exception:  # noqa: BLE001
        return None
    if not tr or not tr.get("ret_val", True):
        return None
    pos, rot = tr["position"], tr["rotation"]                 # rotation x, y, z, w
    Mp = Gf.Matrix4d().SetRotate(Gf.Quatd(float(rot[3]), Gf.Vec3d(float(rot[0]), float(rot[1]), float(rot[2]))))
    Mp.SetTranslateOnly(Gf.Vec3d(float(pos[0]), float(pos[1]), float(pos[2])))
    Mu = Gf.Matrix4d(xc.GetLocalToWorldTransform(body)).RemoveScaleShear()
    return np.array(Mu.GetInverse() * Mp, float)


def body_report(mb, t=None):
    """per moving body: centre of its map samples, its physics position and its USD position (debug / tests)"""
    from pxr import Usd, UsdGeom
    per = {}
    mb._sample(mb.moving, moving=True, per_body=per)
    xc = UsdGeom.XformCache(Usd.TimeCode.Default())
    out = []
    for prim, body, kind in mb.moving:
        b = str(body.GetPath())
        if b in [o[0] for o in out] or b not in per:
            continue
        c = np.concatenate(per[b]).mean(0)
        usd = np.array(xc.GetLocalToWorldTransform(body).ExtractTranslation())[:2]
        phys = None
        try:
            from omni.physx import get_physx_interface
            tr = get_physx_interface().get_rigidbody_transformation(b)
            if tr and tr.get("ret_val", True):
                phys = np.array(tr["position"][:2], float)
        except Exception:  # noqa: BLE001
            pass
        out.append((b, kind, c, phys, usd))
    return out


def grid_png(g, path, marks=(), scale=4):
    """blocked cells dark, R_BLOCK band orange, walkable raised surfaces blue-ish, marks = [(x, y, (r, g, b))]"""
    from PIL import Image, ImageDraw
    img = np.full((g.nx, g.ny, 3), 255, np.uint8)
    img[g.top > 0.01] = (200, 220, 255)
    img[g.dist < R_SOFT] = (235, 235, 200)
    img[g.dist < R_BLOCK] = (240, 180, 120)
    img[g.occ] = (60, 60, 60)
    im = Image.fromarray(np.transpose(img, (1, 0, 2))[::-1]).resize((g.nx * scale, g.ny * scale), Image.NEAREST)
    dr = ImageDraw.Draw(im)
    for x, y, col in marks:
        px, py = (x - g.x0) / RES * scale, (g.ny - 1 - (y - g.y0) / RES) * scale
        dr.ellipse([px - 6, py - 6, px + 6, py + 6], outline=col, width=3)
    im.save(path)
