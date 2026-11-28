"""Navigation layer for the walking G1: occupancy map from the scene's colliders, A* path, path following.

Runner action "nav_goal" = [dx, dy, dyaw] (same frame and semantics as base_goal: relative to the pelvis when the
action arrives). The runner builds a 2D map of everything the robot could hit (collision prims between NAV_Z_LO and
NAV_Z_HI, dynamic bodies at their current physics pose), plans a path that keeps the pelvis away from obstacles, walks it
with a pure-pursuit follower (forward walking + in-place turns: what SONIC does well) and hands the last
FINAL_HANDOVER metres to BaseGoal for the final position and heading.

Pieces (plain numpy / scipy, testable without Isaac):
  Grid.from_footprints(polys)  occupancy grid (RES m cells) + distance to the nearest obstacle (m)
  Grid.plan(start, goal)       A* over 8-connected cells; cost grows near obstacles, cells closer than R_BLOCK are
                               not entered (start / goal inside the margin are escaped / approached at high cost)
  Navigator                    same interface as base_goal.BaseGoal (step / done / blocked / active / err / cmd ...)
  footprints_from_stage()      Isaac: collider footprints (xy convex polygons) from the USD stage + physics poses
"""
import heapq
import math

import numpy as np

from tools.g1.base_goal import BaseGoal, compose, rel, wrap

RES = 0.05                    # m per cell
NAV_Z_LO, NAV_Z_HI = 0.04, 1.75   # obstacle height band (m): what a walking G1 (arms included) can hit; floor excluded
R_BLOCK = 0.36                # pelvis never closer than this to an obstacle: shoulder / hand half width ~0.25 + walking
                              # sway ~0.1 (bench: 0.7 m corridors scraped the hands, 0.8 m doors passed). 0.27 let a path
                              # squeeze past the K03 cart and the robot hit the island and fell (kosmo_nav1)
ESCAPE = 0.6                  # cells closer than R_BLOCK are usable only this close to the start / goal (to get out of /
                              # into a stand point next to furniture), never in between
R_SOFT = 0.65                 # extra cost inside this distance: paths keep to the middle of aisles / doors
W_SOFT = 8.0                  # cost weight of the soft band
R_TOUCH = 0.12                # start / goal closer than this are inside an obstacle: no path
LOOKAHEAD = 0.45              # m, pure pursuit
V_NAV, W_NAV = 0.35, 0.5
TURN_ENTER, TURN_EXIT = math.radians(40), math.radians(12)
FINAL_HANDOVER = 0.5          # m of path left -> BaseGoal takes the final position + heading
STUCK_S, STUCK_DIST, MAX_REPLANS = 4.0, 0.03, 2
NAV_MARGIN = 6.0              # m around start and goal covered by the runner's map
ACC, WACC = 0.5, 1.0


class Grid:
    def __init__(self, x0, y0, nx, ny, occ):
        from scipy.ndimage import distance_transform_edt
        self.x0, self.y0, self.nx, self.ny = x0, y0, nx, ny
        self.occ = occ
        self.dist = distance_transform_edt(~occ) * RES        # m to the nearest occupied cell centre

    @classmethod
    def from_footprints(cls, polys, bounds=None, margin=1.5, points=None):
        """polys: list of (k, 2) arrays, convex xy polygons. points: (n, 2) occupied sample points (rasterised meshes).
        bounds: (xmin, ymin, xmax, ymax); default = everything + margin."""
        if bounds is None:
            parts = list(polys) + ([points] if points is not None and len(points) else [])
            pts = np.concatenate(parts) if parts else np.zeros((1, 2))
            bounds = (pts[:, 0].min() - margin, pts[:, 1].min() - margin, pts[:, 0].max() + margin,
                      pts[:, 1].max() + margin)
        x0, y0 = bounds[0], bounds[1]
        nx = int(math.ceil((bounds[2] - x0) / RES)) + 1
        ny = int(math.ceil((bounds[3] - y0) / RES)) + 1
        occ = np.zeros((nx, ny), bool)
        for P in polys:
            P = np.asarray(P, float)
            i0, j0 = np.floor((P.min(0) - (x0, y0)) / RES).astype(int)
            i1, j1 = np.ceil((P.max(0) - (x0, y0)) / RES).astype(int)
            i0, j0, i1, j1 = max(i0, 0), max(j0, 0), min(i1, nx - 1), min(j1, ny - 1)
            if i1 < i0 or j1 < j0:
                continue
            xs = x0 + np.arange(i0, i1 + 1) * RES
            ys = y0 + np.arange(j0, j1 + 1) * RES
            X, Y = np.meshgrid(xs, ys, indexing="ij")
            inside = np.ones(X.shape, bool)
            sign = None
            for k in range(len(P)):
                ax, ay = P[k]
                bx, by = P[(k + 1) % len(P)]
                cr = (bx - ax) * (Y - ay) - (by - ay) * (X - ax)
                if sign is None:      # orientation from the polygon's signed area
                    area = sum(P[m][0] * P[(m + 1) % len(P)][1] - P[(m + 1) % len(P)][0] * P[m][1]
                               for m in range(len(P)))
                    sign = 1.0 if area >= 0 else -1.0
                inside &= sign * cr >= -1e-9
            # thin obstacles (thinner than a cell) still mark the cells they cross
            if not inside.any():
                c = np.clip(np.round((P.mean(0) - (x0, y0)) / RES).astype(int), 0, [nx - 1, ny - 1])
                occ[c[0], c[1]] = True
            occ[i0:i1 + 1, j0:j1 + 1] |= inside
        if points is not None and len(points):
            ij = np.round((np.asarray(points, float) - (x0, y0)) / RES).astype(int)
            ok = (ij[:, 0] >= 0) & (ij[:, 0] < nx) & (ij[:, 1] >= 0) & (ij[:, 1] < ny)
            occ[ij[ok, 0], ij[ok, 1]] = True
        return cls(x0, y0, nx, ny, occ)

    def cell(self, x, y):
        return (int(round((x - self.x0) / RES)), int(round((y - self.y0) / RES)))

    def xy(self, i, j):
        return (self.x0 + i * RES, self.y0 + j * RES)

    def inside(self, i, j):
        return 0 <= i < self.nx and 0 <= j < self.ny

    def clearance(self, x, y):
        i, j = self.cell(x, y)
        return float(self.dist[i, j]) if self.inside(i, j) else 0.0

    def _cost(self, d):
        """per-metre cost of a cell at distance d from obstacles (inf when blocked)"""
        if d < R_TOUCH:
            return math.inf
        if d < R_BLOCK:
            return 60.0                               # only to get out of / into a tight start / goal
        return 1.0 + (W_SOFT * ((R_SOFT - d) / (R_SOFT - R_BLOCK)) ** 2 if d < R_SOFT else 0.0)

    def plan(self, start, goal):
        """start, goal: (x, y). Returns a list of (x, y) waypoints (start .. goal) or None."""
        s, g = self.cell(*start), self.cell(*goal)
        if not (self.inside(*s) and self.inside(*g)):
            return None
        if self.dist[s] < R_TOUCH or self.dist[g] < R_TOUCH:
            return None
        cost = np.vectorize(self._cost, otypes=[float])(self.dist)
        I, J = np.meshgrid(np.arange(self.nx), np.arange(self.ny), indexing="ij")
        near = (np.hypot(I - s[0], J - s[1]) * RES <= ESCAPE) | (np.hypot(I - g[0], J - g[1]) * RES <= ESCAPE)
        cost[(self.dist < R_BLOCK) & ~near] = math.inf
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

    def _free_line(self, a, b, need):
        """straight a -> b keeps clearance >= need and never enters a cell the planner may not use"""
        n = max(2, int(math.hypot(b[0] - a[0], b[1] - a[1]) / (RES / 2)) + 1)
        for t in np.linspace(0.0, 1.0, n):
            x, y = a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1])
            i, j = self.cell(x, y)
            if not self.inside(i, j) or math.isinf(self._costm[i, j]) or self.clearance(x, y) < need - 1e-6:
                return False
        return True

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


def path_length(pts):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))


class Navigator:
    """Follows a planned path, then BaseGoal for the final pose. Same interface as BaseGoal for the runner."""

    def __init__(self, lim_lo, lim_hi):
        self.lo, self.hi = np.asarray(lim_lo, float), np.asarray(lim_hi, float)
        self.final = BaseGoal(lim_lo, lim_hi)
        self.anchor, self.goal, self.active, self.done, self.blocked = None, None, False, False, False
        self.cmd = np.zeros(3)
        self.mode, self.err = "idle", [0.0, 0.0, 0.0]
        self.path, self.grid, self.state = [], None, "idle"   # state: follow | final | done | no_path | blocked
        self.replans, self.t, self.prog = 0, 0.0, []

    def start(self, pose):
        if self.anchor is None:
            self.anchor = tuple(pose)

    def odom(self, pose):
        return rel(self.anchor, pose) if self.anchor is not None else [0.0, 0.0, 0.0]

    def cancel(self):
        self.active = False
        self.final.cancel()

    def set(self, pose, delta, grid):
        d = list(np.asarray(delta, dtype=float).reshape(-1, 3)[-1])
        self.anchor = tuple(pose)
        self.goal = compose(self.anchor, d)
        self.grid, self.replans = grid, 0
        self.active, self.done, self.blocked = True, False, False
        self.cmd = np.zeros(3)
        self._plan(pose)

    def _plan(self, pose):
        self.t, self.prog = 0.0, []
        p = self.grid.plan(pose[:2], self.goal[:2]) if self.grid is not None else None
        if p is None:
            self.state, self.path, self.active, self.blocked = "no_path", [], False, True
            return
        self.path = p
        self.state, self.mode = "follow", "walk"
        if path_length(p) <= FINAL_HANDOVER:
            self._handover(pose)

    def _handover(self, pose):
        self.state = "final"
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

    def step(self, pose, dt):
        self.err = rel(pose, self.goal)
        if not self.active:
            self.cmd = np.zeros(3)
            return self.cmd.copy()
        if self.state == "final":
            c = self.final.step(pose, dt)
            self.cmd, self.mode = c, "final:" + self.final.mode
            self.done = self.final.done
            if self.final.blocked:
                self.state, self.active, self.blocked = "blocked", False, True
                self.cmd = np.zeros(3)
            elif self.done:
                self.state = "done"
            return self.cmd.copy()
        self.t += dt
        rem = self.remaining(pose)
        if rem <= FINAL_HANDOVER:
            self._handover(pose)
            return self.step(pose, 0.0)
        # blocked / lost: no progress along the path for STUCK_S -> replan from here (MAX_REPLANS), then give up
        if self.mode != "walk":       # turning on the spot does not shorten the path: not a lack of progress
            self.prog = []
        self.prog.append((self.t, rem))
        while self.prog and self.prog[0][0] < self.t - STUCK_S - 1e-9:
            self.prog.pop(0)
        if self.t - self.prog[0][0] >= STUCK_S - 0.05 and self.prog[0][1] - rem < STUCK_DIST:
            if self.replans < MAX_REPLANS:
                self.replans += 1
                self._plan(pose)
                if not self.active:
                    self.cmd = np.zeros(3)
                    return self.cmd.copy()
            else:
                self.state, self.active, self.blocked = "blocked", False, True
                self.cmd = np.zeros(3)
                return self.cmd.copy()
        la = self._lookahead()
        e = wrap(math.atan2(la[1] - pose[1], la[0] - pose[0]) - pose[2])
        if self.mode == "walk" and abs(e) > TURN_ENTER:
            self.mode = "spot"
        elif self.mode == "spot" and abs(e) < TURN_EXIT:
            self.mode = "walk"
        if self.mode == "spot":
            want = np.array([0.0, 0.0, math.copysign(W_NAV, e)])
        else:
            v = V_NAV * max(0.4, math.cos(e))
            want = np.array([v, 0.0, float(np.clip(1.5 * e, -W_NAV, W_NAV))])
        lim = np.array([ACC, ACC, WACC]) * dt
        self.cmd = np.clip(self.cmd + np.clip(want - self.cmd, -lim, lim), self.lo, self.hi)
        return self.cmd.copy()


# ---------------------------------------------------------------- Isaac: footprints from the stage
def footprints_from_stage(stage, skip_prefixes=("/World/Robot",), z_lo=NAV_Z_LO, z_hi=NAV_Z_HI):
    """Convex xy footprints of every collider whose world bounds overlap [z_lo, z_hi].
    Colliders of dynamic rigid bodies are moved to the body's current physics pose (the USD pose of a simulated body
    is not updated by physics). Returns (polys, names)."""
    from pxr import Gf, Usd, UsdGeom, UsdPhysics
    try:
        from omni.physx import get_physx_interface
        px = get_physx_interface()
    except Exception:  # noqa: BLE001
        px = None
    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                       UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide])
    xcache = UsdGeom.XformCache(Usd.TimeCode.Default())
    body_fix = {}

    def correction(prim):
        """physics pose * inverse(USD pose) of the dynamic rigid body owning prim, or None"""
        p = prim
        while p and p.IsValid() and str(p.GetPath()) != "/":
            if p.HasAPI(UsdPhysics.RigidBodyAPI):
                en = UsdPhysics.RigidBodyAPI(p).GetRigidBodyEnabledAttr().Get()
                kin = UsdPhysics.RigidBodyAPI(p).GetKinematicEnabledAttr().Get()
                if en is False or kin:
                    return None
                key = str(p.GetPath())
                if key not in body_fix:
                    M = None
                    if px is not None:
                        try:
                            tr = px.get_rigidbody_transformation(key)
                            if tr and tr.get("ret_val", True):
                                pos, rot = tr["position"], tr["rotation"]     # rot: x, y, z, w
                                Mp = Gf.Matrix4d().SetTranslateOnly(Gf.Vec3d(*pos))
                                Mp.SetRotateOnly(Gf.Quatd(float(rot[3]), Gf.Vec3d(float(rot[0]), float(rot[1]),
                                                                                    float(rot[2]))))
                                Mu = xcache.GetLocalToWorldTransform(p)
                                Mu_n = Gf.Matrix4d(Mu).RemoveScaleShear()
                                M = Mu_n.GetInverse() * Mp     # row-vector convention: x * Mu^-1 * Mp
                        except Exception:  # noqa: BLE001
                            M = None
                    body_fix[key] = M
                return body_fix[key]
            p = p.GetParent()
        return None

    polys, names, pts = [], [], []
    for prim in stage.Traverse():
        path = str(prim.GetPath())
        if any(path.startswith(s) for s in skip_prefixes) or not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if not prim.IsA(UsdGeom.Boundable) and not prim.IsA(UsdGeom.Imageable):
            continue
        en = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
        if en is False:
            continue
        bb = cache.ComputeUntransformedBound(prim)
        rng = bb.GetRange()
        if rng.IsEmpty():
            continue
        M = bb.GetMatrix() * xcache.GetLocalToWorldTransform(prim)
        fix = correction(prim)
        if fix is not None:
            M = M * fix
        lo, hi = rng.GetMin(), rng.GetMax()
        big = (hi[0] - lo[0]) * (hi[1] - lo[1]) > BIG_FOOTPRINT or (hi[0] - lo[0]) * (hi[2] - lo[2]) > BIG_FOOTPRINT \
            or (hi[1] - lo[1]) * (hi[2] - lo[2]) > BIG_FOOTPRINT
        if big and fix is None and prim.IsA(UsdGeom.Mesh) and path in _MESH_CACHE:
            pts.append(_MESH_CACHE[path])
            names.append(path + " (mesh, cached)")
            continue
        if big and fix is None and prim.IsA(UsdGeom.Mesh):
            # a large static mesh (the store shell: walls, counters, floor in one mesh) -> its triangles, not its box
            mesh = UsdGeom.Mesh(prim)
            P = np.array(mesh.GetPointsAttr().Get() or [], float)
            if len(P):
                Mw = np.array(xcache.GetLocalToWorldTransform(prim), float)       # row-vector 4x4
                Pw = P @ Mw[:3, :3] + Mw[3, :3]
                tris = fan_triangles(np.array(mesh.GetFaceVertexCountsAttr().Get(), int),
                                     np.array(mesh.GetFaceVertexIndicesAttr().Get(), int))
                _MESH_CACHE[path] = rasterise_triangles(Pw, tris, z_lo, z_hi)
                pts.append(_MESH_CACHE[path])
                names.append(path + " (mesh)")
            continue
        corners = np.array([M.Transform(Gf.Vec3d(x, y, z)) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                            for z in (lo[2], hi[2])], float)
        if corners[:, 2].max() < z_lo or corners[:, 2].min() > z_hi:
            continue
        xy = corners[:, :2]
        polys.append(convex_hull(xy))
        names.append(path)
    return polys, names, (np.concatenate(pts) if pts else np.zeros((0, 2)))


_MESH_CACHE = {}              # static big meshes, rasterised once per process
BIG_FOOTPRINT = 4.0           # m^2: a collider whose bounding box face is larger is rasterised triangle by triangle


def fan_triangles(counts, idx):
    """faceVertexCounts / faceVertexIndices -> (m, 3) triangle vertex indices (fan triangulation)"""
    tris, off = [], 0
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    tri3 = counts == 3
    if tri3.any():
        s3 = starts[tri3]
        tris.append(np.stack([idx[s3], idx[s3 + 1], idx[s3 + 2]], 1))
    for s, c in zip(starts[~tri3], counts[~tri3]):
        for k in range(1, c - 1):
            tris.append(np.array([[idx[s], idx[s + k], idx[s + k + 1]]]))
    return np.concatenate(tris) if tris else np.zeros((0, 3), int)


def rasterise_triangles(Pw, tris, z_lo, z_hi, step=RES / 2):
    """xy sample points covering every triangle that overlaps the height band [z_lo, z_hi]
    (its part inside the band: edges sampled densely, large horizontal faces filled)."""
    T = Pw[tris]                                          # (m, 3, 3)
    zmin, zmax = T[:, :, 2].min(1), T[:, :, 2].max(1)
    T = T[(zmax >= z_lo) & (zmin <= z_hi)]
    if not len(T):
        return np.zeros((0, 2))
    out = []
    # edges: n samples per edge from its xy length
    for a, b in ((0, 1), (1, 2), (2, 0)):
        A, B = T[:, a, :2], T[:, b, :2]
        L = np.linalg.norm(B - A, axis=1)
        n = np.maximum(2, np.ceil(L / step).astype(int) + 1)
        rep_ = np.repeat(np.arange(len(T)), n)
        u = np.concatenate([np.linspace(0, 1, k) for k in n]) if len(n) < 20000 else \
            (np.arange(n.sum()) - np.repeat(np.cumsum(n) - n, n)) / np.repeat(n - 1, n)
        out.append(A[rep_] + (B - A)[rep_] * u[:, None])
    # interiors of triangles with a real xy area (tables, shelves): grid fill
    A, B, C = T[:, 0, :2], T[:, 1, :2], T[:, 2, :2]
    area = 0.5 * np.abs((B[:, 0] - A[:, 0]) * (C[:, 1] - A[:, 1]) - (C[:, 0] - A[:, 0]) * (B[:, 1] - A[:, 1]))
    for k in np.nonzero(area > step * step)[0]:
        lo, hi = np.minimum(np.minimum(A[k], B[k]), C[k]), np.maximum(np.maximum(A[k], B[k]), C[k])
        xs, ys = np.arange(lo[0], hi[0] + step, step), np.arange(lo[1], hi[1] + step, step)
        X, Y = np.meshgrid(xs, ys, indexing="ij")
        Q = np.stack([X.ravel(), Y.ravel()], 1)
        v0, v1, v2 = C[k] - A[k], B[k] - A[k], Q - A[k]
        d00, d01, d11 = v0 @ v0, v0 @ v1, v1 @ v1
        d20, d21 = v2 @ v0, v2 @ v1
        den = d00 * d11 - d01 * d01
        if abs(den) < 1e-12:
            continue
        u = (d11 * d20 - d01 * d21) / den
        v = (d00 * d21 - d01 * d20) / den
        out.append(Q[(u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6)])
    return np.concatenate(out) if out else np.zeros((0, 2))


def convex_hull(pts):
    """Andrew's monotone chain, counter-clockwise, (k, 2) array"""
    P = sorted(set((round(float(x), 5), round(float(y), 5)) for x, y in pts))
    if len(P) <= 2:
        return np.array(P, float)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lower, upper = [], []
    for p in P:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(P):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    return np.array(lower[:-1] + upper[:-1], float)
