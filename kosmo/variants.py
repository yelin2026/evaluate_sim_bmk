"""Seeded initial-state variants of the Kosmo task layouts (BMK 3).

    python3 kosmo/variants.py --task open_microwave --layout L2 --seeds 0-19      # plain python3 (pxr) in geniesim4
    python3 kosmo/variants.py --all --seeds 0-19 [--manifest out.json]
    python3 kosmo/variants.py --task ... --layout L0 --zero                         # check the unperturbed layout only

For (task, layout, seed) it writes <kosmo>/tasks/<task>/variants/<L>_s<seed:04d>.usda: an over layer that sublayers
../<L>.usda and only re-poses things (robot, task objects, cart) or adds distractors. Same seed -> same file.
Root customLayerData:
  layout_json               the layout dict with the sampled values (robot_xy, microwave, orange_xy/z, drinks, goal...)
  init_joint_positions_deg  copied from the layout
  variant_json              {task, layout, seed, base, tries, samples: {...}, config_sha}
Ranges: kosmo/variant_cfg/{common,<task>}.yaml. Every sample is checked geometrically before it is written:
  - objects on surfaces: footprint on free cells of tasks/free_space.json (cells under the movable scene objects'
    original poses are freed, the movable objects are then checked pairwise instead)
  - no overlap between movable objects / distractors (z ranges overlapping), gap >= pair_gap_m
  - robot (and cart) disc/rect not on counter/table cells
  - microwave: door sweep 0..106 deg clear of surface obstacles, objects and the robot; stance in front of the door
Physics settling is checked separately (kosmo/validate_variants.py, Isaac Sim).
Run with --kosmo to point at another scene root. Does not touch build_tasks.py or the layout files.
"""
import argparse
import copy
import hashlib
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
import yaml
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, Vt

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from layouts import BOTTLE_HALF, TASKS as LAYOUTS  # noqa: E402

DEFAULT_KOSMO = "/geniesim_assets/background/kosmo_appliances"
PELVIS_Z = 0.793            # as build_tasks.py
ROBOT_ROOT_JOINT = "root_joint"
SCENE_MOVABLES = ["Microwave", "KettleFrontLeft", "KettleFrontRight", "KettleRearLeft", "KettleRearRight"]
TASK_MOVABLES = ["Orange", "GrapeJuice", "OrangeJuice", "Cola", "ShoppingCart"]
OBSTACLE_Z = (0.30, 1.60)
FLAT_TOL = 0.006            # |hit - surface z| for a free cell (as free_space_probe.py)
LIFT_BAND = 0.02            # hits within this of the surface count as surface when lifting objects onto bumps
OVERHEAD_DZ = 0.70          # hits this far above the surface are wall cabinets over it   # grid hit heights that block the robot / cart (above: overhead shelves, ignore)


# ------------------------------------------------------------------ small geometry
def rot(yaw_deg):
    a = math.radians(yaw_deg)
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def wrap(deg):
    return (deg + 180.0) % 360.0 - 180.0


class Shape:
    """2D footprint in the object frame: circle (cx, cy, r) or rect (cx, cy, hx, hy)."""

    def __init__(self, kind, c, a, b=None):
        self.kind, self.c, self.a, self.b = kind, np.asarray(c, float), float(a), (float(b) if b is not None else None)

    def poly(self, pose, inflate=0.0):
        x, y, yaw = pose
        if self.kind == "circle":
            n = 16
            r = (self.a + inflate) / math.cos(math.pi / n)
            loc = np.array([[r * math.cos(2 * math.pi * k / n), r * math.sin(2 * math.pi * k / n)] for k in range(n)])
        else:
            hx, hy = self.a + inflate, self.b + inflate
            loc = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]])
        return (loc + self.c) @ rot(yaw).T + [x, y]

    def points(self, pose, step=0.01):
        x, y, yaw = pose
        if self.kind == "circle":
            g = np.arange(-self.a, self.a + 1e-9, step)
            P = np.array([[u, v] for u in g for v in g if u * u + v * v <= self.a ** 2])
        else:
            gx, gy = np.arange(-self.a, self.a + 1e-9, step), np.arange(-self.b, self.b + 1e-9, step)
            P = np.array([[u, v] for u in gx for v in gy])
        return (P + self.c) @ rot(yaw).T + [x, y]

    def centre(self, pose):
        return self.c @ rot(pose[2]).T + pose[:2]


def sat_overlap(A, B):
    for P in (A, B):
        for i in range(len(P)):
            e = P[(i + 1) % len(P)] - P[i]
            n = np.array([-e[1], e[0]])
            a, b = A @ n, B @ n
            if a.max() < b.min() or b.max() < a.min():
                return False
    return True


def point_in_poly(p, P):
    return sat_overlap(np.array([p, p + [1e-6, 0], p + [0, 1e-6]]), P)


def pair_gap(sa, pa, sb, pb):
    """exact gap for circle pairs, None otherwise"""
    if sa.kind == sb.kind == "circle":
        return float(np.linalg.norm(sa.centre(pa) - sb.centre(pb)) - sa.a - sb.a)
    return None


def shapes_clash(sa, pa, sb, pb, gap, base_gap=None, base_clash=False):
    g = pair_gap(sa, pa, sb, pb)
    if g is not None:
        need = gap if base_gap is None else min(gap, base_gap - 1e-4)
        return g < need
    if base_clash:  # already within the gap in the hand layout: only require no actual overlap
        return sat_overlap(sa.poly(pa), sb.poly(pb))
    return sat_overlap(sa.poly(pa, gap / 2), sb.poly(pb, gap / 2))


# ------------------------------------------------------------------ free-space grid
class Grid:
    def __init__(self, path):
        d = json.load(open(path))
        self.R = {}
        for name, r in d.items():
            hits = np.array(r["hits"], float)
            # free_space.json marks a cell free when the hit is within 6 mm of the surface. Here also: covered from
            # above by the wall cabinets (ray hits > z + 0.7 m; the counter under them can't be seen from above and is
            # assumed clear - the physics check catches clutter)
            flat = np.abs(hits - r["z"]) < FLAT_TOL
            free = flat | (hits > r["z"] + OVERHEAD_DZ)
            self.R[name] = dict(x0=r["x0"], y0=r["y0"], step=r["step"], z=r["z"], free=free, flat=flat, hits=hits)

    def copy(self):
        g = copy.copy(self)
        g.R = {k: dict(v, free=v["free"].copy(), flat=v["flat"].copy()) for k, v in self.R.items()}
        return g

    def idx(self, r, p):
        i = int(round((p[0] - r["x0"]) / r["step"]))
        j = int(round((p[1] - r["y0"]) / r["step"]))
        if 0 <= i < r["free"].shape[0] and 0 <= j < r["free"].shape[1]:
            return i, j
        return None

    def surface(self, p, z_bottom, tol=0.02):
        """region whose surface height matches z_bottom and whose grid contains p"""
        for name, r in self.R.items():
            if abs(r["z"] - z_bottom) < tol and self.idx(r, p) is not None:
                return name
        return None

    def free_frac(self, region, pts, strict=False):
        """fraction of pts on free cells; strict: only cells actually seen flat (not hidden under wall cabinets)"""
        r = self.R[region]
        key = "flat" if strict else "free"
        ok = 0
        for p in pts:
            ij = self.idx(r, p)
            ok += bool(ij is not None and r[key][ij])
        return ok / max(1, len(pts))

    def unblock(self, pts):
        for r in self.R.values():
            for p in pts:
                ij = self.idx(r, p)
                if ij is not None and abs(r["hits"][ij] - r["z"]) < 0.40:  # only cells on/over this surface
                    r["free"][ij] = True
                    r["flat"][ij] = True

    def local_top(self, region, pts):
        """highest surface hit under pts (within LIFT_BAND of the region height); the scanned tops are not flat"""
        r = self.R[region]
        top = -1e9
        for p in pts:
            ij = self.idx(r, p)
            if ij is not None and abs(r["hits"][ij] - r["z"]) < LIFT_BAND:
                top = max(top, r["hits"][ij])
        return top if top > -1e8 else None

    def obstacle_cells(self, pts):
        """points standing on counter / table bodies (for floor things: robot, cart)"""
        n = 0
        for p in pts:
            for r in self.R.values():
                ij = self.idx(r, p)
                if ij is not None and OBSTACLE_Z[0] < r["hits"][ij] < OBSTACLE_Z[1]:
                    n += 1
                    break
        return n

    def surface_blocked(self, region, p, z_top):
        """True when p is over the region and something stands on the surface there (below z_top)"""
        r = self.R[region]
        ij = self.idx(r, p)
        if ij is None or r["free"][ij]:
            return False
        h = r["hits"][ij]
        return r["z"] + 0.006 < h < z_top


# ------------------------------------------------------------------ scene facts (read once per layout)
def world_pose(prim):
    M = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    t = M.ExtractTranslation()
    x_axis = M.TransformDir(Gf.Vec3d(1, 0, 0))
    return M, np.array([t[0], t[1], t[2]]), math.degrees(math.atan2(x_axis[1], x_axis[0]))


def local_rect(bc, prim):
    r = bc.ComputeUntransformedBound(prim).ComputeAlignedRange()
    lo, hi = r.GetMin(), r.GetMax()
    return Shape("rect", ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2), (hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2), \
        (float(lo[2]), float(hi[2]))


class Obj:
    def __init__(self, name, M, pos, yaw, shape, zr):
        self.name, self.M, self.pos, self.yaw, self.shape = name, M, pos, yaw, shape
        self.zr = (pos[2] + zr[0], pos[2] + zr[1])   # world z range (upright objects)
        self.pose = np.array([pos[0], pos[1], yaw])   # current (sampled) pose
        self.moved = False
        self.static = False

    def base_pose(self):
        return np.array([self.pos[0], self.pos[1], self.yaw])


def read_layout(kosmo, task, L, fp_cfg):
    stage = Usd.Stage.Open(str(kosmo / "tasks" / task / f"{L}.usda"))
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    objs = {}
    for name in SCENE_MOVABLES + TASK_MOVABLES:
        p = stage.GetPrimAtPath(f"/World/Objects/{name}")
        # physics_overrides.usda holds overs for every task's objects; only objects defined in this task count
        if not p.IsValid() or not p.IsDefined() or bc.ComputeUntransformedBound(p).GetRange().IsEmpty():
            continue
        M, pos, yaw = world_pose(p)
        shape, zr = local_rect(bc, p)
        f = fp_cfg.get(name)
        if f and "circle" in f:
            shape = Shape("circle", (0, 0), f["circle"])
        objs[name] = Obj(name, M, pos, yaw, shape, zr)
    # every other rigid scene object under /World/Objects (boxes, signs on the island ...) is a static obstacle
    for p in stage.GetPrimAtPath("/World/Objects").GetChildren():
        n = p.GetName()
        if n in objs or not p.IsDefined() or not any(q.HasAPI(UsdPhysics.RigidBodyAPI) for q in Usd.PrimRange(p)) \
                or bc.ComputeUntransformedBound(p).GetRange().IsEmpty():
            continue
        M, pos, yaw = world_pose(p)
        shape, zr = local_rect(bc, p)
        objs[n] = Obj(n, M, pos, yaw, shape, zr)
        objs[n].static = True
    door = None
    if "Microwave" in objs:
        mw = stage.GetPrimAtPath("/World/Objects/Microwave")
        j = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath("/World/Objects/Microwave/Model/Joints/door_hinge"))
        cab = stage.GetPrimAtPath(j.GetBody0Rel().GetTargets()[0])
        hinge_w = UsdGeom.Xformable(cab).ComputeLocalToWorldTransform(0).Transform(Gf.Vec3d(*j.GetLocalPos0Attr().Get()))
        hinge = objs["Microwave"].M.GetInverse().Transform(hinge_w)
        dr = bc.ComputeRelativeBound(stage.GetPrimAtPath(j.GetBody1Rel().GetTargets()[0]), mw).ComputeAlignedRange()
        sgn = 1.0 if hinge[0] < (dr.GetMin()[0] + dr.GetMax()[0]) / 2 else -1.0
        length = max(abs(dr.GetMax()[0] - hinge[0]), abs(dr.GetMin()[0] - hinge[0]))
        door = dict(hinge=np.array([hinge[0], hinge[1]]), sgn=sgn, length=float(length),
                    front_y=float(dr.GetMin()[1]))
    robot = stage.GetPrimAtPath("/World/Robot")
    _, rpos, ryaw = world_pose(robot)
    data = stage.GetRootLayer().customLayerData
    task_cd = dict(stage.GetPrimAtPath("/World/Task").GetCustomDataByKey("task") or {})
    return dict(objs=objs, door=door, robot=np.array([rpos[0], rpos[1], ryaw]), layer_data=dict(data),
                layout=json.loads(data["layout_json"]), task_cd=task_cd)


def scene_base_footprints(kosmo, fp_cfg):
    """footprint points of the movable scene objects at their scene.usda poses (cells to free in the grid)"""
    stage = Usd.Stage.Open(str(kosmo / "scene.usda"))
    bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
    pts = []
    for name in SCENE_MOVABLES:
        p = stage.GetPrimAtPath(f"/World/Objects/{name}")
        if not p.IsValid():
            continue
        _, pos, yaw = world_pose(p)
        shape, _ = local_rect(bc, p)
        sh = Shape("rect", shape.c, shape.a + 0.015, shape.b + 0.015)  # + scan / ray margin
        pts.append(sh.points((pos[0], pos[1], yaw)))
    return np.concatenate(pts)


_ASSET_CACHE = {}


def asset_info(assets_root, rel_path):
    if rel_path not in _ASSET_CACHE:
        st = Usd.Stage.Open(str(assets_root / rel_path))
        bc = UsdGeom.BBoxCache(Usd.TimeCode.Default(), ["default", "render"])
        r = bc.ComputeWorldBound(st.GetDefaultPrim()).ComputeAlignedRange()
        lo, hi = r.GetMin(), r.GetMax()
        _ASSET_CACHE[rel_path] = dict(shape=Shape("rect", ((lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2),
                                                  (hi[0] - lo[0]) / 2, (hi[1] - lo[1]) / 2),
                                      z0=float(lo[2]), h=float(hi[2] - lo[2]))
    return _ASSET_CACHE[rel_path]


# ------------------------------------------------------------------ config
def deep_merge(a, b):
    out = dict(a)
    for k, v in (b or {}).items():
        out[k] = deep_merge(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def load_cfg(task, layout):
    c = yaml.safe_load(open(HERE / "variant_cfg" / "common.yaml"))
    t = yaml.safe_load(open(HERE / "variant_cfg" / f"{task}.yaml"))
    per = (t.pop("layouts", None) or {}).get(layout, {})
    cfg = deep_merge(deep_merge(c, t), per)
    sha = hashlib.sha256(json.dumps(cfg, sort_keys=True).encode()).hexdigest()[:12]
    return cfg, sha


def rng_for(task, layout, seed):
    h = int(hashlib.sha256(f"kosmo-variant/{task}/{layout}/{seed}".encode()).hexdigest()[:16], 16)
    return np.random.default_rng(h)


def disc(rng, r):
    a, d = rng.uniform(0, 2 * math.pi), r * math.sqrt(rng.uniform())
    return np.array([d * math.cos(a), d * math.sin(a)])


# ------------------------------------------------------------------ the sampler
class Sampler:
    def __init__(self, kosmo, task, L, grid, scene_pts):
        self.kosmo, self.task, self.L = kosmo, task, L
        self.cfg, self.cfg_sha = load_cfg(task, L)
        self.info = read_layout(kosmo, task, L, self.cfg.get("footprints", {}))
        self.grid = grid.copy()
        self.grid.unblock(scene_pts)
        self.assets_root = kosmo.parent.parent
        self.layout = self.info["layout"]
        objs = self.info["objs"]
        # region (surface) of every movable that sits on a surface, and its free fraction in the hand layout
        self.region, self.base_frac, self.base_top = {}, {}, {}
        for o in objs.values():
            if o.static:
                continue
            self.region[o.name] = self.grid.surface(o.pos[:2], o.zr[0])
            if self.region[o.name]:
                self.base_frac[o.name] = self.grid.free_frac(self.region[o.name], o.shape.points(o.base_pose()),
                                                             strict=not self.cfg.get("overhead_free", True))
                self.base_top[o.name] = self.grid.local_top(self.region[o.name], o.shape.points(o.base_pose()))
        # base pair gaps / clashes (hand layout tolerance)
        self.base_pairs = {}
        names = list(objs)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                A, B = objs[a], objs[b]
                g = pair_gap(A.shape, A.base_pose(), B.shape, B.base_pose())
                clash = g is None and sat_overlap(A.shape.poly(A.base_pose(), self.cfg["pair_gap_m"] / 2),
                                                  B.shape.poly(B.base_pose(), self.cfg["pair_gap_m"] / 2))
                self.base_pairs[(a, b)] = (g, clash)
        rb = self.info["robot"]
        self.robot_r = self.cfg["robot"]["footprint_r_m"]
        self.base_robot_cells = self.grid.obstacle_cells(Shape("circle", (0, 0), self.robot_r).points(rb))
        self.cart_base_cells = None
        if "ShoppingCart" in objs:
            c = objs["ShoppingCart"]
            self.cart_base_cells = self.grid.obstacle_cells(c.shape.points(c.base_pose(), 0.02))

    # ---------------------------------------------------------------- helpers
    def target_names(self):
        if self.task == "open_microwave":
            return ["Microwave"]
        if self.task == "move_orange_to_table":
            return ["Orange"]
        return [d[0] for d in self.layout["drinks"]]

    def anchor_points(self, objs):
        pts = []
        for a in self.cfg["distractors"].get("anchors", []):
            if a == "$goal":
                pts.append((np.array(self.layout["goal_xy"]), self.layout["goal_z"]))
            elif a == "$drinks":
                ds = [objs[d[0]] for d in self.layout["drinks"]]
                pts.append((np.mean([o.pose[:2] for o in ds], axis=0), ds[0].zr[0]))
            else:
                o = objs[a]
                pts.append((o.pose[:2], o.zr[0]))
        return pts

    def door_points(self, mw_pose):
        d = self.info["door"]
        out = []
        for th in np.radians(np.arange(0, self.cfg["door"]["max_deg"] + 1e-6, 6.0)):
            for s in np.linspace(0.0, d["length"], 8):
                loc = d["hinge"] + s * np.array([d["sgn"] * math.cos(th), -math.sin(th)])
                out.append(loc @ rot(mw_pose[2]).T + mw_pose[:2])
        return np.array(out)

    # ---------------------------------------------------------------- one attempt
    def attempt(self, rng, zero=False):
        """sample once; returns (sample dict, None) or (None, reject reason)"""
        cfg = self.cfg
        objs = {k: copy.copy(v) for k, v in self.info["objs"].items()}
        for o in objs.values():
            o.pose = o.base_pose()
        s = {"robot": None, "objects": {}, "distractors": []}
        k = 0.0 if zero else 1.0
        rb = self.info["robot"]
        dxy = disc(rng, cfg["robot"]["xy_m"]) * k
        dyaw = rng.uniform(-1, 1) * cfg["robot"]["yaw_deg"] * k
        robot = np.array([rb[0] + dxy[0], rb[1] + dxy[1], wrap(rb[2] + dyaw)])
        s["robot"] = robot

        # ---- task objects
        if self.task == "cart_drinks_to_cart":
            dc = cfg["drinks"]
            drinks = self.layout["drinks"]
            P = np.array([[d[1], d[2]] for d in drinks])
            u = P[-1] - P[0]
            u /= np.linalg.norm(u)
            v = np.array([-u[1], u[0]])
            c = P.mean(axis=0)
            along = (P - c) @ u
            names = [d[0] for d in drinks]
            if dc.get("permute_order") and not zero:
                names = [names[i] for i in rng.permutation(len(names))]
            scale = rng.uniform(*dc["spacing_scale"]) if not zero else 1.0
            shift = rng.uniform(-1, 1) * dc["row_shift_m"] * k
            surface = drinks[0][3] - BOTTLE_HALF[drinks[0][0]] - 0.001
            new_rows, slots = [], []
            for i, n in enumerate(names):
                p = c + (along[i] * scale + shift + rng.uniform(-1, 1) * dc["along_m"] * k) * u \
                    + rng.uniform(-1, 1) * dc["across_m"] * k * v + (P[i] - c - along[i] * u)
                yaw = rng.uniform(-180, 180) if (dc.get("yaw") == "free" and not zero) else drinks[i][4]
                objs[n].pose = np.array([p[0], p[1], yaw])
                objs[n].z_new = surface + BOTTLE_HALF[n] + 0.001
                objs[n].moved = True
                new_rows.append([n, round(float(p[0]), 4), round(float(p[1]), 4), round(objs[n].z_new, 4), round(float(yaw), 2)])
                slots.append(p)
            s["drinks"] = new_rows
            s["drink_order"] = names
            s["spacing_scale"] = round(float(scale), 4)
            s["row_shift_m"] = round(float(shift), 4)
            s["row_delta"] = (np.mean(slots, axis=0) - c) @ u * u
            if cfg.get("cart_follows_robot") and "ShoppingCart" in objs:
                cart = objs["ShoppingCart"]
                rel = cart.base_pose()[:2] - rb[:2]
                p = robot[:2] + rel @ rot(dyaw).T
                cart.pose = np.array([p[0], p[1], wrap(cart.yaw + dyaw)])
                cart.moved = True
        else:
            for key, rng_cfg in cfg["objects"].items():
                if not rng_cfg:  # null in a per-layout override = keep the hand-placed pose
                    continue
                name = key
                o = objs[name]
                d = disc(rng, rng_cfg["xy_m"]) * k
                yw = (rng.uniform(-180, 180) if rng_cfg.get("yaw_deg") == "free"
                      else rng.uniform(-1, 1) * rng_cfg["yaw_deg"]) * k
                o.pose = np.array([o.pos[0] + d[0], o.pos[1] + d[1], wrap(o.yaw + yw)])
                o.moved = True
                if rng_cfg.get("extra_z_m"):
                    o.extra_z = float(rng_cfg["extra_z_m"])

        # ---- checks: surfaces
        for o in objs.values():
            if not o.moved or self.region.get(o.name) is None:
                continue
            pts = o.shape.points(o.pose)
            frac = self.grid.free_frac(self.region[o.name], pts, strict=not cfg.get("overhead_free", True))
            if frac < min(cfg["grid_min_free"], self.base_frac[o.name]) - 0.005:
                return None, f"surface:{o.name}"
            # lift onto bumps of the scanned top: bottom >= highest surface hit under the footprint + 1 mm,
            # unless the hand layout already sits that way (then keep its height)
            top = self.grid.local_top(self.region[o.name], pts)
            z = getattr(o, "z_new", o.pos[2])
            bottom = z + (o.zr[0] - o.pos[2])
            base_top = self.base_top.get(o.name)
            if top is not None and top + 0.001 > bottom and not (base_top is not None and top <= base_top + 1e-4):
                o.z_new = z + (top + 0.001 - bottom)
            if getattr(o, "extra_z", 0.0):  # drop from a bit higher where the top can't be seen (under the cabinets)
                o.z_new = getattr(o, "z_new", o.pos[2]) + o.extra_z
        # ---- checks: pairs
        names = list(objs)
        for i, a in enumerate(names):
            for b in names[i + 1:]:
                A, B = objs[a], objs[b]
                if not (A.moved or B.moved) or A.zr[1] < B.zr[0] or B.zr[1] < A.zr[0]:
                    continue
                g0, clash0 = self.base_pairs[(a, b)]
                if shapes_clash(A.shape, A.pose, B.shape, B.pose, cfg["pair_gap_m"], g0, clash0):
                    return None, f"pair:{a}-{b}"
        # ---- checks: robot / cart on the floor
        cells = self.grid.obstacle_cells(Shape("circle", (0, 0), self.robot_r).points(robot))
        if cells > max(cfg["robot"]["max_obstacle_cells"], self.base_robot_cells):
            return None, "robot:obstacle"
        if "ShoppingCart" in objs and objs["ShoppingCart"].moved:
            c = objs["ShoppingCart"]
            if self.grid.obstacle_cells(c.shape.points(c.pose, 0.02)) > self.cart_base_cells:
                return None, "cart:obstacle"
        # ---- checks: microwave door + stance
        door_pts = None
        if self.task == "open_microwave":
            mw = objs["Microwave"]
            door_pts = self.door_points(mw.pose)
            reg = self.region["Microwave"]
            for p in door_pts:
                if reg and self.grid.surface_blocked(reg, p, mw.zr[1] + 0.05):
                    return None, "door:surface"
                for o in objs.values():
                    if o.name != "Microwave" and o.zr[0] < mw.zr[1] and o.zr[1] > mw.zr[0] \
                            and point_in_poly(p, o.shape.poly(o.pose)):
                        return None, f"door:{o.name}"
            if np.min(np.linalg.norm(door_pts - robot[:2], axis=1)) < cfg["door"]["robot_min_m"]:
                return None, "door:robot"
            fwd = rot(mw.pose[2]) @ np.array([0.0, -1.0])        # door normal (object -Y)
            rel = robot[:2] - mw.pose[:2]
            if rel @ fwd < cfg["stance"]["min_forward_m"]:
                return None, "stance:forward"
            bearing = wrap(math.degrees(math.atan2(-rel[1], -rel[0])) - robot[2])
            if abs(bearing) > cfg["stance"]["max_bearing_deg"]:
                return None, "stance:bearing"

        # ---- distractors
        dcfg = cfg["distractors"]
        n_d = 0 if zero else int(rng.integers(dcfg["count"][0], dcfg["count"][1] + 1))
        anchors = self.anchor_points(objs)
        placed = []
        for di in range(n_d):
            asset = dcfg["pool"][int(rng.integers(len(dcfg["pool"])))]
            ai = asset_info(self.assets_root, asset)
            ok = False
            for _ in range(30):
                ap, az = anchors[int(rng.integers(len(anchors)))]
                p = ap + disc(rng, dcfg["anchor_r_m"])
                yaw = rng.uniform(-180, 180)
                reg = self.grid.surface(p, az)
                if reg is None:
                    continue
                pose = np.array([p[0], p[1], yaw])
                inflated = Shape("rect", ai["shape"].c, ai["shape"].a + dcfg["edge_m"], ai["shape"].b + dcfg["edge_m"])
                if self.grid.free_frac(reg, inflated.points(pose), strict=True) < 1.0:
                    continue
                zb = max(self.grid.R[reg]["z"], self.grid.local_top(reg, ai["shape"].points(pose)) or -1e9)
                zr = (zb, zb + ai["h"])
                bad = False
                for o in list(objs.values()) + placed:
                    if o.zr[1] < zr[0] or zr[1] < o.zr[0]:
                        continue
                    if sat_overlap(ai["shape"].poly(pose, dcfg["clear_m"] / 2), o.shape.poly(o.pose, dcfg["clear_m"] / 2)):
                        bad = True
                        break
                if bad:
                    continue
                if door_pts is not None and any(point_in_poly(q, ai["shape"].poly(pose, 0.02)) for q in door_pts):
                    continue
                if self.task == "move_orange_to_table" and \
                        np.linalg.norm(ai["shape"].centre(pose) - np.array(self.layout["goal_xy"])) < cfg["goal_keep_out_m"]:
                    continue
                if np.linalg.norm(p - robot[:2]) < 0.35:
                    continue
                d = Obj(f"Distractor{di}", None, np.array([p[0], p[1], zb - ai["z0"] + 0.002]), yaw, ai["shape"],
                        (ai["z0"], ai["z0"] + ai["h"]))
                d.pose, d.moved, d.asset, d.region = pose, True, asset, reg
                placed.append(d)
                s["distractors"].append({"name": d.name, "asset": asset, "region": reg,
                                         "x": round(float(p[0]), 4), "y": round(float(p[1]), 4),
                                         "z": round(float(d.pos[2]), 4), "yaw": round(float(yaw), 2)})
                ok = True
                break
            if not ok:
                break  # fewer distractors than drawn: keep what fits (recorded count is what was placed)
        s["objects"] = {o.name: o for o in objs.values() if o.moved}
        return s, None

    def sample(self, seed, zero=False):
        rng = rng_for(self.task, self.L, seed)
        reasons = {}
        for t in range(1 if zero else self.cfg["max_tries"]):
            s, why = self.attempt(rng, zero)
            if s is not None:
                s["tries"], s["rejects"] = t + 1, reasons
                return s
            reasons[why] = reasons.get(why, 0) + 1
        return {"failed": True, "rejects": reasons}

    # ---------------------------------------------------------------- writing
    def write(self, seed, s, out=None):
        out = out or self.kosmo / "tasks" / self.task / "variants" / f"{self.L}_s{seed:04d}.usda"
        out.parent.mkdir(parents=True, exist_ok=True)
        if out.exists():
            out.unlink()
        layer = Sdf.Layer.CreateNew(str(out))
        layer.subLayerPaths.append(os.path.relpath(self.kosmo / "tasks" / self.task / f"{self.L}.usda", out.parent))
        root = layer.pseudoRoot
        root.SetInfo("upAxis", "Z")
        root.SetInfo("metersPerUnit", 1.0)
        root.SetInfo("defaultPrim", "World")

        def over(path):
            sp = Sdf.CreatePrimInLayer(layer, path)
            return sp

        def set_attr(sp, name, tname, value, uniform=False):
            a = sp.attributes.get(name) or Sdf.AttributeSpec(
                sp, name, tname, Sdf.VariabilityUniform if uniform else Sdf.VariabilityVarying)
            a.default = value

        def set_pose(path, M):
            sp = over(path)
            set_attr(sp, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, Vt.TokenArray(["xformOp:transform:pose"]), True)
            set_attr(sp, "xformOp:transform:pose", Sdf.ValueTypeNames.Matrix4d, M)

        def pose_matrix(x, y, z, yaw):
            return Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), float(yaw))) * \
                Gf.Matrix4d().SetTranslate(Gf.Vec3d(float(x), float(y), float(z)))

        # robot (Xform pose + the fixed root joint's world frame)
        rx, ry, ryaw = [float(v) for v in s["robot"]]
        set_pose("/World/Robot", pose_matrix(rx, ry, PELVIS_Z, ryaw))
        rj = over(f"/World/Robot/{ROBOT_ROOT_JOINT}")
        set_attr(rj, "physics:localPos0", Sdf.ValueTypeNames.Point3f, Gf.Vec3f(rx, ry, PELVIS_Z))
        q = Gf.Rotation(Gf.Vec3d(0, 0, 1), ryaw).GetQuat()
        set_attr(rj, "physics:localRot0", Sdf.ValueTypeNames.Quatf,
                 Gf.Quatf(q.GetReal(), *[float(v) for v in q.GetImaginary()]))
        # objects: new = base * T(-p) * Rz(dyaw) * T(p')  (row vectors: rotate about the object origin, then move)
        objrec = {}
        for name, o in s["objects"].items():
            x, y, yaw = [float(v) for v in o.pose]
            z = getattr(o, "z_new", o.pos[2])
            dyaw = wrap(yaw - o.yaw)
            M = o.M * Gf.Matrix4d().SetTranslate(Gf.Vec3d(*[-float(v) for v in o.pos])) * \
                Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), dyaw)) * \
                Gf.Matrix4d().SetTranslate(Gf.Vec3d(x, y, float(z)))
            set_pose(f"/World/Objects/{name}", M)
            objrec[name] = {"x": round(x, 4), "y": round(y, 4), "z": round(float(z), 4), "yaw": round(yaw, 2),
                            "dx": round(x - o.pos[0], 4), "dy": round(y - o.pos[1], 4), "dyaw": round(dyaw, 2)}
        for d in s["distractors"]:
            sp = over(f"/World/Objects/{d['name']}")
            sp.specifier = Sdf.SpecifierDef
            sp.typeName = "Xform"
            sp.referenceList.Prepend(Sdf.Reference(os.path.relpath(self.assets_root / d["asset"], out.parent)))
            set_pose(sp.path.pathString, pose_matrix(d["x"], d["y"], d["z"], d["yaw"]))
            ent = over(f"/World/Objects/{d['name']}/entity")
            set_attr(ent, "physics:mass", Sdf.ValueTypeNames.Float, float(self.cfg["distractors"]["mass_kg"]))

        # layout dict with the sampled values
        L = copy.deepcopy(self.layout)
        L["robot_xy"] = [round(rx, 4), round(ry, 4)]
        L["robot_yaw_deg"] = round(ryaw, 2)
        if self.task == "open_microwave":
            if "Microwave" in objrec:  # else kept at the hand pose (per-layout `Microwave: null`)
                m = objrec["Microwave"]
                L["microwave"] = dict(L["microwave"], xy=[m["x"], m["y"]], yaw=round(L["microwave"]["yaw"] + m["dyaw"], 2))
        elif self.task == "move_orange_to_table":
            m = objrec["Orange"]
            L["orange_xy"] = [m["x"], m["y"]]
            L["orange_z"] = m["z"]
        else:
            L["drinks"] = [[n, x, y, objrec[n]["z"], yaw] for n, x, y, _z, yaw in s["drinks"]]  # z after lifting
            L["start"] = L["robot_xy"]
            if self.cfg["drinks"].get("shift_goal"):
                dlt = s["row_delta"]
                L["goal"] = [round(L["goal"][0] + float(dlt[0]), 4), round(L["goal"][1] + float(dlt[1]), 4)]
                L["final"] = [round(L["final"][0] + float(dlt[0]), 4), round(L["final"][1] + float(dlt[1]), 4)]
        L["distractors"] = [d["name"] for d in s["distractors"]]
        L["variant"] = f"{self.L}_s{seed:04d}"
        rb = self.info["robot"]
        var = {"task": self.task, "layout": self.L, "seed": seed, "base": f"{self.L}.usda", "config_sha": self.cfg_sha,
               "tries": s["tries"], "rejects": s["rejects"],
               "samples": {"robot": {"x": round(rx, 4), "y": round(ry, 4), "yaw": round(ryaw, 2),
                                     "dx": round(rx - float(rb[0]), 4), "dy": round(ry - float(rb[1]), 4),
                                     "dyaw": round(wrap(ryaw - float(rb[2])), 2)},
                           "objects": objrec, "distractors": s["distractors"]}}
        for k in ("drink_order", "spacing_scale", "row_shift_m"):
            if k in s:
                var["samples"][k] = s[k]
        task_cd = {k: v for k, v in self.info["task_cd"].items()}
        task_cd.update(robot_xy=str(tuple(L["robot_xy"])), robot_yaw_deg=L["robot_yaw_deg"], variant=L["variant"])
        tsp = over("/World/Task")
        tsp.customData = {"task": task_cd}
        layer.customLayerData = {
            "init_joint_positions_deg": dict(self.info["layer_data"].get("init_joint_positions_deg", {})),
            "layout_json": json.dumps(L, ensure_ascii=False),
            "variant_json": json.dumps(var, ensure_ascii=False, sort_keys=True)}
        layer.Save()
        return out, var


def parse_seeds(spec):
    out = []
    for part in spec.split(","):
        if "-" in part:
            a, b = part.split("-")
            out += list(range(int(a), int(b) + 1))
        elif part:
            out.append(int(part))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--kosmo", default=DEFAULT_KOSMO)
    ap.add_argument("--task", help="open_microwave | move_orange_to_table | cart_drinks_to_cart")
    ap.add_argument("--layout", help="L0..L4, comma list; default all")
    ap.add_argument("--all", action="store_true", help="all tasks")
    ap.add_argument("--seeds", default="0-19")
    ap.add_argument("--zero", action="store_true", help="only check the unperturbed layouts, write nothing")
    ap.add_argument("--dry", action="store_true", help="sample + check, write nothing")
    ap.add_argument("--manifest", default="", help="write a JSON list of generated variants here")
    a = ap.parse_args()
    kosmo = Path(a.kosmo)
    tasks = list(LAYOUTS) if a.all or not a.task else [a.task]
    grid = Grid(kosmo / "tasks" / "free_space.json")
    common = yaml.safe_load(open(HERE / "variant_cfg" / "common.yaml"))
    scene_pts = scene_base_footprints(kosmo, common.get("footprints", {}))
    manifest = []
    for task in tasks:
        layouts = a.layout.split(",") if a.layout else [L["name"] for L in LAYOUTS[task]]
        for L in layouts:
            S = Sampler(kosmo, task, L, grid, scene_pts)
            if a.zero:
                s = S.sample(0, zero=True)
                print(f"{task} {L} base layout: {'OK' if not s.get('failed') else 'REJECT ' + str(s['rejects'])}",
                      f"(robot base cells {S.base_robot_cells}, free frac {({k: round(v, 3) for k, v in S.base_frac.items()})})", flush=True)
                continue
            tries, fails = [], []
            for seed in parse_seeds(a.seeds):
                s = S.sample(seed)
                if s.get("failed"):
                    fails.append(seed)
                    print(f"{task} {L} s{seed:04d} FAILED {s['rejects']}", flush=True)
                    manifest.append({"task": task, "layout": L, "seed": seed, "ok": False, "rejects": s["rejects"]})
                    continue
                tries.append(s["tries"])
                if a.dry:
                    var = {"tries": s["tries"], "rejects": s["rejects"]}
                    out = None
                else:
                    out, var = S.write(seed, s)
                manifest.append({"task": task, "layout": L, "seed": seed, "ok": True, "usd": str(out) if out else None,
                                 "tries": var["tries"], "rejects": var["rejects"],
                                 "n_distractors": len(s["distractors"])})
            acc = len(tries) / max(1, sum(tries) + len(fails) * S.cfg["max_tries"])
            print(f"{task} {L}: {len(tries)} ok, {len(fails)} failed, sampler acceptance {acc:.2f} "
                  f"(mean tries {np.mean(tries) if tries else float('nan'):.1f})", flush=True)
    if a.manifest:
        Path(a.manifest).parent.mkdir(parents=True, exist_ok=True)
        json.dump(manifest, open(a.manifest, "w"), indent=1, ensure_ascii=False)


if __name__ == "__main__":
    main()
