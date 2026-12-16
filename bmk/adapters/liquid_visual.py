"""A real-looking drink in an open cup: genie_sim's PBD liquid (its pour_50ml task: particle system + isosurface), run in
a physics scene of its own, so it cannot change the episode.

The episode's physics is CPU PhysX (bmk/sim_settings.py) and judged as such; particles need GPU PhysX. So the liquid gets
its own PhysicsScene with GPU dynamics, holding
  * the particles,
  * an invisible kinematic copy of the cup's inner wall and floor, moved to the real cup's pose every physics step,
  * thin boxes under the flat surfaces of the scene (a spill runs over the table and drops to the floor); particles
    fall through triangle-mesh colliders, measured in Isaac 6.2.
That scene is stepped by hand (updateType Disabled), at HZ and only while the cup moves or its drink still settles.
One way only: the cup moves the liquid, the liquid never pushes the cup. The drink sloshes while the cup is carried and
runs out when the cup is tipped; "spilled" is still judged by the cup's tilt.

An asset opts in with customData on the prim of its painted liquid surface (hidden while the particles run):
  bmk_liquid = {"profile": [[z, r_inner], ...] (bottom to rim, the cup body's frame, metres), "fill_z": z of the surface,
                "color": [r, g, b], "emissive": [r, g, b]}
Env: BMK_LIQUID=0 switches it off (the painted surface stays).
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path

ROOT = "/World/BmkLiquid"
SCENE = "/BmkLiquidScene"            # created last: prims without a simulationOwner stay in the episode's scene
TEMPLATE = Path(__file__).resolve().parents[2] / "configs/liquid/genie_liquid.usda"
GRAIN = float(os.environ.get("BMK_LIQUID_GRAIN", "1.5"))     # particle size, x genie's (fluidRestOffset 1 mm)
SPACING = 0.00155 * GRAIN            # grid the cup is filled with, measured: at rest the surface then stands at fill_z
LENGTHS = {"contactOffset": 0.0025, "fluidRestOffset": 0.001, "particleContactOffset": 0.0025, "restOffset": 0.0015,
           "solidRestOffset": 0.00125, "physxParticleIsosurface:gridSpacing": 0.0014,
           "physxParticleIsosurface:surfaceDistance": 0.0018}
SOLVER_ITERS = int(os.environ.get("BMK_LIQUID_ITERS", "8"))
HZ = float(os.environ.get("BMK_LIQUID_HZ", "120"))     # at 60 a quick turn (1.2 m/s at the cup) pushes drink through the wall
REST_S = 2.5                         # the cup lies still this long: the liquid is frozen until it moves again
REACH = 8.0                          # metres around the cup's path that can catch a spill
FLOOR_T = 0.05
WALL_T = 0.014                       # only the liquid sees these walls: thick enough that a fast cup does not pass through it
BOTTOM_T = 0.012
RIM_DROP = float(os.environ.get("BMK_LIQUID_RIM", "0.005"))     # particles keep their contact distance from the rim, as if it were this much higher
SEGS = 24
# a thin drink; genie's own values (viscosity 2.5e6, cohesion 200) stand in a heap like paste
PBD = {"viscosity": 0.002, "cohesion": 0.02, "surfaceTension": 0.0074, "friction": 0.1, "damping": 0.0}


def enabled() -> bool:
    return os.environ.get("BMK_LIQUID", "1") != "0"


def radius_at(profile, z: float) -> float:
    p = sorted(profile)
    if z <= p[0][0]:
        return p[0][1]
    for (z0, r0), (z1, r1) in zip(p[:-1], p[1:]):
        if z <= z1:
            return r0 + (r1 - r0) * (z - z0) / max(z1 - z0, 1e-9)
    return p[-1][1]


def fill_points(profile, fill_z: float, gap: float = 0.0015 * GRAIN):
    """particle centres on a grid, inside the cup from its floor to fill_z (cup frame)"""
    z0 = min(z for z, _ in profile)
    out, z = [], z0 + gap
    while z <= fill_z - SPACING / 2 + 1e-9:
        r = radius_at(profile, z) - gap
        n = int(r / SPACING) + 1
        out += [(i * SPACING, j * SPACING, z) for i in range(-n, n + 1) for j in range(-n, n + 1)
                if (i * i + j * j) * SPACING ** 2 <= r * r]
        z += SPACING
    return out


def find(stage, root: str):
    """[(painted surface prim, its rigid body prim, config)] under `root`"""
    from pxr import Usd, UsdPhysics
    out = []
    rp = stage.GetPrimAtPath(root)
    for p in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
        cfg = p.GetCustomDataByKey("bmk_liquid")
        if not cfg:
            continue
        cfg = json.loads(cfg) if isinstance(cfg, str) else dict(cfg)
        b = p
        while b and not b.HasAPI(UsdPhysics.RigidBodyAPI):
            b = b.GetParent()
        if b:
            out.append((p, b, cfg))
    return out


def tops(V, F, lo, hi, cell=0.02, dz=0.015, min_cells=12):
    """flat upward surfaces of a triangle mesh as boxes [(x0, y0, x1, y1, z)]: rasterised at `cell`, one layer per height
    step, merged into rectangles"""
    import numpy as np
    A, B, C = V[F[:, 0]], V[F[:, 1]], V[F[:, 2]]
    n = np.cross(B - A, C - A); ar = np.linalg.norm(n, axis=1)
    ok = (ar > 1e-12) & (np.abs(n[:, 2]) > 0.94 * ar)
    ok &= (np.maximum(np.maximum(A, B), C)[:, :2] > lo).all(1) & (np.minimum(np.minimum(A, B), C)[:, :2] < hi).all(1)
    A, B, C = A[ok], B[ok], C[ok]
    W, H = [int(np.ceil((hi[k] - lo[k]) / cell)) for k in (0, 1)]
    layers = {}
    for a, b, c in zip(A, B, C):
        mn = np.maximum(np.floor((np.minimum(np.minimum(a, b), c)[:2] - lo) / cell - 0.5).astype(int), 0)
        mx = np.minimum(np.ceil((np.maximum(np.maximum(a, b), c)[:2] - lo) / cell + 0.5).astype(int), [W, H])
        if (mx <= mn).any(): continue
        X, Y = np.meshgrid(lo[0] + (np.arange(mn[0], mx[0]) + .5) * cell, lo[1] + (np.arange(mn[1], mx[1]) + .5) * cell, indexing="ij")
        d = (b[0]-a[0])*(c[1]-a[1]) - (c[0]-a[0])*(b[1]-a[1])
        u = ((X-a[0])*(c[1]-a[1]) - (c[0]-a[0])*(Y-a[1])) / d; v = ((b[0]-a[0])*(Y-a[1]) - (X-a[0])*(b[1]-a[1])) / d
        m = (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6)
        if not m.any(): continue
        z = a[2] + u * (b[2]-a[2]) + v * (c[2]-a[2])
        I, J = np.nonzero(m)
        for i, j, zz in zip(I + mn[0], J + mn[1], z[m]): layers.setdefault(int(round(zz / dz)), {})[(i, j)] = zz
    out = []
    for k, cells in layers.items():
        if len(cells) < min_cells: continue
        G = np.zeros((W, H), bool); Z = np.zeros((W, H))
        for (i, j), zz in cells.items(): G[i, j] = True; Z[i, j] = zz
        for i in range(W):
            j = 0
            while j < H:
                if not G[i, j]: j += 1; continue
                e = j
                while e < H and G[i, e]: e += 1
                w = i + 1
                while w < W and G[w, j:e].all(): w += 1
                out.append((lo[0] + i*cell, lo[1] + j*cell, lo[0] + w*cell, lo[1] + e*cell, float(np.median(Z[i:w, j:e]))))
                G[i:w, j:e] = False; j = e
    return out


def build_all(stage, root: str, robot: str, log=print):
    """a CupLiquid for every marked cup under `root`; a liquid that cannot be built never stops the episode"""
    from pxr import UsdGeom
    out = []
    for surf, body, cfg in (find(stage, root) if enabled() else []):
        try:
            m = UsdGeom.Xformable(body).ComputeLocalToWorldTransform(0).RemoveScaleShear()
            q = m.ExtractRotationQuat()
            out.append(CupLiquid(stage, surf, body, cfg, (list(m.ExtractTranslation()), [q.GetReal(), *q.GetImaginary()]),
                                 skip=(robot, root), name=f"cup{len(out)}"))
            log(f"liquid in {body.GetPath()}: {out[-1].count} particles, {out[-1].boxes} support boxes")
        except Exception as e:
            log(f"WARNING: no liquid in {body.GetPath()}: {type(e).__name__}: {e}")
    return out


class CupLiquid:
    """build before physics is initialised, then follow(t) after every physics step"""

    def __init__(self, stage, surface, body, cfg, pose, path=(), skip=("/World/Robot",), name="cup0"):
        from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt
        self.stage, self.body, self.cfg, self.root = stage, body, cfg, f"{ROOT}/{name}"
        self.prev, self.steps, self.boxes, self.spent = None, 0, 0, 0.0
        if os.environ.get("BMK_LIQUID_COLOR"):      # look tests: "r,g,b;r,g,b" = colour; glow
            cfg = dict(cfg, **{k: [float(x) for x in v.split(",")] for k, v in zip(("color", "emissive"), os.environ["BMK_LIQUID_COLOR"].split(";"))})
        prof = [tuple(map(float, x)) for x in cfg["profile"]]
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            sc = stage.GetPrimAtPath(SCENE)
            if not sc:
                s = UsdPhysics.Scene.Define(stage, SCENE)
                s.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); s.CreateGravityMagnitudeAttr(9.81)
                px = PhysxSchema.PhysxSceneAPI.Apply(s.GetPrim())
                px.CreateEnableGPUDynamicsAttr(True); px.CreateBroadphaseTypeAttr("GPU"); px.CreateSolverTypeAttr("TGS")
                px.CreateTimeStepsPerSecondAttr(int(HZ)); px.CreateUpdateTypeAttr("Disabled")
                UsdGeom.Scope.Define(stage, ROOT)
                self.boxes = self._supports(stage, [pose[0], *path], skip)
            UsdGeom.Imageable(surface).MakeInvisible()
            # the cup's inside
            cup = UsdGeom.Xform.Define(stage, f"{self.root}/Walls")
            self.op_t = cup.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
            self.op_r = cup.AddOrientOp(UsdGeom.XformOp.PrecisionDouble)
            rb = UsdPhysics.RigidBodyAPI.Apply(cup.GetPrim())
            rb.CreateKinematicEnabledAttr(True)
            rb.CreateSimulationOwnerRel().SetTargets([SCENE])
            cup.CreatePurposeAttr(UsdGeom.Tokens.guide)
            self._place(*pose)
            zs = [z for z, _ in prof]
            top = zs[-1] - RIM_DROP
            levels = [zs[0] + (top - zs[0]) * k / 5 for k in range(6)]
            for k, (z0, z1) in enumerate(zip(levels[:-1], levels[1:])):
                r = min(radius_at(prof, z0), radius_at(prof, z1))
                rm = (radius_at(prof, z0) + radius_at(prof, z1)) / 2
                for i in range(SEGS):
                    a = 2 * math.pi * i / SEGS
                    c = UsdGeom.Cube.Define(stage, f"{self.root}/Walls/w_{k}_{i}")
                    c.CreateSizeAttr(1.0)
                    c.AddTranslateOp().Set(Gf.Vec3d((rm + WALL_T / 2) * math.cos(a), (rm + WALL_T / 2) * math.sin(a), (z0 + z1) / 2))
                    c.AddRotateZOp().Set(math.degrees(a))
                    c.AddScaleOp().Set(Gf.Vec3f(WALL_T, 2 * math.pi * (r + WALL_T) / SEGS * 1.1, z1 - z0 + 0.001))
                    UsdPhysics.CollisionAPI.Apply(c.GetPrim())
            c = UsdGeom.Cylinder.Define(stage, f"{self.root}/Walls/bottom")
            c.CreateRadiusAttr(prof[0][1] + WALL_T); c.CreateHeightAttr(BOTTOM_T); c.CreateAxisAttr("Z")
            c.AddTranslateOp().Set(Gf.Vec3d(0, 0, prof[0][0] - BOTTOM_T / 2))
            UsdPhysics.CollisionAPI.Apply(c.GetPrim())
            # genie's liquid
            liq = stage.DefinePrim(f"{self.root}/Liquid", "Xform")
            liq.GetReferences().AddReference(str(TEMPLATE))
            e = f"{self.root}/Liquid/entity"
            stage.GetPrimAtPath(f"{e}/System").GetRelationship("simulationOwner").SetTargets([SCENE])
            ps = stage.GetPrimAtPath(f"{e}/System")
            for k, v in LENGTHS.items():
                ps.GetAttribute(k).Set(v * GRAIN)
            ps.GetAttribute("solverPositionIterationCount").Set(SOLVER_ITERS)
            for kv in filter(None, os.environ.get("BMK_LIQUID_SYS", "").split(",")):      # tuning only: name=value
                k, v = kv.split("=")
                at = ps.GetAttribute(k); at.Set(type(at.Get())(float(v)) if not isinstance(at.Get(), bool) else v == "1")
            P = fill_points(prof, float(cfg["fill_z"]))
            m = Gf.Matrix4d().SetRotate(Gf.Quatd(*map(float, pose[1]))); m.SetTranslateOnly(Gf.Vec3d(*map(float, pose[0])))
            pts = stage.GetPrimAtPath(f"{e}/Particles")
            inst = UsdGeom.PointInstancer(pts)
            inst.CreatePositionsAttr(Vt.Vec3fArray([Gf.Vec3f(m.Transform(Gf.Vec3d(*x))) for x in P]))
            inst.CreateVelocitiesAttr(Vt.Vec3fArray([Gf.Vec3f(0)] * len(P)))
            inst.CreateProtoIndicesAttr(Vt.IntArray([0] * len(P)))
            UsdGeom.Imageable(pts).MakeInvisible()          # the surface mesh is the drink; the beads stay where they started
            pts.GetAttribute("physics:mass").Set(len(P) * 1000 * SPACING ** 3)
            mat = stage.GetPrimAtPath(f"{e}/Looks/FluidPhysics")
            for k, v in {**PBD, **(cfg.get("pbd") or {})}.items():
                mat.GetAttribute(f"physxPBDMaterial:{k}").Set(float(v))
            sh = UsdShade.Shader(stage.GetPrimAtPath(f"{e}/Looks/OpaqueLiquid/Shader"))
            col = [float(v) for v in cfg.get("color") or (0.95, 0.93, 0.88)]
            sh.GetInput("diffuseColor").Set(Gf.Vec3f(*col))
            if cfg.get("emissive"):      # scanned rooms have their light baked in: unlit things look dark
                sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*[float(v) for v in cfg["emissive"]]))
        self.count, self.surface = len(P), f"{e}/System/Isosurface"

    @staticmethod
    def _supports(stage, around, skip):
        """boxes for the flat tops of every fixed collision mesh near the cup"""
        import numpy as np
        from pxr import Gf, Usd, UsdGeom, UsdPhysics
        c = np.array(around, float)
        lo, hi = c.min(0)[:2] - REACH, c.max(0)[:2] + REACH
        zmax, boxes, solids = c[:, 2].max() + 0.3, [], []
        it = iter(Usd.PrimRange(stage.GetPseudoRoot()))
        for p in it:
            path = str(p.GetPath())
            if path.startswith(ROOT) or any(path.startswith(k) for k in skip) or p.HasAPI(UsdPhysics.RigidBodyAPI):
                it.PruneChildren(); continue
            if not p.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if p.GetTypeName() in ("Cube", "Cylinder"):
                solids.append(p); continue
            if not p.IsA(UsdGeom.Mesh):
                continue
            m = UsdGeom.Mesh(p)
            V, F, N = m.GetPointsAttr().Get(), m.GetFaceVertexIndicesAttr().Get(), m.GetFaceVertexCountsAttr().Get()
            if not V or not F:
                continue
            if os.environ.get("BMK_LIQUID_MESH") == "0":
                continue
            V, F, N = np.array(V, float), np.array(F), np.array(N)
            V = (np.c_[V, np.ones(len(V))] @ np.array(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0)))[:, :3]
            o = np.r_[0, np.cumsum(N)[:-1]]
            T = np.concatenate([np.stack([F[o[N > k + 1]], F[o[N > k + 1] + k], F[o[N > k + 1] + k + 1]], 1) for k in range(1, int(N.max()) - 1)])
            T = T[V[T][:, :, 2].max(1) < zmax]
            boxes += tops(V, T, lo, hi) if len(T) else []
        UsdGeom.Scope.Define(stage, f"{ROOT}/Fixed").MakeInvisible()
        for i, (x0, y0, x1, y1, z) in enumerate(boxes):
            b = UsdGeom.Cube.Define(stage, f"{ROOT}/Fixed/b_{i}")
            b.CreateSizeAttr(1.0)
            b.AddTranslateOp().Set(Gf.Vec3d((x0 + x1) / 2, (y0 + y1) / 2, z - FLOOR_T / 2))
            b.AddScaleOp().Set(Gf.Vec3f(x1 - x0, y1 - y0, FLOOR_T))
            UsdPhysics.CollisionAPI.Apply(b.GetPrim()).CreateSimulationOwnerRel().SetTargets([SCENE])
        for i, p in enumerate(solids):
            b = stage.DefinePrim(f"{ROOT}/Fixed/s_{i}", p.GetTypeName())
            for k in ("size", "radius", "height", "axis", "extent"):
                if p.GetAttribute(k) and p.GetAttribute(k).Get() is not None:
                    b.GetAttribute(k).Set(p.GetAttribute(k).Get())
            UsdGeom.Xformable(b).AddTransformOp().Set(UsdGeom.Xformable(p).ComputeLocalToWorldTransform(0))
            UsdPhysics.CollisionAPI.Apply(b).CreateSimulationOwnerRel().SetTargets([SCENE])
        if min([b[4] for b in boxes] or [0.0]) < 0.05:      # scanned floors have holes; the room's floor is z = 0
            b = UsdGeom.Cube.Define(stage, f"{ROOT}/Fixed/floor"); b.CreateSizeAttr(1.0)
            b.AddTranslateOp().Set(Gf.Vec3d(*((lo + hi) / 2), -0.5)); b.AddScaleOp().Set(Gf.Vec3f(*(hi - lo), 1.0))
            UsdPhysics.CollisionAPI.Apply(b.GetPrim()).CreateSimulationOwnerRel().SetTargets([SCENE])
        return len(boxes) + len(solids)

    def _place(self, pos, quat):
        from pxr import Gf
        self.op_t.Set(Gf.Vec3d(*map(float, pos)))
        self.op_r.Set(Gf.Quatd(float(quat[0]), Gf.Vec3d(*map(float, quat[1:]))))

    def step(self, pos, quat, t, draw=True):
        """`t` simulated seconds, `pos`/`quat` the cup's pose then; moves the liquid on to t. Call when a frame is due or
        at least every 1/HZ s. The surface is written to the stage only with `draw`: writing costs as much as the physics"""
        pos, quat = [float(v) for v in pos], [float(v) for v in quat]
        if self.prev is None:
            self.prev, self.t, self.moved, self.still = (pos, quat), t, t, (pos, quat)
        p0, q0 = self.prev
        ps, qs = self.still                 # against the pose it last woke at, so a slow creep wakes it too (0.5 mm, 0.5 deg)
        if sum((a - b) ** 2 for a, b in zip(pos, ps)) > 5e-4 ** 2 or 1 - abs(sum(a * b for a, b in zip(quat, qs))) > 1e-5:
            self.moved, self.still = t, (pos, quat)
        n = int(math.floor((t - self.t) * HZ + 1e-6))
        if n <= 0:
            return
        self.t += n / HZ
        if t - self.moved > REST_S and self.steps:
            self.prev = (pos, quat)
            return
        if sum(a * b for a, b in zip(q0, quat)) < 0:
            q0 = [-v for v in q0]
        for k in range(1, n + 1):
            u = k / n
            q = [a + (b - a) * u for a, b in zip(q0, quat)]
            m = math.sqrt(sum(v * v for v in q)) or 1.0
            self._advance([a + (b - a) * u for a, b in zip(p0, pos)], [v / m for v in q], draw and k == n)
        self.prev = (pos, quat)

    def follow(self, t, draw=True):
        """step() with the cup's pose read from PhysX"""
        import omni.physx
        T = omni.physx.get_physx_interface().get_rigidbody_transformation(str(self.body.GetPath()))
        if T.get("ret_val"):
            x, y, z, w = T["rotation"]
            self.step(T["position"], (w, x, y, z), t, draw)

    def _advance(self, pos, quat, draw):
        import carb
        import omni.physx
        from pxr import PhysicsSchemaTools, Sdf, Usd
        px, t0 = omni.physx.get_physx_simulation_interface(), time.time()
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            self._place(pos, quat)
        carb.settings.get_settings().set_bool("/physics/updateParticlesToUsd", bool(draw))
        sid = PhysicsSchemaTools.sdfPathToInt(Sdf.Path(SCENE))
        px.simulate_scene(sid, 1 / HZ, self.steps / HZ)
        px.fetch_results_scene(sid)
        self.steps += 1
        self.spent += time.time() - t0

    def points(self):
        import numpy as np
        from pxr import UsdGeom
        p = self.stage.GetPrimAtPath(self.surface)
        return np.array((UsdGeom.Mesh(p).GetPointsAttr().Get() if p else None) or [], float).reshape(-1, 3)

    def level(self):
        """(share of the surface points inside the cup, highest of them above the cup's bottom in metres)"""
        import numpy as np
        P = self.points()
        if not len(P) or not self.prev:
            return None
        (p, (w, x, y, z)) = self.prev
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        L = (P - np.array(p)) @ R
        prof = self.cfg["profile"]
        zt, r = max(float(a[0]) for a in prof), max(float(a[1]) for a in prof)
        m = (np.hypot(L[:, 0], L[:, 1]) < r + 0.004) & (L[:, 2] > -0.01) & (L[:, 2] < zt + 0.004)
        return round(float(m.mean()), 3), round(float(L[m, 2].max()), 4) if m.any() else None
