"""RenderHold: an object at rest is drawn perfectly still.

PhysX writes the pose of an awake rigid body at every step, also when it only rests (it shivers by a few micrometres). The
real-time path tracer then now and again throws away the body's denoiser history: the object flashes for one to three
frames while everything around it stays calm (hot cup in the open microwave, 12-17: 10 flashes in 8 s, 0 with the cup
fixed). More sub-frames, other anti-aliasing, texture streaming off and hiding the collision shapes did not help.

Pictures only. The physics bodies are not touched: their visual parts are hidden and a twin of each (an internal reference
outside the body, no physics in it) is drawn instead. The twin is moved only when the body really moves. Build it before
the physics is initialised (changing the stage under a running PhysX made it parse the scene again, hang or crash), call
update() before every rendered frame. Env: BMK_RENDER_HOLD=0 switches it off.
"""
from __future__ import annotations

import math
import os

ROOT = "/World/BmkRenderHold"
MOVE_M, MOVE_DEG = 5e-5, 0.03        # more than this since the last frame = the body moves: draw it where it is
DRIFT_M, DRIFT_DEG = 2e-4, 0.1       # a rested body that crept this far is drawn at its new place


def distance(a, b):
    """(metres, degrees) between two rigid 4x4 matrices (row vectors: rotation in [:3][:3], translation in row 3)"""
    d = math.sqrt(sum((a[3][k] - b[3][k]) ** 2 for k in range(3)))
    # from the difference of the rotations, not the trace: acos near 1 cannot resolve a hundredth of a degree
    s = sum((a[i][j] - b[i][j]) ** 2 for i in range(3) for j in range(3))
    return d, math.degrees(2 * math.asin(min(1.0, math.sqrt(s / 8.0))))


def keep(now, last, shown):
    """True: leave the twin where it is drawn. `now`, `last`: the body in this and the previous frame"""
    if last is None or shown is None:
        return False
    d, r = distance(now, last)
    if d > MOVE_M or r > MOVE_DEG:
        return False
    d, r = distance(now, shown)
    return d <= DRIFT_M and r <= DRIFT_DEG


class RenderHold:
    def __init__(self, stage, root: str, log=print):
        self.stage, self.bodies, self.writes, self.shells = stage, [], 0, 0
        try:
            self._build(root, log)
        except Exception as e:                       # a picture problem never stops an episode
            log(f"WARNING: no render hold: {type(e).__name__}: {e}")
            with self._session():
                self.stage.RemovePrim(ROOT)
                for b in self.bodies:
                    for p, _, _ in b["parts"]:
                        p.GetAttribute("visibility").Clear()
            self.bodies = []

    def _session(self):
        from pxr import Usd
        return Usd.EditContext(self.stage, self.stage.GetSessionLayer())

    def _build(self, root, log):
        from pxr import Sdf, Usd, UsdGeom, UsdPhysics, UsdShade
        stage, rp = self.stage, self.stage.GetPrimAtPath(root)
        if os.environ.get("BMK_RENDER_HOLD", "1") == "0" or not rp or not rp.IsValid():
            return
        cache, skipped = UsdGeom.XformCache(Usd.TimeCode.Default()), []
        with self._session():
            UsdGeom.Xform.Define(stage, ROOT)
            for b in [p for p in Usd.PrimRange(rp) if p.HasAPI(UsdPhysics.RigidBodyAPI)]:
                world = cache.GetLocalToWorldTransform(b)
                rigid = world.RemoveScaleShear()
                rec = {"path": str(b.GetPath()), "parts": [], "last": None, "shown": None}
                for p in self._visual_parts(b):
                    if UsdGeom.Imageable(p).ComputeVisibility() == UsdGeom.Tokens.invisible:
                        continue
                    bound = []                        # materials outside the part are lost in a reference: bind them again
                    for q in Usd.PrimRange(p, Usd.TraverseInstanceProxies()):
                        if q.IsA(UsdGeom.Gprim) or q.IsA(UsdGeom.Subset):
                            m = UsdShade.MaterialBindingAPI(q).ComputeBoundMaterial()[0]
                            if m:
                                bound.append((q.GetPath().MakeRelativePath(p.GetPath()), m))
                    twin = UsdGeom.Xform.Define(stage, f"{ROOT}/b{len(self.bodies)}_{len(rec['parts'])}") if p.IsA(UsdGeom.Xform) \
                        else UsdGeom.Xformable(stage.DefinePrim(f"{ROOT}/b{len(self.bodies)}_{len(rec['parts'])}", p.GetTypeName()))
                    t = twin.GetPrim()
                    t.GetReferences().AddInternalReference(p.GetPath())
                    t.SetInstanceable(False)
                    op = twin.AddTransformOp(UsdGeom.XformOp.PrecisionDouble, "bmkHold")
                    twin.SetXformOpOrder([op])          # ROOT is at the origin. Never reset the transform stack here: hangs and heap corruption (5 of 10 runs)
                    local = cache.GetLocalToWorldTransform(p) * rigid.GetInverse()      # the part in the body's frame, with its scale
                    op.Set(local * rigid)
                    UsdGeom.Imageable(t).CreateVisibilityAttr().Set(UsdGeom.Tokens.inherited)
                    for rel, m in bound:
                        q = t if rel == Sdf.Path.reflexiveRelativePath else stage.GetPrimAtPath(t.GetPath().AppendPath(rel))
                        if q and q.IsValid() and not q.IsInstanceProxy():
                            UsdShade.MaterialBindingAPI.Apply(q).Bind(m)
                    rec["parts"].append((p, op, local))
                for p, _, _ in rec["parts"]:
                    self._keep_bounds(p, cache)
                    UsdGeom.Imageable(p).MakeInvisible()
                (self.bodies if rec["parts"] else skipped).append(rec)
        log(f"render hold: {len(self.bodies)} bodies drawn still at rest, parts {[len(b['parts']) for b in self.bodies]}"
            + (f"; not possible for {[b['path'] for b in skipped]}" if skipped else ""))

    def _keep_bounds(self, part, cache):
        """The judge measures an object by the bounds of what is visible in it (Isaac's compute_aabb), and `part` is about to
        be hidden: leave a mesh without faces in its place for each shape in it, with the same extent - nothing to draw"""
        from pxr import Usd, UsdGeom
        inv = cache.GetLocalToWorldTransform(part.GetParent()).GetInverse()
        for q in [q for q in Usd.PrimRange(part, Usd.TraverseInstanceProxies()) if q.IsA(UsdGeom.Boundable)]:
            if UsdGeom.Imageable(q).ComputeVisibility() == UsdGeom.Tokens.invisible:
                continue
            b = UsdGeom.Boundable(q)
            ext = b.GetExtentAttr().Get() or UsdGeom.Boundable.ComputeExtentFromPlugins(b, Usd.TimeCode.Default())
            if not ext:
                continue
            m = UsdGeom.Mesh.Define(self.stage, part.GetParent().GetPath().AppendChild(f"BmkBounds_{self.shells}"))
            m.CreateExtentAttr(ext); m.CreatePurposeAttr(UsdGeom.Imageable(q).ComputePurpose())
            m.AddTransformOp().Set(cache.GetLocalToWorldTransform(q) * inv)
            self.shells += 1

    @staticmethod
    def _visual_parts(body):
        """topmost drawable prims under the body with no physics anywhere below them"""
        from pxr import Usd, UsdGeom, UsdPhysics
        out = []

        def physical(p):
            return any(q.HasAPI(UsdPhysics.CollisionAPI) or q.HasAPI(UsdPhysics.RigidBodyAPI) or q.IsA(UsdPhysics.Joint)
                       or q.GetTypeName().startswith("Physx") for q in Usd.PrimRange(p, Usd.TraverseInstanceProxies()))

        def drawable(p):
            return any(q.IsA(UsdGeom.Gprim) for q in Usd.PrimRange(p, Usd.TraverseInstanceProxies()))

        def walk(p):
            for c in p.GetChildren():
                if c.HasAPI(UsdPhysics.RigidBodyAPI) or not drawable(c):
                    continue
                if c.IsA(UsdGeom.Xformable) and not physical(c):
                    out.append(c)
                elif not c.IsInstance():
                    walk(c)
        walk(body)
        return out

    @staticmethod
    def _pose(path):
        """the body's pose from PhysX, None if it has none"""
        import omni.physx
        from pxr import Gf
        T = omni.physx.get_physx_interface().get_rigidbody_transformation(path)
        if not T.get("ret_val"):
            return None
        x, y, z, w = (float(v) for v in T["rotation"])
        m = Gf.Matrix4d().SetRotate(Gf.Quatd(w, Gf.Vec3d(x, y, z)).GetNormalized())
        m.SetTranslateOnly(Gf.Vec3d(*(float(v) for v in T["position"])))
        return m

    def update(self):
        if not self.bodies:
            return
        todo = []
        for b in self.bodies:
            now = self._pose(b["path"])
            if now is None:
                continue
            last, b["last"] = b["last"], now
            if not keep(now, last, b["shown"]):
                b["shown"] = now
                todo += [(op, local * now) for _, op, local in b["parts"]]
                self.writes += 1
        if todo:
            from pxr import Sdf
            with self._session(), Sdf.ChangeBlock():       # one notice for all parts, not one each
                for op, m in todo:
                    op.Set(m)
