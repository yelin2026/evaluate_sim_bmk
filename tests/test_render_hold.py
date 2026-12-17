"""bmk/adapters/render_hold.py、render_lights.py：不开仿真能查的部分"""
import math

import pytest

from bmk.adapters import render_hold as rh


def pose(x=0.0, deg=0.0):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[c, s, 0, 0], [-s, c, 0, 0], [0, 0, 1, 0], [x, 0, 0, 1]]


def test_shiver_is_held_and_motion_is_shown():
    assert not rh.keep(pose(), None, None)                       # first frame: draw it
    assert rh.keep(pose(3e-6), pose(), pose())                   # micrometres: leave it
    assert not rh.keep(pose(1e-3), pose(), pose())               # it moves
    assert not rh.keep(pose(deg=.1), pose(), pose())             # it turns
    assert not rh.keep(pose(3e-4), pose(2.9e-4), pose())         # slow creep adds up: draw it at the new place


def test_twin_follows_body_and_materials_survive(monkeypatch):
    pytest.importorskip("pxr")
    from pxr import Gf, Usd, UsdGeom, UsdPhysics, UsdShade
    st = Usd.Stage.CreateInMemory()
    b = UsdGeom.Xform.Define(st, "/World/Objects/Cup"); b.AddTranslateOp().Set(Gf.Vec3d(1, 0, 0)); UsdPhysics.RigidBodyAPI.Apply(b.GetPrim())
    v = UsdGeom.Cube.Define(st, "/World/Objects/Cup/Visuals/body"); UsdGeom.Xform.Define(st, "/World/Objects/Cup/Visuals")
    m = UsdShade.Material.Define(st, "/World/Objects/Cup/Looks/red"); UsdShade.MaterialBindingAPI.Apply(v.GetPrim()).Bind(m)
    c = UsdGeom.Cube.Define(st, "/World/Objects/Cup/Collisions/box"); UsdPhysics.CollisionAPI.Apply(c.GetPrim())
    v.AddRotateXYZOp().Set(Gf.Vec3f(10, 20, 30)); v.AddScaleOp().Set(Gf.Vec3f(.1, .2, .3)); b.AddRotateZOp().Set(40)

    def box(path):                                               # what the judge measures (isaacsim compute_aabb)
        r = UsdGeom.BBoxCache(0, [UsdGeom.Tokens.default_], useExtentsHint=True).ComputeWorldBound(st.GetPrimAtPath(path)).ComputeAlignedRange()
        return [*r.GetMin(), *r.GetMax()]
    c.AddScaleOp().Set(Gf.Vec3f(.01, .01, .01)); before = box("/World/Objects/Cup")
    h = rh.RenderHold(st, "/World/Objects", lambda *_: None)
    assert h.shells == 1 and box("/World/Objects/Cup") == pytest.approx(before, abs=1e-9)
    assert len(h.bodies) == 1
    tw = st.GetPrimAtPath(rh.ROOT + "/b0_0")
    cube = next(p for p in Usd.PrimRange(tw) if p.IsA(UsdGeom.Cube))
    assert UsdShade.MaterialBindingAPI(cube).ComputeBoundMaterial()[0].GetPath() == m.GetPath()
    assert UsdGeom.Imageable(cube).ComputeVisibility() == "inherited" and UsdGeom.Imageable(v).ComputeVisibility() == "invisible"
    assert not any(p.HasAPI(UsdPhysics.CollisionAPI) or p.HasAPI(UsdPhysics.RigidBodyAPI) for p in Usd.PrimRange(tw))
    monkeypatch.setattr(h, "_pose", lambda path: Gf.Matrix4d().SetTranslate(Gf.Vec3d(2, 0, 0)))
    h.update(); h.update()
    assert h.writes == 1
    assert UsdGeom.Xformable(cube).ComputeLocalToWorldTransform(0).ExtractTranslation() == Gf.Vec3d(2, 0, 0)
