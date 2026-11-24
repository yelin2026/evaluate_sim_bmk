"""Canonical PhysX settings for kosmo BMK episodes (BMK 6: reproducibility).

Usage (inside Isaac Sim, after the task stage is open and the SimulationContext exists,
BEFORE physics is initialised / the timeline plays):

    from bmk.sim_settings import CANONICAL, apply_physics_settings
    apply_physics_settings(stage, CANONICAL)

or bake them into a sublayer that the task USD (or the runner) adds on top:

    python -m bmk.sim_settings --write-layer out/physics_settings.usda

The study that picked these values is docs/bmk6_reproducibility.md. Only `pxr` is needed
here (imported lazily), so the module imports fine outside Isaac Sim.

Runner rules that are NOT scene attributes (the episode loop must follow them):
  * advance physics only with SimulationContext.step(render=False); refresh cameras with
    SimulationContext.render(). rep.orchestrator.step() (and app.update() while the timeline plays)
    also advances physics by rendering_dt outside the control loop -> render on/off changes results.
  * physics_dt 1/120 with one PhysX step per control tick (substeps=1), CPU device.
"""
from __future__ import annotations

import argparse
import copy

# Scene-level knobs. Keys map 1:1 to physxScene:* attributes (see _SCENE_ATTRS) plus a few
# runner-side values (dt, substeps, device) that the episode loop / SimulationContext must honour.
# None = leave whatever SimulationContext / the USD already set (that is the "as before BMK 6" baseline:
# render_task3.py & co. get CPU PhysX, TGS, CCD on, stabilization off, per-body iteration counts).
DEFAULTS_ISAAC = {
    "physics_dt": 1 / 120,
    "rendering_dt": 1 / 30,
    "substeps": 1,          # physics steps per 1/120 s control tick (dt_physx = physics_dt / substeps)
    "device": None,         # "cpu" -> CPU dynamics + MBP broadphase; "cuda" -> GPU dynamics + GPU broadphase
    "enhanced_determinism": None,
    "solver": None,         # "TGS" | "PGS"
    "pos_iters": None,      # forces min=max position iterations on the scene (overrides per-body values)
    "vel_iters": None,
    "stabilization": None,
    "ccd": None,
    "render": False,        # whether replicator/app.update() render steps run during the episode
}

# Picked from the measured study (docs/bmk6_reproducibility.md).
CANONICAL = dict(DEFAULTS_ISAAC)
CANONICAL.update({
    "device": "cpu",
    "enhanced_determinism": True,
    "solver": "TGS",
    "ccd": True,
    "stabilization": False,
})

_SCENE_ATTRS = {
    "enhanced_determinism": "physxScene:enableEnhancedDeterminism",
    "stabilization": "physxScene:enableStabilization",
    "ccd": "physxScene:enableCCD",
    "solver": "physxScene:solverType",
}


def settings(**overrides) -> dict:
    s = copy.deepcopy(CANONICAL)
    unknown = set(overrides) - set(s)
    if unknown:
        raise KeyError(f"unknown sim settings: {sorted(unknown)}")
    s.update(overrides)
    return s


def _scene_prims(stage):
    return [p for p in stage.Traverse() if p.GetTypeName() == "PhysicsScene"]


def scene_attributes(s: dict | None = None) -> dict:
    """physxScene:* attribute name -> (value, Sdf type name) for the given settings (None = untouched)."""
    s = s or CANONICAL
    out = {"physxScene:timeStepsPerSecond": (int(round(s["substeps"] / s["physics_dt"])), "UInt")}
    if s["device"] is not None:
        gpu = s["device"].startswith("cuda")
        out["physxScene:enableGPUDynamics"] = (gpu, "Bool")
        out["physxScene:broadphaseType"] = ("GPU" if gpu else "MBP", "Token")
    for key, attr in _SCENE_ATTRS.items():
        if s[key] is not None:
            out[attr] = (s[key], "Token" if key == "solver" else "Bool")
    for key, name in (("pos_iters", "Position"), ("vel_iters", "Velocity")):
        if s[key] is not None:
            out[f"physxScene:min{name}IterationCount"] = (int(s[key]), "UInt")
            out[f"physxScene:max{name}IterationCount"] = (int(s[key]), "UInt")
    return out


def apply_physics_settings(stage, s: dict | None = None) -> list[str]:
    """Write the settings onto every PhysicsScene prim of `stage` (current edit target).
    Returns the scene prim paths touched. Call before physics starts (before play / initialize_physics)."""
    from pxr import Sdf
    attrs = scene_attributes(s)
    out = []
    for prim in _scene_prims(stage):
        if "PhysxSceneAPI" not in prim.GetAppliedSchemas():
            prim.AddAppliedSchema("PhysxSceneAPI")
        for name, (v, t) in attrs.items():
            a = prim.GetAttribute(name)
            if not a:
                a = prim.CreateAttribute(name, getattr(Sdf.ValueTypeNames, t))
            a.Set(v)
        out.append(str(prim.GetPath()))
    return out


def apply_carb_settings(s: dict | None = None) -> None:
    """Process-level settings that also affect results (call once after SimulationApp starts)."""
    import carb
    s = s or CANONICAL
    if s["device"] is None:
        return
    carb.settings.get_settings().set_bool("/physics/suppressReadback", s["device"].startswith("cuda"))


def write_layer(path: str, s: dict | None = None, scene_path: str = "/World/PhysicsScene") -> None:
    """Write an `over` layer carrying the scene settings, to sublayer on top of a task USD
    (stronger than scene.usda, so put it FIRST in the task's subLayers)."""
    from pxr import Sdf, Usd
    s = s or CANONICAL
    st = Usd.Stage.CreateNew(path)
    st.DefinePrim(scene_path, "PhysicsScene")      # typed so apply_physics_settings finds it ...
    apply_physics_settings(st, s)
    lyr = st.GetRootLayer()
    p = Sdf.Path(scene_path)
    while p != Sdf.Path.absoluteRootPath:          # ... then turn it and its parents into pure overs
        spec = lyr.GetPrimAtPath(p)
        spec.specifier = Sdf.SpecifierOver
        spec.typeName = ""
        p = p.GetParentPath()
    lyr.customLayerData = {"bmk_sim_settings": {k: str(v) for k, v in s.items()},
                           "note": "generated by bmk/sim_settings.py; runner-side keys (rendering_dt, render) "
                                   "are not USD attributes and must be honoured by the episode loop"}
    lyr.Save()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--write-layer")
    ap.add_argument("--scene-path", default="/World/PhysicsScene")
    a = ap.parse_args()
    if a.write_layer:
        write_layer(a.write_layer, scene_path=a.scene_path)
        print("wrote", a.write_layer)
    else:
        for k, v in CANONICAL.items():
            print(f"{k:22s} {v}")
