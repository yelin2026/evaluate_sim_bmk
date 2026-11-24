"""BMK 6 determinism study: run the scripted task-3 episode (kosmo/render_task3.py) several times
in ONE Isaac Sim process under different PhysX settings and record final + intermediate poses.

    /isaac-sim/python.sh tools/bmk6/det_study.py <task.usda> <out.json> \
        --variants '[{"name":"base","repeats":5,"settings":{}}, ...]'

render_task3.py is not modified: it is executed with runpy, with SimulationApp / SimulationContext
swapped for patched versions that (a) reuse one app, (b) apply bmk.sim_settings before physics
starts, (c) run `substeps` physics steps per sim.step call, (d) count every PhysX step (also the
ones replicator/app.update trigger while rendering), (e) snapshot object poses every 30 control
ticks and at the end. `settings.render=true` runs the episode in video mode (replicator steps
every frame, PNG writes disabled) to measure the render on/off effect.
"""
import argparse
import hashlib
import json
import os
import runpy
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, REPO)

ap = argparse.ArgumentParser()
ap.add_argument("task_usda")
ap.add_argument("out_json")
ap.add_argument("--variants", required=True, help="JSON list or @file")
ap.add_argument("--script", default=os.path.join(REPO, "kosmo", "render_task3.py"))
args = ap.parse_args()
VARIANTS = json.loads(open(args.variants[1:]).read() if args.variants.startswith("@") else args.variants)

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": 960, "height": 540})

import isaacsim  # noqa: E402
import numpy as np  # noqa: E402
import omni.physx  # noqa: E402
import omni.usd  # noqa: E402
import PIL.Image  # noqa: E402
import isaacsim.core.api as core_api  # noqa: E402
from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleRigidPrim  # noqa: E402

from bmk.sim_settings import DEFAULTS_ISAAC, apply_physics_settings  # noqa: E402

OBJS = ["GrapeJuice", "OrangeJuice", "Cola", "ShoppingCart"]
CUR = {}          # current settings
RUN = {}          # current run record

isaacsim.SimulationApp = lambda *a, **k: app
_real_close = app.close
app.close = lambda *a, **k: None
PIL.Image.Image.save = lambda *a, **k: None   # render variant: render but never write PNGs

_step_sub = omni.physx.get_physx_interface().subscribe_physics_step_events(
    lambda dt: RUN.__setitem__("physx_steps", RUN.get("physx_steps", 0) + 1) if RUN else None)


def read_poses():
    out = {}
    for n, p in RUN["prims"].items():
        pos, q = p.get_world_pose()
        out[n] = [float(x) for x in pos] + [float(x) for x in q]
    return out


class DetSim(SimulationContext):
    def __init__(self, physics_dt=None, rendering_dt=None, **kw):
        if getattr(self, "_det_init", False):
            return
        s = CUR
        if s["device"] == "cpu":       # cuda: keep the process default (what render_task3 gets), see run order note
            kw["device"] = "cpu"
        super().__init__(physics_dt=s["physics_dt"] / s["substeps"], rendering_dt=s["rendering_dt"], **kw)
        stage = omni.usd.get_context().get_stage()
        RUN["scenes"] = apply_physics_settings(stage, s)
        if s.get("jitter_mm"):   # sensitivity probe: shift the drinks by a seeded sub-mm xy offset before physics
            from pxr import Gf, UsdGeom
            rng = np.random.default_rng(int(s.get("seed", 0)) * 1000 + RUN["rep"])
            RUN["jitter"] = {}
            for n in OBJS[:3]:
                xf = UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/Objects/{n}"))
                d = rng.normal(0, s["jitter_mm"] / 1000.0, 2)
                M = xf.GetLocalTransformation() * Gf.Matrix4d().SetTranslate(Gf.Vec3d(d[0], d[1], 0))
                xf.MakeMatrixXform().Set(M)
                RUN["jitter"][n] = [float(d[0]), float(d[1])]
        from isaacsim.core.simulation_manager import SimulationManager
        RUN["device_actual"] = SimulationManager.get_physics_sim_device()
        prim = stage.GetPrimAtPath(RUN["scenes"][0])
        RUN["scene_attrs"] = {a.GetName(): str(a.Get()) for a in prim.GetAttributes() if a.GetName().startswith("physxScene:")}
        self._det_init = True
        self._ticks = 0

    def step(self, render=True, update_fabric=False):
        for _ in range(CUR["substeps"]):
            super().step(render=render, update_fabric=update_fabric)
        self._ticks += 1
        if "prims" not in RUN:
            RUN["prims"] = {}
            for n in OBJS:
                p = SingleRigidPrim(f"/World/Objects/{n}/entity")
                p.initialize()
                RUN["prims"][n] = p
        if self._ticks % 120 == 0:     # every 1 s of sim time (30 control frames)
            RUN["traj"].append(read_poses())

    def stop(self):
        if "prims" in RUN and "final" not in RUN:
            RUN["final"] = read_poses()
            RUN["ticks"] = self._ticks
        super().stop()


core_api.SimulationContext = DetSim
import isaacsim.core.api.simulation_context as _scm  # noqa: E402
_scm.SimulationContext = DetSim

results = {"task": args.task_usda, "script": args.script,
           "script_sha256": hashlib.sha256(open(args.script, "rb").read()).hexdigest(), "variants": []}
for v in VARIANTS:
    s = dict(DEFAULTS_ISAAC)
    s.update(v.get("settings", {}))
    vr = {"name": v["name"], "settings": s, "runs": []}
    results["variants"].append(vr)
    for r in range(int(v.get("repeats", 3))):
        CUR.clear()
        CUR.update(s)
        RUN.clear()
        RUN.update({"traj": [], "physx_steps": 0, "rep": r})
        SimulationContext.clear_instance()
        mode = "video" if s.get("render") else "dry"
        sys.argv = [args.script, args.task_usda, f"/tmp/bmk6_frames_{os.getpid()}", "--mode", mode]
        t0 = time.time()
        err = None
        try:
            runpy.run_path(args.script, run_name="__main__")
        except SystemExit:
            pass
        except Exception as e:  # keep going with the other variants
            import traceback
            traceback.print_exc()
            err = repr(e)
        rec = {k: RUN.get(k) for k in ("final", "traj", "physx_steps", "ticks", "scenes", "device_actual", "scene_attrs", "jitter")}
        rec.update(wall_s=round(time.time() - t0, 1), error=err)
        vr["runs"].append(rec)
        print(f"[bmk6] {v['name']} run {r}: dev={rec['device_actual']} steps={rec['physx_steps']} ticks={rec['ticks']} wall={rec['wall_s']}s "
              f"final={ {k: [round(x, 4) for x in p[:3]] for k, p in (rec['final'] or {}).items()} }", flush=True)
        json.dump(results, open(args.out_json, "w"), indent=1)
    SimulationContext.clear_instance()

json.dump(results, open(args.out_json, "w"), indent=1)
print("[bmk6] wrote", args.out_json, flush=True)
_real_close()
