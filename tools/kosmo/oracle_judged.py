"""Run a BMK-2 reference solution (kosmo/oracle_*.py) with the BMK judge hook attached (online K0x judging).

    /isaac-sim/python.sh tools/kosmo/oracle_judged.py <task name> kosmo/oracle_open_microwave.py <oracle args...>
    env: BMK_SPEC=specs/tasks/K01.yaml BMK_BINDINGS='<kosmo_layout bindings>' BMK_OUT=<dir>

Purpose (BMK7 test validation, item 1): show that the judge (BmkJudgeHook + K0x card, same as in
tools/g1/run_episode.py) calls a reference-solution episode a success, and that kosmo_metrics / the reports read
its output. The oracle files are not edited: oracle_sim.Rig is patched when the oracle imports it.
  * Rig.start  -> G1Api / G1Env shim (bmk/adapters/isaac_g1.py) + BmkJudgeHook.start_callback
  * every physics substep -> api.tick (contacts, judge at 20 Hz); every frame (30 Hz) -> step_callback (control step)
  * rig.sim.stop -> end_callback (writes result.json) before the oracle stops physics
Note: the oracle robot is G1 + Dex3 (BMK-2), the runner's is G1 + Dex1; gripper joints are mapped to the Dex3
index finger. The oracle grasp is kinematic (FollowGrasp: the door angle follows the held bar point, palm ~10 cm
off the bar), so "touch" may legitimately never trigger; K01 success does not need it.
"""
import importlib.abc
import importlib.util
import json
import os
import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
TASK = sys.argv[1]
SCRIPT = str(Path(sys.argv[2]).resolve())
sys.argv = [SCRIPT] + sys.argv[3:]

os.environ.setdefault("BMK_CONTRACT", str(ROOT / "contracts/kosmo_g1.yaml"))
os.environ.setdefault("BMK_OUT", str(ROOT / "out/runs_oracle_judged"))
os.environ.setdefault("BMK_SNAPSHOT", "0")
os.environ.setdefault("BMK_REACH", "0")
os.environ.setdefault("BMK_CONTROL_HZ", "30")          # oracle frame = 4 substeps at 120 Hz
os.environ.setdefault("BMK_GRIP_OPEN", "lower")        # Dex3 index_0: 0 open .. 0.9 closed (oracle FINGERS_CLOSED)
os.environ.setdefault("BMK_GRIP_DELTA", "0.3")
os.environ.setdefault("BMK_EE_LINKS", json.dumps({"left": "left_hand_palm_link", "right": "right_hand_palm_link"}))

STATE = {}


def preauthor_contacts():
    """Contact reports must be on before physics starts (as in run_episode.py): the hook applying
    PhysxContactReportAPI during play rebuilds the bodies and invalidates every tensor view."""
    import omni.usd
    from pxr import PhysxSchema, Usd, UsdPhysics
    stage = omni.usd.get_context().get_stage()
    n = 0
    for root in ("/World/Robot", "/World/Objects"):
        rp = stage.GetPrimAtPath(root)
        for prim in (Usd.PrimRange(rp) if rp and rp.IsValid() else []):
            if prim.HasAPI(UsdPhysics.RigidBodyAPI) and not prim.HasAPI(PhysxSchema.PhysxContactReportAPI):
                PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
                n += 1
    print(f"[oracle_judged] contact reports pre-authored on {n} rigid bodies", flush=True)


def make_hook(stage, robot):
    """G1Api + G1Env + BmkJudgeHook for the oracle's robot. The oracle teleports the robot root every frame, so the
    pelvis is the articulation's root link: a SingleRigidPrim on it would invalidate the physics view (BMK1 gotcha),
    and every view the oracle makes afterwards fails. Use the articulation itself for the pelvis pose instead."""
    import isaacsim.core.prims as P
    from bmk.adapters.isaac_g1 import G1Api, G1Env
    from bmk.adapters.geniesim_hook import BmkJudgeHook
    orig = P.SingleRigidPrim
    P.SingleRigidPrim = lambda path, *a, **k: robot if str(path).endswith("/pelvis") else orig(path, *a, **k)
    try:
        api = G1Api(stage, robot)
    finally:
        P.SingleRigidPrim = orig
    env = G1Env(api, TASK)
    env.cfg["gripper_joints"] = ["left_hand_index_0_joint", "right_hand_index_0_joint"]
    hook = BmkJudgeHook()
    hook.start_callback(env, None)
    STATE.update(api=api, env=env, hook=hook)


def patch(mod):
    Rig = mod.Rig
    start0, frames0 = Rig.start, Rig.frames

    def start(self, *a, **k):
        preauthor_contacts()
        r = start0(self, *a, **k)
        make_hook(self.stage, self.robot)
        api = STATE["api"]
        self.hooks.append(lambda rig: api.tick(rig.sim.get_physics_dt(), rig.t))   # state after the previous substep
        stop0 = self.sim.stop

        def stop(*a2, **k2):
            finish("oracle stop")
            return stop0(*a2, **k2)
        self.sim.stop = stop
        return r

    def frames(self, n, fn=None):
        if "hook" not in STATE:
            return frames0(self, n, fn)

        def fn2(t, k):
            if fn:
                fn(t, k)
            STATE["env"].current_step += 1
            STATE["hook"].step_callback(STATE["env"], None)
        return frames0(self, n, fn2)

    Rig.start, Rig.frames = start, frames


def finish(why):
    h = STATE.get("hook")
    if h is None or STATE.get("done"):
        return
    STATE["done"] = True
    h.end_callback(STATE["env"], None)
    try:
        res = json.loads((h.out_dir / "result.json").read_text())
        r = res.get("result") or {}
        print(f"[oracle_judged] {why}: success={r.get('success')} end={r.get('end_reason')} "
              f"first_achieved_t={r.get('first_achieved_t')} tags={r.get('failure_tags')} "
              f"RESULT_DIR {h.out_dir}", flush=True)
    except Exception as e:
        print(f"[oracle_judged] {why}: result.json unreadable: {e}", flush=True)


class _Finder(importlib.abc.MetaPathFinder):
    def find_spec(self, name, path, target=None):
        if name != "oracle_sim":
            return None
        sys.meta_path.remove(self)
        try:
            spec = importlib.util.find_spec(name)
        finally:
            sys.meta_path.insert(0, self)
        if spec is None:
            return None
        exec0 = spec.loader.exec_module

        def exec_module(m):
            exec0(m)
            patch(m)
        spec.loader.exec_module = exec_module
        return spec


def patch_generic():
    """Scripts without oracle_sim.Rig (kosmo/render_task3.py, the K03 scripted reference): hook onto every
    SimulationContext.step; one control step = SUBSTEPS physics steps (render_task3: 4 x 1/120 s per frame)."""
    from isaacsim.core.api import SimulationContext
    step0, stop0, init0 = SimulationContext.step, SimulationContext.stop, SimulationContext.initialize_physics

    def initialize_physics(self, *a, **k):
        preauthor_contacts()
        return init0(self, *a, **k)
    SimulationContext.initialize_physics = initialize_physics
    sub = int(os.environ.get("ORACLE_SUBSTEPS", "4"))

    def step(self, *a, **k):
        r = step0(self, *a, **k)
        if "hook" not in STATE and self.is_playing():
            from isaacsim.core.prims import SingleArticulation
            import omni.usd
            robot = SingleArticulation("/World/Robot")
            robot.initialize()
            make_hook(omni.usd.get_context().get_stage(), robot)
            STATE.update(n=0, t=0.0)
        if "hook" in STATE and not STATE.get("done"):
            STATE["t"] += self.get_physics_dt()
            STATE["api"].tick(self.get_physics_dt(), STATE["t"])
            STATE["n"] += 1
            if STATE["n"] % sub == 0:
                STATE["env"].current_step += 1
                STATE["hook"].step_callback(STATE["env"], None)
        return r

    def stop(self, *a, **k):
        finish("script stop")
        return stop0(self, *a, **k)
    SimulationContext.step, SimulationContext.stop = step, stop


def patch_app_close():
    import isaacsim
    close0 = isaacsim.SimulationApp.close

    def close(self, *a, **k):
        finish("app close")
        return close0(self, *a, **k)
    isaacsim.SimulationApp.close = close


if os.path.basename(SCRIPT).startswith("oracle_"):
    sys.meta_path.insert(0, _Finder())
else:
    import isaacsim
    _App0 = isaacsim.SimulationApp.__init__

    def _app_init(self, *a, **k):   # isaacsim.core.api only imports once the app runs
        _App0(self, *a, **k)
        patch_generic()
    isaacsim.SimulationApp.__init__ = _app_init
patch_app_close()
try:
    runpy.run_path(SCRIPT, run_name="__main__")
finally:
    finish("script end")
