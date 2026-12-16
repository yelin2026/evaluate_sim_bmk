"""SleepGuard: wakes a rigid body that PhysX puts to sleep while it is still moving.

12-16 (R1 Pro hotel tidy, episode mi3, found by the user in the video): a handbag squeezed out of the gripper against the
wardrobe lost its last contact at t = 148.27 s and PhysX set it asleep in the same step, 1.02 m above the floor and moving
at about 0.1 m/s. A sleeping body gets no gravity: the bag hung in the air for the remaining 122 s (pose constant to the last
bit, contact force 0). A cup did the same in another episode. A replay of the recorded actions gives the identical freeze.
Sleep itself is kept (switching it off slows the simulation and changes every trajectory): only a body that falls asleep
faster than V_MIN is woken, so an episode without this fault stays the same.
"""
import math
from typing import Dict, List, Optional

V_MIN = 0.03          # m/s over one of the last two physics steps; PhysX may let a body rest below about 0.01


class SleepGuard:
    """io: bodies() -> [path], asleep(path) -> bool, position(path) -> (x, y, z) or None, wake(path)"""

    def __init__(self, io, v_min: float = V_MIN):
        self.io, self.v_min = io, v_min
        self.paths: Optional[List[str]] = None
        self.last: Dict[str, list] = {}           # up to 3 newest positions while awake
        self.down: Dict[str, bool] = {}
        self.events: List[dict] = []

    def step(self, dt: float, t: float) -> None:
        if self.paths is None:
            self.paths = list(self.io.bodies())
        for k in self.paths:
            asleep = self.io.asleep(k)
            if asleep and self.down.get(k, True):
                self.down[k] = True
                continue
            p = self.io.position(k)
            if p is None:
                continue
            h = self.last.setdefault(k, [])
            h.append(p)
            del h[:-3]
            self.down[k] = asleep
            if asleep:
                v = max((math.dist(a, b) for a, b in zip(h, h[1:])), default=0.0) / dt if dt else 0.0
                if v > self.v_min:
                    self.io.wake(k)
                    self.down[k] = False
                    self.events.append({"t": round(t, 3), "body": k, "speed": round(v, 3), "pos": [round(float(x), 3) for x in p]})
                h.clear()


class PhysxIO:
    """the rigid bodies under the given root prims of the open stage"""

    def __init__(self, roots):
        self.roots = list(roots)

    def bodies(self):
        from isaacsim.core.utils.stage import get_current_stage
        from omni.physx import get_physx_interface, get_physx_simulation_interface
        from pxr import PhysicsSchemaTools, Usd, UsdPhysics, UsdUtils
        stage = get_current_stage()
        self.sim, self.px = get_physx_simulation_interface(), get_physx_interface()
        self.sid = UsdUtils.StageCache.Get().GetId(stage).ToLongInt()
        self.ids = {}
        for r in self.roots:
            rp = stage.GetPrimAtPath(r)
            for p in Usd.PrimRange(rp) if rp and rp.IsValid() else ():
                if p.HasAPI(UsdPhysics.RigidBodyAPI) and not UsdPhysics.RigidBodyAPI(p).GetKinematicEnabledAttr().Get() \
                        and UsdPhysics.RigidBodyAPI(p).GetRigidBodyEnabledAttr().Get() is not False:
                    self.ids[str(p.GetPath())] = PhysicsSchemaTools.sdfPathToInt(str(p.GetPath()))
        return list(self.ids)

    def asleep(self, k):
        return bool(self.sim.is_sleeping(self.sid, self.ids[k]))

    def position(self, k):
        r = self.px.get_rigidbody_transformation(k)
        return tuple(float(x) for x in r["position"]) if r.get("ret_val") else None

    def wake(self, k):
        self.sim.wake_up(self.sid, self.ids[k])
