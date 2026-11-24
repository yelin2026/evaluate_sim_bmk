"""Genie Sim 里的人体替身：建运动学刚体（躯干胶囊、手掌、手指），读接触，执行 bmk/human.py 的指令。

- 建在 /World/bmk_human 下：运动学刚体 + 碰撞 + 接触报告（阈值 0），肤色。手不动、人不走。
- 接触：从钩子的接触收集器里取“机器人连杆 ↔ 人体替身”的接触对，冲量 ÷ 物理步长 = 接触力；夹爪连杆碰到手指 = finger_contact。
- 固定在人手上（attach）：每个物理步把商品摆回开始固定时的位姿、速度清零（人手不动，等价于跟着手）。
- 拉力：和施力测试同一条路（PhysX apply_force_at_pos），由钩子统一施加。
"""
from __future__ import annotations

from typing import Dict, Optional, Tuple

from ..human import BODY_H, BODY_R, PALM_HALF, HumanModel

ROOT = "/World/bmk_human"


def _kinematic(stage, path: str, kind: str, size, pos, color=(0.87, 0.68, 0.55)):
    from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
    if kind == "capsule":
        g = UsdGeom.Capsule.Define(stage, path)
        g.CreateRadiusAttr(size[0])
        g.CreateHeightAttr(size[1])
        g.CreateAxisAttr("Z")
    else:
        g = UsdGeom.Cube.Define(stage, path)
        g.CreateSizeAttr(1.0)
        UsdGeom.XformCommonAPI(g).SetScale(Gf.Vec3f(*[2 * v for v in size]))
    UsdGeom.XformCommonAPI(g).SetTranslate(Gf.Vec3d(*pos))
    g.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    prim = g.GetPrim()
    UsdPhysics.CollisionAPI.Apply(prim)
    rb = UsdPhysics.RigidBodyAPI.Apply(prim)
    rb.CreateKinematicEnabledAttr(True)
    api = PhysxSchema.PhysxContactReportAPI.Apply(prim)
    api.CreateThresholdAttr().Set(0.0)
    return str(prim.GetPath())


class GenieSimHuman:
    def __init__(self, cfg: dict, reader, robot_radius_m: float = 0.35):
        self.model = HumanModel(cfg, robot_radius_m)
        self.cfg = cfg
        self.reader = reader
        self.paths: Dict[str, str] = {}
        self._rigid = None
        self._pin: Optional[Tuple] = None
        self.cmd = {"attach": self.model.attach, "force": []}

    def setup(self):
        from isaacsim.core.utils.stage import get_current_stage
        stage = get_current_stage()
        m = self.model
        bx, by = m.body
        hx, hy, hz = m.hand
        self.paths["body"] = _kinematic(stage, f"{ROOT}/body", "capsule", (BODY_R, BODY_H - 2 * BODY_R),
                                        (bx, by, BODY_H / 2))
        self.paths["palm"] = _kinematic(stage, f"{ROOT}/palm", "cube", PALM_HALF, (hx, hy, hz - PALM_HALF[2]))
        # 手指：手掌靠人体一侧一条（判夹到手指）
        fx, fy = hx + m.pull_dir[0] * 0.06, hy + m.pull_dir[1] * 0.06
        self.paths["finger"] = _kinematic(stage, f"{ROOT}/finger", "cube", (0.04, 0.012, 0.012), (fx, fy, hz + 0.012))
        if m.mode == "give":
            self._place_in_hand()

    def _rigid_prim(self):
        if self._rigid is None:
            from isaacsim.core.prims import SingleRigidPrim
            self._rigid = SingleRigidPrim(self.reader.objects[self.model.obj])
        return self._rigid

    def _place_in_hand(self):
        import numpy as np
        rp = self._rigid_prim()
        pos, quat = rp.get_world_pose()
        q = self.cfg.get("obj_quat")
        quat = np.array(q, dtype=float) if q else quat
        hx, hy, hz = self.model.hand
        rp.set_world_pose(np.array([hx, hy, hz + float(self.cfg.get("obj_half_h", 0.05)) + 0.002]), quat)
        rp.set_linear_velocity(np.zeros(3))
        rp.set_angular_velocity(np.zeros(3))

    def contacts(self, physics_dt: float) -> Tuple[float, bool]:
        """机器人与人体替身的最大接触力（N）、夹爪是否碰到手指。"""
        col = self.reader.contacts
        with col.lock:
            pairs = dict(col.pairs)
        robot = self.reader.robot_root or "\x00"
        f, finger = 0.0, False
        dt = physics_dt or 1 / 60
        for (a, b), imp in pairs.items():
            hum = a if a.startswith(ROOT) else (b if b.startswith(ROOT) else None)
            other = b if hum == a else a
            if hum is None or not other.startswith(robot + "/"):
                continue
            f = max(f, imp / dt)
            if hum == self.paths.get("finger") and any(k in other.lower() for k in ("gripper", "finger", "hand")):
                finger = True
        return f, finger

    def step(self, s, physics_dt: float):
        f, finger = self.contacts(physics_dt)
        self.cmd = self.model.step(s, f, finger)
        return self.cmd

    def tick(self):
        """每个物理步：收货时按人手弹簧阻尼施力（用这一步的实时位姿和速度）；递货时把商品固定在人手上。"""
        import numpy as np
        sp = self.cmd.get("spring")
        if sp and self.model.anchor is not None:
            rp = self._rigid_prim()
            pos, _ = rp.get_world_pose()
            vel = rp.get_linear_velocity()
            f = self.model.spring_force([float(v) for v in pos], [float(v) for v in vel])
            if not hasattr(self, "_mass"):
                try:
                    self._mass = float(rp.get_mass())
                except Exception:
                    self._mass = 0.0
            f[2] += self._mass * 9.81      # 人手托住商品的重量；8 N 上限只管拉扯 / 扶稳（满瓶橙汁 > 8 N，2026-11-23 实测会托不住）
            self._apply(f, [float(v) for v in pos])
        if not self.cmd.get("attach"):
            self._pin = None
            return
        rp = self._rigid_prim()
        if self._pin is None:
            self._pin = rp.get_world_pose()
        rp.set_world_pose(*self._pin)
        rp.set_linear_velocity(np.zeros(3))
        rp.set_angular_velocity(np.zeros(3))

    def _apply(self, f, pos):
        import carb
        import omni.physx
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import PhysicsSchemaTools, Usd, UsdPhysics, UsdUtils
        if not hasattr(self, "_body"):
            root = get_current_stage().GetPrimAtPath(self.reader.objects[self.model.obj])
            self._body = next((str(p.GetPath()) for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.RigidBodyAPI)), None)
            st = get_current_stage()
            sid = UsdUtils.StageCache.Get().GetId(st).ToLongInt()
            self._sid = sid if sid >= 0 else UsdUtils.StageCache.Get().Insert(st).ToLongInt()
        if self._body:
            omni.physx.get_physx_simulation_interface().apply_force_at_pos(
                self._sid, PhysicsSchemaTools.sdfPathToInt(self._body), carb.Float3(*f), carb.Float3(*pos), "Force")

    def summary(self) -> dict:
        return {"mode": self.model.mode, "obj": self.model.obj, "hand": self.model.hand, "body": self.model.body,
                "holding": self.model.holding, "events": self.model.log, "prims": self.paths}
