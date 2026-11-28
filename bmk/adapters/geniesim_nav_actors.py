"""导航测评台的场景道具：目标点标记、临时障碍（纸箱 / 堆头）、走动的人体替身。由判定钩子按 BMK_NAV_ACTORS 建。

BMK_NAV_ACTORS='{
  "goal": {"pos": [x, y], "yaw_deg": 90},                      # 导航点标记：/World/bmk_nav/goal（只有外观、没有碰撞），
                                                               # 判定里登记成物体 nav_goal（NAV.* 规格卡的 $goal 绑它）
  "actors": [
    {"id": "box1", "kind": "box", "pos": [x, y], "half": [0.3, 0.4, 0.5], "yaw_deg": 0},       # 临时障碍（运动学刚体，有碰撞）
    {"id": "p1", "kind": "human", "path": [[x, y], ...], "speed": 0.8, "t0": 2.0,              # 行人：沿折线走（运动学胶囊，
     "mode": "once" | "pingpong" | "loop", "radius": 0.2, "height": 1.7}                        # 半径 0.2 m、高 1.7 m，有碰撞）
  ],
  "state_file": "<路径>"                                       # 每 0.1 仿真秒写一次道具状态（导航模块的“感知”读它，
}'                                                             # 相当于真值感知；正式评测的被测方要换成自己的感知）

信号：WorldState.human_min_dist = 机器人（底盘矩形 + 两只夹爪）到最近行人胶囊表面的水平距离（collision_human 用）；
机器人与道具的接触算进 robot_scene_impulse（collision_scene 用，见 geniesim_hook BMK_SCENE_IMPULSE）。
summary() 进 result.json 的 nav_actors：每个行人的最小距离、接触次数。
"""
from __future__ import annotations

import json
import math
import os
from typing import Dict, List, Optional, Tuple

ROOT = "/World/bmk_nav"
CHASSIS = (-0.375, 0.382, -0.318, 0.318)


def path_point(path: List[Tuple[float, float]], s: float, mode: str) -> Tuple[float, float, float]:
    """折线上弧长 s 处的点和行进方向（mode：once 走完停在终点；pingpong 来回；loop 首尾相接循环）。"""
    pts = [tuple(map(float, p[:2])) for p in path]
    if mode == "loop" and pts[0] != pts[-1]:
        pts = pts + [pts[0]]
    seg = [math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts[:-1], pts[1:])]
    total = sum(seg)
    if total < 1e-9:
        return pts[0][0], pts[0][1], 0.0
    back = False
    if mode == "once":
        s = min(max(s, 0.0), total)
    elif mode == "pingpong":
        s = s % (2 * total)
        if s > total:
            s, back = 2 * total - s, True
    else:
        s = s % total
    for (a, b), L in zip(zip(pts[:-1], pts[1:]), seg):
        if s <= L:
            f = s / max(L, 1e-9)
            h = math.atan2(b[1] - a[1], b[0] - a[0]) + (math.pi if back else 0.0)
            return a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1]), h
        s -= L
    a, b = pts[-2], pts[-1]
    return b[0], b[1], math.atan2(b[1] - a[1], b[0] - a[0])


def rect_point_dist(pose: Tuple[float, float, float], p: Tuple[float, float], rect=CHASSIS) -> float:
    """世界点到机器人底盘矩形（base_link 系 rect，位姿 pose）的水平距离；在里面为 0。"""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = p[0] - x, p[1] - y
    u, v = c * dx + s * dy, -s * dx + c * dy
    ex = max(rect[0] - u, 0.0, u - rect[1])
    ey = max(rect[2] - v, 0.0, v - rect[3])
    return math.hypot(ex, ey)


class NavActors:
    def __init__(self, cfg: dict, reader):
        self.cfg = cfg
        self.reader = reader
        self.actors = list(cfg.get("actors") or [])
        self.state_file = cfg.get("state_file") or os.environ.get("BMK_NAV_ACTORS_STATE")
        self.paths: Dict[str, str] = {}
        self._prims = {}
        self.t = 0.0
        self._next_write = 0.0
        self.min_dist: Dict[str, float] = {}
        self.contacts: Dict[str, int] = {}
        self._touching: Dict[str, bool] = {}

    # ---------- 回合开始（物理线程） ----------
    def setup(self):
        from isaacsim.core.utils.stage import get_current_stage
        from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics
        stage = get_current_stage()
        UsdGeom.Xform.Define(stage, ROOT)
        goal = self.cfg.get("goal")
        if goal:
            gx, gy = (float(v) for v in goal["pos"][:2])
            yd = float(goal.get("yaw_deg") or 0.0)
            xf = UsdGeom.Xform.Define(stage, f"{ROOT}/goal")
            api = UsdGeom.XformCommonAPI(xf)
            api.SetTranslate(Gf.Vec3d(gx, gy, 0.0))
            api.SetRotate(Gf.Vec3f(0.0, 0.0, yd))
            disc = UsdGeom.Cylinder.Define(stage, f"{ROOT}/goal/disc")      # 只有外观：地上一个薄圆片 + 朝向箭头
            disc.CreateRadiusAttr(0.15)
            disc.CreateHeightAttr(0.004)
            disc.CreateAxisAttr("Z")
            UsdGeom.XformCommonAPI(disc).SetTranslate(Gf.Vec3d(0, 0, 0.003))
            disc.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.8, 0.2)])
            arrow = UsdGeom.Cube.Define(stage, f"{ROOT}/goal/arrow")
            arrow.CreateSizeAttr(1.0)
            UsdGeom.XformCommonAPI(arrow).SetTranslate(Gf.Vec3d(0.2, 0, 0.004))
            UsdGeom.XformCommonAPI(arrow).SetScale(Gf.Vec3f(0.2, 0.04, 0.004))
            arrow.CreateDisplayColorAttr([Gf.Vec3f(0.1, 0.8, 0.2)])
            self.reader.objects["nav_goal"] = f"{ROOT}/goal"
        for a in self.actors:
            aid = a["id"]
            path = f"{ROOT}/{aid}"
            if a.get("kind") == "human":
                r, h = float(a.get("radius", 0.2)), float(a.get("height", 1.7))
                x, y, yaw = path_point(a["path"], 0.0, a.get("mode", "once"))
                g = UsdGeom.Capsule.Define(stage, path)
                g.CreateRadiusAttr(r)
                g.CreateHeightAttr(max(h - 2 * r, 0.01))
                g.CreateAxisAttr("Z")
                UsdGeom.XformCommonAPI(g).SetTranslate(Gf.Vec3d(x, y, h / 2))
                g.CreateDisplayColorAttr([Gf.Vec3f(0.87, 0.68, 0.55)])
                a["_pos"] = (x, y)
            else:
                hx, hy, hz = (float(v) for v in a.get("half", (0.3, 0.3, 0.4)))
                g = UsdGeom.Cube.Define(stage, path)
                g.CreateSizeAttr(1.0)
                api = UsdGeom.XformCommonAPI(g)
                api.SetTranslate(Gf.Vec3d(float(a["pos"][0]), float(a["pos"][1]), hz))
                api.SetRotate(Gf.Vec3f(0.0, 0.0, float(a.get("yaw_deg", 0.0))))
                api.SetScale(Gf.Vec3f(2 * hx, 2 * hy, 2 * hz))
                g.CreateDisplayColorAttr([Gf.Vec3f(0.72, 0.55, 0.33)])
                a["_pos"] = (float(a["pos"][0]), float(a["pos"][1]))
            prim = g.GetPrim()
            UsdPhysics.CollisionAPI.Apply(prim)
            rb = UsdPhysics.RigidBodyAPI.Apply(prim)
            rb.CreateKinematicEnabledAttr(True)
            PhysxSchema.PhysxContactReportAPI.Apply(prim).CreateThresholdAttr().Set(0.0)
            self.paths[aid] = path
            self.min_dist[aid] = math.inf
            self.contacts[aid] = 0

    # ---------- 每个物理步 ----------
    def tick(self, t: float):
        """行人沿路线走（运动学刚体：每步设位姿，PhysX 按运动学目标推开碰到的东西）。"""
        self.t = t
        for a in self.actors:
            if a.get("kind") != "human":
                continue
            s = max(0.0, t - float(a.get("t0", 0.0))) * float(a.get("speed", 0.8))
            x, y, yaw = path_point(a["path"], s, a.get("mode", "once"))
            a["_pos"] = (x, y)
            a["_yaw"] = yaw
            prim = self._prims.get(a["id"])
            if prim is None:
                from isaacsim.core.prims import SingleXFormPrim
                prim = self._prims[a["id"]] = SingleXFormPrim(self.paths[a["id"]])
            import numpy as np
            h = yaw / 2
            prim.set_world_pose(np.array([x, y, float(a.get("height", 1.7)) / 2]),
                                np.array([math.cos(h), 0.0, 0.0, math.sin(h)]))

    # ---------- 每次采样（20 Hz） ----------
    def step(self, s):
        """写 human_min_dist、统计接触，按时写状态文件。"""
        base = s.robot.base
        pose = (base[0], base[1], math.radians(base[2]))
        hands = [g.pos[:2] for g in s.grippers.values() if getattr(g, "pos", None) is not None]
        dmin = math.inf
        for a in self.actors:
            if a.get("kind") != "human":
                continue
            p = a["_pos"]
            r = float(a.get("radius", 0.2))
            d = rect_point_dist(pose, p) - r
            for h in hands:
                d = min(d, math.hypot(h[0] - p[0], h[1] - p[1]) - r - 0.05)
            d = max(d, 0.0)
            self.min_dist[a["id"]] = min(self.min_dist[a["id"]], d)
            dmin = min(dmin, d)
        if dmin < math.inf:
            s.human_min_dist = min(s.human_min_dist, dmin)
        # 接触：机器人连杆 ↔ 道具
        col = self.reader.contacts
        with col.lock:
            pairs = dict(col.pairs)
        robot = (self.reader.robot_root or "\x00") + "/"
        touching = {aid: False for aid in self.paths}
        for (a, b), imp in pairs.items():
            for aid, path in self.paths.items():
                if (a == path and b.startswith(robot)) or (b == path and a.startswith(robot)):
                    touching[aid] = True
        for aid, on in touching.items():
            if on and not self._touching.get(aid):
                self.contacts[aid] += 1
            self._touching[aid] = on
        if self.state_file and s.t + 1e-9 >= self._next_write:
            self._next_write = s.t + 0.1
            self.write_state(s.t)

    def write_state(self, t: float):
        out = []
        for a in self.actors:
            if a.get("kind") == "human":
                out.append({"id": a["id"], "kind": "human", "pos": list(a["_pos"]), "radius": float(a.get("radius", 0.2)),
                            "yaw": a.get("_yaw", 0.0)})
            else:
                hx, hy, _ = a.get("half", (0.3, 0.3, 0.4))
                out.append({"id": a["id"], "kind": "box", "shape": "box", "pos": list(a["_pos"]), "half": [hx, hy],
                            "yaw": math.radians(float(a.get("yaw_deg", 0.0)))})
        tmp = self.state_file + ".tmp"
        with open(tmp, "w") as f:
            json.dump({"t": t, "actors": out}, f)
        os.replace(tmp, self.state_file)

    def summary(self) -> dict:
        return {"actors": [a["id"] for a in self.actors], "goal": self.cfg.get("goal"),
                "min_dist_m": {k: (None if math.isinf(v) else round(v, 3)) for k, v in self.min_dist.items()},
                "contacts": dict(self.contacts)}
