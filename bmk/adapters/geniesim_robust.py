"""扰动集 / corner case 难例集的回合开局改动（12-08，tools/kosmo/robust_followup.py 规划，判定钩子按 BMK_ROBUST 执行）。

BMK_ROBUST='{
  "dim": "pose",                                   # 维度名（只记录，报告按它分组）
  "obj_jitter": [{"obj": "Apple", "rel": [along, lateral], "dyaw_deg": 12}],      # 物体平移 + 绕竖直轴转；rel = 以
                                                   #   “机器人 → 物体”方向为 x 轴的水平偏移（米），也可写 "xy": [dx, dy]（世界系）
  "light": {"scale": 0.45, "temp_k": 3200},        # 场景里所有 UsdLux 灯：强度 × scale，打开色温并设成 temp_k
  "spawn": [{"id": "d1", "usd": "<资产 .usd(a)>" | "copy": "<物体 id>" | "box": [hx, hy, hz],
             "near": "<物体 id>", "rel": [along, lateral] | "xy": [x, y], "yaw_deg": 0, "kinematic": false,
             "max_extent": 0.25}]                  # 放在 near 物体旁边（底面贴着它的底面高度），或世界系 xy（地面）
}'
- 物体 id 是判定用的实例名（绑定里的 Apple、Cola…），在 StateReader.objects 里查 prim。
- spawn 的物体放在 /World/bmk_robust 下，不在资产契约里，判定看不见它（只是干扰）；"copy" 复制目标物体的 USD 引用和缩放
  （相似物紧挨着），"usd" 引用别的资产（宿主机模式下 /geniesim_assets 前缀换成 ASSETS_DIR），"box" 是纯色方块（遮挡 / 窄通道）。
- 引用进来的资产尺寸异常（最长边 > max_extent 或 < 2 cm）时整体缩放到合理大小，避免单位不一致的资产把场景撑爆。
- summary() 写进 result.json 的 "robust"：每项实际做了什么、失败原因；回合结束时干扰物有没有掉下去（掉 > 5 cm 记 fell）。
  报告只用 applied 全部成功的回合（tools/kosmo/robust_followup.py aggregate）。
"""
from __future__ import annotations

import math
import os
from typing import Any, Dict, List, Optional, Tuple

ROOT = "/World/bmk_robust"


def _yaw_q(deg: float):
    h = math.radians(deg) / 2
    return (math.cos(h), 0.0, 0.0, math.sin(h))


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def rel_to_world(robot_xy: Tuple[float, float], obj_xy: Tuple[float, float], rel) -> Tuple[float, float]:
    """以“机器人 → 物体”方向为 x 轴的偏移 (along, lateral) → 世界系偏移 (dx, dy)。"""
    ux, uy = obj_xy[0] - robot_xy[0], obj_xy[1] - robot_xy[1]
    n = math.hypot(ux, uy) or 1.0
    ux, uy = ux / n, uy / n
    a, l = float(rel[0]), float(rel[1])
    return a * ux - l * uy, a * uy + l * ux


def map_asset(path: str) -> str:
    """宿主机模式：清单里的 /geniesim_assets/... 换成本机资产目录。"""
    ad = os.environ.get("ASSETS_DIR", "")
    if path.startswith("/geniesim_assets/") and ad and not os.path.exists(path):
        return ad.rstrip("/") + path[len("/geniesim_assets"):]
    return path


class Robust:
    def __init__(self, cfg: Dict[str, Any], env, reader):
        self.cfg, self.env, self.reader = cfg or {}, env, reader
        self.report: Dict[str, Any] = {"dim": self.cfg.get("dim"), "case": self.cfg.get("case"), "applied": [], "errors": []}
        self._spawned: List[Tuple[str, str, float]] = []      # (id, prim 路径, 放下时底面 z)

    # ------------------------------------------------------------ 工具
    def _stage(self):
        from isaacsim.core.utils.stage import get_current_stage
        return get_current_stage()

    def _aabb(self, path: str):
        from isaacsim.core.utils.bounds import compute_aabb, create_bbox_cache
        b = compute_aabb(create_bbox_cache(), path)
        return [float(v) for v in b]           # xmin ymin zmin xmax ymax zmax

    def _robot_xy(self):
        pos, _q = self.env.api_core.get_obj_world_pose("robot")
        return float(pos[0]), float(pos[1])

    def _obj_path(self, oid: str) -> str:
        p = (self.reader.objects or {}).get(oid) if self.reader else None
        if not p:
            raise RuntimeError(f"找不到物体 {oid}")
        return p

    def _obj_center(self, oid: str):
        b = self._aabb(self._obj_path(oid))
        return (b[0] + b[3]) / 2, (b[1] + b[4]) / 2, b[2], b

    # ------------------------------------------------------------ 物体位姿
    def _jitter(self, items: List[dict]) -> None:
        import numpy as np
        from pxr import Usd, UsdPhysics
        stage = self._stage()
        rxy = self._robot_xy()
        jobs = []
        for it in items:
            oid = it["obj"]
            root = self._obj_path(oid)
            cx, cy, _z, _b = self._obj_center(oid)
            if "rel" in it:
                dx, dy = rel_to_world(rxy, (cx, cy), it["rel"])
            else:
                dx, dy = (float(v) for v in it.get("xy", (0, 0)))
            dyaw = float(it.get("dyaw_deg", 0))
            paths = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath(root)) if p.HasAPI(UsdPhysics.RigidBodyAPI)
                     and not UsdPhysics.RigidBodyAPI(p).GetKinematicEnabledAttr().Get()]
            if not paths:
                raise RuntimeError(f"{oid} 下没有动态刚体（固定件 / 布料不能挪）")
            jobs.append((oid, paths, cx, cy, dx, dy, dyaw))
            self.report["applied"].append({"op": "obj_jitter", "obj": oid, "dx": round(dx, 4), "dy": round(dy, 4), "dyaw_deg": round(dyaw, 2)})

        def _do():
            from isaacsim.core.prims import SingleRigidPrim
            for _oid, paths, cx, cy, dx, dy, dyaw in jobs:
                c, s = math.cos(math.radians(dyaw)), math.sin(math.radians(dyaw))
                for path in paths:
                    rb = SingleRigidPrim(path)
                    pos, q = rb.get_world_pose()
                    px, py = float(pos[0]) - cx, float(pos[1]) - cy          # 绕物体包围盒中心转
                    nx, ny = cx + c * px - s * py + dx, cy + s * px + c * py + dy
                    nq = _qmul(_yaw_q(dyaw), tuple(float(v) for v in q))
                    rb.set_world_pose(np.array([nx, ny, float(pos[2]) + 0.002]), np.array(nq))
                    rb.set_linear_velocity(np.zeros(3))
                    rb.set_angular_velocity(np.zeros(3))
        self.env.api_core.run_on_physics_loop(_do)

    # ------------------------------------------------------------ 灯光
    def _light(self, cfg: dict) -> None:
        from pxr import UsdLux
        stage = self._stage()
        k, temp = float(cfg.get("scale", 1.0)), cfg.get("temp_k")
        n = 0
        for p in stage.Traverse():
            if not p.HasAPI(UsdLux.LightAPI):
                continue
            L = UsdLux.LightAPI(p)
            a = L.GetIntensityAttr()
            v = a.Get() if a else None
            if v is not None:
                a.Set(float(v) * k)
            if temp:
                L.CreateEnableColorTemperatureAttr().Set(True)
                L.CreateColorTemperatureAttr().Set(float(temp))
            n += 1
        if not n:
            raise RuntimeError("场景里没有 UsdLux 灯（背景是 3DGS 时光照烘在背景里，改不了）")
        self.report["applied"].append({"op": "light", "lights": n, "scale": k, "temp_k": temp})

    # ------------------------------------------------------------ 干扰物
    def _ref_of(self, prim) -> Optional[str]:
        """prim 组合后的第一个外部引用（绝对路径）。"""
        for spec in prim.GetPrimStack():
            rl = spec.referenceList
            for items in (rl.prependedItems, rl.explicitItems, rl.appendedItems, rl.addedItems):
                for r in items:
                    if r.assetPath:
                        return spec.layer.ComputeAbsolutePath(r.assetPath)
        return None

    def _spawn(self, items: List[dict]) -> None:
        from pxr import Gf, UsdGeom, UsdPhysics
        stage = self._stage()
        UsdGeom.Xform.Define(stage, ROOT)
        rxy = self._robot_xy()
        for k, it in enumerate(items):
            sid = it.get("id") or f"d{k}"
            path = f"{ROOT}/{sid}"
            if it.get("near"):
                cx, cy, zmin, _b = self._obj_center(it["near"])
                if "rel" in it:
                    dx, dy = rel_to_world(rxy, (cx, cy), it["rel"])
                    x, y = cx + dx, cy + dy
                else:
                    x, y = cx + float(it.get("xy", (0, 0))[0]), cy + float(it.get("xy", (0, 0))[1])
                floor = zmin
            else:
                x, y = (float(v) for v in it["xy"])
                floor = float(it.get("z", 0.0))
            yaw = float(it.get("yaw_deg", 0.0))
            scale = None
            if "box" in it:
                hx, hy, hz = (float(v) for v in it["box"])
                g = UsdGeom.Cube.Define(stage, path)
                g.CreateSizeAttr(2.0)
                api = UsdGeom.XformCommonAPI(g)
                api.SetTranslate(Gf.Vec3d(x, y, floor + hz + 0.003))
                api.SetRotate(Gf.Vec3f(0, 0, yaw))
                api.SetScale(Gf.Vec3f(hx, hy, hz))
                g.CreateDisplayColorAttr([Gf.Vec3f(*(it.get("color") or (0.55, 0.45, 0.32)))])
                prim = g.GetPrim()
                UsdPhysics.CollisionAPI.Apply(prim)
                rb = UsdPhysics.RigidBodyAPI.Apply(prim)
                if it.get("kinematic"):
                    rb.CreateKinematicEnabledAttr().Set(True)
                else:
                    UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(it.get("mass", 0.4)))
                kind = "box"
            else:
                if it.get("copy"):
                    src = stage.GetPrimAtPath(self._obj_path(it["copy"]))
                    asset = self._ref_of(src)
                    if not asset:
                        raise RuntimeError(f"{it['copy']} 没有外部引用，复制不了")
                    sv = UsdGeom.XformCommonAPI(src).GetXformVectors(0)
                    scale = tuple(float(v) for v in sv[2]) if sv else None
                else:
                    asset = map_asset(str(it["usd"]))
                    if not os.path.exists(asset):
                        raise RuntimeError(f"资产不存在：{asset}")
                prim = stage.DefinePrim(path, "Xform")
                prim.GetReferences().AddReference(asset)
                api = UsdGeom.XformCommonAPI(prim)
                api.SetTranslate(Gf.Vec3d(x, y, floor + 0.05))
                api.SetRotate(Gf.Vec3f(0, 0, yaw))
                if scale:
                    api.SetScale(Gf.Vec3f(*scale))
                b = self._aabb(path)
                ext = max(b[3] - b[0], b[4] - b[1], b[5] - b[2])
                lim = float(it.get("max_extent", 0.25))
                if ext > lim or ext < 0.02:            # 单位不一致的资产：缩到最长边 0.12 m
                    f = 0.12 / max(ext, 1e-6)
                    s0 = scale or (1.0, 1.0, 1.0)
                    api.SetScale(Gf.Vec3f(*(v * f for v in s0)))
                    b = self._aabb(path)
                api.SetTranslate(Gf.Vec3d(x, y, floor + 0.05 + (floor + 0.004 - b[2])))     # 底面贴着支撑面
                kind = "copy" if it.get("copy") else "usd"
            self._spawned.append((sid, path, floor))
            self.report["applied"].append({"op": "spawn", "id": sid, "kind": kind, "near": it.get("near"),
                                           "x": round(x, 3), "y": round(y, 3), "floor_z": round(floor, 3)})

    # ------------------------------------------------------------ 入口
    def _safe(self, key, fn, v):
        try:
            fn(v)
        except Exception as e:
            self.report["errors"].append(f"{key}: {type(e).__name__}: {e}"[:300])

    def apply(self) -> None:
        """回合开始时调（钩子 start_callback，reader.setup 之后）。改舞台（灯、加物体）和 nav_actors 一样放到物理线程做。"""
        if self.cfg.get("obj_jitter"):
            self._safe("obj_jitter", self._jitter, self.cfg["obj_jitter"])
        stage_jobs = [(k, fn, self.cfg[k]) for k, fn in (("light", self._light), ("spawn", self._spawn)) if self.cfg.get(k)]
        if stage_jobs:
            def _jobs():
                for k, fn, v in stage_jobs:
                    self._safe(k, fn, v)
                print(f"[bmk_hook] 扰动 / 难例（舞台）：{self.report}", flush=True)
            self.env.api_core.run_on_physics_loop(_jobs)

    def finish(self) -> None:
        """回合结束：干扰物掉下支撑面（底面比放下时低 5 cm 以上）记 fell。"""
        for sid, path, floor in self._spawned:
            try:
                b = self._aabb(path)
                if b[2] < floor - 0.05:
                    self.report.setdefault("fell", []).append(sid)
            except Exception:
                pass

    def summary(self) -> dict:
        r = dict(self.report)
        r["ok"] = not r["errors"]
        return r
