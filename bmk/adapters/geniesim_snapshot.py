"""回合存档与恢复：诊断时从失败前的状态重跑，不必每次从头跑。

存档（BMK_SNAPSHOT=<秒>，缺省 1.0；0 关闭）：钩子每隔这么多仿真秒，在物理线程里存一份完整状态，追加到
<回合输出目录>/snapshots.jsonl，每行一份：
  t / step        钩子计时（秒）与控制步
  robot           底座位姿（世界系，位置 + 四元数 wxyz）、整机所有关节的名字 / 位置 / 速度（含腰、头、夹爪内侧关节）
  objects         钩子跟踪的每个物体：根 prim、刚体位姿（wxyz）、线速度、角速度
  articulations   场景里的铰接物体（门、抽屉……）：各关节位置
  held            当时被夹住的物体：{手: {obj, offset}}，offset = 物体位置 − 夹爪中心（世界系）

恢复（BMK_RESTORE=<snapshots.jsonl 或回合输出目录>@<秒>）：取 t ≤ 该秒的最后一份存档，在回合开始时把底座、整机关节
（同时对齐关节驱动目标，速度清零）、物体、铰接物体都写回去，然后冻结 BMK_RESTORE_LOCK 秒（缺省 1.0）：每个物理步再写一遍，
盖掉被测模型照“恢复前的第一帧观测”出的动作（见 Restorer 说明）。放开后被测模型接手。
恢复结果写进 result.json 的 restore 字段：用了哪份存档、写回的数量、at_release（冻结结束时与存档的偏差 = 恢复精度）、
settled（放开后 0.5 s 的偏差，以及手里的物体是否还在手里）。

限制（2026-11-23）：
- Genie Sim 自己的检查树（分段进度）不恢复，从第一段重新检查；我们的判定也从恢复时刻重新计时。
- 被测模型那一侧的记忆（Agent 的决策历史、端到端策略的历史帧）不恢复，相当于模型从这个状态冷启动。
- 只恢复钩子跟踪的物体（场景 /World/Objects 等根下的物体 + 契约实例）；背景里的静态物体本来就不动。
"""
from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any, Dict, Optional
from .geniesim_signals import robot_link_pose

CENTER_LINK = {"left": "gripper_l_center_link", "right": "gripper_r_center_link"}


def _f(v):
    return [float(x) for x in v]


_RIGID: Dict[str, Any] = {}


def _rigid(root: str):
    """物体的刚体句柄（缓存）。只认本来就带 RigidBodyAPI 的 prim（根或其下 entity）——RigidPrim 的部分 setter 会给
    普通 prim 补上 RigidBodyAPI，货架这类静态件被这样包一下会变成会掉的刚体。不是刚体返回 None。"""
    if root in _RIGID:
        return _RIGID[root]
    from isaacsim.core.prims import SingleRigidPrim
    from isaacsim.core.utils.stage import get_current_stage
    from pxr import UsdPhysics
    stage = get_current_stage()
    rp = None
    for path in (root + "/entity", root):
        prim = stage.GetPrimAtPath(path)
        if prim and prim.IsValid() and prim.HasAPI(UsdPhysics.RigidBodyAPI):
            rp = SingleRigidPrim(path, reset_xform_properties=False)
            try:
                rp.initialize()
            except Exception:
                pass
            break
    _RIGID[root] = rp
    return rp


def reset_cache() -> None:
    """每个回合开始时清缓存（Genie Sim 换场景后旧句柄失效）。"""
    _RIGID.clear()


def load_snapshot(spec: str) -> Dict[str, Any]:
    """spec = <snapshots.jsonl 或回合输出目录>@<秒>：取 t ≤ 秒的最后一份。"""
    path, _, t = spec.rpartition("@")
    if not path:
        raise ValueError(f"BMK_RESTORE 写法：<snapshots.jsonl 或目录>@<秒>，收到 {spec!r}")
    p = Path(path)
    if p.is_dir():
        found = sorted(p.glob("snapshots.jsonl")) or sorted(p.glob("*/snapshots.jsonl"))
        if not found:
            raise FileNotFoundError(f"{p} 下没有 snapshots.jsonl")
        p = found[-1]
    t = float(t)
    best = None
    with open(p, encoding="utf-8") as f:
        for line in f:
            if not line.strip():
                continue
            s = json.loads(line)
            if s["t"] <= t + 1e-9:
                best = s
            else:
                break
    if best is None:
        raise ValueError(f"{p} 里没有 t ≤ {t} 的存档")
    best["_source"] = str(p)
    return best


class Snapshotter:
    def __init__(self, env, reader, out_dir: Path, every_s: float):
        self.env, self.reader, self.api = env, reader, env.api_core
        self.every_s = every_s
        self.next_t = 0.0
        self.path = Path(out_dir) / "snapshots.jsonl"
        self.n = 0

    # ---------- 存档（物理线程，钩子 _on_tick 里调用） ----------
    def maybe_save(self, t: float, step: int, state) -> None:
        if self.every_s <= 0 or t + 1e-9 < self.next_t:
            return
        self.next_t = t + self.every_s
        snap = capture(self.api, self.reader, state)
        snap.update(t=round(t, 4), step=step)
        with open(self.path, "a", encoding="utf-8") as f:
            f.write(json.dumps(snap) + "\n")
        self.n += 1


def capture(api, reader, state=None) -> Dict[str, Any]:
    from isaacsim.core.utils.xforms import get_world_pose
    art = api._get_articulation()
    bp, bq = art.get_world_pose()
    robot = {"base_pos": _f(bp), "base_quat": _f(bq), "dof_names": list(art.dof_names),
             "q": _f(art.get_joint_positions()), "qd": _f(art.get_joint_velocities())}
    objects = {}
    for oid, root in reader.objects.items():
        try:
            rp = _rigid(root)
            if rp is None:
                continue      # 不是刚体（货架、背景件）：不存
            p, q = rp.get_world_pose()
            objects[oid] = {"root": root, "pos": _f(p), "quat": _f(q),
                            "lin_vel": _f(rp.get_linear_velocity()), "ang_vel": _f(rp.get_angular_velocity())}
        except Exception as e:
            # 带 RigidBodyAPI 但物理引擎里没有对应刚体（如被禁用的购物车）：记一次，之后跳过，免得每秒刷 PhysX 报错
            _RIGID[root] = None
            objects.setdefault("_errors", {})[oid] = f"{type(e).__name__}: {e}"[:200]
    errs = objects.pop("_errors", None)
    arts = {}
    for root, a in (getattr(api, "articulat_objects", {}) or {}).items():
        try:
            arts[root] = {"q": _f(a.get_joint_positions())}
        except Exception:
            continue
    held = {}
    if state is not None:
        for hand, g in (state.grippers or {}).items():
            touching = sorted(o for o in g.held_objects() if o in objects)
            if g.closed and touching:
                oid = touching[0]
                gc, _ = robot_link_pose(reader.api, f"{reader.robot_root}/{CENTER_LINK[hand]}")
                held[hand] = {"obj": oid, "offset": [o - c for o, c in zip(objects[oid]["pos"], _f(gc))]}
    out = {"robot": robot, "objects": objects, "articulations": arts, "held": held}
    if errs:
        out["errors"] = errs
    return out


class Restorer:
    """把一份存档写回仿真。

    时序问题（2026-11-23 仿真里查明）：写回要到下一个物理步才生效，而 Genie Sim 在那之前已经给被测模型拍了第一帧观测
    （还是回合初始状态）；模型照旧状态出的第一段动作会把手臂拉回初始姿态、把夹爪打开，手里的东西就掉了。
    所以恢复后冻结 lock_s 秒：每个物理步把整机关节（位置 + 驱动目标）、所有物体位姿写回存档值、速度清零，盖掉这段时间
    模型的动作；到点放开时，模型已经按恢复后的状态推理过几次，再接手控制。
    核对：at_release = 冻结结束、交给模型那一刻的偏差（恢复精度，2026-11-23 实测物体 ≤ 1 mm）；settled = 放开后 settle_s 秒的
    偏差，外加手里的物体是否还在手里（这时模型已经在动，关节偏差反映的是模型的动作）。写回后第一个物理步读回的还是旧值，不用它。
    """

    def __init__(self, env, reader, snap: Dict[str, Any], lock_s: float = 1.0, settle_s: float = 0.5):
        self.env, self.reader, self.api, self.snap = env, reader, env.api_core, snap
        self.lock_s, self.settle_s = lock_s, settle_s
        self.report: Dict[str, Any] = {"source": snap.get("_source"), "t": snap["t"], "step": snap.get("step"),
                                       "lock_s": lock_s, "held": {h: v["obj"] for h, v in snap.get("held", {}).items()}}
        self._idx = self._q = None

    def apply(self) -> None:
        """回合开始时调用（钩子 start_callback，reader.setup 之后）。底座走 Genie Sim 的 reset_robot_base，其余在物理线程写。"""
        r = self.snap["robot"]
        self.api.reset_robot_base(r["base_pos"], r["base_quat"])
        self.api.run_on_physics_loop(self._write_all)

    def _write_robot(self) -> None:
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction
        art = self.api._get_articulation()
        if self._idx is None:
            names = list(art.dof_names)
            pairs = [(names.index(n), v) for n, v in zip(self.snap["robot"]["dof_names"], self.snap["robot"]["q"]) if n in names]
            self._idx = np.array([i for i, _ in pairs])
            self._q = np.array([v for _, v in pairs])
            self.report["joints"] = len(pairs)
        art.set_joint_positions(self._q, joint_indices=self._idx)
        art.set_joint_velocities(np.zeros(len(self._idx)), joint_indices=self._idx)
        art.apply_action(ArticulationAction(joint_positions=self._q, joint_indices=self._idx))

    def _write_objects(self, keep_vel: bool) -> None:
        import numpy as np
        n, missing = 0, []
        for oid, o in self.snap["objects"].items():
            rp = _rigid(self.reader.objects.get(oid, o["root"]))
            if rp is None:
                missing.append(oid)
                continue
            try:
                rp.set_world_pose(np.array(o["pos"]), np.array(o["quat"]))
                rp.set_linear_velocity(np.array(o["lin_vel"]) if keep_vel else np.zeros(3))
                rp.set_angular_velocity(np.array(o["ang_vel"]) if keep_vel else np.zeros(3))
                n += 1
            except Exception:
                missing.append(oid)
        self.report["objects"], self.report["objects_missing"] = n, missing

    def _write_all(self) -> None:
        import numpy as np
        from isaacsim.core.utils.types import ArticulationAction
        self._write_robot()
        self._write_objects(keep_vel=self.lock_s <= 0)
        n_art = 0
        for root, a in self.snap.get("articulations", {}).items():
            sa = (getattr(self.api, "articulat_objects", {}) or {}).get(root)
            if sa is None:
                continue
            v = np.array(a["q"])
            sa.set_joint_positions(v)
            sa.set_joint_velocities(np.zeros(len(v)))
            try:
                sa.apply_action(ArticulationAction(joint_positions=v))
            except Exception:
                pass
            n_art += 1
        self.report["articulations"] = n_art

    def tick(self, t: float) -> None:
        """每个物理步（钩子 _on_tick 调用）。"""
        if t <= self.lock_s:
            self._write_robot()
            self._write_objects(keep_vel=False)
        elif "at_release" not in self.report:
            self.report["at_release"] = self.verify(check_held=True)
        elif "settled" not in self.report and t >= self.lock_s + self.settle_s:
            self.report["settled"] = self.verify(check_held=True)

    def verify(self, check_held: bool = False) -> Dict[str, Any]:
        """读一次实际状态和存档比：物体位置最大偏差、关节最大偏差、底座偏差；check_held 时看存档里手里的物体是否还在手里
        （离夹爪中心的偏移和存档差 < 3 cm）。"""
        import numpy as np
        from isaacsim.core.utils.xforms import get_world_pose
        now = capture(self.api, self.reader)
        dp = {oid: float(np.linalg.norm(np.array(o["pos"]) - np.array(now["objects"][oid]["pos"])))
              for oid, o in self.snap["objects"].items() if oid in now["objects"]}
        nq = dict(zip(now["robot"]["dof_names"], now["robot"]["q"]))
        dq = {n: abs(v - nq[n]) for n, v in zip(self.snap["robot"]["dof_names"], self.snap["robot"]["q"]) if n in nq}
        worst = max(dp, key=dp.get) if dp else None
        wj = max(dq, key=dq.get) if dq else None
        out = {"obj_max_err_m": round(dp[worst], 4) if worst else None, "obj_worst": worst,
               "joint_max_err_rad": round(dq[wj], 4) if wj else None, "joint_worst": wj,
               "base_err_m": round(float(np.linalg.norm(np.array(self.snap["robot"]["base_pos"][:2])
                                                        - np.array(now["robot"]["base_pos"][:2]))), 4)}
        if check_held:
            held = {}
            for hand, h in self.snap.get("held", {}).items():
                o = now["objects"].get(h["obj"])
                if o is None:
                    continue
                gc, _ = robot_link_pose(self.api, f"{self.reader.robot_root}/{CENTER_LINK[hand]}")
                off = np.array(o["pos"]) - np.array(_f(gc))
                held[hand] = {"obj": h["obj"], "offset_err_m": round(float(np.linalg.norm(off - np.array(h["offset"]))), 4)}
                held[hand]["still_held"] = held[hand]["offset_err_m"] < 0.03
            out["held"] = held
        return out


def snapshot_every() -> float:
    return float(os.environ.get("BMK_SNAPSHOT", "1.0") or 0)


def restore_spec() -> Optional[str]:
    return os.environ.get("BMK_RESTORE") or None


def restore_lock_s() -> float:
    return float(os.environ.get("BMK_RESTORE_LOCK", "1.0"))
