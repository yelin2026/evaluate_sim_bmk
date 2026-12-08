"""诊断层 D2 在 A 轨上的真值替换：每个技能参数可以单独换成真值，看哪一项是瓶颈（BMK 三轨测评设计 · D2 真值替换在 A 轨上更好用）。

  SKILL_GT=reach.point                  reach 的目标点换成真值（把手 / 抓取点 / 放置点） → “指点”是不是瓶颈
  SKILL_GT=reach.approach               接近方向换成真值（正对门面 / 从上方）
  SKILL_GT=pull_arc.direction           开门方向换成真值    → “判断铰接方向”是不是瓶颈
  SKILL_GT=navigate_to.goal             导航目标换成参考站位 → “站位”是不是瓶颈（对应 O2）
  SKILL_GT=feedback                     每次技能结束在 skill_finished 里附真值反馈（门的角度、物体位置、夹爪接触）
                                        → “察觉失败”是不是瓶颈
多个用逗号连。真值来源：清单条目（SKILL_MANIFEST + SKILL_TASK：站位、放置点、微波炉几何）+ 钩子写的 BMK_TARGET_FILE（物体在
base_link 下的位置、底座世界位姿）+ 钩子的 states.jsonl（BMK_OUT，门关节角）。替换了什么原样记进 skill_log.jsonl 和 skill_finished。

参考解脚本（SKILL_ALLOW_GT_ARGS=1）：参数里写 {"gt": true}（可以再带别的参数覆盖）的技能全部参数取真值，用来验证“参数给真值时
技能能完成任务”（实施步骤 1 的通过标准）。
"""
from __future__ import annotations

import json
import math
import os
import sys
from pathlib import Path
from typing import Optional

import numpy as np

from . import truth_guard

CODE = Path(__file__).resolve().parents[1]


def _get(d, path):
    for k in (path or "").split("."):
        d = d.get(k) if isinstance(d, dict) else None
    return d


class GtProvider:
    def __init__(self, entry: dict, targets_file: str, hook_dir: str, keys: set, nav=None, noise: str = "",
                 seed: Optional[int] = None):
        self.entry, self.targets_file, self.hook_dir, self.keys = entry, targets_file, hook_dir, keys
        self.nav = nav
        # 敏感性检查（准入检查 2）：真值参数上加噪声，如 "reach.point=0.03,pull_arc.direction=flip"
        self.noise = []
        for item in (noise or "").split(","):
            k, _, v = item.strip().partition("=")
            sk, _, param = k.partition(".")
            if sk and param and v:
                self.noise.append((sk, param, v))
        import random
        self.rng = random.Random(seed if seed is not None else (hash(entry.get("task", "")) & 0xFFFF))
        self.feedback = "feedback" in keys
        self.task = entry.get("kosmo_task") or ""
        if nav is not None:
            self._install_world_goal(nav)

    @classmethod
    def from_env(cls, nav=None) -> "GtProvider":
        task = os.environ.get("SKILL_TASK", "")
        entry = {}
        for f in os.environ.get("SKILL_MANIFEST", "").split(","):
            f = f.strip()
            if not f:
                continue
            p = f if os.path.isabs(f) else str(CODE / f)
            for m in json.load(open(p)):
                if m.get("task") == task:
                    entry = m
        keys = {k.strip() for k in os.environ.get("SKILL_GT", "").split(",") if k.strip()}
        seed = os.environ.get("SKILL_NOISE_SEED")
        return cls(entry, os.environ.get("BMK_TARGET_FILE", ""),
                   os.environ.get("SKILL_HOOK_DIR") or os.environ.get("BMK_OUT", ""), keys, nav,
                   os.environ.get("SKILL_GT_NOISE", ""), int(seed) if seed else None)

    # ------------------------------------------------------------ 真值读取
    def targets(self, wait_s: float = 20.0) -> Optional[dict]:
        """钩子每 0.25 s 写一次真值文件；回合一开始（第一次决策时）可能还没写出来，等一会儿（12-01 K02 开局就抓，4/5 没拿到真值）。"""
        import time
        truth_guard.check_call("targets")
        t0 = time.time()
        while True:
            try:
                with open(self.targets_file) as f:
                    return json.load(f)
            except (OSError, json.JSONDecodeError, TypeError):
                if time.time() - t0 > wait_s:
                    return None
                time.sleep(0.5)

    def world_to_base(self, p_w) -> np.ndarray:
        tg = self.targets()
        if not tg:
            raise RuntimeError("truth file unavailable")
        bp, Rb = np.array(tg["base"]["pos"], float), np.array(tg["base"]["rot"], float)
        return Rb.T @ (np.asarray(p_w, float) - bp)

    def dir_world_to_base(self, v_w) -> np.ndarray:
        tg = self.targets()
        Rb = np.array(tg["base"]["rot"], float)
        return Rb.T @ np.asarray(v_w, float)

    def holding(self) -> bool:
        tg = self.targets() or {}
        return any((tg.get("gripper_contacts") or {}).get(a) for a in ("left", "right"))

    def last_state(self) -> Optional[dict]:
        truth_guard.check_call("hook states")
        p = Path(self.hook_dir) / "states.jsonl" if self.hook_dir else None
        if not p or not p.exists():
            return None
        with open(p, "rb") as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 400_000))
            lines = f.read().splitlines()
        for ln in reversed(lines):
            try:
                return json.loads(ln)
            except json.JSONDecodeError:
                continue
        return None

    # ------------------------------------------------------------ 各任务的真值参数
    def _microwave(self):
        truth_guard.check_call("microwave geometry")
        sys.path.insert(0, str(CODE / "tools/kosmo/g2m"))
        import mw_geom as G   # noqa: E402
        m = self.entry
        li = int(m["layout"][1])
        lay = dict(G.LAYOUTS[li], surface_z=m["microwave"]["z"] - G.MW_HALF_H)
        hinge, handle, _ = G.hinge_handle(lay)
        f = G.mw_front(lay["yaw"])
        n_w = np.array([f[0], f[1], 0.0])
        return hinge, handle, n_w

    def gt_args(self, name: str) -> dict:
        """该原子操作的全部真值参数（base_link 系的点用 {"base": [...]}；方向用 base_link 向量）。"""
        t = self.task
        if t == "open_microwave" and name in ("reach", "pull_arc"):
            hinge, handle, n_w = self._microwave()
            n_b = self.dir_world_to_base(n_w)
            if name == "reach":
                # 参考解：夹爪中心停在把手竖杆中心前 1.5 cm（沿手指方向），左手，正对门面
                p = self.world_to_base(handle + n_w * 0.015)
                return {"arm": "left", "point": {"base": p.round(4).tolist()},
                        "approach": (-n_b).round(4).tolist()}
            d_left = np.cross(n_b, [0.0, 0.0, 1.0])
            side = "left" if (self.world_to_base(hinge) - self.world_to_base(handle)) @ d_left > 0 else "right"
            return {"arm": "left", "direction": side, "target_deg": 85.0}
        if t == "move_orange_to_table" and name == "reach":
            pl = self.entry.get("plan", {})
            if self.holding():
                # 放：夹爪中心停在放置点上方 release 高度（橘子底离台面 5 mm，同参考解 place）
                geo = self.entry["bindings"]["geo"]
                p = self.world_to_base([pl["place_xy"][0], pl["place_xy"][1], geo["goal_top_z"]])
                return {"arm": "right", "point": {"base": p.round(4).tolist()}, "approach": "top",
                        "insert_m": -0.037, "standoff_m": 0.10}
            tg = self.targets()
            o = np.array(tg["objects"][self.entry["bindings"]["orange"]], float)
            # 参考解：从上方抓，夹爪中心在球心下方 pad（-0.024）、往前 grasp_dx。高度按参考解的 plan.orange_z（世界系）：
            # 真值文件的“物体中心”比它低约 1.5 cm，按真值文件算指尖会扎进台面 1.6 cm（12-01 K02 L2 停在台面上）
            o = o + np.array([pl.get("grasp_dx", 0.01), 0.0, 0.0])
            if pl.get("orange_z") is not None:
                bp, Rb = np.array(tg["base"]["pos"], float), np.array(tg["base"]["rot"], float)
                ow = Rb @ o + bp
                ow[2] = float(pl["orange_z"])
                o = Rb.T @ (ow - bp)
            # 两指朝向不给：对球形橘子在几个朝向里挑逆解走得通的（atoms._reach_rotations，同参考解 orange_ik.YAWS）
            return {"arm": "right", "point": {"base": o.round(4).tolist()}, "approach": "top",
                    "insert_m": -float(pl.get("pad", -0.024))}
        if name == "reach" and not t and self.entry.get("source") == "generative-sim-bmk":
            return self._bmkgen_reach()
        if name == "navigate_to":
            return {"goal": self.stance_goal()}
        raise KeyError(f"no ground truth for {name} in task {t or '(none)'}")

    PICK_KEYS = ("obj", "d1", "tool")

    def _bmkgen_reach(self) -> dict:
        """generative-sim-bmk 任务的通用真值 reach（12-08，诊断跟进批次 SKILL_GT=reach.point,reach.approach）：
        手里没东西 = 抓：要搬的物体（绑定 obj / d1 / tool）中心，从上方接近；
        手里有东西 = 放：容器（绑定 container）中心上方 8 cm，或目标台面点（geo.goal_xy + goal_top_z）上方 8 cm，从上方。
        铰接（门 / 抽屉把手）没有几何真值，不替换（KeyError → 该参数照用模型给的）。"""
        b = self.entry.get("bindings") or {}
        obj = next((b[k] for k in self.PICK_KEYS if isinstance(b.get(k), str)), None)
        if not obj:
            raise KeyError("no pickable object binding")
        tg = self.targets() or {}
        objs = tg.get("objects") or {}
        arm = self.entry.get("arm") or "right"
        if self.holding():
            cont = b.get("container")
            if isinstance(cont, str) and cont in objs:
                p = np.array(objs[cont], float) + np.array([0.0, 0.0, 0.08])
            else:
                geo = b.get("geo") or {}
                if not geo.get("goal_xy") or geo.get("goal_top_z") is None:
                    raise KeyError("no place target")
                p = self.world_to_base([geo["goal_xy"][0], geo["goal_xy"][1], float(geo["goal_top_z"]) + 0.08])
            return {"arm": arm, "point": {"base": np.asarray(p, float).round(4).tolist()}, "approach": "top"}
        if obj not in objs:
            raise KeyError(f"{obj} not in targets")
        return {"arm": arm, "point": {"base": np.array(objs[obj], float).round(4).tolist()}, "approach": "top"}

    def stance_goal(self):
        m, t = self.entry, self.task
        if not t and isinstance(m.get("stance"), list):
            # generative-sim-bmk：诊断跟进清单里的站位（tools/kosmo/diag_followup.py：geo.goal_stance 或链式成功回合的实测站位）
            st = m["stance"]
            return {"world": [float(st[0]), float(st[1]), float(st[2])]}
        if t == "open_microwave":
            st = m["stance"]
        elif t == "move_orange_to_table":
            st = m["plan"]["stand"] if self.holding() else m["plan"]["grasp_stance"]
        else:
            ref = json.load(open(CODE / "specs/diagnosis/reference/kosmo_g2m.json")).get(t, {})
            st = _get(m, ref.get("stance"))
        if not st:
            raise KeyError(f"no reference stance for task {t}")
        return {"world": [float(st[0]), float(st[1]), float(st[2])]}

    # ------------------------------------------------------------ 替换
    def substitute(self, name: str, args: dict, obs=None, allow_all=False):
        """返回 (替换后的参数, 替换了哪些参数名)。"""
        used = []
        if allow_all and args.pop("gt", None) is True:
            gt = self.gt_args(name)
            for k, v in gt.items():
                if k not in args:
                    args[k] = v
                    used.append(f"{name}.{k}")
            return self._apply_noise(name, args, used)
        for key in self.keys:
            sk, _, param = key.partition(".")
            if sk != name or not param:
                continue
            try:
                gt = self.gt_args(name)
            except (KeyError, RuntimeError):
                continue
            if param in gt:
                args[param] = gt[param]
                used.append(key)
        return self._apply_noise(name, args, used)

    FLIP = {"left": "right", "right": "left", "up": "down", "down": "up"}

    def _apply_noise(self, name, args, used):
        """只改换成了真值的参数：点在垂直接近方向的平面里往随机方向偏 v 米；direction=flip 反向；
        point_z=<米> 竖直固定抬高；arm=left|right 换手（后两项是诊断用的固定扰动）。"""
        for sk, param, v in self.noise:
            key = f"{name}.point" if param in ("point_z", "point_in") else f"{name}.{param}"   # 改的是 point 这个真值参数
            if sk != name or key not in used:
                continue
            if param == "point" and isinstance(args.get("point"), dict) and "base" in args["point"]:
                p = np.array(args["point"]["base"], float)
                ap = args.get("approach", "top")
                if isinstance(ap, (list, tuple)):
                    z = np.array(ap, float)
                elif ap == "top":
                    z = np.array([0.0, 0.0, -1.0])
                else:
                    z = np.array([p[0], p[1], 0.0])
                z = z / np.linalg.norm(z)
                e1 = np.cross(z, [0.0, 0.0, 1.0])
                e1 = e1 / np.linalg.norm(e1) if np.linalg.norm(e1) > 1e-3 else np.array([0.0, 1.0, 0.0])
                e2 = np.cross(z, e1)
                a = self.rng.uniform(0, 2 * math.pi)
                p = p + (math.cos(a) * e1 + math.sin(a) * e2) * float(v)
                args["point"] = {"base": p.round(4).tolist()}
                used.append(f"{name}.{param}~{v}")
            elif param == "point_z" and f"{name}.point" in used and isinstance(args.get("point"), dict) \
                    and "base" in args["point"]:
                # 诊断用的固定偏移（不是随机噪声）：点竖直抬 v 米，如 reach.point_z=0.03（12-04 查模型拉门时抓点偏高是否导致滑脱）
                p = np.array(args["point"]["base"], float)
                p[2] += float(v)
                args["point"] = {"base": p.round(4).tolist()}
                used.append(f"{name}.point_z+{v}")
            elif param == "point_in" and isinstance(args.get("point"), dict) and "base" in args["point"] \
                    and isinstance(args.get("approach"), (list, tuple)):
                # 诊断用：点沿接近方向往里挪 v 米（模型点在把手表面后面 1–2.5 cm，12-04）
                p = np.array(args["point"]["base"], float) + np.asarray(args["approach"], float) * float(v)
                args["point"] = {"base": p.round(4).tolist()}
                used.append(f"{name}.point_in+{v}")
            elif param == "approach" and v == "normal" and f"{name}.approach" in used:
                # 诊断用：接近方向不给真值，换成技能按深度拟合的门面法线（模型都这么给）
                args["approach"] = "normal"
                used.append(f"{name}.approach=normal")
            elif param == "arm" and v in ("left", "right") and f"{name}.arm" in used:
                # 诊断用：换手，如 reach.arm=right,pull_arc.arm=right（12-04 查右手拉门是否技能本身就做不到）
                args["arm"] = v
                used.append(f"{name}.arm={v}")
            elif param == "direction" and v == "flip" and args.get("direction") in self.FLIP:
                args["direction"] = self.FLIP[args["direction"]]
                used.append(f"{name}.{param}~flip")
        return args, used

    def navigate_goal(self, goal):
        """navigate_to 的目标：SKILL_GT 含 navigate_to.goal 时（或参考解脚本写 {"gt": true}，启动器只在 SKILL_ALLOW_GT_ARGS=1
        时放行）换成参考站位。"""
        if "navigate_to.goal" in self.keys or (isinstance(goal, dict) and goal.get("gt") is True):
            return self.stance_goal(), True
        return goal, False

    def truth_feedback(self) -> dict:
        s = self.last_state()
        if not s:
            return {"available": False}
        objs = [v for v in (self.entry.get("bindings") or {}).values() if isinstance(v, str)]
        out = {"t": s.get("t")}
        doors = {k: round(abs(v), 1) for k, v in (s.get("joints") or {}).items()          # 钩子记的铰接关节角是度
                 if k.split(".")[0] in objs and k.endswith(".door")}
        if doors:
            out["door_angle_deg"] = doors
        pos = {o: [round(c, 3) for c in s["objects"][o]["pos"]] for o in objs if o in (s.get("objects") or {})}
        if pos:
            out["object_world_pos"] = pos
        out["gripper_contacts"] = {a: g.get("contacts") for a, g in (s.get("grippers") or {}).items()}
        return out

    def _install_world_goal(self, nav):
        """navigate_to 只认地名和相对目标；真值站位是世界坐标：给导航模块的目标解析加一个 {"world": [x, y, yaw_deg]}（只有开了
        真值替换时才有）。"""
        orig = nav._resolve_goal

        def resolve(goal, pose):
            if isinstance(goal, dict) and "world" in goal:
                x, y, yd = goal["world"]
                return (float(x), float(y), math.radians(float(yd))), f"world[{x:.2f},{y:.2f},{yd:.0f}]"
            return orig(goal, pose)

        nav._resolve_goal = resolve
