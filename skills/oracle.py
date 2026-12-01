"""诊断层 D2 在 A 轨上的真值替换：每个技能参数可以单独换成真值，看哪一项是瓶颈（BMK 三轨测评设计 · D2 真值替换在 A 轨上更好用）。

  SKILL_GT=open_articulated.handle      把手点换成真值      → “指点”是不是瓶颈
  SKILL_GT=open_articulated.direction   开门方向换成真值    → “判断铰接方向”是不是瓶颈
  SKILL_GT=navigate_to.goal             导航目标换成参考站位 → “站位”是不是瓶颈（对应 O2）
  SKILL_GT=grasp.point / place.point    抓取点 / 放置点换成真值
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

CODE = Path(__file__).resolve().parents[1]


def _get(d, path):
    for k in (path or "").split("."):
        d = d.get(k) if isinstance(d, dict) else None
    return d


class GtProvider:
    def __init__(self, entry: dict, targets_file: str, hook_dir: str, keys: set, nav=None):
        self.entry, self.targets_file, self.hook_dir, self.keys = entry, targets_file, hook_dir, keys
        self.nav = nav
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
        return cls(entry, os.environ.get("BMK_TARGET_FILE", ""),
                   os.environ.get("SKILL_HOOK_DIR") or os.environ.get("BMK_OUT", ""), keys, nav)

    # ------------------------------------------------------------ 真值读取
    def targets(self) -> Optional[dict]:
        try:
            with open(self.targets_file) as f:
                return json.load(f)
        except (OSError, json.JSONDecodeError, TypeError):
            return None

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
        """该技能的全部真值参数（base_link 系的点用 {"base": [...]}）。"""
        t = self.task
        if name == "open_articulated" and t == "open_microwave":
            hinge, handle, n_w = self._microwave()
            # 参考解：夹爪中心停在把手竖杆中心前 1.5 cm（沿手指方向），左手
            p = self.world_to_base(handle + n_w * 0.015)
            n_b = self.dir_world_to_base(n_w)
            d_left = np.cross(n_b, [0.0, 0.0, 1.0])
            side = "left" if (self.world_to_base(hinge) - self.world_to_base(handle)) @ d_left > 0 else "right"
            return {"arm": "left", "handle": {"base": p.round(4).tolist()}, "direction": side, "target_deg": 85.0}
        if name == "grasp" and t == "move_orange_to_table":
            tg = self.targets()
            o = np.array(tg["objects"][self.entry["bindings"]["orange"]], float)
            pl = self.entry.get("plan", {})
            # 参考解：从上方抓，夹爪中心在球心下方 pad（-0.024）、往前 grasp_dx
            o = o + np.array([pl.get("grasp_dx", 0.01), 0.0, 0.0])
            # 两指沿物体水平方向最窄的那根轴合拢（橘子 10.4 × 9.5 cm，夹爪张不开宽的那边：12-01 技能参考解手指落在橘子顶上）
            name = self.entry["bindings"]["orange"]
            ext = np.array(tg["objects_size"][name], float)     # 世界系包围盒边长（钩子 objects_size）
            ax_w = np.array([1.0, 0.0, 0.0]) if ext[0] <= ext[1] else np.array([0.0, 1.0, 0.0])
            ax = self.dir_world_to_base(ax_w)
            ax = np.array([ax[0], ax[1], 0.0]) / max(1e-9, float(np.hypot(ax[0], ax[1])))
            h = np.array([o[0], o[1], 0.0]) / max(1e-9, float(np.hypot(o[0], o[1])))
            y0 = np.cross([0.0, 0.0, 1.0], h)                     # 技能缺省的开合方向
            yaw = math.degrees(math.atan2(float(np.cross(y0, ax)[2]), float(y0 @ ax)))
            yaw = (yaw + 90) % 180 - 90                           # 平行夹爪 ±180° 等价
            return {"arm": "right", "point": {"base": o.round(4).tolist()}, "approach": "top",
                    "insert_m": -float(pl.get("pad", -0.024)), "finger_yaw_deg": round(yaw, 1)}
        if name == "place" and t == "move_orange_to_table":
            pl, geo = self.entry["plan"], self.entry["bindings"]["geo"]
            p = self.world_to_base([pl["place_xy"][0], pl["place_xy"][1], geo["goal_top_z"]])
            return {"arm": "right", "point": {"base": p.round(4).tolist()}, "release_height_m": 0.037}
        if name == "navigate_to":
            return {"goal": self.stance_goal()}
        if name in ("retract", "release"):
            return {"arm": "both"}
        raise KeyError(f"no ground truth for {name} in task {t or '(none)'}")

    def stance_goal(self):
        m, t = self.entry, self.task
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
            return args, used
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
