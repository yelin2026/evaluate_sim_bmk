"""脚本化人体模型（HRI.GIVE 收货 / HRI.TAKE 递货的“顾客 / 店员”），和仿真器无关的行为逻辑。

替身形体（适配层按这些尺寸建运动学刚体，带碰撞和接触报告）：躯干胶囊（body 处，半径 0.18 m、高 1.6 m）、
一只摊开的手掌（hand 处，0.10 × 0.08 × 0.02 m，掌心朝上）、手指（手掌朝人体一侧的一条，判“夹到手指”）。
人不走动，手不动；动作由下面的状态机表达：

收货（mode: receive，HRI.GIVE）
- 商品进入手掌上方的握持区（手掌水平外扩 4 cm、往上 25 cm）并停留 grasp_s（0.3 s）→ 人握住（human.holding）。
- 握住后人手是柔顺的：在握住时的位置往身体方向偏 2 cm 处设锚点，适配层每个物理步按弹簧阻尼
  F = k·(锚点 − 位置) − c·速度（k 400 N/m、c 25 N·s/m，上限 pull_n = 8 N）施力。
  另加商品重量的向上托力（适配层按刚体质量算）。机器人还夹着：这个力就是“往回拉”（机器人一直不松手就是 held_too_tight）；
  机器人松手：商品被托在锚点，不会被恒力甩飞，也不会因为太重掉下去。
  （2026-11-23 实测：原来用 8 N 恒力，夹爪一松，0.3 kg 的瓶子 0.25 s 就被拽出 24 cm、人“脱手”。）
- 机器人把商品拽离握持区 10 cm 以上：人脱手（holding 清空）。
- 机器人在人握住之前就松手：商品自己掉（dropped / early_release）。

递货（mode: give，HRI.TAKE）
- 开局商品在人手里（适配层摆到掌心上方并固定）。
- 机器人夹住（夹爪闭合且接触商品）持续 release_after_s（0.5 s）→ 人松手（holding 清空、不再固定）。

信号（写进 WorldState.human / human_min_dist）：holding；contact_force（机器人与人体替身接触力的最大值，适配层从接触报告给）；
finger_contact（夹爪碰到手指，适配层给）；min_dist（夹爪中心 / 底盘外接圆到躯干胶囊、手掌的最近距离）。

配置：BMK_HUMAN='{"mode": "receive", "obj": "<商品 id>", "hand": [x, y, z], "body": [x, y]}'（世界系，hand 是掌心顶面中心）。
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

from .state import AABB, WorldState

BODY_R, BODY_H = 0.18, 1.6
PALM_HALF = (0.05, 0.04, 0.01)


def box_dist(b: AABB, p) -> float:
    return math.sqrt(sum(max(b.lo[i] - p[i], 0.0, p[i] - b.hi[i]) ** 2 for i in range(3)))


class HumanModel:
    def __init__(self, cfg: dict, robot_radius_m: float = 0.35):
        self.mode = cfg.get("mode", "receive")
        self.obj = cfg["obj"]
        self.hand = tuple(float(v) for v in cfg["hand"])          # 掌心顶面中心
        bx, by = (float(v) for v in cfg["body"][:2])
        self.body = (bx, by)
        self.grasp_s = float(cfg.get("grasp_s", 0.3))
        self.release_after_s = float(cfg.get("release_after_s", 0.5))
        self.pull_n = float(cfg.get("pull_n", 8.0))
        self.k = float(cfg.get("k", 400.0))
        self.c = float(cfg.get("c", 25.0))
        self.anchor: Optional[Tuple[float, float, float]] = None
        self.robot_r = robot_radius_m
        d = (bx - self.hand[0], by - self.hand[1])
        n = math.hypot(*d) or 1.0
        self.pull_dir = (d[0] / n, d[1] / n, 0.0)
        self.holding = self.mode == "give"
        self.zone_since: Optional[float] = None
        self.robot_since: Optional[float] = None
        self.attach = self.mode == "give"    # 适配层：商品固定在人手上
        self.log: List[dict] = []

    # ---- 形体 ----
    def palm_box(self) -> AABB:
        x, y, z = self.hand
        hx, hy, hz = PALM_HALF
        return AABB((x - hx, y - hy, z - 2 * hz), (x + hx, y + hy, z))

    def grip_zone(self) -> AABB:
        p = self.palm_box()
        return AABB((p.lo[0] - 0.04, p.lo[1] - 0.04, p.hi[2] - 0.01), (p.hi[0] + 0.04, p.hi[1] + 0.04, p.hi[2] + 0.25))

    def dist_to(self, p: Tuple[float, float, float]) -> float:
        """点到人体替身（躯干胶囊 + 手掌）的距离。"""
        d_h = max(0.0, math.hypot(p[0] - self.body[0], p[1] - self.body[1]) - BODY_R)
        d_v = max(0.0, -p[2], p[2] - BODY_H)
        return min(math.hypot(d_h, d_v), box_dist(self.palm_box(), p))

    # ---- 每帧 ----
    def _robot_holds(self, s: WorldState) -> bool:
        return any(g.closed and self.obj in g.contacts for g in s.grippers.values())

    def step(self, s: WorldState, contact_force: float = 0.0, finger_contact: bool = False) -> Dict[str, object]:
        """更新状态、填 s.human；返回给适配层的指令：{"attach": bool, "force": [(物体, 力)]}。"""
        o = s.objects.get(self.obj)
        robot = self._robot_holds(s)
        force = []
        if o is not None:
            c = o.aabb.center()
            z = self.grip_zone()
            in_zone = all(z.lo[i] <= c[i] <= z.hi[i] for i in range(3)) or (
                z.contains_xy(c) and o.aabb.lo[2] <= z.hi[2] and o.aabb.hi[2] >= z.lo[2])
            if self.mode == "receive":
                if not self.holding:
                    if in_zone:
                        self.zone_since = s.t if self.zone_since is None else self.zone_since
                        if s.t - self.zone_since >= self.grasp_s - 1e-9:
                            self.holding = True
                            self.anchor = tuple(c[i] + 0.02 * self.pull_dir[i] for i in range(3))
                            self.log.append({"t": round(s.t, 3), "event": "human_grasp", "robot_holding": robot})
                    else:
                        self.zone_since = None
                else:
                    if math.dist(c, self.anchor) > 0.10:      # 被机器人拽走 / 掉了
                        self.holding, self.anchor = False, None
                        self.log.append({"t": round(s.t, 3), "event": "human_lost"})
                    elif not robot and not self.attach:
                        self.attach = True                    # 只作记录：此后商品完全由人手（弹簧）托着
                        self.log.append({"t": round(s.t, 3), "event": "robot_released_to_human"})
            else:   # give
                if self.holding:
                    if robot:
                        self.robot_since = s.t if self.robot_since is None else self.robot_since
                        if s.t - self.robot_since >= self.release_after_s - 1e-9:
                            self.holding, self.attach = False, False
                            self.log.append({"t": round(s.t, 3), "event": "human_release"})
                    else:
                        self.robot_since = None
        s.human.holding = {self.obj} if self.holding else set()
        s.human.contact_force = float(contact_force)
        s.human.finger_contact = bool(finger_contact)
        pts = [g.pos for g in s.grippers.values() if g.pos is not None]
        bx, by, _ = s.robot.base
        d = min([self.dist_to(p) for p in pts] or [math.inf])
        d = min(d, max(0.0, math.hypot(bx - self.body[0], by - self.body[1]) - BODY_R - self.robot_r))
        s.human.min_dist = d
        s.human_min_dist = d
        spring = None
        if self.mode == "receive" and self.holding and self.anchor is not None:
            spring = {"obj": self.obj, "anchor": self.anchor, "k": self.k, "c": self.c, "fmax": self.pull_n}
        return {"attach": self.mode == "give" and self.attach and self.holding, "force": force, "spring": spring}

    def spring_force(self, pos, vel) -> List[float]:
        """适配层每个物理步调用：人手对商品的弹簧阻尼力（N），模长不超过 pull_n。"""
        f = [self.k * (a - p) - self.c * v for a, p, v in zip(self.anchor, pos, vel)]
        n = math.sqrt(sum(x * x for x in f))
        return [x * self.pull_n / n for x in f] if n > self.pull_n else f
