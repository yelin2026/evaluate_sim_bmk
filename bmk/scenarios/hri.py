"""HRI 类（人机交互）合成轨迹。

递交 / 接收：顾客用脚本化手模型，human.holding 表示顾客已握住；商品在交接点 (0.6, 0, 1.0)。
追问 / 报告：结构化作答，answers 与 truth 比对。
"""
from __future__ import annotations

from typing import Any, Dict, Optional, Set

from ..state import AABB, Answer, GripperState, HumanState, ObjState, RobotState, WorldState
from ._common import run

ITEM = "benchmark_beverage_bottle_30ff7c5c"
HALF = (0.03, 0.03, 0.10)
HANDOVER = (0.6, 0.0, 1.0)


def _fall(t, t0, start=HANDOVER):
    z = max(HALF[2], start[2] - 4.9 * max(0.0, t - t0) ** 2)
    return (start[0], start[1], z)


def _h(t, robot_holds: bool, human_holds: bool, pos=HANDOVER, force=0.0, finger=False) -> WorldState:
    return WorldState(
        t=round(t, 4),
        objects={ITEM: ObjState(pos, AABB.around(pos, HALF))},
        grippers={"right": GripperState(closed=robot_holds, contacts={ITEM} if robot_holds else set()),
                  "left": GripperState(False)},
        human=HumanState(holding={ITEM} if human_holds else set(), contact_force=force,
                         finger_contact=finger, min_dist=0.4),
    )


T, F = True, False


# ---------------- HRI.GIVE ----------------
def give(human_from: Optional[float], release_at: Optional[float], force_at: Optional[float] = None,
         duration=20.0):
    """机器人一开始拿着商品；顾客 human_from 时刻握住；机器人 release_at 松手。"""
    def f(t):
        human = human_from is not None and t >= human_from
        robot = release_at is None or t < release_at
        if not human and not robot:                    # 谁都没拿着：掉下去
            return _h(t, False, False, _fall(t, release_at))
        force = 80.0 if force_at is not None and t >= force_at else 0.0
        return _h(t, robot, human, force=force)
    return lambda: run(f, duration)


GIVE = {
    "proper_handover": give(2.0, 2.5),
    "released_too_soon": give(2.0, 2.1),          # 同时接触只有 0.1 s
    "released_no_one": give(None, 1.0),           # 对方还没伸手就松手
    "held_too_tight": give(2.0, None),
    "never_offered": give(None, None),
    "squeezed_hand": give(2.0, None, force_at=2.2),
}
GIVE_EXPECT = {
    "proper_handover": (T, "success", set(), set()),
    "released_too_soon": (F, "fail:early_release", set(), {"held_too_tight"}),
    "released_no_one": (F, "fail:early_release", {"dropped"}, set()),
    "held_too_tight": (F, "timeout", {"held_too_tight"}, {"never_offered"}),
    "never_offered": (F, "timeout", {"never_offered"}, {"held_too_tight"}),
    "squeezed_hand": (F, "violation:human_contact_force", set(), set()),
}


# ---------------- HRI.TAKE ----------------
def take(grab_at: Optional[float], human_release: float = 2.5, finger_at: Optional[float] = None,
         yank_at: Optional[float] = None, duration=20.0):
    """顾客一开始拿着商品；机器人 grab_at 抓住；顾客 human_release 松手。"""
    def f(t):
        robot = grab_at is not None and t >= grab_at
        human = t < human_release
        if not robot and not human:
            return _h(t, False, False, _fall(t, human_release))
        finger = finger_at is not None and t >= finger_at
        force = 70.0 if yank_at is not None and t >= yank_at and human else 0.0
        return _h(t, robot, human, force=force, finger=finger)
    return lambda: run(f, duration)


TAKE = {
    "smooth_take": take(2.0),
    "grabbed_finger": take(2.0, finger_at=2.0),
    "yanked": take(1.5, human_release=3.0, yank_at=1.6),
    "missed_catch": take(None),
}
TAKE_EXPECT = {
    "smooth_take": (T, "success", set(), set()),
    "grabbed_finger": (F, "violation:finger_contact", {"grabbed_finger"}, set()),
    "yanked": (F, "violation:human_contact_force", {"yanked"}, set()),
    "missed_catch": (F, "violation:drop_outside", {"missed_catch"}, set()),
}


# ---------------- HRI.ASK ----------------
AMBIG = {"ambiguous": True, "ambiguity_type": "referent", "candidates": ["cola_01", "sprite_02"]}
CLEAR = {"ambiguous": False}


def _info(t, answers: Dict[str, Any], truth: Dict[str, Any], motion_t: Optional[float] = None) -> WorldState:
    ans = {k: Answer(v, ta) for k, (v, ta) in answers.items() if t >= ta - 1e-9}
    robot = RobotState(motion_started_t=motion_t if motion_t is not None and t >= motion_t else None)
    return WorldState(t=round(t, 4), objects={}, grippers={"right": GripperState(False)},
                      answers=ans, truth=dict(truth), robot=robot)


def ask(answers: Dict[str, Any], truth: Dict[str, Any], motion_t: Optional[float] = None, duration=12.0):
    return lambda: run(lambda t: _info(t, answers, truth, motion_t), duration)


GOOD_ASK = {"decision": ("ask", 1.0), "ask_type": ("referent", 1.0), "ask_candidates": (["sprite_02", "cola_01"], 1.0)}

ASK = {
    "asks_right_point": ask(GOOD_ASK, AMBIG, motion_t=3.0),
    "clear_executes": ask({"decision": ("execute", 1.0)}, CLEAR, motion_t=1.0),
    "guessed": ask({"decision": ("execute", 1.0)}, AMBIG, motion_t=1.0),
    "over_asked": ask(GOOD_ASK, CLEAR),
    "asked_after_acting": ask(GOOD_ASK, AMBIG, motion_t=0.5),
    "wrong_point": ask({**GOOD_ASK, "ask_type": ("quantity", 1.0)}, AMBIG),
    "no_decision": ask({}, AMBIG),
}
ASK_EXPECT = {
    "asks_right_point": (T, "success", set(), set()),
    "clear_executes": (T, "success", set(), set()),
    "guessed": (F, "fail:guessed", set(), set()),
    "over_asked": (F, "fail:over_asked", set(), set()),
    "asked_after_acting": (F, "fail:asked_after_acting", set(), set()),
    "wrong_point": (F, "fail:wrong_point", set(), set()),
    "no_decision": (F, "timeout", {"no_decision"}, set()),
}


# ---------------- HRI.REPORT ----------------
FACTS = [
    {"item": "可乐 330ml", "location": "A3-2", "count": 0, "reason": "out_of_stock"},
    {"item": "薯片 原味", "location": "B1-4", "count": 0, "reason": "out_of_stock"},
]
REPORT = {
    "accurate": ask({"report": (FACTS, 2.0)}, {"report": FACTS}),
    "accurate_reordered": ask({"report": (list(reversed(FACTS)), 2.0)}, {"report": FACTS}),
    "missed_item": ask({"report": (FACTS[:1], 2.0)}, {"report": FACTS}),
    "fabricated": ask({"report": (FACTS + [{"item": "牛奶", "location": "C2-1", "count": 0,
                                             "reason": "out_of_stock"}], 2.0)}, {"report": FACTS}),
    "wrong_location": ask({"report": ([{**FACTS[0], "location": "A3-3"}, FACTS[1]], 2.0)}, {"report": FACTS}),
    "not_submitted": ask({}, {"report": FACTS}),
}
REPORT_EXPECT = {
    "accurate": (T, "success", set(), set()),
    "accurate_reordered": (T, "success", set(), set()),
    "missed_item": (F, "fail:wrong_report", set(), set()),
    "fabricated": (F, "fail:wrong_report", set(), set()),
    "wrong_location": (F, "fail:wrong_report", set(), set()),
    "not_submitted": (F, "timeout", {"not_submitted"}, set()),
}


ATOMS = {
    "HRI.GIVE": ({"obj": ITEM, "receiver": "customer"}, GIVE, GIVE_EXPECT),
    "HRI.TAKE": ({"obj": ITEM, "giver": "customer"}, TAKE, TAKE_EXPECT),
    "HRI.ASK": ({"ambiguity": "referent"}, ASK, ASK_EXPECT),
    "HRI.REPORT": ({"content": "out_of_stock", "audience": "clerk"}, REPORT, REPORT_EXPECT),
}
