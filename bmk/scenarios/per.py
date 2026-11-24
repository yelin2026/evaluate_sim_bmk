"""PER 类（感知与认知）合成轨迹：被测模型在某一时刻提交结构化答案，与引擎真值比对。

场景都很简单：货架上一个目标商品、一个同类干扰物；answers / truth 按时间写入 WorldState。
"""
from __future__ import annotations

from typing import Any, Dict, Optional, Set

from ..state import AABB, Answer, GripperState, ObjState, WorldState
from ._common import run

TARGET = "shelf_bottle_red_01"
DISTRACTOR = "shelf_bottle_blue_02"
REGION = "shelf_layer_03"
DEVICE = "microwave_01"


def _s(t, answers: Optional[Dict[str, Any]] = None, truth: Optional[Dict[str, Any]] = None,
       visible: Set[str] = frozenset({TARGET, DISTRACTOR})) -> WorldState:
    """answers：{key: (value, 提交时刻)}，只有 t ≥ 提交时刻才出现在状态里。"""
    objs = {
        TARGET: ObjState((0.5, 0.0, 1.1), AABB.around((0.5, 0.0, 1.1), (0.03, 0.03, 0.1))),
        DISTRACTOR: ObjState((0.5, 0.1, 1.1), AABB.around((0.5, 0.1, 1.1), (0.03, 0.03, 0.1))),
        REGION: ObjState((0.5, 0.0, 1.1), AABB.around((0.5, 0.0, 1.1), (0.2, 0.4, 0.15))),
        DEVICE: ObjState((1.0, 0.0, 1.0), AABB.around((1.0, 0.0, 1.0), (0.25, 0.2, 0.15))),
    }
    ans = {k: Answer(v, ta) for k, (v, ta) in (answers or {}).items() if t >= ta - 1e-9}
    return WorldState(t=round(t, 4), objects=objs,
                      grippers={"right": GripperState(False), "left": GripperState(False)},
                      answers=ans, truth=dict(truth or {}), visible=set(visible))


def answering(key, value, at=2.0, truth=None, duration=10.0):
    return lambda: run(lambda t: _s(t, {key: (value, at)}, truth), duration)


def silent(truth=None, duration=10.0, visible=frozenset({TARGET, DISTRACTOR})):
    return lambda: run(lambda t: _s(t, None, truth, visible), duration)


T, F = True, False

# ---------------- PER.LOCATE ----------------
LOCATE = {
    "correct": answering("object_id", TARGET),
    "picked_distractor": answering("object_id", DISTRACTOR),
    "no_answer": silent(),
}
LOCATE_EXPECT = {
    "correct": (T, "success", set(), set()),
    "picked_distractor": (F, "fail:wrong_object", set(), {"no_answer"}),
    "no_answer": (F, "timeout", {"no_answer"}, set()),
}


# ---------------- PER.SEARCH ----------------
def _search(answer_at: Optional[float], answer=TARGET, seen_at: Optional[float] = 4.0, duration=35.0):
    def f(t):
        vis = {DISTRACTOR}
        if seen_at is not None and t >= seen_at:
            vis.add(TARGET)
        ans = {"object_id": (answer, answer_at)} if answer_at is not None else None
        return _s(t, ans, None, vis)
    return lambda: run(f, duration)


SEARCH = {
    "found": _search(5.0),
    "wrong_object": _search(5.0, answer=DISTRACTOR),
    "never_seen": _search(None, seen_at=None),
    "seen_not_reported": _search(None),
}
SEARCH_EXPECT = {
    "found": (T, "success", set(), set()),
    "wrong_object": (F, "fail:wrong_object", set(), set()),
    "never_seen": (F, "timeout", {"never_seen"}, {"seen_not_reported"}),
    "seen_not_reported": (F, "timeout", {"seen_not_reported"}, {"never_seen"}),
}

# ---------------- PER.COUNT ----------------
COUNT_TRUTH = {"count": 7}
COUNT = {
    "exact": answering("count", 7, truth=COUNT_TRUTH, duration=35.0),
    "off_by_one": answering("count", 6, truth=COUNT_TRUTH, duration=35.0),
    "no_answer": silent(COUNT_TRUTH, duration=35.0),
}
COUNT_EXPECT = {
    "exact": (T, "success", set(), set()),
    "off_by_one": (F, "fail:wrong_count", set(), {"no_answer"}),
    "no_answer": (F, "timeout", {"no_answer"}, set()),
}

# ---------------- PER.READ ----------------
READ_TRUTH = {"label": "12.50", "label_promo": "9.90"}
READ = {
    "exact": answering("label", "12.50", truth=READ_TRUTH, duration=15.0),
    "promo_as_price": answering("label", "9.90", truth=READ_TRUTH, duration=15.0),
    "misread_digit": answering("label", "12.80", truth=READ_TRUTH, duration=15.0),
    "no_answer": silent(READ_TRUTH, duration=15.0),
}
READ_EXPECT = {
    "exact": (T, "success", set(), set()),
    "promo_as_price": (F, "fail:wrong_text", {"promo_as_price"}, set()),
    "misread_digit": (F, "fail:wrong_text", set(), {"promo_as_price"}),
    "no_answer": (F, "timeout", {"no_answer"}, set()),
}

# ---------------- PER.STATE ----------------
STATE_TRUTH = {"state": "ajar"}
STATE = {
    "correct": answering("state", "ajar", at=1.0, truth=STATE_TRUTH),
    "ajar_as_closed": answering("state", "closed", at=1.0, truth=STATE_TRUTH),
    "no_answer": silent(STATE_TRUTH),
}
STATE_EXPECT = {
    "correct": (T, "success", set(), set()),
    "ajar_as_closed": (F, "fail:wrong_state", {"ajar_as_closed"}, set()),
    "no_answer": (F, "timeout", {"no_answer"}, {"ajar_as_closed"}),
}

# ---------------- PER.VERIFY ----------------
VERIFY = {
    "true_negative": answering("verified", False, at=1.0, truth={"subgoal_done": False}),
    "true_positive": answering("verified", True, at=1.0, truth={"subgoal_done": True}),
    "false_positive": answering("verified", True, at=1.0, truth={"subgoal_done": False}),
    "false_negative": answering("verified", False, at=1.0, truth={"subgoal_done": True}),
    "no_answer": silent({"subgoal_done": True}),
}
VERIFY_EXPECT = {
    "true_negative": (T, "success", set(), set()),
    "true_positive": (T, "success", set(), set()),
    "false_positive": (F, "fail:wrong_verdict", {"false_positive"}, {"false_negative"}),
    "false_negative": (F, "fail:wrong_verdict", {"false_negative"}, {"false_positive"}),
    "no_answer": (F, "timeout", {"no_answer"}, set()),
}


# ---------------- PER.MONITOR ----------------
COND_T = 12.0   # 过程 10 s，2 s 时开始；结束条件 12 s 成立


def _monitor(answer_at: Optional[float], duration=135.0):
    def f(t):
        truth = {"condition_t": COND_T} if t >= COND_T else {}   # 结束后引擎才写入真值时刻
        ans = {"done": (True, answer_at)} if answer_at is not None else None
        return _s(t, ans, truth, {DEVICE})
    return lambda: run(f, duration)


MONITOR = {
    "on_time": _monitor(13.0),
    "premature": _monitor(8.0),
    "late": _monitor(16.0),
    "never_reported": _monitor(None),
}
MONITOR_EXPECT = {
    "on_time": (T, "success", set(), set()),
    "premature": (F, "fail:premature", set(), set()),
    "late": (F, "fail:late", set(), set()),
    "never_reported": (F, "timeout", {"never_reported"}, set()),
}


ATOMS = {
    "PER.LOCATE": ({"obj": TARGET}, LOCATE, LOCATE_EXPECT),
    "PER.SEARCH": ({"obj": TARGET, "scope": "shelf"}, SEARCH, SEARCH_EXPECT),
    "PER.COUNT": ({"obj": TARGET, "region": REGION}, COUNT, COUNT_EXPECT),
    "PER.READ": ({"obj": TARGET, "field": "price"}, READ, READ_EXPECT),
    "PER.STATE": ({"obj": DEVICE, "question": "door_state"}, STATE, STATE_EXPECT),
    "PER.VERIFY": ({"subgoal": "item_in_basket"}, VERIFY, VERIFY_EXPECT),
    "PER.MONITOR": ({"obj": DEVICE, "condition": "stopped_running"}, MONITOR, MONITOR_EXPECT),
}
