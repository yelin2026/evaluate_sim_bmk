"""超时原因标签（bmk/composite.py CompositeJudge._goal_tags，冒烟问题 11）。

CS-STT-3 参考解实测：苹果先放上盘子（检查点 apple 达成），放橘子时把苹果碰下盘子，再报告——每个检查点都达成过，
goal（三个 step_ok 同时成立）从没成立，回合超时。原来只有 `timeout`，现在要说明是哪个条件不成立、哪个检查点失效了。
"""
import sys

import pytest

from bmk.composite import load_any_spec, make_judge
from bmk.contract import AssetContract
from bmk.spec import ROOT
from bmk.state import AABB, Answer, GripperState, ObjState, WorldState

sys.path.insert(0, str(ROOT / "tools/smoke"))
import defs  # noqa: E402

CONTRACT = AssetContract.load(ROOT / "contracts/smoke_g2op.yaml")
TOP = 0.73
HZ = 10.0


def _bmk(bid):
    return next(b for b in defs.all_bmks() if b["id"] == bid)


def _box(center, size):
    return ObjState(center, AABB.around(center, tuple(s / 2 for s in size)))


def stt3_states(knock_apple_at=None, answer=("cs_apple", "cs_orange"), answer_at=8.0, t_end=None):
    """苹果 2 s 放上盘子，橘子 5 s 放上盘子；knock_apple_at：苹果被碰回桌面原位；answer_at 交 placed 答案。"""
    b = _bmk("CS-STT-3")
    obj = {o["id"]: o for o in b["objects"]}
    size = {k: tuple(defs.SIZES[o["asset"]]["size"]) for k, o in obj.items() if o["category"] != "table"}
    px, py, _ = obj["cs_plate"]["pos"]
    plate_top = TOP + size["cs_plate"][2]

    def table_pos(k):
        x, y, _ = obj[k]["pos"]
        return (x, y, TOP + size[k][2] / 2 + 0.0005)

    def plate_pos(k, dy):
        return (px, py + dy, plate_top + size[k][2] / 2 + 0.0005)

    spec = load_any_spec(ROOT / "specs/smoke/CS-STT-3.yaml")
    t_end = t_end if t_end is not None else spec["t_max"] + spec["t_hold"] + 1
    for i in range(int(t_end * HZ) + 1):
        t = round(i / HZ, 4)
        apple = plate_pos("cs_apple", -0.03) if t >= 2.0 and (knock_apple_at is None or t < knock_apple_at) \
            else table_pos("cs_apple")
        orange = plate_pos("cs_orange", 0.03) if t >= 5.0 else table_pos("cs_orange")
        objs = {"cs_plate": _box(plate_pos("cs_plate", 0.0)[:2] + (TOP + size["cs_plate"][2] / 2,), size["cs_plate"]),
                "cs_apple": _box(apple, size["cs_apple"]), "cs_orange": _box(orange, size["cs_orange"]),
                "table": _box((0.0, 0.0, TOP / 2), (0.6, 1.0, TOP))}
        ans = {"placed": Answer(list(answer), answer_at)} if t >= answer_at else {}
        yield WorldState(t=t, step=int(round(t * 30)), objects=objs, answers=ans,
                         grippers={"left": GripperState(False), "right": GripperState(False)})


def judge_stt3(**kw):
    b = _bmk("CS-STT-3")
    spec = load_any_spec(ROOT / "specs/smoke/CS-STT-3.yaml")
    j = make_judge(spec, b["bindings"], CONTRACT)
    for s in stt3_states(**kw):
        if j.step(s):
            break
    return j.result()


def test_stt3_all_steps_done_goal_never_together():
    """步骤都达成过、但目标从没同时成立：判定不变（timeout、没有 first_fail），补上原因标签。"""
    r = judge_stt3(knock_apple_at=5.0)
    assert not r["success"] and r["end_reason"] == "timeout"
    assert r["first_failed_step"] is None and r["progress"] == 1.0
    cp = {c["id"]: c for c in r["checkpoints"]}
    assert all(cp[k]["achieved_t"] is not None for k in ("apple", "orange", "report"))
    tags = r["failure_tags"]
    assert tags[0] == "timeout"
    assert "goal_never_met" in tags
    assert "goal_unmet:apple" in tags and "regressed:apple" in tags
    assert "goal_unmet:orange" not in tags and "goal_unmet:report" not in tags
    assert "regressed:orange" not in tags
    assert not any(t.startswith("first_fail:") for t in tags)


def test_stt3_reference_success_has_no_tags():
    r = judge_stt3()
    assert r["success"] and r["failure_tags"] == []


def test_stt3_wrong_report_names_unmet_report():
    """报告漏了：report 检查点从没达成，first_fail 照旧，同时 goal_unmet:report；没有 regressed（没达成过）。"""
    r = judge_stt3(answer=("cs_apple",), t_end=None)
    assert not r["success"] and r["end_reason"] == "timeout"
    tags = r["failure_tags"]
    assert "first_fail:report" in tags and "facts_missing" in tags
    assert "goal_unmet:report" in tags and "goal_never_met" in tags
    assert not any(t.startswith("regressed:") for t in tags)


def test_goal_tags_not_added_on_violation():
    from bmk.composite import CompositeJudge
    b = _bmk("CS-STT-3")
    spec = load_any_spec(ROOT / "specs/smoke/CS-STT-3.yaml")
    j = make_judge(spec, b["bindings"], CONTRACT)
    assert isinstance(j, CompositeJudge)
    for s in stt3_states(knock_apple_at=5.0, t_end=10.0):
        j.step(s)
    j._finish(False, "violation:drop_outside")
    tags = j.result()["failure_tags"]
    assert tags[0] == "violation:drop_outside"
    assert not any(t.startswith(("goal_unmet:", "regressed:", "goal_never_met")) for t in tags)


def test_goal_label_forms():
    from bmk.composite import CompositeJudge as CJ
    assert CJ._goal_label({"step_ok": {"id": "apple"}}) == "apple"
    assert CJ._goal_label({"group_ok": {"id": "put", "step": "place"}}) == "put.place"
    assert CJ._goal_label({"not": {"holding": {"obj": "$x"}}}) == "not_holding"
    assert CJ._goal_label({"contents_kept": {"container": "$c"}}) == "contents_kept"


def test_capability_layer_ignores_new_tags():
    """能力层只看 success / progress / 卡片能力，不按 failure_tags 统计：新标签不改变它的输出。"""
    import bmk.capability as cap
    src = (ROOT / "bmk/capability.py").read_text(encoding="utf-8")
    assert "failure_tags" not in src and "goal_unmet" not in src
    assert hasattr(cap, "__name__")
