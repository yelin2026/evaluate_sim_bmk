"""子任务 / 任务判定（bmk/composite.py）的合成轨迹测试。

场景：台面上一瓶饮料，旁边一个购物篮（篮里原有一件商品）。机器人右手抓起瓶子、抬起、移到篮子上方、放进去、松手。
按需改写：中途掉落、掉了再捡起来、碰掉篮里原有商品、一直没抓、提前宣布完成……
"""
import pytest

from bmk.composite import CompositeJudge, expand_steps, load_any_spec, make_judge
from bmk.contract import AssetContract
from bmk.judge import AtomJudge
from bmk.scenarios._common import lerp, run
from bmk.spec import ROOT, SpecError
from bmk.state import AABB, Answer, GripperState, ObjState, WorldState

CONTRACT = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
BOTTLE = "benchmark_beverage_bottle_30ff7c5c"
BASKET = "storage_bin"                       # 替身契约里的购物篮：cavity = 包围盒缩 10%
ITEM = "basket_item_01"                      # 篮里原有商品
HALF = (0.03, 0.03, 0.10)
START = (0.2, 0.0, 0.9)                      # 台面顶 z = 0.8
BASKET_BOX = AABB((0.45, 0.25, 0.8), (0.75, 0.55, 1.1))
IN_BASKET = (0.6, 0.4, 0.92)


def ST(name):
    return load_any_spec(ROOT / f"specs/subtasks/{name}.yaml")


def TK(name):
    return load_any_spec(ROOT / f"specs/tasks/{name}.yaml")


def put_in_basket(grab_at=2.0, release_at=9.0, drop_at=None, regrab_at=None, spill_at=None, never_grab=False,
                  claim_at=None, duration=20.0, bottle=BOTTLE, item_pos=(0.52, 0.32, 0.87)):
    """瓶子的轨迹（分段插值）+ 夹爪 + 篮子。drop_at：搬运途中在当前位置松手，落回台面（z = 0.9）；
    regrab_at：掉了之后重新抓起并照常放进篮子（时间整体后移）。"""
    def pose(t):
        if never_grab or t < grab_at:
            return START, False
        shift = 0.0
        if drop_at is not None and t >= drop_at:
            if regrab_at is None or t < regrab_at:
                p, _ = pose_core(drop_at - 1e-6)
                return (p[0], p[1], 0.9), False                 # 掉在台面上（瞬间落下）
            shift = regrab_at - grab_at                          # 重新抓起，整段动作后移
        return pose_core(t - shift)

    def pose_core(t):
        if t < grab_at:
            return START, True
        if t < 3.0:
            return lerp(START, (0.2, 0.0, 1.0), (t - grab_at) / (3.0 - grab_at)), True
        if t < 4.0:
            return (0.2, 0.0, 1.0), True
        if t < 7.0:
            return lerp((0.2, 0.0, 1.0), (0.6, 0.4, 1.2), (t - 4.0) / 3.0), True
        if t < 8.5:
            return lerp((0.6, 0.4, 1.2), IN_BASKET, (t - 7.0) / 1.5), True
        return IN_BASKET, t < release_at

    def f(t):
        p, held = pose(t)
        item = item_pos if spill_at is None or t < spill_at else (0.9, 0.4, 0.85)
        objs = {bottle: ObjState(p, AABB.around(p, HALF)),
                BASKET: ObjState(BASKET_BOX.center(), BASKET_BOX),
                ITEM: ObjState(item, AABB.around(item, (0.03, 0.03, 0.05)))}
        ans = {"task_done": Answer(True, claim_at)} if claim_at is not None and t >= claim_at else {}
        return WorldState(t=round(t, 4), objects=objs, answers=ans,
                          grippers={"right": GripperState(held, {bottle} if held else set()), "left": GripperState(False)})
    return run(f, duration)


def judge(spec, states, **bind):
    j = make_judge(spec, bind, CONTRACT)
    for s in states:
        if j.step(s):
            break
    return j.result()


ST07_BIND = {"obj": BOTTLE, "container": BASKET}


# ---------------- ST07 ----------------
def test_st07_success():
    r = judge(ST("ST07"), put_in_basket(), **ST07_BIND)
    assert r["success"] and r["end_reason"] == "success" and r["progress"] == 1.0
    cp = {c["id"]: c for c in r["checkpoints"]}
    assert cp["grasp"]["achieved_t"] == pytest.approx(2.5, abs=0.06)   # 2.5 s 抬过 5 cm 即达成（中间检查点不要求原地保持）
    assert cp["place"]["achieved_t"] == pytest.approx(11.0)     # 9 s 松手，放稳 2 s
    assert cp["grasp"]["lost"] == 0 and r["losses"] == []       # 放进篮子时松手不算丢失
    assert r["end_t"] == pytest.approx(11.0)
    assert cp["locate"]["required"] is False                    # 感知步骤只记录不计分


def test_st07_dropped_on_the_way():
    r = judge(ST("ST07"), put_in_basket(drop_at=5.5, duration=45), **ST07_BIND)
    assert not r["success"] and r["end_reason"] == "timeout"
    assert r["progress"] == 0.5 and r["first_failed_step"] == "place"
    assert "lost:grasp" in r["failure_tags"] and "first_fail:place" in r["failure_tags"]
    assert r["losses"][0]["step"] == "grasp" and r["losses"][0]["t"] == pytest.approx(5.5)
    assert any(t.startswith("PLACE.IN:") for t in r["step_failure_tags"]) or r["step_failure_tags"] == []


def test_st07_drop_then_recover():
    r = judge(ST("ST07"), put_in_basket(drop_at=5.5, regrab_at=8.0, duration=30), **ST07_BIND)
    assert r["success"] and r["recoveries"] == 1
    assert {c["id"]: c for c in r["checkpoints"]}["grasp"]["lost"] == 1


def test_st07_spilled_existing_item():
    r = judge(ST("ST07"), put_in_basket(spill_at=8.0, duration=45), **ST07_BIND)
    assert not r["success"] and "spilled_contents" in r["failure_tags"]
    assert r["first_failed_step"] is None          # 每个检查点都达成了，没达成的是子目标
    assert r["progress"] == 1.0


def test_st07_never_grasped():
    r = judge(ST("ST07"), put_in_basket(never_grab=True, duration=45), **ST07_BIND)
    assert not r["success"] and r["progress"] == 0.0
    assert r["first_failed_step"] == "grasp" and r["first_failed_atom"] == "GRASP.OPEN/GRASP.CLUTTER"
    assert r["step_failure_tags"], "首个失败步骤要带上原子操作卡的失败标签"


def test_st07_claim_checked_against_truth():
    r = judge(ST("ST07"), put_in_basket(claim_at=6.0), **ST07_BIND)
    assert not r["success"] and r["end_reason"] == "false_claim" and r["claim"] == {"t": 6.0, "correct": False}
    r = judge(ST("ST07"), put_in_basket(claim_at=10.0), **ST07_BIND)      # 放进去了、还没保持够也算对
    assert r["success"] and r["claim"]["correct"] is True


def test_sequential_order():
    """子任务按顺序：抓起之前就满足了“放进去”的状态（瓶子本来就在篮里）不算放置达成。"""
    def already_in(t):
        objs = {BOTTLE: ObjState(IN_BASKET, AABB.around(IN_BASKET, HALF)),
                BASKET: ObjState(BASKET_BOX.center(), BASKET_BOX)}
        return WorldState(t=round(t, 4), objects=objs, grippers={"right": GripperState(False), "left": GripperState(False)})
    r = judge(ST("ST07"), run(already_in, 45), **ST07_BIND)
    assert not r["success"] and r["first_failed_step"] == "grasp"
    assert {c["id"]: c for c in r["checkpoints"]}["place"]["achieved_t"] is None


# ---------------- 加载与校验 ----------------
def test_make_judge_dispatch():
    assert isinstance(make_judge(ST("ST07"), ST07_BIND, CONTRACT), CompositeJudge)
    assert isinstance(make_judge(load_any_spec(ROOT / "specs/atoms/PLACE.IN.yaml"), ST07_BIND, CONTRACT), AtomJudge)


def test_rejects_bad_specs():
    import copy
    from bmk.composite import validate_composite
    base = ST("ST07")
    bad = copy.deepcopy(base); bad["steps"][1]["with"] = {}
    with pytest.raises(SpecError, match="对象参数"):
        validate_composite(bad)
    bad = copy.deepcopy(base); bad["steps"][1]["keep_until"] = "locate"
    with pytest.raises(SpecError, match="keep_until"):
        validate_composite(bad)
    bad = copy.deepcopy(base); bad["goal"] = {"step_ok": {"id": "nope"}}
    with pytest.raises(SpecError, match="nope"):
        validate_composite(bad)
    bad = copy.deepcopy(base); bad["steps"][2]["atom"] = "PLACE.INTO"
    with pytest.raises(SpecError, match="PLACE.INTO"):
        validate_composite(bad)


# ---------------- 任务：T06 装到购物篮（ST07 × n） ----------------
BOTTLE2 = "benchmark_beverage_bottle_0fe25dfa"
START2 = (0.2, -0.2, 0.9)
IN_BASKET2 = (0.66, 0.46, 0.92)


def two_items(second_at=12.0, skip_second=False, knock_first_at=None, duration=40.0):
    """第一件按 put_in_basket 的时间线放进篮子；second_at 秒起第二件照同样的动作放到篮子另一角。"""
    first = {round(s.t, 4): s for s in put_in_basket(duration=duration)}

    def path(t, start, end):
        if t < 2.0:
            return start, False
        if t < 3.0:
            return lerp(start, (start[0], start[1], 1.0), t - 2.0), True
        if t < 4.0:
            return (start[0], start[1], 1.0), True
        if t < 7.0:
            return lerp((start[0], start[1], 1.0), (end[0], end[1], 1.2), (t - 4.0) / 3.0), True
        if t < 8.5:
            return lerp((end[0], end[1], 1.2), end, (t - 7.0) / 1.5), True
        return end, t < 9.0

    def f(t):
        s = first[round(t, 4)]
        if skip_second or t < second_at:
            p2, held2 = START2, False
        else:
            p2, held2 = path(t - second_at, START2, IN_BASKET2)
        s.objects[BOTTLE2] = ObjState(p2, AABB.around(p2, HALF))
        if knock_first_at is not None and t >= knock_first_at:
            p = (0.9, 0.0, 0.9)
            s.objects[BOTTLE] = ObjState(p, AABB.around(p, HALF))
        if held2:
            s.grippers["right"] = GripperState(True, {BOTTLE2})
        return s
    return run(f, duration)


T06_BIND = {"items": [BOTTLE, BOTTLE2], "basket": BASKET, "dest": "nav_goal_01"}


def test_t06_expands_per_item():
    steps = expand_steps(TK("T06"), T06_BIND)
    ids = [s["id"] for s in steps]
    assert ids[:4] == ["put#1.locate", "put#1.grasp", "put#1.place", "put#1.goal"]
    assert "put#2.goal" in ids and "carry.lift" in ids
    assert {s["id"]: s for s in steps}["put#1.grasp"]["keep_until"] == "put#1.place"
    assert not {s["id"]: s for s in steps}["carry.lift"]["required"]     # [ST08] 可选


def test_t06_success():
    r = judge(TK("T06"), two_items(), **T06_BIND)
    assert r["success"] and r["progress"] == 1.0 and r["level"] == "task"
    assert r["end_t"] == pytest.approx(23.0)        # 第二件 21 s 放下，保持 2 s


def test_t06_second_item_missing():
    r = judge(TK("T06"), two_items(skip_second=True), **T06_BIND)
    assert not r["success"] and r["progress"] == 0.5
    assert r["first_failed_step"] == "put#2.grasp"


def test_t06_first_item_knocked_out_later():
    """第一件放好后被碰出篮子：已完成的子目标被破坏（全程不破坏），任务失败。"""
    r = judge(TK("T06"), two_items(knock_first_at=16.0), **T06_BIND)
    assert not r["success"] and "undone:put#1.goal" in r["failure_tags"]
    assert r["progress"] == 1.0                     # 进度分只数首次达成


# ---------------- 全部卡片在“东西都在”的状态上能求值 ----------------
import glob as _glob
import re as _re

_ALL = sorted(_glob.glob(str(ROOT / "specs/subtasks/*.yaml"))) + sorted(_glob.glob(str(ROOT / "specs/tasks/*.yaml")))
_PART_RE = _re.compile(r"\$[a-z_]+\.([a-z_0-9]+)")


@pytest.mark.parametrize("path", _ALL, ids=lambda p: p.rsplit("/", 1)[-1])
def test_every_card_evaluates(path):
    from bmk.composite import atom_spec
    spec = load_any_spec(path)
    bind = {}
    for k, p in spec["params"].items():
        if p["type"] == "object_ref":
            bind[k] = f"{k}_0"
        elif p["type"] == "object_list":
            bind[k] = [f"{k}_{i}" for i in range(p.get("count", 2))]
        elif p["type"] == "enum":
            bind[k] = p["values"][0]
        elif p["type"] == "text":
            bind[k] = {}        # K0x 卡的 geo（layout 几何 dict）：缺键按求值出错处理，不中断
    bind["difficulty"] = {a: v[0] for a, v in (spec.get("difficulty") or {}).items()}
    j = CompositeJudge(spec, bind, CONTRACT)
    text = open(path, encoding="utf-8").read() + "".join(
        str(atom_spec(a)) for st in j.steps for a in st["atoms"])
    parts = set(_PART_RE.findall(text)) | {"cavity", "door", "handle"}
    ids = [v for v in bind.values() if isinstance(v, str) and v in [f"{k}_0" for k in spec["params"]]]
    ids += [x for v in bind.values() if isinstance(v, list) for x in v]
    ids += [st["with"][k] for st in j.steps for k in st["with"] if isinstance(st["with"][k], str)
            and not st["with"][k].startswith("$") and st["with"][k].endswith("_0")]

    def f(t):
        objs, prts, joints = {}, {}, {}
        for n, oid in enumerate(sorted(set(ids))):
            c = (0.3 * n, 0.0, 1.0)
            objs[oid] = ObjState(c, AABB.around(c, (0.05, 0.05, 0.05)))
            for p in parts:
                prts[f"{oid}.{p}"] = AABB.around(c, (0.1, 0.1, 0.1))
                joints[f"{oid}.{p}"] = 0.0
        return WorldState(t=round(t, 4), objects=objs, parts=prts, joints=joints, groups={i: [] for i in ids},
                          grippers={"right": GripperState(False), "left": GripperState(False)})
    for s in run(f, 3.0):
        j.step(s)
    r = j.result()
    assert r["end_reason"] in ("episode_ended", "timeout", "success") and "checkpoints" in r


# ---------------- 汇总指标 ----------------
def test_scoring_on_judge_records():
    from bmk.scoring import chain_rates, composition_gap, pass_k, task_report, wilson
    recs = [judge(TK("T06"), two_items(), **T06_BIND),
            judge(TK("T06"), two_items(skip_second=True), **T06_BIND)]
    rep = task_report(recs, {"T06": "basic"})
    t = rep["tasks"]["T06"]
    assert t["n"] == 2 and t["strict_sr"] == 0.5 and t["progress"] == 0.75
    assert rep["official"] == {"basic": 0.5}
    assert t["first_failed_steps"] == [("put#2.grasp", 1)]
    ch = chain_rates(recs)
    assert ch["put#1"] == {"n": 2, "conditional_sr": 1.0} and ch["put#2"] == {"n": 2, "conditional_sr": 0.5}
    lo, hi = wilson(50, 100)
    assert 0.40 < lo < 0.41 and 0.59 < hi < 0.60          # n = 100、SR = 50% 时约 ±10 个百分点
    assert pass_k(5, 4, 2) == pytest.approx(6 / 10)
    assert composition_gap([0.9, 0.95, 0.97], 0.62) == pytest.approx(0.2094, abs=1e-3)   # 文档 ST16 示例


def test_intermediate_step_needs_no_static_hold():
    """仿真实测（2026-11-23 ST07）：抬过 5 cm 只 0.15 s 就斜着下降去放置。中间检查点成立即达成，之后由持续检查管。"""
    def brief_lift(t):
        if t < 2.0:
            p, held = START, False
        elif t < 2.5:
            p, held = lerp(START, (0.2, 0.0, 0.96), (t - 2.0) / 0.5), True       # 抬到 6 cm
        elif t < 6.0:
            p, held = lerp((0.2, 0.0, 0.96), IN_BASKET, (t - 2.5) / 3.5), True   # 直接斜着下降去篮子
        else:
            p, held = IN_BASKET, t < 6.5
        objs = {BOTTLE: ObjState(p, AABB.around(p, HALF)), BASKET: ObjState(BASKET_BOX.center(), BASKET_BOX)}
        return WorldState(t=round(t, 4), objects=objs,
                          grippers={"right": GripperState(held, {BOTTLE} if held else set()), "left": GripperState(False)})
    r = judge(ST("ST07"), run(brief_lift, 20), **ST07_BIND)
    assert r["success"], r
    assert {c["id"]: c for c in r["checkpoints"]}["grasp"]["achieved_t"] == pytest.approx(2.45, abs=0.06)


def test_composite_deadline_in_control_steps():
    """时限按控制步数（与 AtomJudge 同口径）：模型推理慢、等推理时物理照走，仿真时间拉长 6 倍，
    控制步数不变 → 仍成功；不给 control_hz 时退回仿真时间、超时。"""
    import copy as _copy
    import dataclasses as _dc
    spec = ST("ST07")
    hz = 30.0
    stretch = 6.0
    base = put_in_basket(duration=12.0)
    slow = [_dc.replace(s, t=round(s.t * stretch, 4), step=int(round(s.t * hz))) for s in base]
    assert slow[-1].t > spec["t_max"] + spec["t_hold"]          # 按仿真时间一定超时
    c = _copy.copy(CONTRACT)
    c.control_hz = hz
    j = make_judge(spec, ST07_BIND, c)
    for s in slow:
        if j.step(s):
            break
    r = j.result()
    assert r["success"], r
    assert r["clock"] == "control_steps" and r["t_max_steps"] == round(spec["t_max"] * hz)
    r2 = judge(spec, slow, **ST07_BIND)
    assert not r2["success"] and r2["clock"] == "sim_time"


def test_platform_finished_truncates_hold():
    """平台判完成、当场结束回合（2026-11-23 用户定）：此刻成立、只是保持没满的算达成，判成功并记 hold_truncated。"""
    spec = ST("ST07")
    states = put_in_basket(duration=12.0)
    cut = [s for s in states if s.t <= 9.3]               # 9.0 s 松手落进篮子，0.3 s 后平台就结束了回合
    j = make_judge(spec, ST07_BIND, CONTRACT)
    for s in cut:
        if j.step(s):
            break
    assert not j.done
    j.platform_finished()
    r = j.result()
    assert r["success"] and r["end_reason"] == "success_platform_end" and r["platform_end"]
    assert r["hold_truncated"]


def test_platform_finished_does_not_rescue_unmet_goal():
    spec = ST("ST07")
    cut = [s for s in put_in_basket(duration=12.0) if s.t <= 5.0]   # 还在搬运途中
    j = make_judge(spec, ST07_BIND, CONTRACT)
    for s in cut:
        j.step(s)
    j.platform_finished()
    r = j.result()
    assert not r["success"] and r["end_reason"] == "episode_ended"
