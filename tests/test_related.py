"""规格卡 related 漏写（2026-12-01 能力冒烟 BMK 问题）：没写 related 键时默认取全部物体参数；校验时被抓取的参数不在
related 里发 RelatedWarning。显式写了 related（包括 []）的卡行为不变。"""
import glob
import warnings

import pytest

from bmk.composite import load_any_spec
from bmk.contract import AssetContract
from bmk.judge import AtomJudge
from bmk.related import RelatedWarning, check_related, manipulated_params, spec_related
from bmk.state import AABB, GripperState, ObjState, WorldState, quat_about_x

PARAMS = {"obj": {"type": "object_ref", "category": ["building_blocks"]},
          "d1": {"type": "object_ref", "category": ["building_blocks"]}}
BASE = {"id": "TEST.REL", "version": "0", "params": PARAMS, "init": [],
        "success": {"all": [{"holding": {"obj": "$obj"}}, {"lifted": {"obj": "$obj", "min_cm": 5}}]},
        "t_max": 20, "t_hold": 1.0, "violations": ["knock_over", "drop_outside"], "failure_tags": {}}
BIND = {"obj": "blk", "d1": "dis", "difficulty": {}}
CONTRACT = {"version": "t", "floor_z": 0.0,
            "categories": {"building_blocks": {"instances": [{"id": "blk"}, {"id": "dis"}]}}}
TABLE = (0.5, 0.0, 0.80)
HALF = (0.02, 0.02, 0.02)


def _spec(**kw):
    s = {**BASE, **kw}
    if s.get("related", 0) is None:
        s.pop("related")
    return s


def _frames(scenario):
    """ref：1 s 抓住积木，抬高 10 cm、在手里转 32°，一直拿着；drop：抬起后 1.6 s 就松手（没保持够），积木掉到地上。"""
    out = []
    for i in range(int(12 / 0.05)):
        t = i * 0.05
        held = 1.0 <= t < (1.6 if scenario == "drop" else 99)
        if t < 1.0:
            p, q = TABLE, (1, 0, 0, 0)
        elif held:
            p, q = (0.5, 0.0, 0.90), quat_about_x(32)
        else:
            p, q = (0.6, 0.0, 0.02), quat_about_x(90)
        out.append(WorldState(t=round(t, 4), objects={
            "blk": ObjState(p, AABB.around(p, HALF), q),
            "dis": ObjState((0.5, 0.2, 0.80), AABB.around((0.5, 0.2, 0.80), HALF))},
            grippers={"right": GripperState(held, {"blk"} if held else set()), "left": GripperState(False)}))
    return out


def _run(spec, scenario):
    j = AtomJudge(spec, BIND, AssetContract(CONTRACT))
    for s in _frames(scenario):
        if j.step(s):
            break
    r = j.result()
    return r, [(e["type"], e["target"]) for e in j.events if e["type"] in ("knock_over", "drop_outside")]


# ---------------------------------------------------------------- 缺省值
def test_default_related_is_all_object_params():
    assert spec_related(_spec(related=None)) == ["$obj", "$d1"]
    spec = _spec(related=None, params={**PARAMS, "items": {"type": "object_list", "category": ["x"]},
                                       "n": {"type": "int"}})
    assert spec_related(spec) == ["$obj", "$d1", "$items"]
    assert spec_related(spec, {"obj": "blk", "d1": None}) == ["$obj"]      # 可选参数没绑定：跳过，不报错


@pytest.mark.parametrize("rel", [[], ["$obj"], ["$d1"]])
def test_explicit_related_unchanged(rel):
    assert spec_related(_spec(related=rel)) == rel


# ---------------------------------------------------------------- 判定（修复前的现象）
def test_missing_related_grasp_tilt_not_knock_over():
    """修复前：related 留空，抓起的积木在手里转 32° 被判 knock_over（致命）。"""
    r, ev = _run(_spec(related=None), "ref")
    assert r["success"] and ev == []


def test_missing_related_drop_is_drop_outside():
    """修复前：目标掉到地上报的是 knock_over，不报 drop_outside。"""
    r, ev = _run(_spec(related=None), "drop")
    assert not r["success"] and r["end_reason"] == "violation:drop_outside" and ev == [("drop_outside", "blk")]


def test_explicit_empty_related_keeps_old_behavior():
    """显式写 related: [] 的卡（导航、计数卡）行为不变：目标物体照旧受 knock_over 监控。"""
    with pytest.warns(RelatedWarning):
        check_related(_spec(related=[]))
    r, ev = _run(_spec(related=[]), "ref")
    assert not r["success"] and ev == [("knock_over", "blk")]


def test_explicit_related_matches_default():
    assert _run(_spec(related=["$obj", "$d1"]), "drop")[1] == _run(_spec(related=None), "drop")[1]


# ---------------------------------------------------------------- 校验报警
def test_check_related_flags_grasped_param_only():
    with pytest.warns(RelatedWarning, match=r"\['obj'\]"):
        assert check_related(_spec(related=["$d1"])) == ["obj"]
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert check_related(_spec(related=None)) == []
        assert check_related(_spec(related=["$obj"])) == []
        assert check_related(_spec(related=[], violations=["collision_scene"])) == []   # 不监控碰倒 / 掉落
        # 抓的是部位（门把手）：物体本身不会被拿起倾斜，不报
        assert check_related(_spec(related=[], success={"holding": {"obj": "$obj.handle"}})) == []


def test_manipulated_params_composite_through_atoms_and_foreach():
    """T04：foreach 里的 DEF.LIFT 抓 $item → 映射回列表参数 items。"""
    with warnings.catch_warnings():
        warnings.simplefilter("ignore", RelatedWarning)
        spec = load_any_spec("specs/tasks/T04.yaml")
    assert "items" in manipulated_params(spec)


KNOWN = {"ST03", "T02", "T04", "T06", "T14", "T19", "T21"}   # 列表参数 items 不在 related 里，待用户定（不在本次改）


def test_repo_cards_no_new_related_warnings():
    """仓库里的卡：除已知待定的几张外不能有 related 报警（新写的卡漏写 related 会在这里失败）。"""
    bad = set()
    for f in sorted(glob.glob("specs/**/*.yaml", recursive=True)):
        if "/diagnosis/" in f or "/ops/" in f:
            continue
        with warnings.catch_warnings(record=True) as w:
            warnings.simplefilter("always")
            load_any_spec(f)
        bad |= {str(x.message).split(":", 1)[0] for x in w if issubclass(x.category, RelatedWarning)}
    assert bad <= KNOWN, sorted(bad - KNOWN)
