"""诊断层 D1：执行阶段打点。"""
import dataclasses
import math

import pytest

from bmk import scenarios
from bmk.contract import AssetContract
from bmk.predicates import EvalContext
from bmk.spec import ROOT
from bmk.stages import _decision_ok, attribution_report, diagnose_atom, stage_defs, stages_for

C = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
ALL = [(a, n) for a, (_, cases) in sorted(scenarios.REGISTRY.items()) for n in cases]


@pytest.mark.parametrize("atom,name", ALL, ids=[f"{a}:{n}" for a, n in ALL])
def test_stages_consistent_with_judge(atom, name):
    """成功回合没有失败阶段，失败回合一定有首个失败阶段（用全部合成轨迹核对阶段定义没有误判）。"""
    base, cases = scenarios.REGISTRY[atom]
    d = diagnose_atom(cases[name](), atom, dict(base), C)
    assert bool(d["success"]) != bool(d["first_failed_stage"]), d["stages"]
    assert d["module"] in (None, *stage_defs()["modules"], "未细分")


def run(atom, name, decisions=None):
    base, cases = scenarios.REGISTRY[atom]
    return diagnose_atom(cases[name](), atom, dict(base), C, decisions=decisions)


def test_wrong_item_is_perception_even_without_decision_log():
    d = run("GRASP.CLUTTER", "clutter_wrong_item")
    assert (d["first_failed_stage"], d["module"]) == ("target", "感知")
    assert run("GRASP.CLUTTER", "clutter_miss")["module"] == "抓取规划"   # 拿对了东西、没夹住


def test_decision_stage_unobservable_without_log_and_checked_with_log():
    d = run("GRASP.OPEN", "miss")
    assert d["stages"][0]["status"] == "unobservable"
    obj = scenarios.REGISTRY["GRASP.OPEN"][0]["obj"]
    d2 = run("GRASP.OPEN", "miss", decisions=[{"skill": "pick", "args": {"object": "别的瓶子"}}])
    assert (d2["first_failed_stage"], d2["module"]) == ("target", "感知")
    d3 = run("GRASP.OPEN", "miss", decisions=[{"skill": "pick", "args": {"object": obj}}])
    assert d3["stages"][0]["status"] == "reached" and d3["module"] == "抓取规划"


def test_place_point_converted_from_base_frame():
    """技能坐标是 base_link 系：底盘朝 180° 时，同一个世界点在 base 系里 x、y 都反号。"""
    base, cases = scenarios.REGISTRY["PLACE.ON"]
    s = cases["on_success"]()[0]
    s = dataclasses.replace(s, robot=dataclasses.replace(s.robot, base=(1.0, 0.5, 180.0)))
    ctx = EvalContext(bindings={**base, "dest": base["surface"]}, contract=C)
    ctx.push(s)
    box = ctx.region("$dest")
    cx, cy = (box.lo[0] + box.hi[0]) / 2, (box.lo[1] + box.hi[1]) / 2
    local = [-(cx - 1.0), -(cy - 0.5), 1.0]                  # 绕 z 转 −180°
    assert _decision_ok("place_in_dest", [{"skill": "place", "args": {"xyz": local}}], ctx)
    far = [cx + 5, cy + 5, 1.0]
    assert not _decision_ok("place_in_dest", [{"skill": "place", "args": {"xyz": far}}], ctx)


def test_default_stages_for_ill_fitting_atoms_and_report():
    assert [s["id"] for s in stages_for("GRASP.HANDLE")] == ["done"]
    assert stages_for("PLACE.IN")[2]["expr"] == {"inside": {"a": "$obj", "b": "$dest", "ratio": 0.5}}
    diags = [run("GRASP.OPEN", "miss"), run("GRASP.OPEN", "slip"), run("GRASP.OPEN", "success")]
    rep = attribution_report(diags)
    assert rep["failures"] == 2 and rep["modules"]["抓取规划"]["n"] == 1 and rep["modules"]["控制"]["n"] == 1
