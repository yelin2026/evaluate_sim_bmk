"""反例测试（方案“上线前验证”）：故意制造失败，必须全部判失败、结束原因和失败标签都对。"""
import json
from pathlib import Path

import pytest

from bmk import scenarios
from bmk.compiler import sample_episodes, to_geniesim
from bmk.contract import AssetContract
from bmk.spec import load_yaml
from bmk.judge import AtomJudge
from bmk.scenarios import grasp, hinge, place_in
from bmk.spec import ROOT, SpecError, load_spec, validate_spec

CONTRACT = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
# 夹爪原始力度（Genie Sim maxForce 15，稳态夹持 91.5 N）下写的用例：契约缺省 2026-11-24 起改成标定后的 28 N，这里固定成 91.5
CONTRACT_G15 = AssetContract({**load_yaml((ROOT / "contracts/placeholder_geniesim.yaml").read_text(encoding="utf-8")), "grip_nominal_n": 91.5})
SPECS = {p.stem: load_spec(p) for p in (ROOT / "specs/atoms").glob("*.yaml")}


def judge(atom, states, **override):
    spec = SPECS[atom]
    base, _ = scenarios.REGISTRY[atom]
    bind = {**base, **override, "difficulty": {k: v[0] for k, v in spec["difficulty"].items()}}
    j = AtomJudge(spec, bind, CONTRACT)
    for s in states:
        if j.step(s):
            break
    return j.result()


# (原子操作, 场景) → (是否成功, 结束原因, 必须出现的标签, 不许出现的标签)；预期写在各合成轨迹模块的 EXPECT 里
CASES = {(a, n): e for a, ex in scenarios.EXPECTATIONS.items() for n, e in ex.items()}


def test_every_scenario_has_expectation():
    all_cases = {(a, n) for a, (_, cases) in scenarios.REGISTRY.items() for n in cases}
    assert all_cases == set(CASES)


def test_every_spec_has_scenarios():
    """每张转写好的规格卡都要有合成轨迹，且至少一条成功、一条失败。"""
    for atom in SPECS:
        assert atom in scenarios.EXPECTATIONS, f"{atom} 没有合成轨迹"
        oks = {e[0] for e in scenarios.EXPECTATIONS[atom].values()}
        assert oks == {True, False}, f"{atom} 需要至少一条成功和一条失败轨迹"


@pytest.mark.parametrize("atom,name", list(CASES), ids=[f"{a}:{n}" for a, n in CASES])
def test_counterexamples(atom, name):
    ok, reason, must, must_not = CASES[(atom, name)]
    r = judge(atom, scenarios.REGISTRY[atom][1][name]())
    tags = set(r["failure_tags"])
    assert r["success"] is ok
    assert r["end_reason"] == reason
    assert must <= tags, r["failure_tags"]
    assert not (must_not & tags), r["failure_tags"]
    if not ok:
        assert r["failure_tags"][0] == reason


# ---------------- 时间语义 ----------------
def test_place_stable_merged_into_hold():
    """stable 与 t_hold 合成一条：4.5 s 松手即达成，保持 2 s 且期间位移 < 1 cm → 6.5 s 成功。"""
    r = judge("PLACE.IN", place_in.success())
    assert r["first_achieved_t"] == pytest.approx(4.5)
    assert r["end_t"] == pytest.approx(6.5)


def test_place_slide_restarts_hold():
    """保持期间滑了 1.5 cm：超过 1 cm 时保持段中断、重新计时，成功时间晚于 6.5 s。"""
    r = judge("PLACE.IN", place_in.slides_after_release())
    assert r["success"] and r["end_t"] > 7.0


def test_grasp_timing():
    # 2.5 s 抬过 5 cm，保持 2 s → 4.5 s
    r = judge("GRASP.OPEN", grasp.success())
    assert r["first_achieved_t"] == pytest.approx(2.5) and r["end_t"] == pytest.approx(4.5)


def test_hinge_timing_and_metric():
    # 5.5 s 松手（门已在 80°），ART 保持 1 s → 6.5 s
    r = judge("ART.HINGE.OPEN", hinge.success())
    assert r["end_t"] == pytest.approx(6.5) and r["metrics"]["door_deg"] == pytest.approx(80.0)


def test_hinge_bounce_is_transient():
    r = judge("ART.HINGE.OPEN", hinge.bounce())
    assert r["transient_success"] is True


def test_hand_param_matters():
    """同一条轨迹（左手抓起），要求左手时成功。"""
    assert judge("GRASP.OPEN", grasp.wrong_hand(), hand="left")["success"] is True


def test_reproducible():
    assert judge("PLACE.IN", place_in.transient()) == judge("PLACE.IN", place_in.transient())


def test_stream_ends_early_is_failure():
    r = judge("PLACE.IN", place_in.success()[:60])
    assert r["success"] is False and r["end_reason"] == "episode_ended"


# ---------------- 配置与编译 ----------------
def test_schema_rejects_unknown_predicate():
    bad = json.loads(json.dumps(SPECS["PLACE.IN"]))
    bad["success"] = {"all": [{"insde": {"a": "$obj", "b": "$container"}}]}
    with pytest.raises(Exception, match="insde"):
        validate_spec(bad)


def test_schema_rejects_uneven_difficulty():
    bad = json.loads(json.dumps(SPECS["PLACE.IN"]))
    bad["difficulty"]["items_inside"] = [0, 3]
    with pytest.raises(SpecError, match="档数"):
        validate_spec(bad)


def test_sampling_counts():
    # 组合数按契约现算：物体 × 容器（需有 cavity）× 3 档 × 3 种说法 × 2 个种子
    spec = SPECS["PLACE.IN"]
    n_obj = len(CONTRACT.candidates(spec["params"]["obj"]["category"]))
    n_cont = len([i for i in CONTRACT.candidates(spec["params"]["container"]["category"]) if "cavity" in i.parts])
    eps = sample_episodes(spec, CONTRACT, seeds=[0, 1])
    assert len(eps) == n_obj * n_cont * 3 * 3 * 2 and len({e.episode_id for e in eps}) == len(eps)
    assert all("cavity" in CONTRACT.instances[e.bindings["container"]].parts for e in eps)
    first = eps[0]
    assert first.instruction == f"把{CONTRACT.instances[first.bindings['obj']].name_zh}放进{CONTRACT.instances[first.bindings['container']].name_zh}"
    # GRASP.OPEN 多一个 hand 枚举参数（右 / 左）
    spec = SPECS["GRASP.OPEN"]
    n_obj = len(CONTRACT.candidates(spec["params"]["obj"]["category"]))
    eps = sample_episodes(spec, CONTRACT, seeds=[0])
    assert len(eps) == n_obj * 2 * 3 * 3 and {e.bindings["hand"] for e in eps} == {"right", "left"}


def test_sampling_reports_missing_assets():
    # 2026-11-24 起契约里有 kosmo 微波炉（标了 cavity），这里去掉微波炉，保持“所有候选都缺部位时报错”的用例
    import copy
    c = copy.copy(CONTRACT)
    c.by_category = {**CONTRACT.by_category, "microwave": []}
    with pytest.raises(ValueError, match="space"):
        sample_episodes(SPECS["GRASP.CONSTRAINED"], c, seeds=[0])


def _export(atom, tmp_path):
    ep = sample_episodes(SPECS[atom], CONTRACT, seeds=[0])[0]
    d = to_geniesim(ep, SPECS[atom], CONTRACT, tmp_path)
    return ep, json.loads((d / "instructions.json").read_text(encoding="utf-8"))["subtask_steps"][0]


def test_export_place(tmp_path: Path):
    ep, step = _export("PLACE.IN", tmp_path)
    assert step["checker"] == {"Inside": f"{ep.bindings['obj']}|{ep.bindings['container']}|1.0"}
    assert step["step_out"] == int((15 + 2) * 30)


def test_export_grasp(tmp_path: Path):
    ep, step = _export("GRASP.OPEN", tmp_path)
    o = ep.bindings["obj"]
    assert step["checker"] == {"ActionSetWaitAll": [
        {"PickUpOnGripper": f"{o}|{ep.bindings['hand']}_gripper"}, {"LiftUp": f"{o}|0.05"}]}


def test_export_hinge_uses_contract_open_deg(tmp_path: Path):
    ep, step = _export("ART.HINGE.OPEN", tmp_path)
    assert step["checker"] == {"PushPull": f"{ep.bindings['appliance']}|1.047198|3.141593|0"}   # 60° 来自契约


# ---------------- “挤坏”按超出本次抓取稳态夹持力的部分判（2026-11-23 改） ----------------
def _force_ctx(contract, force, grippers, steady=None, steady_s=1.0, spike_frames=3):
    """先按 grippers 的状态夹着、受力 steady（缺省 = 每只合着且接触的手一份契约 grip_nominal_n）稳定 steady_s 秒，
    最后 spike_frames 帧受力 force（缺省 3 帧 = 0.1 s，挤坏要持续 FORCE_SUSTAIN_S）。steady_s = 0 时只有这几帧（还在取基准）。"""
    from bmk.predicates import EvalContext
    from bmk.state import AABB, GripperState, ObjState, WorldState
    b = "benchmark_beverage_bottle_30ff7c5c"
    held = sum(contract.grip_nominal(h) for h, (c, touch) in grippers.items() if c and touch)
    steady = held if steady is None else steady
    ctx = EvalContext({}, contract)
    n = int(steady_s * 20)
    for i in range(n + spike_frames):
        s = WorldState(round(i / 20, 3), {b: ObjState((0, 0, 1), AABB((0, 0, 0.9), (0.1, 0.1, 1.1)))},
                       {h: GripperState(c, {b} if touch else set()) for h, (c, touch) in grippers.items()},
                       contact_force={b: force if i >= n else steady})
        ctx.push(s)
    return ctx, b


@pytest.mark.parametrize("force,grippers,fires", [
    (100.0, {"left": (True, True)}, False),                     # 侧抓稳态 91.5 N，峰值 100 N：正常
    (91.5 + 61, {"left": (True, True)}, True),                  # 比稳态多 61 N > 60 N
    (183.0 + 50, {"left": (True, True), "right": (True, True)}, False),   # 双手：稳态 183 N
    (100.0, {"left": (False, True)}, True),                     # 没合爪：基准 0，按绝对受力
    (100.0, {"left": (True, False)}, True),                     # 合着但没碰到它：基准 0
    (47.0, {}, False),                                          # 14 cm 掉落冲击，实测
])
def test_damage_grip_baseline(force, grippers, fires):
    from bmk.monitors import Damage
    ctx, b = _force_ctx(CONTRACT_G15, force, grippers)
    ev = Damage(set()).update(ctx)
    assert bool(ev) is fires, ev


@pytest.mark.parametrize("steady,force,fires", [
    (165.0, 180.0, False),       # 从上往下抓 benchmark 饮料瓶：稳态 ~165 N（2026-11-23 仿真实测），波动不算挤坏
    (165.0, 230.0, True),        # 比稳态多 65 N
    (83.0, 140.0, False),        # genie 橙汁横躺从上往下抓：稳态 ~83 N（另一个窗口实测），多 57 N
])
def test_damage_baseline_follows_grasp(steady, force, fires):
    from bmk.monitors import Damage
    ctx, b = _force_ctx(CONTRACT, force, {"right": (True, True)}, steady=steady)
    assert bool(Damage(set()).update(ctx)) is fires


def test_damage_not_judged_while_settling():
    """合爪后 0.7 s 内还没取到基准：合爪冲击不判“额外力”（仿真实测从上往下抓冲击 210–222 N），只有绝对上限兜底。"""
    import copy
    from bmk.monitors import Damage
    ctx, b = _force_ctx(CONTRACT, 222.0, {"left": (True, True)}, steady_s=0.3)
    assert not Damage(set()).update(ctx)
    raw = copy.deepcopy(__import__("yaml").safe_load((ROOT / "contracts/placeholder_geniesim.yaml").read_text(encoding="utf-8")))
    raw["categories"]["beverage_bottle"]["instances"][0]["max_grip_force_n"] = 200
    ctx, b = _force_ctx(AssetContract(raw), 222.0, {"left": (True, True)}, steady_s=0.3)
    assert Damage(set()).update(ctx)[0]["absolute"] is True


def test_damage_absolute_cap():
    """一合爪就夹得过紧：过大的力进了基准，靠契约可选的 max_grip_force_n 兜底。"""
    import copy
    from bmk.monitors import Damage
    raw = copy.deepcopy(__import__("yaml").safe_load((ROOT / "contracts/placeholder_geniesim.yaml").read_text(encoding="utf-8")))
    raw["categories"]["beverage_bottle"]["instances"][0]["max_grip_force_n"] = 200
    c = AssetContract(raw)
    ctx, b = _force_ctx(c, 250.0, {"left": (True, True)}, steady=250.0)
    ev = Damage(set()).update(ctx)
    assert ev and ev[0].get("absolute") is True
    assert not Damage(set()).update(_force_ctx(CONTRACT, 250.0, {"left": (True, True)}, steady=250.0)[0])


def test_damage_without_grip_nominal_is_absolute():
    """没被夹着的物体基准为 0：按绝对受力判。"""
    from bmk.monitors import Damage
    ctx, b = _force_ctx(CONTRACT, 100.0, {"left": (False, True)}, steady_s=0.0)
    assert Damage(set()).update(ctx)[0]["baseline_n"] == 0


def test_damage_needs_sustained_force():
    """单帧 / 两帧的物理冲击不算挤坏（2026-11-23 Agent 补货实测夹着瓶子平移时 +30~60 N 尖峰 0.1 s 内消失）；持续 0.1 s 才算。"""
    from bmk.monitors import Damage
    for k, fires in ((1, False), (2, False), (3, True)):
        ctx, b = _force_ctx(CONTRACT, 91.5 + 80, {"left": (True, True)}, spike_frames=k)
        assert bool(Damage(set()).update(ctx)) is fires, k


def test_unheld_impact_judged_instantly():
    """没被夹着（基准 0）：撞击 / 摔落的短促冲击不要求持续，单帧超限就判。"""
    from bmk.monitors import Damage
    ctx, b = _force_ctx(CONTRACT, 100.0, {"left": (False, True)}, spike_frames=1)
    assert Damage(set()).update(ctx)[0]["baseline_n"] == 0
