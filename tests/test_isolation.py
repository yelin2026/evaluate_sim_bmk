"""子任务隔离模式：扰动派生、链式条件成功率、误差累积。"""
import json
import math
import random

import pytest

from bmk.isolation import chain_conditional, isolation_report, load_iso_manifest, perturb_snapshot

SNAP = {"t": 8.0, "robot": {"base_pos": [0.4, -0.6, 0.0], "base_quat": [0.0, 0.0, 0.0, 1.0]},
        "objects": {"a": {"pos": [1.0, 0.0, 0.8], "quat": [1.0, 0.0, 0.0, 0.0], "lin_vel": [0, 0, 0], "ang_vel": [0, 0, 0]},
                    "b": {"pos": [0.0, 1.0, 0.8], "quat": [1.0, 0.0, 0.0, 0.0], "lin_vel": [0, 0, 0], "ang_vel": [0, 0, 0]}},
        "held": {}}


def test_perturb_moves_targets_1_to_2_cm_and_5_deg_and_base_when_hand_empty():
    rng = random.Random(1)
    for _ in range(50):
        s, rec = perturb_snapshot(SNAP, ["a"], rng, move_base=True)
        p, p0 = s["objects"]["a"]["pos"], SNAP["objects"]["a"]["pos"]
        d = math.hypot(p[0] - p0[0], p[1] - p0[1]) * 100
        assert 1.0 - 1e-9 <= d <= 2.0 + 1e-9 and p[2] == p0[2]
        yaw = math.degrees(2 * math.atan2(s["objects"]["a"]["quat"][3], s["objects"]["a"]["quat"][0]))
        assert abs(yaw) <= 5.0 + 1e-9
        assert s["objects"]["b"] == SNAP["objects"]["b"]                    # 不是本步的物体不动
        assert rec["base"] and abs(s["robot"]["base_pos"][0] - 0.4) <= 0.02 + 1e-9
    assert SNAP["objects"]["a"]["pos"] == [1.0, 0.0, 0.8]                   # 原存档没被改


def test_held_object_and_base_not_moved():
    snap = {**SNAP, "held": {"right": {"obj": "a", "offset": [0, 0, 0]}}}
    s, rec = perturb_snapshot(snap, ["a"], random.Random(0), move_base=True)
    assert s["objects"]["a"] == snap["objects"]["a"] and rec["base"] is None and s["robot"] == snap["robot"]


def task_rec(*achieved):
    return {"level": "task", "checkpoints": [{"id": f"s{i}", "required": True, "achieved_t": 1.0 if a else None}
                                             for i, a in enumerate(achieved)]}


def test_chain_conditional_and_error_accumulation():
    chain = [task_rec(1, 1, 0), task_rec(1, 0, 0), task_rec(1, 1, 1), task_rec(0, 0, 0)]
    c = chain_conditional(chain)
    assert (c["s1"]["n"], c["s1"]["success"]) == (3, 2) and (c["s2"]["n"], c["s2"]["success"]) == (2, 1)
    iso = [{"step": "s2", "variant": v, "success": ok, "decider": "claude", "restore_err_mm": 0.4}
           for v, ok in enumerate([1, 1, 1, 1, 0])]
    rep = isolation_report(iso, chain)["steps"]["s2|claude"]
    assert rep["sr"] == 0.8 and rep["error_accumulation"] == pytest.approx(0.3) and rep["restore_ok"] is True
    assert rep["by_variant"] == {"原样": [True], "扰动": [True, True, True, False]}


def test_expert_acceptance_and_restore_error_from_result(tmp_path):
    lines = []
    for i, (ok, err_m) in enumerate([(True, 0.0005), (True, 0.0004), (False, 0.0021)]):
        d = tmp_path / f"r{i}"
        d.mkdir()
        (d / "result.json").write_text(json.dumps({"valid": True, "result": {"success": ok},
                                                   "restore": {"at_release": {"obj_max_err_m": err_m}}}))
        lines.append(json.dumps({"run_dir": str(d), "step": "place_oj", "variant": i, "decider": "scripted"}))
    (tmp_path / "m.jsonl").write_text("\n".join(lines))
    e = isolation_report(load_iso_manifest([tmp_path / "m.jsonl"]))["steps"]["place_oj|scripted"]
    assert e["expert_ok"] is False and e["restore_err_mm_max"] == pytest.approx(2.1) and e["restore_ok"] is False


def test_tilted_objects_not_moved():
    """斜靠的物体（倾斜 > 20°）不挪：挪了靠不住，物理上不成立。"""
    q = [math.cos(math.radians(41) / 2), math.sin(math.radians(41) / 2), 0.0, 0.0]      # 绕 x 转 41°
    snap = {**SNAP, "objects": {**SNAP["objects"], "a": {**SNAP["objects"]["a"], "quat": q}}}
    s, rec = perturb_snapshot(snap, ["a"], random.Random(0), move_base=True)
    assert s["objects"]["a"] == snap["objects"]["a"] and rec["skipped_tilted"] == ["a"] and rec["base"]
    # 上方向是物体系 +Y 的瓶子（genie_*）：绕 x 转 −90° 后 +Y 朝上，算立着，照常挪
    q2 = [math.cos(math.radians(-45)), math.sin(math.radians(-45)) * -1, 0.0, 0.0]
    snap2 = {**SNAP, "objects": {**SNAP["objects"], "a": {**SNAP["objects"]["a"], "quat": q2}}}
    s2, rec2 = perturb_snapshot(snap2, ["a"], random.Random(0), move_base=False, up_axes={"a": (0, 1, 0)})
    assert rec2["objects"].get("a") and not rec2["skipped_tilted"]
