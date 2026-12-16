"""五层报告对任意判定卡（generative-sim-bmk 评测包）的通用化：名表兜底、短名 / 大类、任务多时结论仍符合 report_spec。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/kosmo/a2a_report"))

import report_auto as RA  # noqa: E402
from report_spec import check_conclusions  # noqa: E402


def _ep(spec, name, layout, ok, cp):
    return {"task": f"bmkgen_x_{spec}_{layout.lower()}", "spec": spec, "layout": layout, "valid": True,
            "success": ok, "progress": 1.0 if ok else 0.5, "task_name_zh": name, "task_kind": "basic",
            "subtasks": {cp: 3.0, "placed": 5.0 if ok else None}, "first_failed_step": None if ok else "placed",
            "end_reason": "success" if ok else "false_claim", "end_class": "success" if ok else "failed",
            "violations": [], "metrics": {}, "sim_s": 30.0}


EPS = [_ep(f"a2_task_{i}", f"{'GRASP' if i % 2 else 'PLACE'}.T{i} 第 {i} 个很长很长的任务名字", L, (i + j) % 3 == 0, "grasp")
       for i in range(12) for j, L in enumerate(("L0", "L1"))]


def test_names_fall_back_and_follow_data():
    RA.use_episodes(EPS)
    assert RA.TASK_LIST == sorted({e["spec"] for e in EPS})
    assert RA.short("a2_task_3") == "第 3 个很长很长的任务名字"
    assert RA.category("a2_task_3") == "抓取" and RA.category("a2_task_2") == "放置"
    assert RA.KIND_ZH["a2_task_3"] == "基础"
    assert RA.CP_ZH["never_seen_cp"] == "never_seen_cp" and RA.CP_ZH.get("never_seen_cp") == "never_seen_cp"
    assert RA.CP_CAT.get("arrived") == "导航" and RA.CP_CAT["grasp_9"] == "抓取"
    assert RA.TASK_ZH["K01"] == "开微波炉"


def test_conclusions_meet_spec_with_many_tasks():
    RA.use_episodes(EPS)
    concl = RA.conclusions(EPS, [{"task": "bmkgen_x_a2_task_99_l0"}] * 5, {}, None)
    assert check_conclusions(concl) == []


def test_door_checkpoints_are_articulation_not_placing():
    """12-16: opening the microwave (checkpoint id "opened") was counted as placing."""
    e = {**_ep("serve_hot_drink", "给客人取热饮", "L0", False, "opened"), "cp_zh": {"opened": "微波炉门打开到 ≥ 60°", "shut": "微波炉门关上", "placed": "纸杯放到台面上"}}
    assert RA.cp_category(e, "opened") == "铰接开合" and RA.cp_category(e, "shut") == "铰接开合"
    assert RA.cp_category(e, "placed") == "放置"


def test_handle_is_a_grasp_target():
    """a task that opens a door and carries an object: closing on the handle is no empty grasp (2026-12-16)"""
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
    from diag_data import task_objs
    b = {"obj": "HotCup", "art": "Microwave", "geo": "x"}
    assert task_objs("serve_hot_drink", b, {"opened": 1, "lifted": 2}) == (["HotCup"], ["HotCup", "Microwave"])
    assert task_objs("open", {"art": "Microwave"}, {"opened": 1}) == ([], ["Microwave"])
    assert task_objs("pick", {"obj": "Cup"}, {"lifted": 2}) == (["Cup"], ["Cup"])


def test_going_back_with_an_open_gripper_is_noticing():
    from diag_data import BACK_RE
    assert BACK_RE.search("lower the open right gripper over the paper cup on the counter")
    assert BACK_RE.search("reposition the open right gripper above and behind the paper cup")
    assert not BACK_RE.search("carry the paper cup to the round table")
    assert not BACK_RE.search("open the gripper")
