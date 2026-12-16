"""检查点中文名（tools/kosmo/a2a_report/cp_names.py）：按判定式翻译，报告里不再出现 done / in_1 这类英文 id。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
from cp_names import label, labels  # noqa: E402

N = {"obj": "水杯", "container": "碗", "art": "微波炉", "d1": "药瓶", "mark": "可乐"}


def test_basic_predicates():
    assert label({"holding": {"obj": "$obj"}}, N) == "抓住水杯"
    assert label({"all": [{"holding": {"obj": "$obj"}}, {"lifted": {"obj": "$obj", "min_cm": 3}}]}, N) == "抓住并抬起水杯 ≥ 3 cm"
    assert label({"joint_ge": {"joint": "$art.door", "deg": 45}}, N) == "微波炉门打开到 ≥ 45°"
    assert label({"joint_ge": {"joint": "$art.door", "deg": 0.1}}, N) == "微波炉拉出 ≥ 10 cm"
    assert "放进碗" in label({"all": [{"in_local_box": {"obj": "$d1", "frame": "$container"}}, {"released": {"obj": "$d1"}}]}, N)
    assert label({"answered": {"key": "clarify"}}, N) == "主动追问澄清"


def test_labels_from_card():
    spec = {"steps": [{"id": "pouring", "expr": {"fluid_ge": {"key": "in_dst", "min": 0.02}}},
                      {"id": "weird", "expr": {"unknown_pred": {}}}]}
    out = labels(spec, {"obj": "WaterGlass"})
    assert out["pouring"] == "倒进目标的液体 ≥ 2%"
    assert out["weird"] == "unknown_pred"


def test_door_closed_is_not_called_open():
    for e in ({"not": {"joint_ge": {"joint": "$art.door", "deg": 5}}}, {"joint_le": {"joint": "$art.door", "deg": 5}}):
        assert label(e, N) == "微波炉门关到 ≤ 5°"
    assert label({"not": {"joint_le": {"joint": "$art.door", "deg": 3}}}, N) == "微波炉门打开到 ≥ 3°"
    assert label({"not": {"on_polygon": {"obj": "$obj", "region": "r"}}}, N) == "水杯离开台面"


def test_report_shows_the_instruction_the_run_used(tmp_path):
    import json
    from a2a_report_data import run_instruction
    assert run_instruction(tmp_path) is None
    (tmp_path / "agent2act.jsonl").write_text("x\n" + json.dumps({"a": 1}) + "\n" + json.dumps({"episode": ["id", "r1pro", "put it there"]}) + "\n")
    assert run_instruction(tmp_path) == "put it there"


def test_swept_into_a_container():
    names = {"d1": "可乐罐", "d2": "纸团", "pan": "簸箕"}
    assert label({"local_box_count_ge": {"objs": ["$d1"], "frame": "$pan", "n": 1}}, names) == "可乐罐进到簸箕里"
    assert label({"local_box_count_ge": {"objs": ["$d1", "$d2"], "frame": "$pan", "n": 2}}, names) == "可乐罐、纸团进到簸箕里（≥ 2 个）"


def test_card_caption_names_the_round_and_the_note():
    from bmk_cards import _caption
    e = {"layout": "L0", "success": False, "subtasks": {"a": None}, "cp_zh": {"a": "抓住"}, "violations": [], "sim_s": 3.0, "t_max_s": 9.0,
         "failure_tags": [], "end_class": "failed", "task": "x_r2", "spec": "x"}
    h = _caption(e, lambda x: "", None, 2, "转身时碰倒")
    assert "布局 L0 · 第 2 回合" in h and "经过：转身时碰倒" in h
    assert "第" not in _caption(e, lambda x: "", None)
