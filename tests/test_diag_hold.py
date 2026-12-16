"""滑脱 / 松手的判法、每张卡该拿在手里的物体、报告里 BMK 名自动带链接（12-16）。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))

import bmk_cards as B  # noqa: E402
import diag_data as DD  # noqa: E402


def _raw(lost_at, finger_after, flag_open_at=None, n=80, cover=None):
    """20 Hz：1 s 合爪抓住 Cola；lost_at 丢接触，之后手指读数按 finger_after(dt) 走。"""
    out = []
    for i in range(n):
        t = i * 0.05
        closed = t >= 1 and not (flag_open_at and t >= flag_open_at)
        v = 0.0 if t < 1 else (-0.4 if t < lost_at else finger_after(t - lost_at))
        out.append({"t": t, "grippers": {"right": {"closed": closed, "contacts": ["Cola"] if 1 <= t < lost_at else []}},
                    "joints": {"robot.idx72_gripper_r_outer_joint1": v}, "objects": {"Cola": {"pos": [0, 0, 1]}}, "coverage": cover or {}})
    return out


def _types(raw, sub=("grasp_1", "in_1")):
    return [e["type"] for e in DD.state_series(raw, "x", {"d1": "Cola", "container": "Cart"}, subtasks=dict.fromkeys(sub))["events"]]


def test_slip_when_finger_keeps_closing():
    assert _types(_raw(2.0, lambda dt: -min(0.9, 0.4 + dt))) == ["pick", "slip"]


def test_release_when_finger_opens_before_flag():
    # “合着”标志 1 s 后才变，手指已经在往外张 → 松手
    assert _types(_raw(2.0, lambda dt: -max(0.0, 0.4 - dt), flag_open_at=3.0)) == ["pick", "release"]


def test_objects_per_card():
    assert DD.task_objs("x", {"obj": "Board", "tool": "Driver"}, {"grasp": 1}) == (["Driver"], ["Driver"])
    assert DD.task_objs("x", {"obj": "JamJar"}, {"turned": None}) == ([], ["JamJar"])
    assert DD.task_objs("x", {"art": "Fridge"}, {"touch": None}) == ([], ["Fridge"])
    assert DD.task_objs("x", {"mark": "Cola"}, {"arrived": None}) == ([], [])
    assert DD.task_objs("K02", {"orange": "Orange"}) == (["Orange"], ["Orange"])


def test_cloth_is_not_reported_as_zero():
    assert DD.state_series(_raw(2.0, lambda dt: -0.9, cover={"cloth.n": 8}), "x", {"obj": "Cola"}, subtasks={"grasp": None})["hold"] == "norec"


def test_autolink():
    eps = [{"spec": "a", "layout": "L1", "task": "t_a_l1"}, {"spec": "b", "layout": "L0", "task": "t_b_l0"}]
    f = lambda h: B.autolink(h, eps, {"a": "ART-1 打开冰箱", "b": "打开冰箱下层"}, {"a": "ART-1"})   # noqa: E731
    h = f("<td>ART-1 打开冰箱 L1</td>")
    assert "bmks.html#bk-a" in h and "bmks.html#ep-t_a_l1" in h
    assert f("<a href='x'>ART-1 打开冰箱</a>") == "<a href='x'>ART-1 打开冰箱</a>"
    assert f("<svg><text>ART-1</text></svg>") == "<svg><text>ART-1</text></svg>"
    assert "#bk-" not in f("<p>ART-12</p>")
    assert "#bk-b'" in f("<p>打开冰箱下层</p>")


def test_request_times_from_joint_readings(tmp_path):
    import json
    names = [f"robot.idx{20 + i}_arm_{a}_joint{i}" for a in "lr" for i in range(1, 8)] + ["robot.g_gripper_l_x", "robot.g_gripper_r_x"]
    raw = [{"t": i * 0.05, "joints": {n: round(0.01 * i, 4) for n in names}} for i in range(200)]
    reqs = []
    for k, i in enumerate((0, 60, 150)):
        f = tmp_path / f"{k}.json"
        f.write_text(json.dumps({"params": {"states": {"arm_joint_states": [0.01 * i] * 14, "gripper_states": [0.01 * i] * 2}}}))
        reqs.append((k, f))
    t = DD.request_times(reqs, raw)
    assert [round(t[k], 2) for k in range(3)] == [0.0, 3.0, 7.5]
    assert DD.request_times(reqs, [{"t": 0, "joints": {"robot.other": 0}}]) == {}      # 别的机型：对不上就不给


def test_base_decision_in_skill_waypoints():
    k = DD._action_keys({"waypoints": [{"navigate_to": "counter"}, {"close_gripper": {"arm": "left"}}]})
    assert k & DD.BASE_KEYS and not k <= DD.GRIP_KEYS
    assert DD._action_keys({"candidates": [{"base_move": [0, 0, 1], "grippers": None}]}) == {"base_move"}
