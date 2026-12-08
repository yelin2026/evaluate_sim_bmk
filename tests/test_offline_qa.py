"""C 轨离线推理题：通用题型（generic）、按判定卡出题（checkpoints）、字幕条遮挡、题库平衡与判分。"""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from bmk.offline_qa import checkpoints as C  # noqa: E402
from bmk.offline_qa import generic  # noqa: E402


class FakeCam:
    K = {"width": 640, "height": 400}

    def project(self, p):
        x, y, z = p
        return (320 + 400 * x, 200 - 400 * (z - 1.0), 1.0)

    def inside(self, uv, margin=4):
        return uv is not None and margin <= uv[0] <= 636 and margin <= uv[1] <= 396


def _obj(pos, half=(0.03, 0.03, 0.03), quat=(1, 0, 0, 0)):
    p = np.asarray(pos, float)
    h = np.asarray(half, float)
    return {"pos": list(p), "aabb": [list(p - h), list(p + h)], "quat": list(quat)}


TALL = (0.03, 0.03, 0.06)      # 竖着的瓶子：高 / 水平最长边 = 2


# ------------------------------------------------------------------ 通用题型（eval-train-loop 移植 + 12-07 修正）
def test_generic_items_labels_and_margins():
    m = {"bindings": {"obj": "Cola", "x1": "Sprite"}}
    st0 = {"objects": {"Cola": _obj([0, 0, 1.0]), "Sprite": _obj([0.2, 0, 1.0], TALL)}}
    held = {"t": 3, "objects": {"Cola": _obj([0, 0, 1.08]), "Sprite": _obj([0.2, 0, 1.0], TALL)},
            "grippers": {"right": {"contacts": ["Cola"]}}, "visible": ["Cola", "Sprite"]}
    its = {(i["type"], i["object"]): i for i in generic.items(held, FakeCam(), m, "abc", st0)}
    assert its[("holding_object", "Cola")]["gt"]["answer"] == "yes"
    assert its[("object_lifted", "Cola")]["gt"]["answer"] == "yes"
    assert ("point_object", "Cola") not in its                          # 拿在手里不问指点
    assert its[("holding_object", "Sprite")]["gt"]["answer"] == "no"
    assert its[("object_upright", "Sprite")]["gt"]["answer"] == "yes"
    box = its[("point_object", "Sprite")]["gt"]["box"]
    assert box[0] < its[("point_object", "Sprite")]["gt"]["center"][0] < box[2]
    mid = dict(held, objects={"Cola": _obj([0, 0, 1.02]), "Sprite": _obj([0.2, 0, 1.0], TALL)})
    assert not [i for i in generic.items(mid, FakeCam(), m, "abc", st0) if i["type"] == "object_lifted" and i["object"] == "Cola"]


def test_generic_upright_only_for_objects_standing_at_start():
    """开局就躺着的可乐（导航 BMK）：“相对开局没倾斜”不等于“立着”，不出 object_upright。"""
    lying = (0.06, 0.03, 0.03)
    m = {"bindings": {"mark": "Cola"}}
    st0 = {"objects": {"Cola": _obj([0, 0, 1.0], lying)}}
    st = {"t": 1, "objects": {"Cola": _obj([0, 0, 1.0], lying)}, "grippers": {}, "visible": ["Cola"]}
    assert not [i for i in generic.items(st, FakeCam(), m, "a", st0) if i["type"] == "object_upright"]


def test_generic_upright_relative_to_rest_pose():
    q_rest = (math.cos(math.pi / 4), math.sin(math.pi / 4), 0, 0)
    assert generic.tilt_deg(q_rest, q_rest) == pytest.approx(0, abs=1e-6)
    q_tip = (math.cos(math.pi / 2), math.sin(math.pi / 2), 0, 0)
    assert generic.tilt_deg(q_rest, q_tip) == pytest.approx(90, abs=1e-4)


def test_generic_skips_ambiguous_names():
    m = {"bindings": {"obj": "doc_same_juice_0"}}
    objs = {"doc_same_juice_0": _obj([0, 0, 1]), "doc_same_juice_1": _obj([0.1, 0, 1])}
    st = {"objects": objs, "grippers": {}, "visible": list(objs)}
    assert generic.items(st, FakeCam(), m, "x", {"objects": objs}) == []


def test_overlay_height_follows_instruction_length():
    one = generic.overlay_top_px("Open the fridge.")
    three = generic.overlay_top_px("A toy box lies on its side in the shopping cart. Take it out and put it back "
                                   "upright on the shelf in front of you.")
    assert 30 < one < 60 and 85 < three <= 400 // 3 + 4 and three > one
    assert generic.overlay_top_px("") == generic.OVERLAY_TOP_PX
    assert generic.hidden_by_overlay(300, three - 1, three) and not generic.hidden_by_overlay(300, three + 1, three)
    assert generic.hidden_by_overlay(600, 390, three)            # 右下角 Episode 标签


def test_generic_skips_object_behind_subtitle_bar():
    m = {"bindings": {"obj": "Cola"}, "instruction": "Go to the checkout counter and stop facing the cola; there are "
         "cartons in the aisle, do not touch them."}
    top = generic.overlay_top_px(m["instruction"])
    z = 1.0 + (200 - (top - 10)) / 400            # 投影 v = top - 10：在字幕条后面
    st = {"t": 1, "objects": {"Cola": _obj([0, 0, z], TALL)}, "grippers": {}, "visible": ["Cola"]}
    assert generic.items(st, FakeCam(), m, "x", {"objects": st["objects"]}) == []


def test_balance_caps_episode_and_majority():
    from bmk.offline_qa.generate import balance
    items = [{"id": f"q{i}", "run": "r", "task": "t", "type": "holding_object", "answer_format": "choice",
              "gt": {"answer": "yes" if i < 3 else "no"}} for i in range(20)]
    out = balance(items, max_per_episode_type=0, ratio=1.0)
    ans = [it["gt"]["answer"] for it in out]
    assert ans.count("yes") == 3 and ans.count("no") == 3
    assert len(balance(items, max_per_episode_type=5, ratio=0)) == 5


def test_score_point_object():
    from bmk.offline_qa.score import judge
    it = {"type": "point_object", "gt": {"box": [10, 10, 30, 30], "center": [20, 20]}}
    assert judge(it, [15, 25])[0] and not judge(it, [35, 20])[0]


# ------------------------------------------------------------------ 判定卡出题：余量
def _res(x):
    return {"$geo.box_lo": [-0.1, -0.1, 0.0], "$geo.box_hi": [0.1, 0.1, 0.2]}.get(x, x)


def test_perturb_thresholds_and_not_flips():
    e = {"joint_ge": {"joint": "Fridge.door", "deg": 60}}
    assert C.perturb(e, True, _res)["joint_ge"]["deg"] == pytest.approx(66)
    assert C.perturb(e, False, _res)["joint_ge"]["deg"] == pytest.approx(54)
    d = {"joint_ge": {"joint": "Nightstand.door", "deg": 0.05}}             # 抽屉：米，余量 1 cm
    assert C.perturb(d, True, _res)["joint_ge"]["deg"] == pytest.approx(0.06)
    le = {"joint_le": {"joint": "Cap.door", "deg": -180}}
    assert C.perturb(le, True, _res)["joint_le"]["deg"] < -180 < C.perturb(le, False, _res)["joint_le"]["deg"]
    n = {"not": {"tilted": {"obj": "B", "min_deg": 10, "absolute": True}}}
    # not 里收紧 / 放宽互换：外层收紧 = 里面放宽（倾斜门限变小，更难“没倾斜”）
    assert C.perturb(n, True, _res)["not"]["tilted"]["min_deg"] == pytest.approx(5)
    box = C.perturb({"in_local_box": {"obj": "a", "frame": "b", "lo": "$geo.box_lo", "hi": "$geo.box_hi"}}, True, _res)
    assert box["in_local_box"]["lo"][0] == pytest.approx(-0.09) and box["in_local_box"]["hi"][2] == pytest.approx(0.19)
    pin = {"coverage_le": {"region": "cloth.pinned", "max_ratio": 0.5}}
    assert C.perturb(pin, True, _res) == pin                                   # 夹着几只手：不加余量
    assert C.perturb({"coverage_le": {"region": "cloth.out", "max_ratio": 0.2}}, True, _res)["coverage_le"]["max_ratio"] \
        == pytest.approx(0.14)
    assert C.perturb({"holding": {"obj": "a"}}, True, _res) == {"holding": {"obj": "a"}}


# ------------------------------------------------------------------ 判定卡出题：文字
NAMES = {"Cola": "cola", "ShoppingCart": "shopping cart", "BlockS": "small red block", "BlockB": "big blue block",
         "@obj": "towel", "@container": "hamper"}


def test_statements_per_category():
    st = C.statement
    assert st({"holding": {"obj": "Cola"}}, NAMES) == "the robot is holding the cola in a gripper"
    assert "inside the shopping cart" in st({"in_local_box": {"obj": "Cola", "frame": "ShoppingCart", "lo": [0] * 3,
                                                              "hi": [1] * 3}}, NAMES)
    assert "stacked on top of the big blue block" in st({"in_local_box": {"obj": "BlockS", "frame": "BlockB", "lo": [0] * 3,
                                                                          "hi": [1] * 3}}, NAMES, "fine_stack")
    assert st({"joint_ge": {"joint": "FridgeB.door", "deg": 60}}, NAMES) == "the fridge door is open at least 60 degrees"
    assert "pulled out at least 10 cm" in st({"joint_ge": {"joint": "Nightstand.door", "deg": 0.1}}, NAMES)
    assert "cap of the bottle has been turned at least 180 degrees clockwise" in \
        st({"joint_le": {"joint": "TwistBottle.door", "deg": -180}}, NAMES)
    assert "lid of the jam jar has been lifted at least 5 cm" in st({"joint_ge": {"joint": "JamJar.j1", "deg": 0.05}}, NAMES)
    assert "80% of the towel is inside the hamper" in st({"coverage_le": {"region": "cloth.out", "max_ratio": 0.2}}, NAMES)
    assert "60% of the liquid has been poured into the hamper" in st({"fluid_ge": {"key": "in_dst", "min": 0.6}}, NAMES)
    assert "standing upright" in st({"not": {"tilted": {"obj": "Cola", "min_deg": 10, "absolute": True}}}, NAMES)


def test_unaskable_checkpoints():
    assert not C.askable({"answered": {"key": "clarify"}})
    assert not C.askable({"all": [{"step_ok": {"id": "x"}}, {"holding": {"obj": "$o"}}]})
    assert not C.askable({"robot_still": {}})                                 # 单帧看不出是否停下
    assert C.askable({"all": [{"holding": {"obj": "$o"}}, {"lifted": {"obj": "$o", "min_cm": 3}}]})


def test_joint_ladders_bins():
    steps = [{"expr": {"joint_ge": {"joint": "Microwave.door", "deg": d}}} for d in (20, 45, 60)]
    steps.append({"expr": {"not": {"released": {"obj": "Microwave"}}}})
    lad = C.joint_ladders(steps)
    assert lad == {("Microwave.door", "joint_ge"): [20.0, 45.0, 60.0]}
    assert C.ladder_labels([20.0, 45.0, 60.0]) == ["0-20", "20-45", "45-60", "60+"]
    assert C.ladder_labels([0.05, 0.1, 0.15]) == ["0-5", "5-10", "10-15", "15+"]
    assert C.ladder_labels([-30.0, -180.0]) == ["0-30", "30-180", "180+"]
    assert "clockwise" in C.ladder_question("TwistBottle.door", [-30.0, -180.0])
    assert "(cm)" in C.ladder_question("Nightstand.door", [0.05, 0.1, 0.15])


# ------------------------------------------------------------------ 判定卡出题：离线重放真值
def _spec():
    return {"id": "T", "version": "0.1.0", "level": "task", "kind": "basic", "t_max": 60.0, "t_hold": 1.0,
            "params": {"obj": {"type": "object_ref"}, "art": {"type": "object_ref"}}, "order": "any",
            "steps": [{"id": "grasp", "expr": {"holding": {"obj": "$obj"}}},
                      {"id": "door_20", "expr": {"joint_ge": {"joint": "$art.door", "deg": 20}}},
                      {"id": "door_60", "expr": {"joint_ge": {"joint": "$art.door", "deg": 60}}}],
            "goal": {"joint_ge": {"joint": "$art.door", "deg": 60}}, "violations": []}


def _state(t, door, held):
    return {"t": t, "objects": {"Cola": _obj([0, 0, 1.0]), "Fridge": _obj([0.3, 0, 1.0], (0.2, 0.2, 0.4))},
            "grippers": {"right": {"closed": held, "contacts": ["Cola"] if held else []}},
            "joints": {"Fridge.door": door}, "robot": {"base": [0, 0, 0], "head_cam": [0, -1, 1.2],
                                                       "head_dir": [0, 1, 0]}, "visible": ["Cola", "Fridge"]}


def test_card_truth_labels_with_margins():
    from bmk.contract import AssetContract
    from bmk.state import state_from_dict
    rows = [_state(round(0.05 * i, 2), door=min(80.0, 1.0 * i), held=i > 40) for i in range(120)]
    contract = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
    tr = C.CardTruth(_spec(), {"obj": "Cola", "art": "Fridge"}, contract, "frg").run([state_from_dict(r) for r in rows])
    assert tr.ok and {it["id"] for it in tr.items} == {"grasp", "door_20", "door_60"}
    assert tr.ladders == {("Fridge.door", "joint_ge"): [20.0, 60.0]}
    # 门 ~10°（t=0.5 ±0.6 s 内 0–22°，越过了 20° 的余量带 → door_20 不出题），远离 60°（no）
    lab = tr.checkpoint_labels(0.5)
    assert lab.get("door_60") == "no" and "door_20" not in lab
    # t=2.0：门 40°（±12°），door_20 yes、door_60 no；夹爪 t>2.0 才合 → 窗口里有翻转，grasp 不出题
    lab = tr.checkpoint_labels(2.0)
    assert lab["door_20"] == "yes" and lab["door_60"] == "no" and "grasp" not in lab
    assert tr.ladder_labels_at(2.0) == {"Fridge.door|joint_ge": "20-60"}
    # t=5.0：门 80°（到顶），已抓住
    lab = tr.checkpoint_labels(5.0)
    assert lab == {"grasp": "yes", "door_20": "yes", "door_60": "yes"}
    assert tr.ladder_labels_at(5.0) == {"Fridge.door|joint_ge": "60+"}
    # 门刚好 60° 附近（t=3.0，54–66° 余量带）不出题
    assert "door_60" not in tr.checkpoint_labels(3.0)


# ------------------------------------------------------------------ 作答：推理强度
def test_run_gemini_effort_sets_thinking_level(monkeypatch):
    import io
    import json as _json
    from bmk.offline_qa import run as R
    seen = {}

    class Resp(io.BytesIO):
        def __enter__(self):
            return self

        def __exit__(self, *a):
            return False

    def fake_urlopen(req, timeout=None):
        seen["body"] = _json.loads(req.data)
        return Resp(_json.dumps({"candidates": [{"content": {"parts": [{"text": '{"answer": "yes"}'}]}}]}).encode())

    monkeypatch.setattr(R.urllib.request, "urlopen", fake_urlopen)
    assert R.call_gemini("http://x", "aW1n", "q", 5, "high") == '{"answer": "yes"}'
    assert seen["body"]["generationConfig"]["thinkingConfig"] == {"thinkingLevel": "HIGH"}
    R.call_gemini("http://x", "aW1n", "q", 5)
    assert "thinkingConfig" not in seen["body"]["generationConfig"]
