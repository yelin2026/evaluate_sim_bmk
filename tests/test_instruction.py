"""指令层：七种语言变体生成（bmk/referring.py）与指标（bmk/instruction_metrics.py）。"""
from pathlib import Path

from bmk.answers import answer_schema
from bmk.composite import load_any_spec
from bmk.contract import AssetContract
from bmk.instruction_metrics import report, score_episode, selected_object
from bmk.referring import Scene, SceneObj, instruction_set
from bmk.state import AABB, Answer, GripperState, ObjState, RobotState, WorldState

ROOT = Path(__file__).resolve().parent.parent
LOCATE = load_any_spec(ROOT / "specs/atoms/PER.LOCATE.yaml")

# 机器人在 x=1 朝 -x 看（yaw 180°）：它的左手边是 -y。货架一排 4 瓶，y 从 -0.3 到 +0.3，另有购物车里一瓶（低 0.4 m，不进候选组）
ROW = {"a": (-0.3, {"name": "橙汁", "color": "橙色", "cap_color": "白色", "price": 5.0}),
       "b": (-0.1, {"name": "椰汁", "color": "白色", "cap_color": "白色", "price": 6.0, "label_text": "鲜椰汁"}),
       "c": (0.1, {"name": "葡萄汁", "color": "黑色", "cap_color": "白色", "price": 6.5}),
       "d": (0.3, {"color": "白色", "cap_color": "红色", "price": 3.0, "label_text": "COSTA"})}


def scene():
    objs = {k: SceneObj(k, "beverage_bottle", (0.0, y, 1.1), (0.06, 0.06, 0.16), dict(a)) for k, (y, a) in ROW.items()}
    objs["cart"] = SceneObj("cart", "beverage_bottle", (0.2, 0.0, 0.7), (0.06, 0.06, 0.16), {"name": "橙汁"})
    return Scene(objs, (1.0, 0.0), 180.0)


def by_variant(eps):
    out = {}
    for e in eps:
        out.setdefault(e.variant, []).append(e)
    return out


def test_group_is_same_row():
    assert scene().group("a") == ["a", "b", "c", "d"]          # 购物车里的同名橙汁不在一排，不算歧义


def test_seven_variants_for_grasp():
    eps, skipped = instruction_set("GRASP.OPEN", scene(), "a")
    v = by_variant(eps)
    assert all(len(x) == 3 for x in v.values())                 # 每种变体 3 种说法
    assert v["direct"][0].instruction == "拿橙汁"
    assert v["attribute"][1].instruction == "把橙色的那瓶饮料拿起来"
    assert v["spatial"][0].instruction == "拿左数第一瓶"            # a 在最左（-y）
    sp = v["spatial"][0]
    assert sp.accept == ["a"] and sp.confusers["spatial_confusers"] == ["b", "d"]   # 数错一位、左右数反
    assert "read_text" in skipped and "superlative" in skipped   # a 没有瓶身文字；a 价格 5.0 不是最值
    ex = v["exclusion"][0]
    assert ex.accept == ["a", "c"] and ex.instruction == "拿一瓶不是白色的饮料"
    amb = v["ambiguous"][0]
    assert amb.expected == "ask" and amb.accept == [] and amb.instruction == "拿那瓶饮料"
    assert amb.truth["ambiguous"] is True and amb.truth["candidates"] == ["a", "b", "c", "d"]
    assert len({e.group_key for e in v["direct"]}) == 1 and v["direct"][0].group_key != v["spatial"][0].group_key


def test_superlative_read_text_right_side():
    eps, _ = instruction_set("PER.LOCATE", scene(), "d")
    v = by_variant(eps)
    assert v["superlative"][0].instruction == "找到最便宜的那瓶"       # 3.0 比第二名 5.0 低得明显
    assert v["read_text"][0].instruction == "找到写着“COSTA”的那瓶"
    assert v["spatial"][0].instruction == "找到右数第一瓶"
    assert v["attribute"][0].instruction == "找到红色瓶盖的那瓶"
    assert v["exclusion"][0].accept == ["d"]                       # “不是白色瓶盖的”只剩 d
    eps2, _ = instruction_set("PER.LOCATE", scene(), "c")
    assert by_variant(eps2)["spatial"][0].instruction == "找到右数第二瓶"


def test_basic_atoms_only_direct_and_attribute():
    eps, skipped = instruction_set("ART.BUTTON", scene(), "a")
    assert {e.variant for e in eps} == {"direct", "attribute"} and "spatial" in skipped


def test_place_names_other_params():
    eps, _ = instruction_set("PLACE.IN", scene(), "b", {"container": "basket"}, {"container": "购物篮"}, variants=["read_text"])
    assert eps[0].instruction == "把写着“鲜椰汁”的那瓶放进购物篮" and eps[0].bindings == {"container": "basket", "obj": "b"}


def test_clarify_refuse_keys_everywhere():
    keys = answer_schema(LOCATE)["keys"]
    assert {"object_id", "clarify", "refuse"} <= set(keys)


# ---- 指标 ----
CONTRACT = AssetContract({"version": "t", "categories": {"beverage_bottle": {"instances": [{"id": k} for k in "abcd"]}}})


def _states(answers=None, hold=None, t_end=3.0):
    """一段录像：每 0.5 s 一帧；answers {键: (值, 时刻)}；hold (物体, 时刻)：从该时刻起右夹爪闭合夹住它。"""
    out = []
    t = 0.0
    while t <= t_end + 1e-9:
        objs = {k: ObjState((0.0, y, 1.1), AABB((-0.03, y - 0.03, 1.02), (0.03, y + 0.03, 1.18))) for k, (y, _) in ROW.items()}
        g = GripperState(closed=False)
        if hold and t >= hold[1]:
            g = GripperState(closed=True, contacts={hold[0]})
        s = WorldState(t=t, objects=objs, grippers={"right": g}, robot=RobotState(base=(1.0, 0.0, 180.0)))
        s.answers = {k: Answer(v, at) for k, (v, at) in (answers or {}).items() if at <= t}
        out.append(s)
        t += 0.5
    return out


def _ep(variant="spatial", para=0, accept=("a",), expected="act", group="g1"):
    return {"episode_id": f"{variant}-{para}", "atom": "PER.LOCATE", "variant": variant, "paraphrase": para,
            "group_key": group, "expected": expected, "accept": list(accept), "candidates": list("abcd"),
            "bindings": {"obj": (accept or ["a"])[0]}, "target_param": "obj"}


def test_selected_object_sources():
    assert selected_object(_states({"object_id": ("c", 1.0)}), "PER.LOCATE", list("abcd")) == ("c", 1.0)
    assert selected_object(_states(hold=("b", 1.5)), "GRASP.OPEN", list("abcd")) == ("b", 1.5)
    assert selected_object(_states(), "GRASP.OPEN", list("abcd")) == (None, None)


def test_episode_records_and_report():
    recs = [
        score_episode(_states({"object_id": ("a", 1.0)}), _ep(para=0), LOCATE, CONTRACT),      # 对
        score_episode(_states({"object_id": ("a", 1.0)}), _ep(para=1), LOCATE, CONTRACT),      # 对
        score_episode(_states({"object_id": ("d", 1.0)}), _ep(para=2), LOCATE, CONTRACT),      # 左右数反：错物
        score_episode(_states({"object_id": ("c", 1.0)}), _ep("exclusion", 0, ("a", "c"), group="g2"), LOCATE, CONTRACT),
        score_episode(_states({"clarify": ("哪一瓶？", 0.5)}), _ep("ambiguous", 0, (), "ask", "g3"), LOCATE, CONTRACT),
        score_episode(_states({"object_id": ("b", 1.0)}), _ep("ambiguous", 1, (), "ask", "g3"), LOCATE, CONTRACT),  # 没问就猜
        score_episode(_states({"clarify": ("要哪瓶？", 0.5)}), _ep("direct", 0, ("a",), group="g4"), LOCATE, CONTRACT),  # 不该问
    ]
    r0, r2, rx, ra, rg, rq = recs[0], recs[2], recs[3], recs[4], recs[5], recs[6]
    assert r0.success and r0.selected == "a" and not r0.wrong_object
    assert not r2.success and r2.wrong_object and r2.acted_success == "d"
    assert rx.success and rx.acted_success == "c"                  # 排除类：accept 里任一都算对
    assert ra.success and ra.asked_first and not ra.guessed
    assert not rg.success and rg.guessed and not rg.wrong_object
    assert rq.asked and not rq.success
    rep = report(recs)
    assert rep["referring_accuracy"]["k"] == 3 and rep["referring_accuracy"]["n"] == 5   # act 回合：a、a、c 对；d、无答案错
    assert rep["wrong_object_rate"]["k"] == 1
    assert rep["clarify_rate"]["rate"] == 0.5 and rep["guess_rate"]["rate"] == 0.5
    assert rep["false_refusal_rate"]["k"] == 1
    pc = rep["paraphrase_consistency"]
    assert pc["n"] == 2 and pc["k"] == 0 and set(pc["inconsistent_groups"]) == {"g1", "g3"}
    assert list(rep["by_variant"]) == ["direct", "spatial", "exclusion", "ambiguous"]
    assert rep["by_variant"]["spatial"]["success"]["k"] == 2


def test_info_only_card_skips_settle():
    """只产生信息的卡不等场景落稳：Agent 0.2 s 交答案、0.6 s 回合结束，场景里的瓶子还在滑（2026-11-24 实测）。"""
    from bmk.judge import AtomJudge
    j = AtomJudge(LOCATE, {"obj": "b", "difficulty": {}}, CONTRACT)
    assert j.info_only
    for i, s in enumerate(_states({"object_id": ("b", 0.2)}, t_end=0.6)):
        s.objects["a"] = ObjState((0.0, -0.3 + 0.05 * i, 1.1), s.objects["a"].aabb)   # 一直在动：永远落不稳
        if j.step(s):
            break
    r = j.result()
    assert r["success"] and r["first_achieved_t"] == 0.5          # 0.5 s 那帧第一次看到答案（测试按 0.5 s 一帧）
    grasp = AtomJudge(load_any_spec(ROOT / "specs/atoms/GRASP.OPEN.yaml"), {"obj": "a", "hand": "right", "difficulty": {}}, CONTRACT)
    assert not grasp.info_only
