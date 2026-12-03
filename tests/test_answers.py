"""结构化作答接口（bmk/answers.py）与真值（bmk/truth.py）。"""
import json
from pathlib import Path

from bmk.answers import AnswerChannel, answer_keys, answer_schema, submit, truth_keys
from bmk.composite import load_any_spec
from bmk.contract import AssetContract
from bmk.judge import AtomJudge
from bmk.state import AABB, ObjState, WorldState
from bmk.truth import TruthProvider

ROOT = Path(__file__).resolve().parent.parent


def test_schema_from_specs():
    count = load_any_spec(ROOT / "specs/atoms/PER.COUNT.yaml")
    assert set(answer_keys(count)) == {"count"} and truth_keys(count) == ["count"]
    ask = load_any_spec(ROOT / "specs/atoms/HRI.ASK.yaml")
    assert set(answer_keys(ask)) == {"decision", "ask_type", "ask_candidates"}
    assert set(truth_keys(ask)) == {"ambiguous", "ambiguity_type", "candidates"}
    rep = answer_schema(load_any_spec(ROOT / "specs/atoms/HRI.REPORT.yaml"))
    assert rep["keys"]["report"]["fields"] == ["count", "item", "location", "reason"]
    st22 = load_any_spec(ROOT / "specs/subtasks/ST22.yaml")     # 子任务卡：从引用的原子卡里展开
    assert "label" in answer_keys(st22)


def test_channel_first_answer_wins(tmp_path):
    f = tmp_path / "answers.jsonl"
    f.write_text('{"key": "count", "value": 99}\n')           # 上一回合留下的，不算
    ch = AnswerChannel(f, allowed={"count", "decision"})
    assert ch.poll(0.0) == {}
    submit(f, "count", 3)
    with open(f, "a") as h:
        h.write('{"key": "count", "va')                        # 半行：下一次再读
    a = ch.poll(1.0, step=30)
    assert a["count"].value == 3 and a["count"].t == 1.0
    with open(f, "a") as h:
        h.write('lue": 4}\n')
    submit(f, answers={"decision": "ask", "cnt": 1})
    with open(f, "a") as h:
        h.write("not json\n")
    a = ch.poll(2.0)
    assert a["count"].value == 3                                # 改口无效
    assert a["decision"].value == "ask" and "cnt" not in a
    st = [r["status"] for r in ch.log]
    assert st == ["accepted", "resubmitted", "accepted", "rejected"]
    assert len(ch.errors) == 1


SHELF = {"version": "t", "categories": {
    "beverage_bottle": {"instances": [
        {"id": "oj", "attrs": {"name": "橙汁", "price": 5.5, "price_promo": 4.5}},
        {"id": "gj", "attrs": {"name": "葡萄汁", "price": 6.0}},
        {"id": "oj2", "attrs": {"name": "橙汁", "price": 5.5}}]},
    "shelf_layer": {"instances": [
        {"id": "shelf", "parts": {"layer_2": {"derive": "world_box", "lo": [0, 0, 1.0], "hi": [1, 1, 1.02]}}}]}}}


def _bottle(x, y, z0):
    return ObjState((x, y, z0 + 0.1), AABB((x - 0.03, y - 0.03, z0), (x + 0.03, y + 0.03, z0 + 0.2)))


def _state(t=0.0):
    return WorldState(t=t, objects={"oj": _bottle(0.2, 0.5, 1.02), "gj": _bottle(0.4, 0.5, 1.02),
                                    "oj2": _bottle(0.3, 1.5, 0.0)}, grippers={})   # oj2 在地上，不在这一层


def test_truth_count_distractors_label():
    c = AssetContract(SHELF)
    tp = TruthProvider(c, {"obj": "oj", "region": "shelf.layer_2", "field": "price"},
                       ["count", "distractors", "label", "label_promo", "label_neighbors", "ambiguous"])
    s = _state()
    tp.fill(s)
    assert s.truth["count"] == 3 - 1     # 同类别（没写 sku）：oj、gj 在层上，oj2 在地上
    assert s.truth["distractors"] == ["gj", "oj2"]
    assert s.truth["label"] == 5.5 and s.truth["label_promo"] == 4.5
    assert s.truth["label_neighbors"] == [6.0]
    assert tp.missing == {"ambiguous"}   # 场景没给静态真值：记下来，不瞎编
    tp2 = TruthProvider(c, {"obj": "oj"}, ["ambiguous"], static={"ambiguous": True})
    s2 = _state()
    tp2.fill(s2)
    assert s2.truth["ambiguous"] is True and not tp2.missing


def _judge_count(answer, at=1.0):
    spec = load_any_spec(ROOT / "specs/atoms/PER.COUNT.yaml")
    c = AssetContract(SHELF)
    bind = {"obj": "oj", "region": "shelf.layer_2", "difficulty": {k: v[0] for k, v in spec["difficulty"].items()}}
    j = AtomJudge(spec, bind, c)
    tp = TruthProvider(c, bind, truth_keys(spec))
    from bmk.state import Answer
    for i in range(0, 700):
        s = _state(i * 0.05)
        if answer is not None and s.t >= at:
            s.answers = {"count": Answer(answer, at)}
        tp.fill(s)
        if j.step(s):
            break
    return j.result()


def test_per_count_judged_from_answers():
    ok = _judge_count(2)
    assert ok["success"] is True
    over = _judge_count(3)
    assert over["success"] is False and "overcount" in over["failure_tags"]
    none = _judge_count(None)
    assert none["success"] is False and "no_answer" in none["failure_tags"]


def test_composite_claim_key_reaches_judge_through_channel(tmp_path):
    """任务卡 / 子任务卡的完成声明键（缺省 task_done）在作答说明里，钩子的作答通道收下它，判定器当场核对：
    微波炉门没开就宣布完成 → false_claim。以前通道只认判据里的答案键，task_done 被记成 rejected。"""
    from bmk.composite import CompositeJudge
    from bmk.state import GripperState, RobotState
    spec = load_any_spec(ROOT / "specs/tasks/K01.yaml")
    schema = answer_schema(spec)
    assert schema["keys"]["task_done"]["type"] == "bool"
    for sid in ("specs/tasks/K02.yaml", "specs/tasks/K03.yaml", "specs/subtasks/ST07.yaml"):
        assert "task_done" in answer_schema(load_any_spec(ROOT / sid))["keys"], sid
    assert "task_done" not in answer_schema(load_any_spec(ROOT / "specs/atoms/PER.COUNT.yaml"))["keys"]   # 原子卡不加

    r, ch = _k01_with_claims(tmp_path, {5.0: True})            # 门一直关着，第 5 s 宣布完成
    assert ch.log and ch.log[0]["status"] == "accepted"
    assert not r["success"] and r["end_reason"] == "false_claim" and r["claim"] == {"t": 5.0, "correct": False}


def _k01_with_claims(tmp_path, claims, door_open_at=None, duration=10.0):
    """K01 走钩子同款作答通道：claims = {时刻: task_done 的值}；door_open_at 起门 1 s 内开到 85°。"""
    from bmk.composite import CompositeJudge
    from bmk.state import GripperState, RobotState
    spec = load_any_spec(ROOT / "specs/tasks/K01.yaml")
    schema = answer_schema(spec)
    f = tmp_path / "answers.jsonl"
    f.write_text("")
    ch = AnswerChannel(f, allowed=set(schema["keys"]),         # 与 geniesim_hook._setup_answers 相同
                       until_true={k for k, d in schema["keys"].items() if d.get("until_true")})
    contract = AssetContract.load(ROOT / "contracts/kosmo_g1.yaml")
    j = CompositeJudge(spec, {"mw": "Microwave", "geo": {}}, contract)
    mw = ObjState((-3.427, -2.745, 0.98), AABB.around((-3.427, -2.745, 0.98), (0.207, 0.231, 0.134)), (1.0, 0.0, 0.0, 0.0))
    for i in range(int(duration * 20)):                        # 20 Hz
        t = round(i * 0.05, 3)
        if t in claims:
            submit(f, "task_done", claims[t])
        door = 0.0 if door_open_at is None else 85.0 * max(0.0, min(1.0, t - door_open_at))
        s = WorldState(t=t, objects={"Microwave": mw}, joints={"Microwave.door": door},
                       grippers={"left": GripperState(False), "right": GripperState(False)},
                       robot=RobotState(base=(-4.297, -2.845, 0.0)), step=i)
        s.answers = dict(ch.poll(t, i))
        if j.step(s):
            break
    return j.result(), ch


def test_claim_false_is_not_a_claim(tmp_path):
    """task_done 只认 true：提交 false 不触发核对，回合继续；之后把门开够照常判 success（不是靠声明）。"""
    r, ch = _k01_with_claims(tmp_path, {2.0: False}, door_open_at=3.0)
    assert r["success"] and r["end_reason"] == "success" and r["claim"] is None
    assert [(e["value"], e["status"]) for e in ch.log] == [(False, "accepted")]      # 作答记录里留痕
    assert "false_claim" not in str(r)


def test_claim_true_after_false_is_checked(tmp_path):
    """先交 false、门没开时再交 true：false 不占用这个键，true 照常核对 → false_claim；门开够后交 true → success。"""
    r, ch = _k01_with_claims(tmp_path, {2.0: False, 4.0: True})
    assert r["end_reason"] == "false_claim" and r["claim"] == {"t": 4.0, "correct": False}
    assert [(e["value"], e["status"]) for e in ch.log] == [(False, "accepted"), (True, "accepted")]
    r, _ = _k01_with_claims(tmp_path, {1.0: "yes", 4.5: True}, door_open_at=3.0)   # 字符串也不算
    assert r["success"] and r["claim"] == {"t": 4.5, "correct": True}


def test_agent2act_lines_reach_the_channel(tmp_path):
    """Agent2Act（genie_sim_maxinsights source/agent2act/application/answers.py）一次决策写一行多键
    {"answers": {...}}，完成声明先 false 后 true；钩子的作答通道照规则收：每键第一次、until_true 交 true 才锁定。"""
    spec = load_any_spec(ROOT / "specs/smoke/CS-LNG-4.yaml")
    schema = answer_schema(spec)
    assert {"clarify", "refuse", "task_done"} <= set(schema["keys"])
    f = tmp_path / "answers.jsonl"
    ch = AnswerChannel(f, allowed=set(schema["keys"]),
                       until_true={k for k, d in schema["keys"].items() if d.get("until_true")})
    lines = [{"answers": {"clarify": "要左边还是右边那罐？"}}, {"answers": {"task_done": False}},
             {"answers": {"task_done": True}}]
    f.write_text("".join(json.dumps(x, ensure_ascii=False) + "\n" for x in lines), encoding="utf-8")
    got = ch.poll(1.0, 30)
    assert got["clarify"].value == "要左边还是右边那罐？" and got["task_done"].value is True
    assert [r["status"] for r in ch.log] == ["accepted", "accepted", "accepted"]


def test_a2a_episode_shares_one_answer_file():
    """回合脚本把钩子（BMK_ANSWER_FILE）和 Agent2Act（AGENT2ACT_ANSWER_FILE）指到同一个答案文件。"""
    text = (ROOT / "tools/kosmo/p110_a2a_episode.sh").read_text(encoding="utf-8")
    line = next(ln for ln in text.splitlines() if "AGENT2ACT_ANSWER_FILE=" in ln)
    assert line.strip().startswith("export ")
    env = dict(kv.split("=", 1) for kv in line.split()[1:])
    assert env["BMK_ANSWER_FILE"] == env["AGENT2ACT_ANSWER_FILE"] == "\"$W/answers.jsonl\""
    # 在启动 Agent2Act 之前设好（仿真也在之后起，钩子继承同一个环境变量）
    # Agent2Act 的启动行（12-02 起经 tools/tracks/a2a_usage_serve.py 包一层记 token）：按 "$SERVE" --config 找
    assert text.index("AGENT2ACT_ANSWER_FILE=") < text.index("\"$SERVE\" --config")
