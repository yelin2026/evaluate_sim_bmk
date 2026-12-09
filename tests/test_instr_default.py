"""Instruction 层默认测：稳定 / 瞬时拆分（kosmo_metrics.stable_at_end）和语言变体分级（lang_followup / lang_report）。"""
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tools/kosmo"))
sys.path.insert(0, str(ROOT / "tools/kosmo/a2a_report"))
from bmk.kosmo_metrics import stable_at_end  # noqa: E402
import lang_followup as LF  # noqa: E402
import lang_report as LR  # noqa: E402


def test_stable_at_end():
    cps = [{"id": "grasp", "achieved_t": 1.0, "ok_at_end": False, "lost": 0, "recovered": 0},     # 交接给下一步：稳定
           {"id": "lifted", "achieved_t": 2.0, "ok_at_end": False, "lost": 1, "recovered": 0},    # 丢了没恢复：不稳定
           {"id": "placed", "achieved_t": None, "ok_at_end": False, "lost": 0, "recovered": 0}]
    assert stable_at_end(cps) == {"grasp": True, "lifted": False, "placed": None}
    last = [{"id": "done", "achieved_t": 3.0, "ok_at_end": True, "lost": 0, "recovered": 0}]
    assert stable_at_end(last) == {"done": True}
    assert stable_at_end([{"id": "done", "achieved_t": 3.0, "ok_at_end": False, "lost": 0, "recovered": 0}]) == {"done": False}


def _st(objs):
    return {"robot": {"base": [0.0, 0.0, 0.0]},   # 机器人朝 +x，左 = +y
            "objects": {n: {"pos": p, "aabb": [[p[0] - .03, p[1] - .03, p[2] - .05], [p[0] + .03, p[1] + .03, p[2] + .05]]} for n, p in objs.items()}}


def test_spatial_phrase():
    st = _st({"A": [1.0, 0.3, 0.8], "B": [1.0, 0.0, 0.8], "C": [1.0, -0.3, 0.8], "Far": [1.0, 0.0, 1.5]})
    assert LF.small_objects(st) == ["A", "B", "C", "Far"]
    ph, why = LF.spatial_phrase(st, "B", ["A", "B", "C", "Far"])
    assert ph.startswith("the second item from the left") and "3" in why
    assert LF.spatial_phrase(st, "A", ["A", "B", "C"])[0].startswith("the leftmost")
    assert LF.spatial_phrase(_st({"A": [1, 0, .8]}), "A", ["A"])[0] is None


def _ep(root, name, ok, ask_t=None, achieved=(1.0,), held=None):
    hd = root / name / "hook" / "x"
    hd.mkdir(parents=True)
    res = {"result": {"success": ok, "end_reason": "success" if ok else "timeout",
                      "checkpoints": [{"id": f"c{i}", "achieved_t": t} for i, t in enumerate(achieved)]},
           "answers": {"accepted": {"clarify": {"t": ask_t}} if ask_t is not None else {}}}
    (hd / "result.json").write_text(json.dumps(res))
    lines = [json.dumps({"t": 0, "objects": {"Apple": {"pos": [1, 0, .8]}, "Pear": {"pos": [1, .2, .8]}}, "grippers": {}})]
    if held:
        lines += [json.dumps({"t": 0.1 * k, "objects": {}, "grippers": {"right": {"closed": True, "contacts": [held]}}}) for k in range(4)]
    (hd / "states.jsonl").write_text("\n".join(lines))


def test_aggregate_and_render(tmp_path):
    data = tmp_path / "data"; data.mkdir()
    (data / "episodes.jsonl").write_text(json.dumps({"valid": True, "spec": "grs", "layout": "L0", "success": True}))
    run = tmp_path / "run"; run.mkdir()
    _ep(run, "t__LANG_attribute_r0", True, held="Apple")
    _ep(run, "t__LANG_spatial_r0", False, held="Pear")
    _ep(run, "t__LANG_ambiguous_r0", False, ask_t=0.5, achieved=(2.0,))      # 先问后动手：对
    mp = {f"t__LANG_{lv}_r0": {"spec": "grs", "task": "t", "layout": "L0", "level": lv, "expected": "ask" if lv == "ambiguous" else "act",
                               "target": "Apple", "instruction": lv, "note": None} for lv in ("attribute", "spatial", "ambiguous")}
    plan = tmp_path / "lang_plan.json"
    plan.write_text(json.dumps({"map": mp, "skipped": {"superlative": {"grs": "没有同类"}}}))
    R = LF.aggregate(data, plan, [str(run)])
    assert R["curve"]["direct"]["n"] == 1 and R["curve"]["attribute"]["k"] == 1 and R["curve"]["ambiguous"]["k"] == 1
    assert R["metrics"]["wrong_object_rate"]["k"] == 1 and R["metrics"]["referring_accuracy"]["k"] == 1
    html = LR.render(data, {"grs": "抓取"})
    assert "语言变体分级" in html and "有歧义应追问" in html and "错物率" in html and "不跑：没有同类" in html


def test_render_without_data(tmp_path):
    assert "本轮没有语言变体的结果" in LR.render(tmp_path, {})
