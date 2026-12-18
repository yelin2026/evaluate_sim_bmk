"""同组自动对比（auto_peers.py）：分组键、每个被测方只取最新一批、人写的 peers.json 不覆盖、调试批次不进组。"""
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
import auto_peers as A  # noqa: E402


def mk(root, name, dut, end, tasks=("a", "b"), track="A", agent="c1", eff="high", debug=None):
    d = root / name
    d.mkdir()
    (d / "headline.json").write_text(json.dumps({"dut": dut + " + Agent2Act", "tasks": {t: [1, 5] for t in tasks},
                                                 "layers": {"time": {"efforts": {eff: 10}}}}))
    (d / "run_meta.json").write_text(json.dumps({"end_epoch": end, "configs": {name: {"robot": "g2m", "track": track, "policy": "a2a",
                                                 "genie_sim_commit": "x", "g2_agent_commit": agent, **({"debug": debug} if debug else {})}}}))
    return d


def test_group_and_latest(tmp_path):
    a1 = mk(tmp_path, "gem_old", "Gemini 4", 100)
    a2 = mk(tmp_path, "gem_new", "Gemini 4", 200)
    b = mk(tmp_path, "gpt", "GPT-6", 150)
    mk(tmp_path, "other_tasks", "Claude", 160, tasks=("a",))          # Task 集合不同
    mk(tmp_path, "other_skill", "Claude", 170, agent="c2")            # 技能版本不同
    mk(tmp_path, "dbg", "Claude", 180, debug="1")                     # 调试批次
    g = A.group_of(a2, tmp_path)
    assert [x["label"] for x in g] == ["GPT-6 high", "Gemini 4 high"] and [Path(x["dir"]).name for x in g] == ["gpt", "gem_new"]
    assert A.group_of(a1, tmp_path) == []                             # 旧批次不是最新：不动
    assert A.group_of(b, tmp_path)[1]["dir"] == str(a2.resolve())
    ch = A.write_peers(g)
    assert len(ch) == 2 and json.load(open(b / "peers.json"))["self"] == "GPT-6 high" and A.write_peers(g) == []   # 再写一遍没变化


def test_manual_peers_kept(tmp_path):
    a = mk(tmp_path, "x", "M1", 1)
    b = mk(tmp_path, "y", "M2", 2)
    (a / "peers.json").write_text(json.dumps({"group": "人定的", "members": []}))
    ch = A.write_peers(A.group_of(b, tmp_path))
    assert ch == [str(b.resolve())] and json.load(open(a / "peers.json"))["group"] == "人定的"


def test_alone(tmp_path):
    assert A.group_of(mk(tmp_path, "solo", "M", 1), tmp_path) == []
    (tmp_path / "solo2").mkdir()
    assert A.info(tmp_path / "solo2") is None


def test_label_uses_main_effort(tmp_path):
    d = mk(tmp_path, "mix", "M", 1)
    h = json.load(open(d / "headline.json")); h["layers"]["time"]["efforts"] = {"low": 1140, "high": 8}
    (d / "headline.json").write_text(json.dumps(h))
    assert A.info(d)["label"] == "M low"
