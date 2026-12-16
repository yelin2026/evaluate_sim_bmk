"""tools/tracks/a2a_replan_fix.py on the real Agent2Act source (skipped where it is not checked out)."""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
A2A = next((p for p in (Path(os.environ.get("A2A_DIR", "/nonexistent")),
                        Path(os.environ.get("GENIE_SIM_DIR", Path.home() / "codes/genie_sim")) / "source/agent2act")
            if (p / "src/agent2act").is_dir()), None)
pytestmark = pytest.mark.skipif(A2A is None, reason="Agent2Act source not found (A2A_DIR / GENIE_SIM_DIR)")

CHECK = r'''
import json, threading, types, sys
import a2a_replan_fix as F
fixed = F.install()
from agent2act.adapters.kinematics import numerical as N
from agent2act.adapters.planners import anthropic as A, embodied as E, gemini as G
from agent2act.domain.models import ContractError
out = {"installed": fixed}

# 1. a solution exactly on a joint limit survives the interpolation a + (b - a) * 1.0
ik = object.__new__(N.NumericalIK)
ik.bounds, ik.indices = [[-2.0444, 0.3]], {"right": [0], "left": []}
ik.fk = types.SimpleNamespace(poses=lambda q, body: {"right": [0, 0, 0, 0, 0, 0, 1.0]})
q, _, _ = ik._search([0, 0, 0, 0, 0, 0, 1.0], [-2.0444], [], "right")
out["inside"] = all(-2.0444 <= a + (q[0] - a) * 1.0 <= 0.3 for a in (-1.7 + 0.0137 * i for i in range(100)))
out["moved"] = abs(q[0] + 2.0444)

# 2. rounds, not calls: (2 calls) then (1 call) then the decision
def planner(cls, answers):
    p = object.__new__(cls)
    p._closed, p.reasoning_summary, p._call_context, p.max_output_tokens = threading.Event(), None, {}, 100
    p._geometry_tools = lambda: [{"name": "read_depth_pixels"}]
    p.asked, p.bodies = [], []
    p._execute_geometry_call = lambda call, obs: p.asked.append(call["name"]) or {"depth": 1}
    def post(body):
        p.bodies.append(json.loads(json.dumps(body)))
        return answers.pop(0)
    p.post = post
    return p
def gem(n): return {"candidates": [{"finishReason": "STOP", "content": {"role": "model", "parts":
    [{"functionCall": {"name": "read_depth_pixels", "args": {}}} for _ in range(n)] or [{"text": "{}"}]}}]}
def ant(n): return {"type": "message", "stop_reason": "tool_use" if n else "end_turn", "content":
    [{"type": "tool_use", "id": f"t{len(str(n))}{i}", "name": "read_depth_pixels", "input": {}} for i in range(n)] or [{"type": "text", "text": "{}"}]}
def oai(n): return {"status": "completed", "output":
    [{"type": "function_call", "name": "read_depth_pixels", "call_id": f"c{i}", "arguments": "{}"} for i in range(n)] or [{"type": "message"}]}
for name, cls, ans, body in (("gemini", G.GeminiPlanner, gem, {"contents": []}), ("anthropic", A.AnthropicPlanner, ant, {"messages": []}),
                             ("openai", E.EmbodiedPlanner, oai, {"input": []})):
    for plan in ((2, 1, 0), (1, 1, 0), (0,), (1, 1, 1)):
        p = planner(cls, [ans(n) for n in plan])
        try:
            p._tool_decision_response(json.loads(json.dumps(body)), None); res = "decision"
        except ContractError as e:
            res = str(e)
        last = p.bodies[-1]
        closed = last.get("toolConfig", {}).get("functionCallingConfig", {}).get("mode") == "NONE" or last.get("tool_choice") in ("none", {"type": "none"})
        replies = json.dumps(last).count('"functionResponse"') + json.dumps(last).count('"tool_result"') + json.dumps(last).count('"function_call_output"')
        out[f"{name}{plan}"] = [res, len(p.asked), closed, replies]
out["prompt"] = F.ROUND_FACT in E.RAW_DEPTH_INSTRUCTIONS
print("OUT" + json.dumps(out))
'''


def run(**env):
    e = {**os.environ, "PYTHONPATH": f"{A2A}/src:{ROOT}/tools/tracks", **env}
    r = subprocess.run([sys.executable, "-c", CHECK], cwd=A2A, env=e, capture_output=True, text=True, timeout=120)
    assert r.returncode == 0, r.stderr[-2000:]
    return json.loads(r.stdout.split("OUT", 1)[1])


def test_fix():
    o = run()
    assert o["installed"] and o["inside"] and 0 < o["moved"] < 1e-8 and o["prompt"]
    for name in ("gemini", "anthropic", "openai"):
        assert o[f"{name}(2, 1, 0)"] == ["decision", 3, True, 3]          # used to be thrown away as a whole
        assert o[f"{name}(1, 1, 0)"] == ["decision", 2, True, 2]
        assert o[f"{name}(0,)"] == ["decision", 0, False, 0]
        assert o[f"{name}(1, 1, 1)"][0] == "geometry tool budget exceeded"  # a third round is still refused


def test_switch_off_restores_old_behaviour():
    o = run(A2A_REPLAN_FIX="0")
    assert not o["installed"] and not o["prompt"] and o["moved"] == 0
    assert o["gemini(2, 1, 0)"][0] == "geometry tool budget exceeded"


SCRIPTS = ["tools/r1pro/a2a/episode.sh", "tools/g1/a2a/episode.sh", "tools/kosmo/p110_a2a_episode.sh", "tools/agent_bench.sh"]


def test_every_model_launch_goes_through_the_fix():
    for f in SCRIPTS:
        text = (ROOT / f).read_text()
        assert "a2a_replan_fix.py" in text, f


@pytest.mark.parametrize("form", ["script", "module", "nested"])
def test_launcher(tmp_path, form):
    """run as the scripts run it: before a serve script, before -m module, inside a2a_usage_serve.py"""
    (tmp_path / "serve_x.py").write_text("""
import sys
from agent2act.adapters.planners.anthropic import AnthropicPlanner
from agent2act.adapters.planners.embodied import EmbodiedPlanner
from agent2act.adapters.planners.gemini import GeminiPlanner
import agent2act.adapters.kinematics.numerical as N
for c in (GeminiPlanner, AnthropicPlanner, EmbodiedPlanner):
    p = c(model="m", endpoint="http://127.0.0.1:1/v1", diagnostic_mode=True)
    print("DIAG", p.diagnostic_mode, "DIAGNOSTIC OUTPUT" in str(p._request_body([{"type": "input_text", "text": "x"}])))
print("SEARCH", N.NumericalIK._search.__name__, "ARGS", sys.argv[1:])
""")
    fix = str(ROOT / "tools/tracks/a2a_replan_fix.py")
    cmd = {"script": [fix, str(tmp_path / "serve_x.py")], "module": [fix, "-m", "serve_x"],
           "nested": [str(ROOT / "tools/tracks/a2a_usage_serve.py"), fix, str(tmp_path / "serve_x.py")]}[form]
    if not Path(cmd[0]).exists():
        pytest.skip("g2_agent submodule not checked out")

    def go(**env):
        e = {k: v for k, v in os.environ.items() if not k.startswith("A2A_")}
        e["PYTHONPATH"] = str(tmp_path)
        r = subprocess.run([sys.executable, *cmd, "--port", "1"], cwd=A2A, env={**e, **env}, capture_output=True, text=True, timeout=120)
        assert r.returncode == 0, r.stderr[-2000:]
        return r.stdout

    out = go()
    assert "SEARCH inset ARGS ['--port', '1']" in out and out.count("DIAG False False") == 3
    assert "SEARCH _search" in go(A2A_REPLAN_FIX="0")
    assert go(A2A_DIAGNOSTICS="1").count("DIAG True True") == 3
