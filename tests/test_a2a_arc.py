"""tools/tracks/a2a_arc.py: the arc itself, the early stop, and the whole way through Agent2Act (skipped without its source)."""
from __future__ import annotations

import json
import math
import os
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/tracks"))
import a2a_arc as C  # noqa: E402

A2A = next((p for p in (Path(os.environ.get("A2A_DIR", "/nonexistent")),
                        Path(os.environ.get("GENIE_SIM_DIR", Path.home() / "codes/genie_sim")) / "source/agent2act")
            if (p / "src/agent2act").is_dir()), None)
ARC = {"arm": "right", "axis_point": [0.6, 0.2, 1.0], "axis": [0.0, 0.0, 1.0], "angle_rad": -1.2, "hand_angle_rad": -0.4}
START = [0.49, -0.12, 1.03, 0.0, math.sqrt(0.5), 0.0, math.sqrt(0.5)]


def test_circle():
    r = C.radius(START, ARC)
    for f in (0.0, 0.3, 1.0):
        p = C.pose_at(START, ARC, f)
        assert math.dist(p[:2], ARC["axis_point"][:2]) == pytest.approx(r) and p[2] == pytest.approx(START[2])
        assert math.hypot(*p[3:]) == pytest.approx(1.0)
        assert C.turned(START, p, ARC) == pytest.approx(-1.2 * f, abs=1e-9)
    assert 2 * math.acos(abs(sum(a * b for a, b in zip(p[3:], START[3:])))) == pytest.approx(0.4)
    full = {**ARC, "angle_rad": -3.0}
    assert C.turned(START, C.pose_at(START, full, 1.0), full) == pytest.approx(-3.0)
    # a lid: horizontal axis, left-handed sign
    lid = {**ARC, "axis": [0.0, 1.0, 0.0], "angle_rad": -0.7}
    assert C.pose_at(START, lid, 1.0)[1] == pytest.approx(START[1])


def test_profile_is_smooth_and_ends_exactly():
    total, s = C.profile(3.0)
    v = [s(0.01 * i) for i in range(int(total / 0.01) + 2)]
    assert v[0] == 0.0 and v[-1] == 1.0 and all(b >= a for a, b in zip(v, v[1:]))
    assert max(b - a for a, b in zip(v, v[1:])) <= 0.01 / 3.0 + 1e-9


def test_stop_rule():
    r = C.StopRule(closed=True)
    assert [r.check(0.01, 0.8), r.check(0.2, 0.8), r.check(0.01, 0.8), r.check(0.2, 0.8)] == [None] * 4      # single peaks are fine
    assert r.check(0.2, 0.8) == "blocked"
    r = C.StopRule(closed=True)
    assert [r.check(0.0, 0.8), r.check(0.0, 1.0), r.check(0.0, 1.0)] == [None, None, "slipped"]
    r = C.StopRule(closed=True)                # pushing with the closed, empty gripper
    assert [r.check(0.0, 1.0) for _ in range(5)] == [None] * 5
    r = C.StopRule(closed=False)
    assert [r.check(0.0, 1.0) for _ in range(5)] == [None] * 5


CHECK = r'''
import copy, json, sys
import a2a_replan_fix as F, a2a_arc as C, torso as T
F.install(); C.install(); T.install()
import agent2act.adapters.planners.responses as P
from agent2act.bootstrap import ApplicationFactory
from agent2act.configuration import load_config
import r1pro as R
from agent2act.adapters.kinematics.urdf import UrdfKinematics
cdir, kind = sys.argv[1], sys.argv[2]
cf = json.load(open(cdir + "/r1pro_gripper_gemini_argon.json"))
cf["embodiment"]["path"] = cdir + "/r1pro_gripper_embodiment.json"; cf["motion_backend"]["path"] = cdir + "/r1pro_gripper.urdf"
cf["planner"].update(use_depth=False, enable_raw_depth_query=False); cf["execution"]["need_depth"] = False
open("cfg.json", "w").write(json.dumps(cf))
PLAN, SEEN = [], []
def post(self, body):
    SEEN.append(json.dumps(body))
    d = {"mode": "motion", "instruction": "i", "reason": "r", "success_condition": "s", "status": "continue",
         "motion": {"frame": "base_link", "candidates": PLAN}}
    return {"candidates": [{"finishReason": "STOP", "content": {"role": "model", "parts": [{"text": json.dumps(d)}]}}]}
P.ResponsesPlanner._post = post
fk = UrdfKinematics(R.robot_spec("r1pro_gripper", 1 / 30), {"path": cdir + "/r1pro_gripper.urdf", "frame": "base_link",
                    "left_link": "left_ee_link", "right_link": "right_ee_link"})
torso = T.posture(0.1, 0.4) + [0.0]
def req(arms, **st):
    p = fk.poses(arms, torso)
    return {"method": "infer", "params": {"timestamps": {"head": 1, "states": 1}, "images": {}, "prompt": "open", "robot_type": "r1pro_gripper",
            "ee_type": "r1pro_gripper", "task_name": "t", "episode_idx": 0, "episode_done": False,
            "states": {"head_joint_states": [], "arm_joint_states": arms, "waist_joint_states": torso, "gripper_states": [0.0, 0.8],
                       "end_pose": {"base_link": {s + "_arm": {"position": p[s][:3], "orientation": p[s][3:]} for s in ("left", "right")}}, **st}}}
home = [0.0] * 7 + [-0.55, -0.59, -0.25, -1.0, -0.6, -0.35, 0.18]
start = fk.poses(home, torso)["right"]
arc = {"arm": "right", "axis_point": [start[0] + 0.15, start[1] + 0.2, 1.0], "axis": [0, 0, 2.0], "angle_rad": -0.5, "hand_angle_rad": 0.0}
s = ApplicationFactory(load_config("cfg.json")).create_session()
def ask(r, *cands):
    PLAN[:] = list(cands) * (5 // len(cands)); out = s.handle(r)
    assert "result" in out, out
    return out["result"]
a = ask(req(home), {"arc": arc, "grippers": [0.0, 1.0], "torso": None})
m, rows = a["agent2act"], a["right_arm"]["values"]
out = {"compiler": m["compiler"], "issued": m["issued_steps"], "generated": m["generated_steps"], "issued_rad": m["arc"]["issued_rad"],
       "left_still": all(r == a["left_arm"]["values"][0] for r in a["left_arm"]["values"]),
       "turn": C.turned(start, fk.poses(home[:7] + rows[-1], torso)["right"], m["arc"]),
       "off": max(abs(C.radius(fk.poses(home[:7] + r, torso)["right"], m["arc"]) - m["arc"]["radius_m"]) for r in rows),
       "step": max(abs(x - y) for r, q in zip(rows, rows[1:]) for x, y in zip(r, q)), "prompt": "ARC MOTION" in SEEN[-1]}
free = {k: v for k, v in arc.items() if k != "hand_angle_rad"}
for k, w in (("auto", {}), ("rigid", {"hand_angle_rad": -1.4}), ("still", {"hand_angle_rad": 0.0})):
    c = ask(req(home), {"arc": {**free, "angle_rad": -1.4, **w}})["agent2act"]["arc"]; out[k] = [c["issued_rad"], c["hand_angle_rad"]]
c = ask(req(home), {"arc": {**free, "angle_rad": -0.15}})["agent2act"]["arc"]; out["short"] = [c["issued_rad"], c["hand_angle_rad"]]
ask(req(home), {"arc": arc})
half = rows[len(rows) // 2]
b = ask(req(home[:7] + half, arc_stopped=[1]), {"right_pose": start})
out["seen"] = C.turned(start, fk.poses(home[:7] + half, torso)["right"], m["arc"])
def states(body):
    i = body.rfind("arc_result"); return body[i:i + 120].replace("\\", "").replace(" ", "")
out["result"] = states(SEEN[-1]); out["plain"] = b["agent2act"]["compiler"]
ask(req(home), {"right_pose": start}); out["after"] = states(SEEN[-1])
for k, bad in {"two fields": {"arc": arc, "right_pose": start}, "zero axis": {"arc": {**arc, "axis": [0, 0, 0]}},
               "far": {"arc": {**arc, "axis_point": [3.0, 0, 1]}}, "unreachable": {"arc": {**arc, "axis_point": [start[0], start[1] - 1.4, 1.0], "angle_rad": -2.5}}}.items():
    try:
        r = ask(req(home), bad); out[k] = r["agent2act"].get("compiler", "")
    except (AssertionError, Exception) as e:
        out[k] = str(e)[-600:]
print("OUT" + json.dumps(out))
'''


@pytest.mark.skipif(A2A is None, reason="Agent2Act source not found (A2A_DIR / GENIE_SIM_DIR)")
def test_through_agent2act(tmp_path):
    robot = ROOT / "tools/r1pro/a2a/robots/r1pro_gripper"
    env = {k: v for k, v in os.environ.items() if not k.startswith("A2A_")}
    env["A2A_ARC"] = "1"
    env["PYTHONPATH"] = os.pathsep.join(map(str, (A2A / "src", ROOT / "tools/tracks", ROOT / "tools/r1pro/a2a")))
    r = subprocess.run([sys.executable, "-c", CHECK, str(robot), "x"], cwd=tmp_path, env=env, capture_output=True, text=True, timeout=170)
    assert "OUT" in r.stdout, r.stderr[-3000:]
    o = json.loads(r.stdout.split("OUT", 1)[1])
    assert o["compiler"] == C.COMPILER and o["issued"] == o["generated"] > 45          # not cut at execute_steps
    assert o["turn"] == pytest.approx(o["issued_rad"], abs=0.03) and o["left_still"] and o["prompt"]
    assert o["off"] < 0.012 and o["step"] < 0.05                                       # on the circle (IK accepts 1 cm), no jumps
    assert o["plain"] == "urdf_joint"
    assert abs(o["auto"][0]) >= max(abs(o["rigid"][0]), abs(o["still"][0])) - 0.03 and abs(o["rigid"][0]) < abs(o["auto"][0])
    assert o["short"] == [-0.15, -0.15]                                                # nothing in the way: the hand turns with the door
    assert '[-0.5,%s]' % round(o["seen"], 3) in o["result"] and "arc_stop" in o["result"] and "[1]" in o["result"]
    assert "[-0.5," not in o["after"]                                                  # only right after the arc
    assert "only grippers" in o["two fields"] and "must not be zero" in o["zero axis"] and "at most" in o["far"]
    assert o["unreachable"] != C.COMPILER


def test_only_robots_whose_bridge_stops_early_turn_it_on(monkeypatch):
    monkeypatch.delenv("A2A_ARC", raising=False)
    assert not C.enabled()
    for f in ("tools/r1pro/a2a/episode.sh", "tools/g1/a2a/episode.sh", "tools/kosmo/p110_a2a_episode.sh", "tools/agent_bench.sh"):
        assert ("A2A_ARC=${A2A_ARC:-1}" in (ROOT / f).read_text()) == ("r1pro" in f), f
    assert "ARC.StopRule" in (ROOT / "tools/r1pro/a2a/bridge.py").read_text()
