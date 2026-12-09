"""G1 并进统一流程（12-09）：跟进规划认 G1、C 轨认 G1 回合、封面按 G1 写、回合脚本按清单条目给参数。"""
import importlib.util
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))
import test_diag_followup as TD  # noqa: E402

F = TD.F


def _g1(code):
    man = json.loads((code / "man.json").read_text())
    for m in man:
        m["platform"] = "g1_dex1"
        m["base"] = "floating"
    man[0]["stances"] = {"pick": [4.0, 5.0, 0.0]}
    (code / "man.json").write_text(json.dumps(man))


def test_plan_g1_skips_isolation_and_skill_gt(tmp_path):
    code, chain = TD._setup(tmp_path)
    _g1(code)
    P = F.plan(chain, code, "man.json", tmp_path / "fu", layouts=2, iso_reps=2)
    iso = P["isolation"]
    assert iso["episodes"] == 0 and all("G1 回合不存档" in v for v in iso["skipped"].values())
    assert set(iso["skipped"]) == {"apple", "pour"}
    for g in ("gt_nav", "gt_reach"):
        assert all("SKILL_GT" in v for v in P["groups"][g]["skipped"].values()) and not P["groups"][g]["tasks"]
    # 站位取清单 stances（G1 清单没有 goal_stance）：apple_l0 的开局离站位 1 m，D3 能排上
    assert P["stances"]["bmkgen_p_apple_l0"]["source"] == "stances.pick"
    assert "bmkgen_p_apple_l0" in P["groups"]["sweep:0.5"]["tasks"]


def test_robot_detect_in_batch_snippet(tmp_path):
    """p110_a2a_batch.sh 的本体检测：清单 platform g1_* 或任务名 g1a2a_* → g1。"""
    src = (ROOT / "tools/kosmo/p110_a2a_batch.sh").read_text(encoding="utf-8")
    py = src.split('ROBOT=$("$HOST_PY" -c "', 1)[1].split('" "$CODE_HOST"', 1)[0]
    for man, want in (([{"task": "bmkgen_g1_x_l0", "platform": "g1_dex1"}], "g1"), ([{"task": "g1a2a_open_microwave_l0"}], "g1"),
                      ([{"task": "bmkgen_x_l0", "platform": "g2_crsb_90d"}], "g2")):
        (tmp_path / "m.json").write_text(json.dumps(man))
        out = subprocess.run([sys.executable, "-c", py, str(tmp_path), "m.json"], capture_output=True, text=True).stdout.strip()
        assert out == want


def test_ctrack_g1_episode(tmp_path):
    from bmk.offline_qa import generate as G
    ep = tmp_path / "bmkgen_g1_x_l0"
    ep.mkdir()
    (ep / "episode.json").write_text(json.dumps({"robot": "g1_dex1_floating"}))
    assert G.is_g1_episode(ep) and not G.is_g1_episode(tmp_path)
    K = G.g1_head_intrinsics()
    assert (K["width"], K["height"]) == (640, 480) and K["fx"] > 300


def test_meta_dynamic_g1_cover(tmp_path):
    sys.path.insert(0, str(ROOT / "tools/kosmo/a2a_report"))
    import meta_dynamic as MD
    e = {"valid": True, "platform": "g1_dex1", "project": "g1_nav__nav_turn", "spec": "nav_turn", "task_name_zh": "转弯",
         "planner": {"model": "gemini-4-argon"}}
    (tmp_path / "episodes.jsonl").write_text(json.dumps(e) + "\n")
    (tmp_path / "summary.json").write_text("{}")
    ov = MD.overrides(str(tmp_path))
    assert "Agent2FootAct" in ov["COVER"]["被测方"] and "GEAR-SONIC" in ov["COVER"]["运控"]
    assert "G1" in ov["EYEBROW"] and ov["ROBOT_SHORT"] == "G1"
    assert any("G1 运行器" in c[0] for c in ov["CHAIN"])


def test_batch_episode_entry(tmp_path):
    """batch_episode.sh 的清单解析：场景、时限、D3 插值开局、茶水间条目。"""
    src = (ROOT / "tools/g1/a2a/batch_episode.sh").read_text(encoding="utf-8")
    py = src.split("<<'PY'\n", 1)[1].split("\nPY\n", 1)[0]
    man = [{"task": "bmkgen_g1_nav_nav_turn_l0", "scene_usd": "bmkgen_out/x.usda", "contract": "c.yaml", "t_max_steps": 2500,
            "control_hz": 25.0, "base": "floating", "robot": [0.0, 0.0, 0.0], "stances": {"goal": [2.0, 0.0, 90.0]}},
           {"task": "g1a2a_open_microwave_l1", "kosmo_task": "open_microwave", "layout": "L1", "spec": "specs/tasks/K01.yaml"}]
    (tmp_path / "m.json").write_text(json.dumps(man))
    env = dict(os.environ, ALPHA="0.5")
    out = subprocess.run([sys.executable, "-c", py, str(tmp_path), "bmkgen_g1_nav_nav_turn_l0", "m.json"],
                         capture_output=True, text=True, env=env).stdout
    assert "G1_MAX_S=100" in out and "G1_START=1.0000,0.0000,45.00" in out and "/geniesim_assets/bmkgen_out/x.usda" in out
    out = subprocess.run([sys.executable, "-c", py, str(tmp_path), "g1a2a_open_microwave_l1", "m.json"],
                         capture_output=True, text=True, env=dict(os.environ, ALPHA="")).stdout
    assert "G1_KTASK=open_microwave" in out and "G1_LEVEL=L1" in out and "G1_BASE=fixed" in out and "G1_MAX_S=90" in out


def test_ctrack_empty_reason(tmp_path):
    """C 轨一道题都没出成（G1 头部相机看不到目标）：ctrack.json 只记原因，C 轨页显示原因，摘要不引用。"""
    env = dict(os.environ, CTRACK_WHY="头部录像里看不到目标物")
    subprocess.run([sys.executable, str(ROOT / "tools/kosmo/ctrack_summary.py"), str(tmp_path / "bank"), "", str(tmp_path)],
                   check=True, env=env)
    C = json.loads((tmp_path / "ctrack.json").read_text())
    assert C["all"]["n"] == 0 and C["why"] == "头部录像里看不到目标物"
    sys.path.insert(0, str(ROOT / "tools/kosmo/a2a_report"))
    import ctrack_report as CR
    assert "本轮 C 轨没有题：头部录像里看不到目标物" in CR.render(tmp_path, {}, {}, []) and CR.summary(C) is None


def test_d3_start_avoids_furniture(tmp_path):
    """D3 插值开局落进家具时，沿连线挪到最近的空地。"""
    src = (ROOT / "tools/g1/a2a/batch_episode.sh").read_text(encoding="utf-8")
    py = src.split("<<'PY'\n", 1)[1].split("\nPY\n", 1)[0]
    box = [[0.8, -0.5], [1.2, -0.5], [1.2, 0.5], [0.8, 0.5]]          # 中点 (1, 0) 在桌子里
    man = [{"task": "t_l0", "scene_usd": "x.usda", "t_max_steps": 250, "control_hz": 25.0, "robot": [0.0, 0.0, 0.0],
            "stance": [2.0, 0.0, 0.0], "bindings": {"geo": {"furniture": [box]}}}]
    (tmp_path / "m.json").write_text(json.dumps(man))
    out = subprocess.run([sys.executable, "-c", py, str(tmp_path), "t_l0", "m.json"], capture_output=True, text=True,
                         env=dict(os.environ, ALPHA="0.5")).stdout
    start = [l for l in out.splitlines() if "G1_START=" in l][0]
    x = float(start.split("=")[1].strip("'").split(",")[0])
    assert x <= 0.8 - 0.35 + 1e-6 or x >= 1.2 + 0.35 - 1e-6
    assert "G1_ALPHA_USED" in out
