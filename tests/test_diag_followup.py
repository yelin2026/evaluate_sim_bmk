"""诊断跟进（tools/kosmo/diag_followup.py）：链式回合 → 隔离起点 / 站位 / D2·D3 分组；隔离结果汇总。"""
import importlib.util
import json
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("diag_followup", ROOT / "tools/kosmo/diag_followup.py")
F = importlib.util.module_from_spec(spec)
spec.loader.exec_module(F)

CARD = {"id": "K10", "name_zh": "从桌上拿苹果放到台面", "kind": "basic", "t_max": 60.0, "init": [{"x": 1}],
        "steps": [{"id": "grasp", "expr": {"holding": {"obj": "$obj"}}, "keep_until": "placed", "keep": {"holding": {"obj": "$obj"}}},
                  {"id": "lifted", "expr": {"all": [{"holding": {"obj": "$obj"}}, {"lifted": {"obj": "$obj", "min_cm": 5}}]}},
                  {"id": "placed", "expr": {"all": [{"on_polygon": {"obj": "$obj"}}, {"released": {"obj": "$obj"}}]}, "hold_s": 1.0}],
        "goal": {"all": [{"on_polygon": {"obj": "$obj"}}]}, "violations": ["knock_over"],
        "failure_tags": {"never_grasped": {"when": {"not": {"step_done": {"id": "grasp"}}}}}}
FLUID = {"id": "K11", "name_zh": "倒水", "steps": [{"id": "grasp", "expr": {"holding": {"obj": "$obj"}}},
                                                   {"id": "pouring", "expr": {"fluid_ge": {"key": "in_dst", "min": 0.02}}}],
         "goal": {"fluid_ge": {"key": "in_dst", "min": 0.6}}}


def _ep(root, name, cps, success, snaps=(0.0, 1.0, 2.0, 3.0, 4.0, 5.0), base=(1.0, 2.0, 90.0)):
    hd = root / name / "hook" / "20261208-000000"
    hd.mkdir(parents=True)
    res = {"valid": True, "result": {"success": success, "checkpoints": [{"id": k, "achieved_t": t} for k, t in cps.items()]}}
    (hd / "result.json").write_text(json.dumps(res))
    (hd / "snapshots.jsonl").write_text("".join(json.dumps({"robot": {}, "objects": {}, "t": t, "step": int(t * 30)}) + "\n" for t in snaps))
    (hd / "states.jsonl").write_text("".join(json.dumps({"t": t, "robot": {"base": [base[0] + t, base[1], base[2]]}}) + "\n" for t in (0.0, 1.0, 2.0, 3.0)))


def _setup(tmp):
    code = tmp / "code"
    (code / "cards").mkdir(parents=True)
    (code / "cards/apple.yaml").write_text(yaml.safe_dump(CARD, allow_unicode=True))
    (code / "cards/pour.yaml").write_text(yaml.safe_dump(FLUID, allow_unicode=True))
    man = [{"task": f"bmkgen_p_apple_l{i}", "spec": "cards/apple.yaml", "layout": f"L{i}", "robot": [5.0, 5.0, 0.0],
            "bindings": {"obj": "Apple", "geo": {}}, "instruction": "Put the apple on the counter.", "source": "generative-sim-bmk"}
           for i in range(3)]
    man.append({"task": "bmkgen_p_pour_l0", "spec": "cards/pour.yaml", "layout": "L0", "robot": [2.0, 0, 0],
                "bindings": {"obj": "WaterGlass", "geo": {"goal_stance": [0.0, 0.1, 0.0]}}, "instruction": "Pour."})
    (code / "man.json").write_text(json.dumps(man))
    chain = tmp / "out" / "chain_rid"
    _ep(chain, "bmkgen_p_apple_l0", {"grasp": 1.2, "lifted": 2.5, "placed": 4.5}, True)
    _ep(chain, "bmkgen_p_apple_l1", {"grasp": 2.2, "lifted": None, "placed": None}, False)
    _ep(chain, "bmkgen_p_apple_l2", {"grasp": None, "lifted": None, "placed": None}, False)
    _ep(chain, "bmkgen_p_pour_l0", {"grasp": 1.0, "pouring": None}, False)
    return code, chain


def test_subgoal_text():
    b = {"obj": "WaterGlass", "container": "Bowl", "art": "Microwave"}
    assert F.subgoal_en({"holding": {"obj": "$obj"}}, b) == ["grasp the water glass"]
    assert F.subgoal_en({"joint_ge": {"joint": "$art.door", "deg": 45}}, b) == ["open the microwave to at least 45 degrees"]
    assert F.subgoal_en({"joint_ge": {"joint": "$art.door", "deg": 0.1}}, b) == ["pull the microwave open at least 10 cm"]
    s = F.instruction_for({"id": "in_1", "expr": {"all": [{"in_local_box": {"obj": "$obj", "frame": "$container"}},
                                                           {"released": {"obj": "$obj"}}, {"not": {"tilted": {"obj": "$obj"}}}]}},
                          b, "Put the glass in the bowl.")
    assert s.startswith("Put the water glass into the bowl, then let go of the water glass.") and "Overall task" in s
    assert F.preds([x["expr"] for x in FLUID["steps"]]) == {"holding", "fluid_ge"}


def test_plan(tmp_path):
    code, chain = _setup(tmp_path)
    out = tmp_path / "fu"
    P = F.plan(chain, code, "man.json", out, layouts=2, iso_reps=2)
    iso = P["isolation"]
    # lifted：起点 = grasp 达成后第一份存档（l0 在 2.0 s，l1 在 3.0 s），两个布局各一回合；placed 只有 l0 达成了 lifted → 重复一次
    assert iso["planned"]["apple"] == {"lifted": 2, "placed": 2}
    lines = (out / "iso/episodes.txt").read_text().split("\n")
    lifted = [l for l in lines if "__ISO_lifted" in l]
    assert any(l.endswith("@2.000") and l.startswith("bmkgen_p_apple_l0__ISO_lifted_r") for l in lifted)
    assert any(l.endswith("@3.000") and "apple_l1" in l for l in lifted)
    assert all(l.split()[-1].endswith("@3.000") for l in lines if "__ISO_placed" in l)
    assert iso["skipped"]["pour"].startswith("判定用到液体")
    sub = yaml.safe_load((out / "add/configs/followup/iso_cards/apple__placed.yaml").read_text())
    assert [s["id"] for s in sub["steps"]] == ["placed"] and sub["goal"] == CARD["steps"][2]["expr"] and sub["init"] == []
    assert sub["t_hold"] == 1.0 and "keep" not in sub["steps"][0]
    assert "failure_tags" not in sub and sub["violations"] == ["knock_over"]
    tag = next(l.split()[0] for l in lines if "__ISO_lifted" in l)
    assert (out / f"iso/{tag}.bind.json").exists() and "lift the apple" in (out / f"iso/{tag}.instr.txt").read_text()
    # 站位：apple l0 / l1 用 grasp 达成时刻的底盘位姿（states 里 t ≥ 达成时刻的第一帧），pour 用 goal_stance
    assert P["stances"]["bmkgen_p_apple_l0"]["stance"] == [3.0, 2.0, 90.0]
    assert P["stances"]["bmkgen_p_pour_l0"]["source"] == "goal_stance"
    fman = {m["task"]: m for m in json.loads((out / "add/configs/followup/manifest.json").read_text())}
    assert fman["bmkgen_p_apple_l1"]["stance"] == [4.0, 2.0, 90.0] and "stance" not in fman["bmkgen_p_apple_l2"]
    g = P["groups"]
    assert g["gt_reach"]["tasks"] == ["bmkgen_p_apple_l0", "bmkgen_p_apple_l1", "bmkgen_p_pour_l0"] and g["gt_reach"]["env"] == {"SKILL_GT": "reach.point,reach.approach"}
    assert g["gt_nav"]["env"] == {"SKILL_GT": "navigate_to.goal"} and "bmkgen_p_apple_l0" in g["gt_nav"]["tasks"]
    assert "pour" in g["sweep:0"]["skipped"] and g["sweep:0.5"]["env"] == {"SWEEP_START_ALPHA": "0.5"}
    assert "bmkgen_p_pour_l0" in g["sweep:0.5"]["tasks"]


def test_isolation_report(tmp_path):
    code, chain = _setup(tmp_path)
    out = tmp_path / "fu"
    P = F.plan(chain, code, "man.json", out)
    run = tmp_path / "out" / "fu_iso"
    tags = list(P["isolation"]["map"])
    for i, tag in enumerate(tags):
        hd = run / tag / "hook" / "x"
        hd.mkdir(parents=True)
        (hd / "result.json").write_text(json.dumps({"valid": True, "errors": [], "restore": {"at_release": {"obj_max_err_m": 0.0004}},
                                                    "result": {"success": i % 2 == 0, "end_reason": "success" if i % 2 == 0 else "timeout"}}))
    data = tmp_path / "data"
    data.mkdir()
    eps = [{"valid": True, "spec": "apple", "subtasks": {"grasp": 1.2, "lifted": 2.5, "placed": 4.5}},
           {"valid": True, "spec": "apple", "subtasks": {"grasp": 2.2, "lifted": None, "placed": None}},
           {"valid": True, "spec": "apple", "subtasks": {"grasp": None, "lifted": None, "placed": None}}]
    (data / "episodes.jsonl").write_text("".join(json.dumps(e) + "\n" for e in eps))
    r = F.isolation(data, out / "plan.json", [str(run)])
    st = r["tasks"]["apple"]["steps"]
    assert set(st) == {"lifted|model", "placed|model"}
    assert st["lifted|model"]["n"] == 2 and st["lifted|model"]["chain"] == {"n": 2, "success": 1, "sr": 0.5}
    assert "error_accumulation" in st["placed|model"] and st["placed|model"]["restore_err_mm_max"] == 0.4
    assert r["skipped"]["pour"].startswith("判定用到液体")
    assert json.loads((data / "isolation.json").read_text())["n_episodes"] == len(tags)


def test_diag_bench_groups(tmp_path):
    """A 轨真值替换批次（skill_gt）在 D2 里归到 O2 / O3；bmkgen 任务按诊断清单的 stance 算扫描距离。"""
    root = tmp_path / "out"
    man = [{"task": "t_l0", "spec": "cards/apple.yaml", "layout": "L0", "robot": [3.0, 0.0, 0.0], "stance": [0.0, 0.0, 0.0],
            "bindings": {}}]
    mf = tmp_path / "man.json"
    mf.write_text(json.dumps(man))
    rows = []
    for run, cfg, ok in (("chain", {}, False), ("gtnav", {"skill_gt": "navigate_to.goal"}, True),
                         ("gtreach", {"skill_gt": "reach.point,reach.approach"}, True), ("sw", {"sweep_start_alpha": "0.5"}, True)):
        (root / run).mkdir(parents=True)
        (root / run / "run_config.json").write_text(json.dumps(cfg))
        for k in range(2):
            rows.append({"valid": True, "run": run, "task": "t_l0", "spec": "apple", "success": ok, "progress": 1.0 if ok else 0.3,
                         "planner": {"a2a_config": "cfg_high.json"}})
    ep = tmp_path / "eps.jsonl"
    ep.write_text("".join(json.dumps(r) + "\n" for r in rows))
    outj = tmp_path / "d.json"
    subprocess.run([sys.executable, str(ROOT / "tools/kosmo/diag_bench_report.py"), str(outj), str(ep), "--runs-root", str(root),
                    "--manifest", str(mf)], check=True, capture_output=True)
    d = json.loads(outj.read_text())
    assert set(d["d2"]["apple"]) == {"base", "O2", "O3"} and d["d2"]["apple"]["O2"]["k"] == 2
    assert d["d3"]["sweep"]["apple"]["alphas"] == [0.5, 1.0]


def test_isolation_cli_arg_order(tmp_path):
    """bmk_report.py 调法：isolation <数据目录> <隔离批次>... --plan <plan.json>（12-08 验证：位置参数放 --plan 后面会被 argparse 拒）。"""
    code, chain = _setup(tmp_path)
    out = tmp_path / "fu"
    F.plan(chain, code, "man.json", out)
    data = tmp_path / "data"
    data.mkdir()
    run = tmp_path / "out" / "fu_iso"
    run.mkdir(parents=True)
    r = subprocess.run([sys.executable, str(ROOT / "tools/kosmo/diag_followup.py"), "isolation", str(data), str(run),
                        "--plan", str(out / "plan.json")], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr
    assert (data / "isolation.json").exists()
