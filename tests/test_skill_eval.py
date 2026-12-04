"""评测插件 skill_eval（真值替换 / 真值检查，给 g2_agent 技能服务用）的测试；技能本身的测试在 g2_agent/tests。"""
import numpy as np
import pytest


def test_plugin_exposes_guard_and_oracle():
    import skill_eval
    assert hasattr(skill_eval.truth_guard, "install") and hasattr(skill_eval.truth_guard, "active")
    assert hasattr(skill_eval.oracle, "GtProvider")


def test_rule1_skills_cannot_read_ground_truth(tmp_path, monkeypatch):
    from skill_eval import truth_guard as TG
    TG.install()
    f = tmp_path / "states.jsonl"
    f.write_text("{}\n")
    open(f).close()                                                    # 技能外：放行
    with TG.active():
        with pytest.raises(TG.TruthAccessError):
            open(f)
        tg = tmp_path / "targets.json"
        tg.write_text("{}")
        monkeypatch.setenv("BMK_TARGET_FILE", str(tg))
        with pytest.raises(TG.TruthAccessError):
            open(tg)
        monkeypatch.setattr(TG, "ALLOWED_CALLERS", ("tests/test_skill_eval.py",))   # 导航定位那样的白名单调用方
        open(tg).close()
    from skill_eval.oracle import GtProvider
    gt = GtProvider({}, str(tg), str(tmp_path), set())
    with TG.active():
        with pytest.raises(TG.TruthAccessError):
            gt.targets(wait_s=0)


def test_sensitivity_noise_moves_gt_point_and_flips_direction():
    from skill_eval.oracle import GtProvider
    gt = GtProvider({"task": "x"}, "", "", set(), noise="reach.point=0.05,pull_arc.direction=flip", seed=3)
    args, used = gt._apply_noise("reach", {"point": {"base": [0.5, 0.0, 0.9]}, "approach": "top"}, ["reach.point"])
    p = np.array(args["point"]["base"])
    assert np.linalg.norm(p - [0.5, 0, 0.9]) == pytest.approx(0.05, abs=1e-4) and p[2] == pytest.approx(0.9)
    assert "reach.point~0.05" in used
    args, used = gt._apply_noise("pull_arc", {"direction": "left"}, ["pull_arc.direction"])
    assert args["direction"] == "right"
    args, used = gt._apply_noise("reach", {"point": {"base": [0.5, 0, 0.9]}}, [])   # 没换成真值的参数不加噪声
    assert args["point"]["base"] == [0.5, 0, 0.9]


def test_agent_server_loads_plugin(monkeypatch):
    """g2_agent 的技能服务按 SKILL_EVAL_PLUGIN 拿到这里的 truth_guard（不设插件就是空检查）。"""
    import ast
    import pathlib
    src = (pathlib.Path(__file__).resolve().parents[1] / "g2_agent/tools/skills/a2a_skill_serve.py").read_text()
    ast.parse(src)
    assert 'os.environ.get("SKILL_EVAL_PLUGIN"' in src and "EVAL.oracle.GtProvider" in src
    ep = (pathlib.Path(__file__).resolve().parents[1] / "tools/kosmo/p110_a2a_episode.sh").read_text()
    assert "SKILL_EVAL_PLUGIN=skill_eval" in ep


def test_fixed_perturbations_point_z_and_arm():
    from skill_eval.oracle import GtProvider
    gt = GtProvider({"task": "x"}, "", "", set(), noise="reach.point_z=0.03,reach.arm=right,pull_arc.arm=right")
    args, used = gt._apply_noise("reach", {"arm": "left", "point": {"base": [0.5, 0.0, 0.9]}}, ["reach.point", "reach.arm"])
    assert args["point"]["base"] == [0.5, 0.0, 0.93] and args["arm"] == "right"
    args, used = gt._apply_noise("pull_arc", {"arm": "left", "direction": "left"}, ["pull_arc.arm"])
    assert args["arm"] == "right"


def test_fixed_perturbations_point_in_and_normal():
    from skill_eval.oracle import GtProvider
    gt = GtProvider({"task": "x"}, "", "", set(), noise="reach.point_in=0.02,reach.approach=normal")
    args, used = gt._apply_noise("reach", {"point": {"base": [0.5, 0.0, 0.9]}, "approach": [1.0, 0.0, 0.0]},
                                 ["reach.point", "reach.approach"])
    assert args["point"]["base"] == [0.52, 0.0, 0.9] and args["approach"] == "normal"
