"""运行器施加的测试（bmk/probes.py）：触发、施力窗口、通过 / 不通过、重新触发。"""
from pathlib import Path

from bmk.composite import load_any_spec
from bmk.contract import AssetContract
from bmk.judge import AtomJudge
from bmk.probes import ProbeRunner
from bmk.state import AABB, GripperState, ObjState, WorldState

ROOT = Path(__file__).resolve().parent.parent
C = AssetContract({"version": "t", "categories": {"beverage_bottle": {"instances": [{"id": "b"}]}}})
BIND = {"obj": "b", "hand": "right", "difficulty": {"level": 1}}


def _state(t, held, z=0.85, grip_z=None):
    p = (0.5, 0.0, z)
    g = GripperState(held, {"b"} if held else set(), pos=(0.5, 0.0, grip_z if grip_z is not None else z + 0.05))
    return WorldState(t=round(t, 3), objects={"b": ObjState(p, AABB.around(p, (0.03, 0.03, 0.08)))},
                      grippers={"right": g, "left": GripperState(False)})


def _traj(slip_at=None, drop_at=None, end=8.0):
    """0.5 s 抓住、1.0–1.5 s 抬高 10 cm；slip_at 起物体相对夹爪往下滑 3 cm；drop_at 起脱手。"""
    out = []
    for i in range(int(end * 20) + 1):
        t = i * 0.05
        held = t >= 0.5 and (drop_at is None or t < drop_at)
        z = 0.85 + (0.10 * min(1.0, max(0.0, (t - 1.0) / 0.5)))
        gz = z + 0.05
        if slip_at is not None and t >= slip_at:
            z -= 0.03
        out.append(_state(t, held, z, gz))
    return out


def _run(spec, traj):
    pr = ProbeRunner.from_spec(spec, BIND, C)
    forces = []
    for s in traj:
        f = pr.step(s)
        if f:
            forces.append((s.t, f[0][1][2]))
    return pr, forces


def test_pull_passes_then_heavy_runs():
    spec = load_any_spec(ROOT / "tests/specs/TEST.PULL.yaml")
    pr, forces = _run(spec, _traj())
    s = pr.summary()
    assert s["pull_5n"]["result"] is True and s["pull_heavy"]["result"] is True
    r5 = s["pull_5n"]["runs"][0]
    assert 2.2 <= r5["t0"] <= 2.35 and r5["force_n"] == 5.0       # 抬高（≥5 cm 在 1.25 s）后持续 1 s 才施力
    assert s["pull_heavy"]["runs"][0]["t0"] > r5["t1"]
    assert min(f for _, f in forces) == -150.0 and any(abs(f + 5.0) < 1e-9 for _, f in forces)


def test_pull_fails_on_slip_or_drop():
    spec = load_any_spec(ROOT / "tests/specs/TEST.PULL.yaml")
    pr, _ = _run(spec, _traj(slip_at=2.7))
    run = pr.summary()["pull_5n"]["runs"][0]
    assert run["pass"] is False and run["slip_cm"] >= 2.9
    pr, forces = _run(spec, _traj(drop_at=2.6))
    run = pr.summary()["pull_5n"]["runs"][0]
    assert pr.summary()["pull_5n"]["result"] is False
    assert abs(run["t1"] - 2.6) < 0.06                     # 一脱手就停力，不再加满 1 s
    assert max(t for t, _ in forces) < 2.6


def test_judge_sees_probe_result():
    spec = load_any_spec(ROOT / "tests/specs/TEST.PULL.yaml")
    pr = ProbeRunner.from_spec(spec, BIND, C)
    j = AtomJudge(spec, BIND, C)
    for s in _traj():
        pr.step(s)
        if j.step(s):
            break
    r = j.result()
    assert r["success"] is True and 3.2 <= r["first_achieved_t"] <= 3.35


def test_env_override(monkeypatch):
    spec = load_any_spec(ROOT / "tests/specs/TEST.PULL.yaml")
    monkeypatch.setenv("BMK_PROBES", '{"pull_heavy": {"force_n": 80}}')
    pr = ProbeRunner.from_spec(spec, BIND, C)
    assert {p.name: p.force_n for p in pr.probes} == {"pull_5n": 5.0, "pull_heavy": 80.0}
