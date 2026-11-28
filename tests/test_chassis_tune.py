"""bmk/adapters/geniesim_chassis_tune.py：底盘伺服限速 / 按段长走（直接调 genie_sim 的 SwervePosePlanner，不开 Isaac）。"""
import importlib.util
import os
import sys
import types

import numpy as np
import pytest

# genie_sim 的包 __init__ 会导入 Isaac 的 pxr.PhysxSchema；chassis_pose.py 本身只用 numpy，按文件路径单独加载
SRC = os.environ.get("GENIESIM_SRC", "/workspace/source/geniesim_benchmark/src")
PATH = os.path.join(SRC, "geniesim_benchmark/benchmark/envs/chassis_pose.py")
if not os.path.exists(PATH):
    pytest.skip("没有 genie_sim 源码（在 geniesim4 容器里跑）", allow_module_level=True)
_spec = importlib.util.spec_from_file_location("geniesim_benchmark.benchmark.envs.chassis_pose", PATH)
cp = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(cp)


@pytest.fixture(autouse=True)
def _stub_package(monkeypatch):
    envs = types.ModuleType("geniesim_benchmark.benchmark.envs")
    envs.chassis_pose = cp
    for name, mod in (("geniesim_benchmark", types.ModuleType("geniesim_benchmark")),
                      ("geniesim_benchmark.benchmark", types.ModuleType("geniesim_benchmark.benchmark")),
                      ("geniesim_benchmark.benchmark.envs", envs),
                      ("geniesim_benchmark.benchmark.envs.chassis_pose", cp)):
        monkeypatch.setitem(sys.modules, name, mod)

LIM = [[-2.6, 2.6]] * 4
POS = [[0.23, 0.22], [-0.23, 0.22], [0.23, -0.22], [-0.23, -0.22]]


def rollout(planner, dist=1.2, T=4.4):
    """理想执行第一段命令的简化闭环：返回峰值速度和终点。"""
    x = v = t = 0.0
    dt = 1 / 30
    vs = []
    st = {"steer": np.zeros(4), "drive": np.zeros(4), "filtered": np.zeros(4), "twist": np.zeros(3)}
    while t < T + 1.0:
        planner.solve(np.array([dist - x, 0.0, 0.0]), st, T - t, 30.0)
        v += float(np.clip(planner.last_command[0] - v, -2.1 * dt, 2.1 * dt))
        x += v * dt
        t += dt
        vs.append(v)
        st = dict(st, drive=np.full(4, v / 0.07), filtered=np.full(4, v / 0.07), twist=np.array([v, 0.0, 0.0]))
    return max(vs), x


def test_tune_caps_speed_and_still_arrives():
    orig = cp.SwervePosePlanner.solve
    try:
        v0, x0 = rollout(cp.SwervePosePlanner(LIM, POS, 0.07, 4.0, 0.05))
        from bmk.adapters import geniesim_chassis_tune as tune
        tune.install_tune({"max_speed": 0.35, "max_accel": 0.6, "pace": 1.5})
        v1, x1 = rollout(cp.SwervePosePlanner(LIM, POS, 0.07, 4.0, 0.05))
    finally:
        cp.SwervePosePlanner.solve = orig
    assert abs(x0 - 1.2) < 0.02 and abs(x1 - 1.2) < 0.02
    assert v1 <= 0.35 + 1e-6 and v1 < v0
