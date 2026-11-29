"""geniesim_chassis_tune.install_atomic_obs：观测里的连杆位姿和关节同一次 get_obs_bundle 取（不开 Isaac，用假 PiEnv）。"""
import sys
import types

import pytest


class Courier:
    def __init__(self, clock):
        self.clock = clock

    def get_obs_bundle(self, fetch_images=True, link_names=None):
        t = self.clock["t"]
        self.clock["t"] += 1          # 每次读数时间往前走（底盘在动）
        return {"joint_state": {"j": t}, "link_poses": {n: (n, t) for n in (link_names or ())}}


class Api:
    def __init__(self, clock):
        self.clock = clock

    def _get_link_world_pose(self, name):
        t = self.clock["t"]
        self.clock["t"] += 1
        return (name, t)


class PiEnv:
    def __init__(self):
        clock = {"t": 0}
        self.data_courier, self.api_core = Courier(clock), Api(clock)

    def get_observation(self, fetch_images=True):
        b = self.data_courier.get_obs_bundle(fetch_images=fetch_images)
        return {"joints_t": b["joint_state"]["j"],
                "base": self.api_core._get_link_world_pose("base_link"),
                "arm": self.api_core._get_link_world_pose("arm_base_link")}


@pytest.fixture
def tune(monkeypatch):
    envs = types.ModuleType("geniesim_benchmark.benchmark.envs")
    envs.pi_env = types.ModuleType("pi_env")
    envs.pi_env.PiEnv = type("PiEnv", (PiEnv,), {})
    for name, mod in (("geniesim_benchmark", types.ModuleType("geniesim_benchmark")),
                      ("geniesim_benchmark.benchmark", types.ModuleType("geniesim_benchmark.benchmark")),
                      ("geniesim_benchmark.benchmark.envs", envs),
                      ("geniesim_benchmark.benchmark.envs.pi_env", envs.pi_env)):
        monkeypatch.setitem(sys.modules, name, mod)
    from bmk.adapters import geniesim_chassis_tune as t
    return t, envs.pi_env.PiEnv


def test_unpatched_reads_skew(tune):
    _, cls = tune
    obs = cls().get_observation()
    assert obs["base"][1] != obs["joints_t"] != obs["arm"][1]


def test_atomic_same_instant_and_restored(tune):
    t, cls = tune
    t.install_atomic_obs()
    t.install_atomic_obs()            # 重复装不叠加
    env = cls()
    for _ in range(3):
        obs = env.get_observation()
        assert obs["base"][1] == obs["arm"][1] == obs["joints_t"]
    assert "get_obs_bundle" not in vars(env.data_courier)
    assert "_get_link_world_pose" not in vars(env.api_core)
    assert env.api_core._get_link_world_pose("x")[0] == "x"
