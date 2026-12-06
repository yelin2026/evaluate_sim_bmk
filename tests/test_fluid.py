"""液体判定（bmk/fluid.py）：绑定解析、粒子比例测量、fluid_* 谓词。"""
import json
import math

import numpy as np
import pytest

from bmk import fluid
from bmk.contract import AssetContract
from bmk.predicates import PREDICATES, EvalContext, eval_expr
from bmk.spec import ROOT, load_yaml
from bmk.state import WorldState, quat_about_z

CONTRACT = AssetContract(load_yaml((ROOT / "contracts/placeholder_geniesim.yaml").read_text(encoding="utf-8")))

# 2026-12-05 nine_liq2（壶倒咖啡）manifest 里的真实绑定
GEO = {"particles": "/Workspace/Fluid/liquid/entity/Particles", "count": 1000, "src": "Carafe", "dst": "CoffeeCup",
       "src_env": {"c": [0.0, 0.0], "r": 0.0443, "z0": -0.0844, "z1": 0.1455},
       "dst_cav": {"c": [-0.0013, 0.0007], "r": 0.0349, "z0": -0.0394, "z1": 0.0506}, "dst_r_out": 0.068}


def ctx_with(cov, bindings=None):
    c = EvalContext(bindings=bindings or {}, contract=CONTRACT)
    c.history.append(WorldState(t=0.0, objects={}, grippers={}, coverage=dict(cov)))
    return c


def test_registered():
    for k in ("fluid_ge", "fluid_le", "fluid_frac", "cloth_ge", "cloth_le", "cloth_frac"):
        assert PREDICATES[k] is fluid.FLUID_PREDICATES[k]


def test_geo_from_bindings():
    b = {"obj": "Carafe", "geo": {"layout": "L0", "fluid": GEO}}
    assert fluid.geo_from_bindings(b) == GEO
    assert fluid.geo_from_bindings(json.dumps(b)) == GEO
    assert fluid.geo_from_bindings({"geo": {"layout": "L0"}}) is None
    assert fluid.geo_from_bindings("not json") is None
    assert fluid.geo_from_bindings(None) is None


def test_measure_rotated_receiver():
    """接水杯绕 z 转 90°：内腔圆柱随杯子转，杯里的点（世界系）都算 in_dst"""
    cup_pos, cup_q = (1.0, 2.0, 0.75), quat_about_z(90.0)
    jug_pos = (0.8, 2.0, 0.80)
    rng = np.random.default_rng(0)
    r = rng.uniform(0, 0.033, 600)
    a = rng.uniform(0, 2 * math.pi, 600)
    inside = np.c_[cup_pos[0] + r * np.cos(a), cup_pos[1] + r * np.sin(a), cup_pos[2] + rng.uniform(-0.035, 0.045, 600)]
    in_jug = np.c_[np.full(300, jug_pos[0]), np.full(300, jug_pos[1]), np.full(300, jug_pos[2] + 0.02)]
    on_table = np.c_[np.full(100, cup_pos[0] + 0.12), np.full(100, cup_pos[1]), np.full(100, 0.72)]
    out = fluid.measure(np.r_[inside, in_jug, on_table], GEO, {"CoffeeCup": (cup_pos, cup_q), "Carafe": (jug_pos, (1, 0, 0, 0))})
    assert out["fluid.in_dst"] == pytest.approx(0.6, abs=0.01)
    assert out["fluid.in_src"] == pytest.approx(0.3)
    assert out["fluid.spilled"] == pytest.approx(0.1, abs=0.01)
    assert out["fluid.total"] == pytest.approx(1.0)
    assert out["fluid.spill_low"] == pytest.approx(0.1, abs=0.01)
    assert out["fluid.dbg_spill_far"] == pytest.approx(0.1, abs=0.01)      # 桌上那摊在杯子远离壶的一侧


def test_measure_carry_without_receiver():
    geo = dict(GEO, dst=None, dst_cav=None)
    P = np.array([[0.0, 0.0, 0.85], [0.5, 0.0, 0.0]])
    out = fluid.measure(P, dict(geo, count=2), {"Carafe": ((0.0, 0.0, 0.8), (1, 0, 0, 0))})
    assert out["fluid.in_src"] == 0.5 and out["fluid.spilled"] == 0.5 and out["fluid.in_dst"] == 0.0
    assert "fluid.spill_at_dst" not in out


def test_predicates_and_missing_signal():
    c = ctx_with({"fluid.in_dst": 0.62, "fluid.spilled": 0.05})
    assert eval_expr({"fluid_ge": {"key": "in_dst", "min": 0.6}}, c) is True
    assert eval_expr({"fluid_le": {"key": "spilled", "max": 0.15}}, c) is True
    assert eval_expr({"fluid_ge": {"key": "in_dst", "min": 0.7}}, c) is False
    assert eval_expr({"fluid_frac": {"key": "in_dst"}}, c) == pytest.approx(0.62)
    empty = ctx_with({})                       # 没有信号（钩子没挂上）：一律判假，不会悄悄判成功
    assert eval_expr({"fluid_ge": {"key": "in_dst", "min": 0.0}}, empty) is False
    assert eval_expr({"fluid_le": {"key": "spilled", "max": 1.0}}, empty) is False
    assert math.isnan(eval_expr({"fluid_frac": {"key": "in_dst"}}, empty))
    assert eval_expr({"cloth_ge": {"key": "folded", "min": 0.1}}, empty) is False


def test_signals_from_env(monkeypatch):
    monkeypatch.setenv("BMK_BINDINGS", json.dumps({"geo": {"fluid": GEO}}))
    s = fluid.FluidSignals.from_env()
    assert s is not None and s.geo["dst"] == "CoffeeCup"
    monkeypatch.setenv("BMK_BINDINGS", json.dumps({"obj": "x"}))
    assert fluid.FluidSignals.from_env() is None


def test_recorder(tmp_path, monkeypatch):
    monkeypatch.setattr(fluid, "REC_N", 3)
    rec = fluid.FluidRecorder(tmp_path, GEO)
    P = np.array([[1.0, 2.0, 0.8], [1.01, 2.0, 0.8], [1.0, 2.01, 0.8], [1.0, 2.0, 0.81], [1.02, 2.0, 0.8]])
    rec.add(0.0, P)
    rec.add(0.05, P + 1)                       # < 1 / REC_HZ later: skipped
    rec.add(0.2, P + [0, 0, -0.05])
    rec.close()
    head = json.loads((tmp_path / "fluid_particles.json").read_text())
    assert head["count"] == 5 and head["n"] == 3 and head["stride"] == 2
    raw = (tmp_path / "fluid_particles.bin").read_bytes()
    size = 4 + head["n"] * 3 * 2
    assert len(raw) == 2 * size
    t1 = np.frombuffer(raw[size:size + 4], np.float32)[0]
    Q = np.frombuffer(raw[size + 4:2 * size], np.float16).reshape(-1, 3).astype(float) + head["origin"]
    assert t1 == pytest.approx(0.2)
    assert Q[:, 2] == pytest.approx(P[::2, 2] - 0.05, abs=1e-3)
