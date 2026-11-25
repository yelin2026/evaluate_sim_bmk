"""K02 0.2.0（把橘子拿到卡座桌，e96b569）的合成回合测试：放上桌后滚下去要标 orange_rolled_off。

从 0.72 m 的桌子滚落到地面只要约 0.4 s，比持续检查的宽限 keep_grace_s（1 s）短；drop_outside 是致命违规，
当场结束回合。CompositeJudge.result() 要把这段“还没满宽限的丢失”补记上，否则 step_lost(placed) 永远为假。
"""
import yaml

from bmk.contract import AssetContract
from bmk.kosmo_metrics import score_episode
from bmk.spec import ROOT
from bmk.state import state_from_dict

H = 0.064            # 橘子高 6.4 cm，宽 7.4 cm
GEO = {"layout": "L0", "goal_table": "T11", "goal_top_z": 0.723, "goal_xy": [-4.3, -7.4], "furniture": [],
       "goal_polygon": [[-4.6, -7.95], [-3.95, -7.95], [-3.95, -6.8], [-4.6, -6.8]]}
BIND = {"orange": "Orange", "goal_table": "T11", "geo": GEO}


def _contract(tmp_path):
    c = yaml.safe_load((ROOT / "contracts/placeholder_geniesim.yaml").read_text(encoding="utf-8"))
    if not any(i.get("id") == "Orange" for cat in c["categories"].values() for i in cat.get("instances", [])):
        c["categories"]["orange"] = {"instances": [{"id": "Orange", "name_zh": "橘子", "prim": "/World/Objects/Orange"}]}
    p = tmp_path / "contract.yaml"
    p.write_text(yaml.safe_dump(c, allow_unicode=True), encoding="utf-8")
    return AssetContract.load(p)


def _lerp(a, b, u):
    return [x + (y - x) * u for x, y in zip(a, b)]


def _pose(t, roll):
    """水吧台 → 抬起 → 搬到 T11 上方 → 放下（4 s 松手）→ roll 时 5.5 s 起 0.4 s 内滚出桌面落地。"""
    A, B, C, D = [-3.60, -3.10, 0.833], [-3.60, -3.10, 0.95], [-4.30, -7.40, 0.85], [-4.30, -7.40, 0.723]
    if t < 1:
        return A, t >= 0.5
    if t < 1.5:
        return _lerp(A, B, (t - 1) / 0.5), True
    if t < 3:
        return _lerp(B, C, (t - 1.5) / 1.5), True
    if t < 4:
        return _lerp(C, D, t - 3), True
    if not roll or t < 5.5:
        return D, False
    u = min((t - 5.5) / 0.4, 1.0)
    return [-4.30 + 0.5 * u, -7.40, 0.723 * (1 - u)], False


def _states(roll, dur=9.0, hz=30):
    out = []
    for i in range(int(dur * hz)):
        t = i / hz
        p, hold = _pose(t, roll)
        lo, hi = [p[0] - 0.037, p[1] - 0.037, p[2]], [p[0] + 0.037, p[1] + 0.037, p[2] + H]
        g = {"closed": hold, "contacts": ["Orange"] if hold else [], "grasp_type": None, "pos": None}
        out.append(state_from_dict({"t": t, "step": i, "grippers": {"right": g, "left": {**g, "closed": False, "contacts": []}},
                                    "objects": {"Orange": {"pos": [p[0], p[1], p[2] + H / 2], "aabb": [lo, hi], "quat": [1, 0, 0, 0]}}}))
    return out


def test_k02_placed_then_rolled_off(tmp_path):
    rep = score_episode("K02", BIND, _states(roll=True), _contract(tmp_path), control_hz=30)
    assert not rep["success"]
    assert rep["end_reason"] == "violation:drop_outside"
    assert rep["subtasks"]["placed"] is not None                  # 放好过（4 个检查点都达成）
    assert "orange_rolled_off" in rep["judge"]["failure_tags"]
    assert "orange_rolled_off" in rep["penalties"]
    assert "orange_on_floor" in rep["penalties"]


def test_k02_placed_and_stays(tmp_path):
    rep = score_episode("K02", BIND, _states(roll=False), _contract(tmp_path), control_hz=30)
    assert rep["success"] and rep["progress"] == 1.0
    assert rep["penalties"] == []
