"""脚本化人体模型（bmk/human.py）+ HRI.GIVE / HRI.TAKE 判定。"""
from pathlib import Path

from bmk.composite import load_any_spec
from bmk.contract import AssetContract
from bmk.human import HumanModel
from bmk.judge import AtomJudge
from bmk.state import AABB, GripperState, ObjState, WorldState

ROOT = Path(__file__).resolve().parent.parent
C = AssetContract({"version": "t", "categories": {"beverage_bottle": {"instances": [{"id": "b"}]}}})
HAND = (0.0, -0.8, 0.95)


def _st(t, bz, held, by=-0.8, grip_pos=None):
    p = (0.0, by, bz)
    g = GripperState(held, {"b"} if held else set(), pos=grip_pos or (0.0, by, bz + 0.03))
    return WorldState(t=round(t, 3), objects={"b": ObjState(p, AABB.around(p, (0.03, 0.03, 0.047)))},
                      grippers={"right": g, "left": GripperState(False)})


def _give(release_t, end=8.0, lower_to=0.998):
    """机器人拿着瓶子从 1.10 m 降到掌心上方，release_t 松手；人握住后物体被固定（适配层），这里模拟成停在原处。"""
    hm = HumanModel({"mode": "receive", "obj": "b", "hand": HAND, "body": [0.0, -1.25]})
    spec = load_any_spec(ROOT / "specs/atoms/HRI.GIVE.yaml")
    bind = {"obj": "b", "receiver": "customer", "difficulty": {k: v[0] for k, v in spec["difficulty"].items()}}
    j = AtomJudge(spec, bind, C)
    falling, z = False, 1.10
    for i in range(int(end * 20) + 1):
        t = i * 0.05
        held = release_t is None or t < release_t
        if held:
            z = max(lower_to, 1.10 - 0.1 * t)
        elif not hm.holding:
            falling = True
        if falling:
            z = max(0.05, z - 0.2)
        s = _st(t, z, held)
        cmd = hm.step(s)
        if j.step(s):
            break
    return j.result(), hm, cmd


def test_give_success():
    r, hm, cmd = _give(release_t=2.0)
    assert r["success"] is True, r
    assert [e["event"] for e in hm.log] == ["human_grasp", "robot_released_to_human"]
    assert cmd["spring"] and not cmd["attach"]            # 收货：松手后由人手弹簧托着，不是固定


def test_give_early_release_drops():
    r, hm, _ = _give(release_t=0.5)          # 还在 1.05 m，没进握持区就松手
    assert r["success"] is False and "early_release" in r["end_reason"]


def test_give_never_releases():
    r, hm, cmd = _give(release_t=None, end=20)
    assert r["success"] is False and "held_too_tight" in r["failure_tags"]
    a = cmd["spring"]["anchor"]
    assert abs(a[1] - (-0.8 - 0.02)) < 0.01                 # 锚点在握住位置往身体方向（-y）偏 2 cm


def test_spring_force_limited_and_damped():
    hm = HumanModel({"mode": "receive", "obj": "b", "hand": HAND, "body": [0.0, -1.25]})
    hm.anchor = (0.0, -0.82, 1.0)
    f = hm.spring_force((0.0, -0.80, 1.0), (0, 0, 0))     # 偏 2 cm：400 × 0.02 = 8 N，正好到上限
    assert abs(f[1] + 8.0) < 1e-6
    f = hm.spring_force((0.0, -0.70, 1.0), (0, 0, 0))     # 偏 12 cm：限到 8 N
    assert abs(sum(x * x for x in f) ** 0.5 - 8.0) < 1e-6
    f = hm.spring_force((0.0, -0.82, 1.0), (0, -1.0, 0))  # 在锚点、往身体方向 1 m/s：阻尼往回拉（限 8 N）
    assert f[1] > 7.9


def test_take_human_releases_after_robot_grip():
    hm = HumanModel({"mode": "give", "obj": "b", "hand": HAND, "body": [0.0, -1.25]})
    assert hm.holding
    for i in range(30):
        t = i * 0.05
        s = _st(t, 0.998, held=t >= 0.5)
        hm.step(s)
    assert not hm.holding and hm.log[0]["event"] == "human_release" and abs(hm.log[0]["t"] - 1.0) < 0.06


def test_min_dist():
    hm = HumanModel({"mode": "receive", "obj": "b", "hand": HAND, "body": [0.0, -1.25]})
    s = _st(0, 1.2, False, grip_pos=(0.0, -0.8, 1.05))
    hm.step(s)
    assert abs(s.human.min_dist - 0.10) < 1e-6      # 夹爪在掌心正上方 10 cm
