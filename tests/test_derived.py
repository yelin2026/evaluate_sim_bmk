"""派生关系（bmk/derived.py）：挂上、插入、盖上、扫码、按键、门锁。"""
import math

from bmk.contract import AssetContract
from bmk.derived import DerivedRelations, clip_segment
from bmk.state import AABB, GripperState, ObjState, WorldState

Q0 = (1.0, 0.0, 0.0, 0.0)


def _q_axis(axis, deg):
    h = math.radians(deg) / 2
    return (math.cos(h), *(a * math.sin(h) for a in axis))


def _obj(c, half, q=Q0):
    from bmk.derived import box_from_local
    return ObjState(c, box_from_local(c, q, tuple(-h for h in half), half), q)


def _st(t, objs, grip=None, joints=None, contacts=()):
    return WorldState(t=round(t, 3), objects=objs, grippers=grip or {"right": GripperState(False)},
                      joints=joints or {}, contacts={frozenset(x) for x in contacts})


def test_clip_segment():
    assert clip_segment((-2, 0, 0), (2, 0, 0), (-1, -1, -1), (1, 1, 1))[:2] == (0.25, 0.75)
    assert clip_segment((-2, 5, 0), (2, 5, 0), (-1, -1, -1), (1, 1, 1)) is None


def test_hung_needs_rod_through_hole_and_still():
    c = AssetContract({"version": "t", "categories": {
        "peg_hook": {"instances": [{"id": "hook", "parts": {"rod": {"derive": "world_box", "lo": [0.4, -0.005, 1.195], "hi": [0.7, 0.005, 1.205]}}}]},
        "hanging_snack": {"instances": [{"id": "snack", "parts": {"hang_hole": {}}}]}}})
    d = DerivedRelations(c)
    held = {"right": GripperState(True, {"snack"})}
    out = []
    for i in range(30):
        t = i * 0.05
        s = _st(t, {"snack": _obj((0.6, 0.0, 1.12), (0.05, 0.01, 0.09))}, grip=held if t < 0.5 else None)
        d.update(s)
        out.append(s.hung.get("snack"))
    assert out[5] is None                 # 夹着时不算挂上
    assert out[-1] == "hook"              # 松手后静止 0.3 s：挂上
    d2 = DerivedRelations(c)               # 挂孔不在钩杆上（物体放低了 10 cm）
    for i in range(30):
        s = _st(i * 0.05, {"snack": _obj((0.6, 0.0, 1.02), (0.05, 0.01, 0.09))})
        d2.update(s)
    assert "snack" not in s.hung
    c3 = AssetContract({"version": "t", "categories": {   # 放在货架层上、钩杆区域恰好穿过顶部：是放着，不算挂上
        "peg_hook": {"instances": [{"id": "hook", "parts": {"rod": {"derive": "world_box", "lo": [0.4, -0.005, 1.195], "hi": [0.7, 0.005, 1.205]}}}]},
        "shelf_layer": {"instances": [{"id": "shelf", "parts": {"layer": {"derive": "world_box", "lo": [0, -0.5, 1.0], "hi": [1, 0.5, 1.03]}}}]},
        "hanging_snack": {"instances": [{"id": "snack", "parts": {"hang_hole": {}}}]}}})
    d3 = DerivedRelations(c3)
    for i in range(30):
        s = _st(i * 0.05, {"snack": _obj((0.6, 0.0, 1.12), (0.05, 0.01, 0.09))})
        d3.update(s)
    assert "snack" not in s.hung


def _skewer_case(tool_c, tool_q, held=False):
    c = AssetContract({"version": "t", "categories": {
        "skewer": {"instances": [{"id": "sk", "parts": {"axis": {"axis": [0, 0, 1], "length_m": 0.20}}}]},
        "sausage": {"instances": [{"id": "sa", "parts": {"channel": {"channel": [0, 0, 1]}}}]}}})
    d = DerivedRelations(c)
    objs = {"sa": _obj((0.5, 0.0, 0.9), (0.012, 0.012, 0.06)), "sk": _obj(tool_c, (0.002, 0.002, 0.10), tool_q)}
    s = _st(0, objs, grip={"right": GripperState(held, {"sk"} if held else set())}, contacts=[("sk", "sa")])
    d.update(s)
    return s.insertions.get("sk|sa")


def test_insertion_depth_angle_side_exit():
    ins = _skewer_case((0.5, 0.0, 0.9 + 0.10 - 0.06), Q0)   # 尖端从下往上插到香肠中心偏上 4 cm…尖端在 z=1.0
    assert ins["depth_ratio"] >= 0.99 and ins["angle_deg"] < 1 and not ins["side_exit"] and ins["attached"]
    half = _skewer_case((0.5, 0.0, 0.9 - 0.10), Q0)          # 尖端刚到香肠中心：插进一半
    assert abs(half["depth_ratio"] - 0.5) < 0.02
    q = _q_axis((0, 1, 0), 60)                               # 斜 60° 插：尖端从侧面穿出
    side = _skewer_case((0.5 - 0.05, 0.0, 0.9 - 0.03), q)
    assert side["angle_deg"] > 50 and side["side_exit"]
    assert _skewer_case((0.5, 0.0, 0.9 - 0.10), Q0, held=False)["attached"]


def test_cap_on_then_latched():
    c = AssetContract({"version": "t", "categories": {
        "paper_cup": {"instances": [{"id": "cup", "parts": {"mouth": {"seat_depth_m": 0.004}}}]},
        "cup_lid": {"instances": [{"id": "lid"}]}}})
    d = DerivedRelations(c)
    cup = _obj((0.5, 0.0, 0.85), (0.04, 0.04, 0.05))          # 杯口顶面 z=0.90
    res = []
    for i, (z, tilt) in enumerate([(0.95, 0), (0.905, 0), (0.904, 12), (0.8955, 0), (0.8955, 0), (0.8955, 0),
                                   (0.8955, 0), (0.8955, 0), (0.8955, 0), (0.8955, 0)]):
        lid = _obj((0.5, 0.0, z + 0.005), (0.042, 0.042, 0.005), _q_axis((1, 0, 0), tilt))
        s = _st(i * 0.05, {"cup": cup, "lid": lid})
        d.update(s)
        res.append(s.caps.get("lid"))
    assert res[0] is None                                    # 还在上方 5 cm
    assert res[1]["on"] == "cup" and not res[1]["latched"]   # 搭上了、没压到位
    assert res[2] is None                                    # 歪了 12°：不算盖上
    assert not res[3]["latched"] and res[-1]["latched"]      # 压下 4.5 mm、保持 0.3 s 后扣上


def test_scan_once_per_pass():
    c = AssetContract({"version": "t", "categories": {
        "scan_window": {"instances": [{"id": "pos", "parts": {"window": {"derive": "world_box", "lo": [0.4, -0.1, 0.9], "hi": [0.6, 0.1, 1.1], "dir": [0, 0, 1]}}}]},
        "snack_box": {"instances": [{"id": "box", "parts": {"barcode": {"normal": [0, 0, -1]}}}, {"id": "other", "parts": {"barcode": {"normal": [0, 0, 1]}}}]}}})
    d = DerivedRelations(c)
    for i in range(80):
        t = i * 0.05
        x = 0.5 if (0.5 <= t < 1.0 or 2.0 <= t < 2.5 or 2.8 <= t < 3.2) else 1.5
        s = _st(t, {"box": _obj((x, 0.0, 1.0), (0.05, 0.03, 0.02)), "other": _obj((0.5, 0.0, 1.0), (0.05, 0.03, 0.02))})
        d.update(s)
    times = [t for o, t in s.scans if o == "box"]
    # 第一次（0.5–1.0）、第二次（2.0–2.5，离开超过 0.5 s 后再扫）；第三次与第二次只隔 0.3 s，不重复解码
    assert len(times) == 2 and abs(times[0] - 0.7) < 0.06 and abs(times[1] - 2.2) < 0.06
    assert all(o != "other" for o, _ in s.scans)             # 条码朝上（背对扫描光）：扫不到


def test_press_geometric_and_joint():
    c = AssetContract({"version": "t", "categories": {
        "microwave": {"instances": [{"id": "mw", "parts": {
            "start": {"button": True, "derive": "local_box", "lo": [0.2, -0.3, 0.1], "hi": [0.22, -0.28, 0.12]},
            "door_open": {"button": True, "unit": "m", "press_travel": 0.003}}}]}}})
    d = DerivedRelations(c)
    mw = _obj((0.0, 0.0, 0.8), (0.2, 0.3, 0.15))
    for i in range(40):
        t = i * 0.05
        tip = (0.21, -0.29, 0.91) if (0.3 <= t < 0.6 or 1.0 <= t < 1.04) else (0.5, 0.0, 1.2)
        s = _st(t, {"mw": mw}, grip={"right": GripperState(False, pos=tip)},
                joints={"mw.door_open": 0.004 if 1.5 <= t < 1.7 else 0.0})
        d.update(s)
    assert s.presses == {"mw.start": 1, "mw.door_open": 1}   # 第二次只碰了 0.04 s，不算


def test_door_latched():
    c = AssetContract({"version": "t", "categories": {"fridge": {"instances": [{"id": "f", "parts": {"door": {"joint_index": 0}}}]}}})
    d = DerivedRelations(c)
    s = _st(0, {"f": _obj((0, 0, 1), (0.3, 0.3, 0.8))}, joints={"f.door": 1.0})
    d.update(s)
    assert "f.door" in s.latched
    s = _st(0.05, {"f": _obj((0, 0, 1), (0.3, 0.3, 0.8))}, joints={"f.door": 15.0})
    d.update(s)
    assert "f.door" not in s.latched
