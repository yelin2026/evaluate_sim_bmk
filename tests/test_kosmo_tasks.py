"""Kosmo 家电店任务卡 K01–K03（specs/tasks/K0*.yaml）、谓词（bmk/kosmo_predicates.py）、layout → 绑定
（bmk/kosmo_layout.py）、成绩汇总（bmk/kosmo_metrics.py）的测试。不需要 GPU。

- layout：kosmo/layouts.py 的 15 个 layout（与任务 USD 里的 layout_json 同源）逐个生成绑定，核对目标点在目标台面上等。
- 合成轨迹：按 L0 的真实坐标造状态（橘子、购物车 entity 的朝向与资产一致），每张卡一条成功、若干条失败 / 扣分。
- 录像：tests/data/kosmo/ 两段 G1 运行器录的真实回合（2026-11-24，ART.HINGE.OPEN 绑定 Microwave，旧站位 0.70 m）：
  空跑（门 0.3°）、自检（直接把门转到 85°）。只保留了用得到的字段和 6 个物体。
"""
import json
import math
from pathlib import Path

import pytest

from bmk.composite import load_any_spec
from bmk.contract import AssetContract
from bmk.kosmo_layout import (BASKET_HI, BASKET_LO, bindings_for, convex_hull, mw_front, point_in_polygon,
                              polygon_dist, polygons_gap, read_layout, surface_at, surfaces)
from bmk.kosmo_metrics import load_states, score_episode
from bmk.scenarios._common import lerp, run
from bmk.spec import ROOT
from bmk.state import AABB, GripperState, ObjState, RobotState, WorldState
from kosmo.layouts import TASKS

CONTRACT = AssetContract.load(ROOT / "contracts/kosmo_g1.yaml")
DATA = Path(__file__).parent / "data/kosmo"
S2 = math.sqrt(0.5)
Q_UP_Y = (S2, S2, 0.0, 0.0)              # 饮料 entity：物体系 y → 世界 z（站立）
Q_CART = (0.5, 0.5, 0.5, 0.5)            # 购物车 entity（L0）：局部 x → 世界 y、y → z、z → x


def layout(task, i):
    return json.loads(json.dumps(TASKS[task][i]))      # 与 USD 里的 layout_json 一样：元组变列表


def spec(k):
    return load_any_spec(ROOT / f"specs/tasks/{k}.yaml")


# ======================= 几何与 layout 映射 =======================
def test_polygon_helpers():
    sq = [[0, 0], [1, 0], [1, 1], [0, 1]]
    assert point_in_polygon(0.5, 0.5, sq) and not point_in_polygon(1.5, 0.5, sq)
    assert polygon_dist(0.5, 0.5, sq) == 0 and abs(polygon_dist(2, 0.5, sq) - 1) < 1e-9
    assert polygons_gap(sq, [[1.5, 0], [2, 0], [2, 1], [1.5, 1]]) == pytest.approx(0.5)
    assert polygons_gap(sq, [[0.5, -1], [0.6, -1], [0.6, 2], [0.5, 2]]) == 0       # 十字相交，顶点都不在对方里
    assert sorted(map(tuple, convex_hull([(0, 0), (1, 0), (1, 1), (0, 1), (0.5, 0.5)]))) == [(0, 0), (0, 1), (1, 0), (1, 1)]
    assert mw_front(-90.0) == pytest.approx([-1, 0], abs=1e-6) and mw_front(90.0) == pytest.approx([1, 0], abs=1e-6)
    assert mw_front(180.0) == pytest.approx([0, 1], abs=1e-6)


def test_surfaces_file():
    s = surfaces()
    assert set(s) >= {"T07", "T08", "T09", "T10", "T11", "wall_counter", "island_sink"}
    for name, v in s.items():
        assert len(v["polygon"]) >= 4 and 0.7 < v["top_z"] < 1.1, name


@pytest.mark.parametrize("i", range(5))
def test_layout_microwave(i):
    L = layout("open_microwave", i)
    b = bindings_for(L)
    assert b["mw"] == "Microwave" and b["geo"]["mw_front"] == pytest.approx(mw_front(L["microwave"]["yaw"]))
    sup = surfaces()[b["geo"]["support"]]
    x, y = L["microwave"]["xy"]
    assert point_in_polygon(x, y, sup["polygon"])
    assert L["microwave"]["z"] - 0.13125 == pytest.approx(sup["top_z"], abs=0.01)   # 微波炉底面就在这个台面上
    # 机器人开局在门正前方，不在台面里
    rx, ry = L["robot_xy"]
    assert polygon_dist(rx, ry, sup["polygon"]) > 0.2


@pytest.mark.parametrize("i", range(5))
def test_layout_orange(i):
    L = layout("move_orange_to_table", i)
    b = bindings_for(L)
    g = b["geo"]
    assert b["orange"] == "Orange" and b["goal_table"] == L["table"] == g["goal_table"]
    assert point_in_polygon(*L["goal_xy"], g["goal_polygon"])               # layout 的目标点在目标台面多边形内
    assert polygon_dist(*L["goal_xy"], g["goal_polygon"]) == 0
    assert g["goal_top_z"] == pytest.approx(surfaces()[L["table"]]["top_z"], abs=0.005)
    # 出发台面（水吧台）也在家具里；起点在水吧台上、不在目标桌上
    assert len(g["furniture"]) == 2
    ox, oy = L["orange_xy"]
    assert surface_at(ox, oy) == "wall_counter"
    assert not point_in_polygon(ox, oy, g["goal_polygon"]) and point_in_polygon(ox, oy, g["furniture"][1])


def test_orange_in_contracts():
    """两个契约都有 orange 类别、实例 Orange（资产根就是刚体，prim 指根），K02 能编译绑定。"""
    from bmk.composite import CompositeJudge
    for c in ("kosmo_g1", "placeholder_geniesim"):
        ct = AssetContract.load(ROOT / f"contracts/{c}.yaml")
        assert ct.instances["Orange"].prim.endswith("/Objects/Orange")
        CompositeJudge(spec("K02"), OR_BIND, ct)


@pytest.mark.parametrize("i", range(5))
def test_layout_cart(i):
    L = layout("cart_drinks_to_cart", i)
    b = bindings_for(L)
    g = b["geo"]
    assert b["cart"] == "ShoppingCart" and [b["d1"], b["d2"], b["d3"]] == [d[0] for d in L["drinks"]]
    top = surfaces()[g["counter"]]["top_z"]
    for name, x, y, z, _yaw in L["drinks"]:
        assert point_in_polygon(x, y, g["counter_polygon"]), name
        assert z - {"Cola": 0.058}.get(name, 0.0855) == pytest.approx(top, abs=0.01)
    # L3/L4 moved from the island sink to booth tables T07/T08 (d79654d)
    assert g["counter"] == ("wall_counter", "wall_counter", "wall_counter", "T07", "T08")[i]
    assert g["basket_lo"] == BASKET_LO and g["basket_hi"] == BASKET_HI


def test_read_layout_from_usda(tmp_path):
    L = layout("move_orange_to_table", 2)
    L["note"] = "it's 后排"                          # 单引号要按 USD 字符串转义
    text = json.dumps(L, ensure_ascii=False).replace("'", "\\'")
    p = tmp_path / "L2_s7.usda"
    p.write_text(f'#usda 1.0\n(\n    customLayerData = {{\n        string layout_json = \'{text}\'\n    }}\n)\n',
                 encoding="utf-8")
    assert read_layout(str(p)) == L
    from bmk.kosmo_layout import bindings_for_usda
    out = bindings_for_usda(str(p))
    assert out["spec"] == "specs/tasks/K02.yaml" and out["bindings"]["goal_table"] == "T09"


def test_randomized_variant_layout():
    """BMK3 的随机变体：目标点、橘子的位置换成采样值，卡不用改。"""
    L = layout("move_orange_to_table", 0)
    L.update({"table": "T09", "goal_xy": [-8.30, -7.40], "goal_z": 0.7385, "orange_xy": [-3.70, -1.00]})
    g = bindings_for(L)["geo"]
    assert g["goal_table"] == "T09" and point_in_polygon(-8.30, -7.40, g["goal_polygon"])
    assert surface_at(-3.70, -1.00) == "wall_counter" and point_in_polygon(-3.70, -1.00, g["furniture"][1])
    M = layout("open_microwave", 3)
    M["microwave"].update({"xy": [-8.30, 2.60], "yaw": 70.0})
    gm = bindings_for(M)["geo"]
    assert gm["support"] == "T08" and gm["mw_front"] == pytest.approx(mw_front(70.0))


def test_cards_load():
    for k in ("K01", "K02", "K03"):
        s = spec(k)
        assert s["level"] == "task" and s["body"]["embodiments"] == ["biped"]


# ======================= 合成轨迹 =======================
def ws(t, objects, grippers=None, base=(0.0, 0.0), joints=None, step=None):
    g = grippers or {"left": GripperState(False), "right": GripperState(False)}
    return WorldState(t=round(t, 4), objects=objects, grippers=g, joints=joints or {},
                      robot=RobotState(base=(base[0], base[1], 0.0)), step=step)


def box_obj(center, half, quat=(1.0, 0.0, 0.0, 0.0)):
    return ObjState(tuple(center), AABB.around(tuple(center), tuple(half)), quat)


def score(k, bind, states):
    return score_episode(k, bind, states, CONTRACT)


# ---------------- K01 开微波炉 ----------------
MW_L0 = layout("open_microwave", 0)
MW_BIND = bindings_for(MW_L0)
MW_C = (MW_L0["microwave"]["xy"][0], MW_L0["microwave"]["xy"][1], MW_L0["microwave"]["z"])
MW_HALF = (0.207, 0.231, 0.134)


def k01_states(peak=85.0, close_at=None, touch=True, base=None, drag_cm=0.0, duration=8.0, mw_center=MW_C,
               bind=MW_BIND, walk_to=None):
    """walk_to：开局站在 layout 起点（过道上），0–1.5 s 走到 walk_to（K01 0.1.2 起开局要先走到微波炉前）。"""
    base0 = base or tuple(MW_L0["robot_xy"])
    neighbor = (-3.4943, -3.1126, 0.98)

    def f(t):
        base = lerp(base0, walk_to, min(1.0, t / 1.5)) if walk_to else base0
        u = max(0.0, min(1.0, (t - 2.0) / 1.5))
        door = peak * u
        if close_at is not None and t >= close_at:
            door = max(0.0, peak - 120 * (t - close_at))
        c = (mw_center[0] - drag_cm / 100 * u, mw_center[1], mw_center[2])
        held = touch and 1.8 <= t <= 4.0
        objs = {"Microwave": box_obj(c, MW_HALF),
                "KettleFrontLeft": box_obj(neighbor, (0.095, 0.086, 0.146))}
        g = {"left": GripperState(held, {"Microwave"} if held else set()), "right": GripperState(False)}
        return ws(t, objs, g, base=base, joints={"Microwave.door": door})
    return run(f, duration)


def test_k01_success_and_partial():
    r = score("K01", MW_BIND, k01_states())
    assert r["success"] and r["progress"] == 1.0 and r["penalties"] == []
    assert r["partial"]["door_max_deg"] == pytest.approx(85.0) and r["partial"]["touched"]
    assert r["subtasks"]["door_20"] < r["subtasks"]["door_45"] < r["subtasks"]["door_60"]


def test_k01_walk_to_microwave():
    """K01 0.1.2：开局在过道上（离门面约 0.66 m），先走 0.3 m 到微波炉前再开门：照常成功，指标记下走近了多少。"""
    sx, sy = MW_L0["robot_xy"]
    fx, fy = MW_BIND["geo"]["mw_front"]                       # 门朝向（L0 朝 -x，指向机器人）
    to = (sx - fx * 0.30, sy - fy * 0.30)                     # 朝微波炉走 0.3 m
    r = score("K01", MW_BIND, k01_states(walk_to=to))
    assert r["success"] and r["penalties"] == []
    m = r["metrics"]
    assert m["robot_start_dist_m"] == pytest.approx(0.663, abs=0.005)       # 骨盆到微波炉包围盒（门面）
    assert m["robot_min_dist_m"] == pytest.approx(0.663 - 0.30, abs=0.005)
    assert spec("K01")["t_max"] == 90 and "MOB" in spec("K01")["capabilities"]


def test_k01_touch_counts_for_progress_only():
    """门开够了但手没碰到（用手腕 / 小臂推开）：仍算成功，只少 touch 这一份进度，也不标 never_touched。"""
    r = score("K01", MW_BIND, k01_states(touch=False))
    assert r["success"] and r["progress"] == 0.75 and r["penalties"] == []
    assert not r["partial"]["touched"]
    r2 = score("K01", MW_BIND, k01_states(touch=False, peak=50.0))
    assert not r2["success"] and r2["progress"] == 0.5
    assert {"never_touched", "insufficient_opening"} <= set(r2["penalties"])


def test_k01_early_event_in_long_episode():
    """回合比 history 上限（4000 帧 = 200 s）长：开局 1.5 s 内骨盆压进台面投影，之后 260 s 门一直没开。
    判定器自己写的 failure_tags（钩子的 result.json）也要有 robot_hit_furniture：ever 每帧增量求值，不从被截断的
    history 开头回看（BMK4 报告：G1 K03 前 22 s 撞柜台，在线结果漏判）。"""
    import copy
    from bmk.composite import make_judge
    sp = copy.deepcopy(spec("K01"))
    sp["t_max"] = 400
    inside = (-3.5, -1.0)                                         # 水吧台面投影里
    states = k01_states(peak=0.0, touch=False, base=inside, walk_to=tuple(MW_L0["robot_xy"]), duration=260.0)
    assert len(states) > 4000
    j = make_judge(sp, {**MW_BIND, "difficulty": {}}, CONTRACT)
    for st in states:
        if j.step(st):
            break
    r = j.result()
    assert not r["success"] and len(j.ctx.history) == 4000 and j.ctx.history[0].t > 1.5
    assert "robot_hit_furniture" in r["failure_tags"] and "never_touched" in r["failure_tags"]


def test_k01_insufficient_opening():
    r = score("K01", MW_BIND, k01_states(peak=50.0))
    assert not r["success"] and r["progress"] == 0.75
    assert "insufficient_opening" in r["penalties"] and r["judge"]["first_failed_step"] == "door_60"
    assert r["partial"]["door_max_deg"] == pytest.approx(50.0)


def test_k01_door_must_stay_open():
    """开到 85° 后不到 1 s 又关回去：不算成功，标 door_closed_again。"""
    r = score("K01", MW_BIND, k01_states(close_at=3.6))
    assert not r["success"] and "door_closed_again" in r["penalties"]


def test_k01_microwave_dragged():
    r = score("K01", MW_BIND, k01_states(drag_cm=8.0))
    assert r["success"] and "microwave_moved" in r["penalties"]          # 成功了也扣分
    assert r["metrics"]["mw_disp_cm"] >= 5.0


def test_k01_blocked_by_robot_uses_layout_front():
    """L3：微波炉在 T08 上、门朝 +x。机器人站在门前 0.45 m（门扫过区里），门没开够 → blocked_by_robot；
    同一站位换到门背后（-x 侧）就不算挡门。"""
    L = layout("open_microwave", 3)
    b = bindings_for(L)
    c = (L["microwave"]["xy"][0], L["microwave"]["xy"][1], L["microwave"]["z"])
    front = (c[0] + 0.45, c[1])
    r = score("K01", b, k01_states(peak=30.0, base=front, mw_center=c, bind=b))
    assert "blocked_by_robot" in r["penalties"]
    behind = (c[0] - 0.45, c[1])
    r2 = score("K01", b, k01_states(peak=30.0, base=behind, mw_center=c, bind=b))
    assert "blocked_by_robot" not in r2["penalties"]
    assert "robot_hit_furniture" in r2["penalties"]                      # 门背后 0.45 m 已经在 T08 桌面投影里


def test_k01_recorded_idle():
    r = score("K01", MW_BIND, load_states(DATA / "g1_microwave_idle.jsonl.gz"))
    assert not r["success"] and r["progress"] == 0.0 and r["end_reason"] == "episode_ended"
    assert r["penalties"] == ["never_touched"]
    assert r["partial"]["door_max_deg"] < 1.0


def test_k01_recorded_selftest():
    """真实录像：门 1.5 s 起被转到 85°（3.0 s 到位），甩开的门碰到了机器人左手（旧站位 0.70 m）。
    柜体被门的反作用带着滑了 ~2 cm、转了 ~5°：不该被当成“拖动微波炉”。"""
    r = score("K01", MW_BIND, load_states(DATA / "g1_microwave_selftest_85deg.jsonl.gz"))
    assert r["success"] and r["progress"] == 1.0
    # door_60 的达成时刻 = 首次 ≥ 60°（约 2.45 s）+ 保持 1 s；goal 同时保持够 1 s 就结束回合
    assert 3.0 < r["subtasks"]["door_60"] < 4.0 and r["end_t"] == pytest.approx(r["subtasks"]["door_60"], abs=0.1)
    assert r["penalties"] == [] and 1.5 < r["metrics"]["mw_disp_cm"] < 5.0


# ---------------- K02 把橘子拿到卡座桌（0.2.0） ----------------
OR_L0 = layout("move_orange_to_table", 0)
OR_BIND = bindings_for(OR_L0)
OR_HALF = (0.037, 0.037, 0.032)
COUNTER_TOP = 0.836


def k02_states(goal_xy=tuple(OR_L0["goal_xy"]), top=OR_L0["goal_z"], drop_at=None, release=True, roll=False,
               roll_off=None, never_grab=False, bump_neighbor=False, base_into_counter=False, duration=30.0,
               start=tuple(OR_L0["orange_xy"])):
    """抓起（3 s）→ 抬 12 cm → 搬到目标桌上方 → 放下（22 s）→ 22.5 s 松手。
    roll：放下后原地滚了 90°（橘子没有朝向，仍算放好）；roll_off=(t, xyz)：t 时刻滚出台面到 xyz。"""
    from kosmo.layouts import KETTLES
    sx, sy = start
    o_start = (sx, sy, COUNTER_TOP + OR_HALF[2])
    neighbor = "KettleFrontLeft"                                    # 橘子身后那只壶（L0）
    above = (goal_xy[0], goal_xy[1], top + OR_HALF[2] + 0.15)
    rest = (goal_xy[0], goal_xy[1], top + OR_HALF[2])

    def pose(t):
        if never_grab or t < 3.0:
            return o_start, False
        if t < 4.0:
            return lerp(o_start, (o_start[0], o_start[1], o_start[2] + 0.12), t - 3.0), True
        if t < 20.0:
            return lerp((o_start[0], o_start[1], o_start[2] + 0.12), above, (t - 4.0) / 16.0), True
        if t < 22.0:
            return lerp(above, rest, (t - 20.0) / 2.0), True
        return rest, not release or t < 22.5

    def f(t):
        p, held = pose(t)
        q = (1.0, 0.0, 0.0, 0.0)
        if drop_at is not None and t >= drop_at:
            p0, _ = pose(drop_at)
            p, held = (p0[0], p0[1], OR_HALF[2]), False             # 掉到地上
        if roll and t >= 22.5:
            q = (S2, S2, 0.0, 0.0)                                   # 原地滚了 90°
        if roll_off is not None and t >= roll_off[0]:
            p = roll_off[1]
        nb = (*KETTLES[neighbor], COUNTER_TOP + 0.146)
        if bump_neighbor and t >= 3.5:
            nb = (nb[0], nb[1] - 0.04, nb[2])
        objs = {"Orange": box_obj(p, OR_HALF, q), neighbor: box_obj(nb, (0.095, 0.086, 0.146))}
        g = {"left": GripperState(False), "right": GripperState(held, {"Orange"} if held else set())}
        u = max(0.0, min(1.0, (t - 4.0) / 16.0))
        bx, by = lerp((-4.15, sy), (goal_xy[0], goal_xy[1] + 0.75), u)
        if base_into_counter and 2.0 <= t < 3.0:
            bx = -3.80                                               # 骨盆冲进水吧台投影
        return ws(t, objs, g, base=(bx, by))
    return run(f, duration)


def test_k02_success():
    r = score("K02", OR_BIND, k02_states())
    assert r["success"] and r["progress"] == 1.0 and r["penalties"] == []
    p = r["partial"]
    assert p["grasp"] and p["lifted"] and p["carried"] and p["placed"] and p["max_lift_cm"] >= 10
    m = r["metrics"]
    assert m["goal_dist_m"] == 0 and abs(m["bottom_gap_cm"]) < 0.5 and m["carry_cm"] > 300
    assert m["final_tilt_deg"] is None                                # 橘子没有朝向，不出倾斜指标


def test_k02_no_tilt_condition():
    """橘子放下后原地滚了 90°：没有朝向，照样成功（0.1.0 的保温壶这里会判 thermos_tipped）。"""
    r = score("K02", OR_BIND, k02_states(roll=True))
    assert r["success"] and r["penalties"] == []


def test_k02_still_holding():
    r = score("K02", OR_BIND, k02_states(release=False))
    assert not r["success"] and r["progress"] == 0.75 and "still_holding" in r["penalties"]


def test_k02_wrong_table():
    """放到了 T10（另一张卡座桌）上：不是目标桌 T11。"""
    r = score("K02", OR_BIND, k02_states(goal_xy=(-6.40, -7.10), top=0.733))
    assert not r["success"] and "wrong_place" in r["penalties"] and "orange_rolled_off" not in r["penalties"]
    assert r["partial"]["lifted"] and not r["partial"]["placed"]


def test_k02_dropped_on_floor():
    r = score("K02", OR_BIND, k02_states(drop_at=10.0))
    assert not r["success"] and r["end_reason"] == "violation:drop_outside"
    assert {"orange_on_floor", "violation:drop_outside"} <= set(r["penalties"])
    assert "orange_rolled_off" not in r["penalties"]
    assert r["partial"]["lifted"] and not r["partial"]["carried"]


def test_k02_rolled_off_to_floor():
    """placed 已达成（23.5 s）、成功前（24.5 s）滚下桌落地：drop_outside 当帧结束回合，仍记 orange_rolled_off。
    这时 placed 的持续检查还在 1 s 宽限内，step_lost 不成立——所以卡里用 step_done。"""
    gx, gy = OR_L0["goal_xy"]
    r = score("K02", OR_BIND, k02_states(roll_off=(24.0, (gx + 1.0, gy, OR_HALF[2]))))
    assert not r["success"] and r["end_reason"] == "violation:drop_outside"
    assert {"orange_rolled_off", "orange_on_floor"} <= set(r["penalties"])
    assert r["partial"]["placed"] and r["judge"]["checkpoints"][-1]["lost"] == 0


def test_k02_rolled_off_onto_seat():
    """滚出台面落到卡座座椅（离地 0.45 m）上：没落地、不致命，到时限失败，记 orange_rolled_off。"""
    gx, gy = OR_L0["goal_xy"]
    r = score("K02", OR_BIND, k02_states(roll_off=(24.0, (gx, gy + 0.9, 0.45 + OR_HALF[2])), duration=40.0))
    assert not r["success"] and "orange_rolled_off" in r["penalties"] and "orange_on_floor" not in r["penalties"]
    assert r["partial"]["placed"] and r["progress"] == 1.0


def test_k02_never_grasped():
    r = score("K02", OR_BIND, k02_states(never_grab=True, duration=8.0))
    assert r["progress"] == 0.0 and "never_grasped" in r["penalties"]


def test_k02_penalties_on_success():
    """成功了也要记扣分：碰动橘子身后的壶 4 cm、骨盆撞进水吧台投影。"""
    r = score("K02", OR_BIND, k02_states(bump_neighbor=True, base_into_counter=True))
    assert r["success"]
    assert {"others_disturbed", "robot_hit_furniture"} <= set(r["penalties"]) and r["push_events"] == 1


def test_k02_all_layouts_success():
    """同一张卡，5 个 layout 各造一条把橘子放到各自目标桌的轨迹，都判成功；放到 L0 的目标桌上则都失败（L0 自己除外）。"""
    for i in range(5):
        L = layout("move_orange_to_table", i)
        b = bindings_for(L)
        kw = dict(start=tuple(L["orange_xy"]))
        assert score("K02", b, k02_states(goal_xy=tuple(L["goal_xy"]), top=L["goal_z"], **kw))["success"], L["name"]
        wrong = score("K02", b, k02_states(goal_xy=tuple(OR_L0["goal_xy"]), top=OR_L0["goal_z"], **kw))
        assert wrong["success"] == (L["table"] == "T11"), L["name"]


# ---------------- K03 推车装饮料 ----------------
CART_L0 = layout("cart_drinks_to_cart", 0)
CART_BIND = bindings_for(CART_L0)
CART_START = (-4.15, 0.54, 0.413)
CART_END = (-4.15, -0.60, 0.413)
DRINK_HALF = {"GrapeJuice": 0.0855, "OrangeJuice": 0.0855, "Cola": 0.058}


def cart_world(cart_pos, q, local):
    from bmk.state import quat_rotate
    d = quat_rotate(q, local)
    return tuple(a + b for a, b in zip(cart_pos, d))


def k03_states(n_in=3, drop_third=False, cart_q=Q_CART, cart_end=CART_END, tip_cart=False, ram=False,
               outside_slot=False, duration=None):
    """0–10 s 推车到吧台边；之后每瓶 10 s：抓起、抬高、移到车筐上方、放下（躺着）、松手。"""
    slots = [(-0.20, 0.10, 0.0), (0.0, 0.10, 0.0), (0.20, 0.10, 0.0)]     # 车筐局部系（x 沿车长、y 高、z 沿车宽）
    if outside_slot:
        slots[2] = (0.395, 0.10, 0.0)                                    # 越过前挡板，在车的包围盒里但不在车筐里
    drinks = [(n, x, y, z) for n, x, y, z, _ in CART_L0["drinks"]]
    duration = duration or 10.0 + 10.0 * 3 + 4.0

    def cart_at(t):
        u = max(0.0, min(1.0, (t - 1.0) / 8.0))
        if ram:
            u = max(0.0, min(1.0, (t - 1.0) / 1.0))
            p = lerp((-5.0, -0.44, 0.413), (-3.839 - 0.224, -0.44, 0.413), u)   # 横着以 ~0.94 m/s 冲向吧台，停在贴边处
            return p, cart_q
        p = lerp(CART_START, cart_end, u)
        q = cart_q
        if tip_cart and t >= 35.0:
            q = (math.cos(math.radians(15)), math.sin(math.radians(15)), 0.0, 0.0)   # 绕 x 转 30°
        return p, q

    def f(t):
        cp, cq = cart_at(t)
        objs = {"ShoppingCart": box_obj(cp, (0.224, 0.413, 0.41), cq)}
        g = {"left": GripperState(t < 9.5 and t >= 0.5, {"ShoppingCart"} if 0.5 <= t < 9.5 else set()),
             "right": GripperState(False)}
        for k, (name, x, y, z) in enumerate(drinks):
            t0 = 10.0 + 10.0 * k
            h = DRINK_HALF[name]
            start = (x, y, z)
            target = cart_world(cp, cq, slots[k])
            above = (target[0], target[1], 1.05)
            held = False
            q, half = Q_UP_Y, (0.03, 0.03, h)
            if k >= n_in or t < t0 + 1.0:
                p = start
            elif t < t0 + 2.0:
                p, held = lerp(start, (x, y, z + 0.08), t - t0 - 1.0), True
            elif t < t0 + 5.0:
                p, held = lerp((x, y, z + 0.08), above, (t - t0 - 2.0) / 3.0), True
            elif t < t0 + 6.0:
                p, held = lerp(above, target, t - t0 - 5.0), True
                q, half = (1.0, 0.0, 0.0, 0.0), (0.03, h, 0.03)
            else:
                p, held = target, t < t0 + 6.5
                q, half = (1.0, 0.0, 0.0, 0.0), (0.03, h, 0.03)
                if drop_third and k == 2:
                    p = (x - 0.5, y, 0.03)                                # 第三瓶掉在吧台前的地上
            objs[name] = box_obj(p, half, q)
            if held:
                g["right"] = GripperState(True, {name})
        bx, by = lerp((-4.15, 1.2), (-4.05, -0.44), max(0.0, min(1.0, (t - 1.0) / 8.0)))
        return ws(t, objs, g, base=(bx, by))
    return run(f, duration)


def test_k03_success():
    r = score("K03", CART_BIND, k03_states())
    assert r["success"] and r["progress"] == 1.0, r["judge"]
    p = r["partial"]
    assert p["cart_held"] and p["cart_at_counter"] and p["drinks_grasped"] == p["drinks_lifted"] == 3
    assert p["drinks_placed"] == 3 and p["drinks_in_cart"] == 3
    assert r["penalties"] == [] and r["metrics"]["cart_max_tilt_deg"] < 1


def test_k03_two_of_three():
    r = score("K03", CART_BIND, k03_states(n_in=2))
    assert not r["success"] and r["partial"]["drinks_in_cart"] == 2
    assert r["progress"] == pytest.approx(8 / 11, abs=1e-3)
    assert "not_all_in_cart" in r["penalties"] and r["judge"]["first_failed_step"] == "grasp_3"


def test_k03_drink_dropped_on_floor():
    r = score("K03", CART_BIND, k03_states(drop_third=True))
    assert not r["success"] and r["end_reason"] == "violation:drop_outside"
    assert "drink_on_floor" in r["penalties"] and r["partial"]["drinks_in_cart"] == 2


def test_k03_local_frame_follows_cart_yaw():
    """购物车转了 90°（车长沿世界 x）：车筐按车的局部系判，照样成功。"""
    yaw90 = (math.cos(math.radians(45)), 0.0, 0.0, math.sin(math.radians(45)))
    q = tuple(a for a in _qmul(yaw90, Q_CART))
    r = score("K03", CART_BIND, k03_states(cart_q=q, cart_end=(-4.30, -0.60, 0.413)))
    assert r["success"], r["judge"]


def _qmul(a, b):
    w1, x1, y1, z1 = a
    w2, x2, y2, z2 = b
    return (w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2, w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2, w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2)


def test_k03_outside_basket_not_counted():
    """第三瓶放在前挡板外侧（车的包围盒里、车筐外）：不算在车里。"""
    r = score("K03", CART_BIND, k03_states(outside_slot=True))
    assert not r["success"] and r["partial"]["drinks_in_cart"] == 2


def test_k03_cart_tipped():
    r = score("K03", CART_BIND, k03_states())
    assert "cart_tipped" not in r["penalties"]
    r = score("K03", CART_BIND, k03_states(tip_cart=True))
    assert not r["success"] and "cart_tipped" in r["penalties"] and r["metrics"]["cart_max_tilt_deg"] > 25


def test_k03_cart_rammed_into_counter():
    r = score("K03", CART_BIND, k03_states(ram=True, n_in=0, duration=6.0))
    assert "cart_hit_counter" in r["penalties"] and r["metrics"]["cart_max_speed_mps"] > 0.3
    r = score("K03", CART_BIND, k03_states(n_in=0, duration=12.0))          # 慢慢推过去不算撞
    assert "cart_hit_counter" not in r["penalties"] and r["partial"]["cart_at_counter"]


def test_k03_long_episode_keeps_early_events():
    """回合比判定器的历史上限（4000 帧 = 20 Hz 下 200 s）长时，开头撞柜台、车的速度仍要算进扣分和指标
    （BMK7 运行 20261125_163841：300 s 回合，车在前 22 s 被推动，cart_max_speed_mps 曾是 0）。"""
    r = score("K03", CART_BIND, k03_states(ram=True, n_in=0, duration=260.0))        # 20 Hz：5200 帧
    assert len(r["judge"]["checkpoints"]) == 11 and r["end_t"] == pytest.approx(260.0, abs=0.1)
    assert "cart_hit_counter" in r["penalties"] and r["metrics"]["cart_max_speed_mps"] > 0.3


def test_k03_not_at_counter():
    r = score("K03", CART_BIND, k03_states(n_in=0, cart_end=(-4.15, 2.0, 0.413), duration=12.0))
    assert "cart_not_at_counter" in r["penalties"] and not r["partial"]["cart_at_counter"]


def test_k01_door_swing_uses_closed_door_box():
    """门开到 50°（没开够）时包围盒把门板包进去、正面外移 30 cm；站在 L0 操作位（0.87 m）的机器人碰过门，
    不能因为包围盒变大就被判“挡门”。"""
    def grow(states):
        out = []
        for s in states:
            door = s.joints["Microwave.door"]
            o = s.objects["Microwave"]
            ext = 0.30 * min(1.0, door / 50.0)
            box = AABB((o.aabb.lo[0] - ext, o.aabb.lo[1], o.aabb.lo[2]), o.aabb.hi)
            s.objects["Microwave"] = ObjState(o.pos, box, o.quat)
            out.append(s)
        return out
    r = score("K01", MW_BIND, grow(k01_states(peak=50.0)))
    assert not r["success"] and "blocked_by_robot" not in r["penalties"]


def test_time_limit_counts_control_steps():
    """t_max 按控制步数：策略每秒只走 15 个控制步（control_hz 30）时，90 s 的时限要到仿真 180 s 才用完。"""
    def f(t):
        s = k01_states(peak=0.0, touch=False, duration=0.0)[0]
        s.t, s.step = round(t, 4), int(t * 15)
        return s
    states = run(f, 150.0)
    assert score("K01", MW_BIND, states)["end_reason"] == "timeout"                      # 不给 control_hz：按仿真时间 90 s
    r = score_episode("K01", MW_BIND, states, AssetContract.load(ROOT / "contracts/kosmo_g1.yaml"), control_hz=30.0)
    assert r["end_reason"] == "episode_ended" and r["judge"]["t_max_steps"] == 2700
