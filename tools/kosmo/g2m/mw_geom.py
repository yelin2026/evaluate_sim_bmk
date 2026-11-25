"""移动版 G2（genie_sim g2crsb90d）开微波炉 5 个布局的几何：微波炉位姿、门 / 把手轨迹、站位、起点。
生成脚本（build_open_microwave.py）、参考解（ref_open_microwave.py）、离线可达核对（reach_open_microwave.py）共用；不依赖 pxr。

布局原则（用户为智元 G2 定的例外，只写在 G2 自己的脚本里，不改 kosmo/layouts.py）：5 个布局的微波炉都在水吧台上、物理固定。
水吧台可放的地方（2026-11-25 核对，见 build_open_microwave.py 的 check_footprint）：layouts.py 头部写的空闲带 x[-3.80,-3.55]
只有 0.25–0.29 m 深，放不下 0.40 m 深的微波炉；空闲带后面（吊柜下面，射线探测看不到）扫描网格里摆满了货品，
台面全深都空着的只有两段：L0 原位一带（y -3.0 ~ -2.4，朝向 -120° ~ -60° 都放得下）和 y -0.4 ~ 0.7（只能贴前沿放、
朝向 ±12° 以内）。所以 L1/L2 在 L0 一带换朝向，L3/L4 在中段换位置。
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation as R

MW_HALF_H = 0.13125                    # 微波炉原点 = 包围盒中心
MW_HALF_X, MW_HALF_Y = 0.2235, 0.198   # 资产局部系半宽（x）、半深（y，门在 -y 面）
COUNTER_EDGE = -3.839                  # 水吧台前沿 x
# 过道西侧的边（地面以上 0.12–1.6 m 的扫描网格占用，build_open_microwave.occupancy 2026-11-25 核对）：
#   岛台侧翼 x -4.646 只到 y -2.95（bmk.kosmo_layout 的 island_wing 多边形写到 -2.065，与扫描不符：-2.9 往北是空地）；
#   y -2.95 ~ -2.70 在 x -4.95 一线有低矮杂物；再往北到岛台水槽侧 x -5.35
WEST = [(-2.95, -4.646), (-2.70, -4.93), (9.0, -5.33)]
CHASSIS_HALF = (0.33, 0.31)            # G2 底盘半长 / 半宽（轮心 ±0.23/±0.22，轮半径 0.07）

# L0 原位的几何（世界系），换到资产局部系：门轴、把手竖杆中心（ref_server.plan_microwave 同一组数）
MW0 = np.array([-3.427, -2.745, 0.96795]); MW0_YAW = -90.0
HINGE0 = np.array([-3.604, -2.527, 0.985])
HANDLE0 = np.array([-3.6135, -2.854, 0.985])

# 机器人初始姿态 = genie_sim open_the_door_g2_90d（OPEN_THE_DOOR_G2_90D_STATES）
BODY = [-0.6981123166979405, 1.3523379066598955, -0.6, 0.0, 0.0]
HEAD = [0.0, 0.0, 0.34921301919614245]
INIT_ARM = [1.7323838256725361, -1.4511636983067924, -1.5990512941697577, -1.8002556445282796, -0.2202215732473698,
            0.004033890103143022, 0.0007744206133841417,
            -1.7281721695666301, -1.4470093667433506, 1.6010198229527115, -1.79933501637105, 0.2221582239920755,
            -0.001358531735271221, -0.0006869357715750387]


def rz(deg):
    return R.from_euler("z", deg, degrees=True)


def mw_front(yaw_deg):
    """门朝向（单位向量，世界系），同 kosmo/layouts.py::mw_front：L0（-90°）朝 -X"""
    a = math.radians(yaw_deg + 90.0)
    return np.array([-math.cos(a), -math.sin(a)])


# 每个布局：微波炉中心 xy、资产 yaw；stance = 操作站位（x, y, yaw°）；start = 回合起点（x, y, yaw°）。
# 站位：reach_open_microwave.py --sweep 扫出的全程可达站位里，邻域（±5 cm、±10°）里可达站位最多的那个（底盘停偏几厘米也能开门）。
#   机器人都站在门的左前方、身子朝右偏 0–45°：门开到 60–85° 时把手转到机器人左前方，左手手指朝右，人退后、侧过来才够得着。
# 起点：G1 版（layouts.py::mw_layout）一开局就站在门前 0.87 m，所以改成沿墙过道上离站位 2.4–2.6 m、面朝过道方向（朝微波炉走），
#   要先走过去再转身；L0–L2 从北边（过道中段）往南走，L3/L4 从南边（岛台侧翼旁）往北走。站位在微波炉哪一侧，起点就在
#   哪一侧：L4 起初从北头走过来，路线经过门前，手把门带开了 25–30°（2026-11-25 P110），改成从南边来。
#   起点和沿途都在过道里（底盘转身半径 0.45 m 碰不到台面 / 岛台），机器人可以原地转身。
LAYOUTS = [
    {"name": "L0", "xy": (-3.427, -2.745), "yaw": -90.0, "note": "水吧台原位（扫描时的位置），门朝过道",
     "stance": (-4.415, -2.645, -25.0), "start": (-4.40, -0.15, -90.0)},
    {"name": "L1", "xy": (-3.550, -2.710), "yaw": -120.0, "note": "水吧台原位一带，往前挪 12 cm、门向 +y（过道北边）偏 30°",
     "stance": (-4.410, -2.210, -45.0), "start": (-4.40, 0.30, -90.0)},
    {"name": "L2", "xy": (-3.580, -2.700), "yaw": -100.0, "note": "水吧台原位一带，往前挪 15 cm、门向 +y 偏 10°",
     "stance": (-4.555, -2.460, -30.0), "start": (-4.45, 0.10, -90.0)},
    {"name": "L3", "xy": (-3.640, 0.440), "yaw": -90.0, "note": "水吧台中段（水槽左侧），贴台面前沿，门朝过道",
     "stance": (-4.590, 0.415, -5.0), "start": (-4.40, -2.10, 90.0)},
    {"name": "L4", "xy": (-3.570, -0.160), "yaw": -70.0, "note": "水吧台中段，贴台面前沿、门向 -y（过道南边）偏 20°",
     "stance": (-4.460, -0.500, 12.0), "start": (-4.30, -2.80, 90.0)},
]


APPROACH = 0.70      # 最后这段边走边转（m）


def base_path(lay, start):
    """起点到站位之间的底盘路点（不含站位）：先保持起点朝向（面朝走的方向）直走到站位前 APPROACH 处，最后一段平移和
    转身同时做完（参考解按剩余距离比例限转角）。2026-11-25 P110：起点原地先转成面朝台面再侧着走时，L4 的路线从微波炉门前
    经过，伸向台面一侧的左手把门带开 25–30°。"""
    sx, sy, syaw = start
    tx, ty, _ = stance(lay)
    d = math.hypot(tx - sx, ty - sy)
    if d <= APPROACH:
        return []
    u = (d - APPROACH) / d
    return [(sx + (tx - sx) * u, sy + (ty - sy) * u, syaw)]


def local_to_world(lay, p_local):
    c = np.array([*lay["xy"], 0.0])
    return c + rz(lay["yaw"]).apply(p_local)


def mw_center(lay, surface_z=0.8367):
    return np.array([*lay["xy"], surface_z + MW_HALF_H])


def hinge_handle(lay):
    """该布局的门轴、把手（世界系）：L0 几何按微波炉位姿平移旋转（同 ref_server.plan_microwave）。"""
    c = mw_center(lay, lay.get("surface_z", 0.8367))
    Ry = rz(lay["yaw"] - MW0_YAW)
    return c + Ry.apply(HINGE0 - MW0), c + Ry.apply(HANDLE0 - MW0), Ry


def frame(z, x):
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(x, float)
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


# G2 · 90d 平行夹爪的两指沿夹爪中心系 y 轴开合（URDF：gripper_base 相对 arm_end 绕 z 转 90°，手指装在 base 的 ±x 上）；
# ref_server 按 OmniPicker 写的姿态是 x 轴开合。2026-11-25 P110 实测照搬时两指上下张开、指尖顶在把手杆正面，停在杆前 3–4.5 cm
GRIP_ROLL = R.from_euler("z", 90, degrees=True)


def door_pose(lay, th):
    """门开 th 度时把手竖杆中心（世界系）与夹爪中心姿态（手指 z = 门法向朝里，两指开合方向 y 沿门面水平，从两侧捏竖杆）。"""
    hinge, h0, Ry = hinge_handle(lay)
    q = rz(-th) * Ry
    return hinge + rz(-th).apply(h0 - hinge), frame(q.apply([1, 0, 0]), q.apply([0, 1, 0])) * GRIP_ROLL


def default_stance(lay, d=0.80):
    f = mw_front(lay["yaw"])
    x, y = lay["xy"][0] + f[0] * d, lay["xy"][1] + f[1] * d
    return (x, y, math.degrees(math.atan2(-f[1], -f[0])))


def stance(lay):
    return tuple(lay["stance"]) if lay.get("stance") else default_stance(lay)


def chassis_corners(robot):
    x, y, yaw = robot
    hx, hy = CHASSIS_HALF
    return [np.array([x, y]) + rz(yaw).apply([sx * hx, sy * hy, 0])[:2] for sx in (-1, 1) for sy in (-1, 1)]


def west_edge(y):
    return next(x for y1, x in WEST if y < y1)


def stance_free(robot, clear=0.02):
    """底盘矩形（四边上取点）不碰水吧台前沿、不碰过道西侧（岛台侧翼 / 杂物 / 岛台水槽侧）。"""
    x, y, yaw = robot
    hx, hy = CHASSIS_HALF
    pts = [np.array([x, y]) + rz(yaw).apply([u * hx, v * hy, 0])[:2]
           for u in np.linspace(-1, 1, 9) for v in np.linspace(-1, 1, 9) if abs(u) == 1 or abs(v) == 1]
    return all(p[0] < COUNTER_EDGE - clear and p[0] > west_edge(p[1]) + clear for p in pts)
