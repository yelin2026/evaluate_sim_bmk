"""Layout specs: 3 tasks x 5 layouts on the Kosmo scene (world frame, metres, degrees).

Free placement areas come from free_space_probe.py (tasks/free_space.json):
  wall counter (水吧台) z=0.836, free strip x[-3.80,-3.55] for y[-3.2, 1.9] except the sink (y 1.1-1.5)
  island sink side z=1.094, free strip x[-5.70,-5.45] for y[-0.6, 3.6] except its sink (y 2.9-3.3)
  booth tables T07 z=0.750, T08 0.757, T09 0.7385, T10 0.733, T11 0.723 (almost fully free)
L0 of every task = the layout already shown in the first videos.
"""
import math

WALL_Z = 0.836
ISLAND_Z = 1.094
TABLE_Z = {"T07": 0.750, "T08": 0.757, "T09": 0.7385, "T10": 0.733, "T11": 0.723}
MW_HALF_H = 0.13125      # microwave origin is its bbox centre
MW_STANCE = 0.87         # robot pelvis distance from the microwave centre (L0 first version used 0.72:
                         # the door at ~85 deg hit the left hand, found by the G1 eval runner)
MW_HANDLE_SHIFT = 0.10   # robot shifted towards the handle side (away from the hinge / door swing)


def mw_front(yaw_deg):
    """unit vector the microwave door faces, for the asset yaw (L0: -90 deg -> -X)"""
    a = math.radians(yaw_deg + 90.0)
    return (-math.cos(a), -math.sin(a))


def mw_layout(name, xy, z_surface, yaw, note):
    fx, fy = mw_front(yaw)
    lx, ly = -fy, fx  # left of the door normal = handle side (hinge is on the right, e.g. +y for L0)
    rx = xy[0] + fx * MW_STANCE + lx * MW_HANDLE_SHIFT
    ry = xy[1] + fy * MW_STANCE + ly * MW_HANDLE_SHIFT
    ryaw = math.degrees(math.atan2(-fy, -fx))  # face the microwave front
    return {"name": name, "note": note,
            "microwave": {"xy": xy, "z": z_surface + MW_HALF_H, "yaw": yaw},
            "robot_xy": (round(rx, 3), round(ry, 3)), "robot_yaw_deg": round(ryaw, 1)}


OPEN_MICROWAVE = [
    mw_layout("L0", (-3.427, -2.745), 0.8367, -90.0, "水吧台原位（扫描时的位置）"),
    mw_layout("L1", (-4.28, -7.00), TABLE_Z["T11"], 180.0, "沿墙卡座右桌 T11，门朝通道"),
    mw_layout("L2", (-6.40, -7.00), TABLE_Z["T10"], 180.0, "沿墙卡座中桌 T10，门朝通道"),
    mw_layout("L3", (-8.10, 2.45), TABLE_Z["T08"], 90.0, "独立卡座桌 T08，门朝 +X"),
    mw_layout("L4", (-8.10, -2.20), TABLE_Z["T07"], 90.0, "独立卡座桌 T07，门朝 +X"),
]

# thermos ("kettle" asset, origin 0.145 above its bottom); robot starts facing the counter in front of it
KETTLE_OFF = 0.1447
KETTLES = {"KettleFrontLeft": (-3.4943, -3.1126), "KettleFrontRight": (-3.4789, -3.2480),
           "KettleRearLeft": (-3.3389, -3.1104), "KettleRearRight": (-3.3257, -3.2609)}
TABLE_GOAL = {  # goal point on the table + camera eye that looks at it from the open end
    "T11": ((-4.28, -7.05), (-4.30, -5.75, 1.55)),
    "T10": ((-6.40, -7.10), (-6.42, -5.75, 1.55)),
    "T09": ((-8.45, -7.10), (-8.47, -5.75, 1.55)),
    "T07": ((-8.40, -2.20), (-7.05, -2.22, 1.60)),
    "T08": ((-8.40, 2.45), (-7.05, 2.43, 1.60)),
}


def th_layout(name, kettle, table, note, move_to=None):
    kx, ky = move_to if move_to else KETTLES[kettle]
    goal, cam = TABLE_GOAL[table]
    return {"name": name, "note": note, "thermos": kettle, "thermos_xy": (kx, ky) if move_to else None,
            "table": table, "goal_xy": goal, "goal_z": TABLE_Z[table], "table_cam": cam,
            "robot_xy": (-4.15, round(ky, 3)), "robot_yaw_deg": 0.0}


MOVE_THERMOS = [
    th_layout("L0", "KettleFrontLeft", "T11", "前排左侧保温杯 → 沿墙卡座右桌 T11"),
    th_layout("L1", "KettleFrontRight", "T10", "前排右侧保温杯 → 沿墙卡座中桌 T10"),
    # rear-row kettles sit behind the front ones and are out of G1 reach (BMK2 offline IK + collision
    # search), so L2/L3 move them to free counter spots in front of the robot (checked in free_space.json)
    th_layout("L2", "KettleRearLeft", "T09", "后排左侧保温杯挪到水吧台微波炉左侧 → 沿墙卡座左桌 T09", move_to=(-3.66, -2.32)),
    th_layout("L3", "KettleRearRight", "T07", "后排右侧保温杯挪到水吧台中段 → 独立卡座桌 T07", move_to=(-3.66, -0.80)),
    th_layout("L4", "KettleFrontLeft", "T08", "保温杯挪到水吧台中段 → 独立卡座桌 T08", move_to=(-3.68, 0.30)),
]

# K02 v0.2 (user decision 2026-11-25): an orange instead of the thermos (pinching the kettle handle was too hard).
# The orange (assets/fruit/orange/orange.usd, 7.4x7.4x6.4 cm, origin at its centre, bottom 0.0325 below) sits on
# the wall counter ~0.25 m in from the aisle edge (x=-3.66): L0/L1 right in front of the front-row kettle that was
# grasped before; L2-L4 on the free spots the moved kettle used (reach-checked by BMK2). All kettles stay home.
ORANGE_HALF = 0.0325


def or_layout(name, xy, table, note):
    goal, cam = TABLE_GOAL[table]
    return {"name": name, "note": note, "orange_xy": xy, "orange_z": round(WALL_Z + ORANGE_HALF + 0.001, 4),
            "table": table, "goal_xy": goal, "goal_z": TABLE_Z[table], "table_cam": cam,
            "robot_xy": (-4.15, round(xy[1], 3)), "robot_yaw_deg": 0.0}


MOVE_ORANGE = [
    or_layout("L0", (-3.66, -3.11), "T11", "水吧台前排左侧壶前方的橘子 → 沿墙卡座右桌 T11"),
    or_layout("L1", (-3.66, -3.25), "T10", "水吧台前排右侧壶前方的橘子 → 沿墙卡座中桌 T10"),
    or_layout("L2", (-3.66, -2.32), "T09", "水吧台微波炉左侧的橘子 → 沿墙卡座左桌 T09"),
    or_layout("L3", (-3.66, -0.80), "T07", "水吧台中段的橘子 → 独立卡座桌 T07"),
    or_layout("L4", (-3.68, 0.30), "T08", "水吧台中段靠水槽一侧的橘子 → 独立卡座桌 T08"),
]

# task 3: the robot walks with the cart along an aisle (walk_yaw), stops, turns to face the counter
# (face_yaw); the cart then sits on the robot's right side. Drinks: (name, x, y, yaw)
BOTTLE_HALF = {"GrapeJuice": 0.0855, "OrangeJuice": 0.0855, "Cola": 0.0580}


def cart_layout(name, note, surface_z, drinks, start, goal, walk_yaw, face_yaw, final):
    return {"name": name, "note": note,
            "drinks": [(n, x, y, surface_z + BOTTLE_HALF[n] + 0.001, yaw) for n, x, y, yaw in drinks],
            "start": start, "goal": goal, "walk_yaw": walk_yaw, "face_yaw": face_yaw, "final": final,
            "robot_xy": start, "robot_yaw_deg": walk_yaw}


CART_DRINKS = [
    # L0-L2 starts: the cart (0.66 m ahead) must start > 0.9 m from the drinks centre, else K03 cart_at_counter
    # (near_point drinks_xy 0.9 m) is met at t=0 (BMK7: L2 1.3 s for a standing-still policy). Now 1.17-1.23 m.
    cart_layout("L0", "水吧台中段（首版）", WALL_Z,
                [("GrapeJuice", -3.70, -0.24, 0), ("OrangeJuice", -3.70, -0.44, 0), ("Cola", -3.70, -0.64, 0)],
                (-4.15, 1.45), (-4.15, -0.44), -90.0, 0.0, (-4.05, -0.44)),
    cart_layout("L1", "水吧台靠微波炉一侧，可乐在左、间距不等", WALL_Z,
                [("Cola", -3.68, -1.22, 0), ("GrapeJuice", -3.72, -1.45, 35), ("OrangeJuice", -3.66, -1.63, -50)],
                (-4.15, 0.45), (-4.15, -1.43), -90.0, 0.0, (-4.05, -1.43)),
    cart_layout("L2", "水吧台水槽一侧，起点更远", WALL_Z,
                [("OrangeJuice", -3.70, 0.58, 80), ("Cola", -3.66, 0.78, 0), ("GrapeJuice", -3.72, 0.96, -30)],
                (-4.15, 2.60), (-4.15, 0.78), -90.0, 0.0, (-4.05, 0.78)),
    # L3/L4 were on the 1.09 m island sink side: at shoulder height for the fixed-base G1, 6 rounds of fixes
    # never made them reliable (reach limit, 1-3 cm tracking error bumps the drinks). Moved to the two
    # independent booth tables (0.75 m, open +x end on the aisle at x~-7.5), user decision 2026-11-25.
    # Start x -7.38 (not -7.52): the booth backrest beside the start reaches x=-7.65; at -7.52 the READY left arm and the
    # cart started 8-37 mm inside it (BMK3 base check); L4 -7.30: a ledge at y~1.30 reaches x=-7.55. The push runs slightly
    # diagonal to the goal at x=-7.52.
    cart_layout("L3", "独立卡座桌 T07 桌端，从卡座间通道推过来", TABLE_Z["T07"],
                [("GrapeJuice", -8.00, -2.15, 0), ("OrangeJuice", -8.00, -2.35, 20), ("Cola", -8.00, -2.55, 0)],
                (-7.38, -4.05), (-7.52, -2.45), 90.0, 180.0, (-7.62, -2.45)),  # stance 0.10 left of centre: cola reach
    cart_layout("L4", "独立卡座桌 T08 桌端，饮料顺序打乱", TABLE_Z["T08"],
                [("Cola", -8.00, 2.80, 0), ("GrapeJuice", -8.00, 2.60, -60), ("OrangeJuice", -8.00, 2.40, 0)],
                (-7.30, 1.00), (-7.52, 2.60), 90.0, 180.0, (-7.62, 2.60)),
]

# move_thermos_to_table (MOVE_THERMOS) is retired from the BMK (K02 v0.2); kept above for the old scenes
TASKS = {"open_microwave": OPEN_MICROWAVE, "move_orange_to_table": MOVE_ORANGE, "cart_drinks_to_cart": CART_DRINKS}
