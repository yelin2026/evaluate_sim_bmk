"""kosmo K02"移保温壶"→ genie_sim 移动底盘 G2（g2crsb90d：平台 g2_crsb_90d，G2_crsB_90d_wbc.json，free_base）的 5 个布局。

生成（每个布局 i = 0..4）：
  genie_sim 任务 g2m_manip_kosmo_move_thermos_l<i>（sub_task kosmo_g2m_move_thermos_l<i>，和固定底盘版 kosmo_move_thermos_l<i> 分开）：
    config/g2m_manip_kosmo_move_thermos_l<i>.yaml、benchmark/config/eval_tasks/kosmo_g2m_thermos_l<i>.json、
    benchmark/config/llm_task/kosmo_g2m_move_thermos_l<i>/0/（物体都在背景里，前景为空）、
    robot_init_states.py 里"# kosmo G2m move_thermos"那一段（初始姿态 KOSMO_G2M_THERMOS_STATES）
  场景外壳 genie_sim_assets/background/kosmo_appliances/genie_g2/g2m_move_thermos_l<i>.usda（叠加 genie_g2/background.usda，按布局挪壶）
  判定绑定 + 参考解路线 → configs/kosmo_g2m/move_thermos.json（字段同 configs/kosmo_g2/manifest.json，另加 platform、plan）

布局（G2 的例外只写在这里，不改 kosmo/layouts.py 和判定卡）：
  壶的位置、目标卡座桌、目标点照 layouts.py 的 MOVE_THERMOS / TABLE_GOAL；挪过位置的壶（L2–L4）朝向 15.6°，同 G1 版任务
  （kosmo/build_tasks.py）。判定绑定直接用 bmk.kosmo_layout.bindings_for（G1 版绑定：目标台面 = 卡座桌多边形）。
  起点 = G1 版起点的 y、朝向 0°，x 从 -4.15 挪到过道中线 -4.23：G2 底盘外壳 x -0.375~+0.382、y ±0.318，-4.15 时前沿顶进
  水吧台柜体立面（x≈-3.80，台面伸到 -3.839、高 0.836）约 3 cm；-4.23 时前沿离柜体 5 cm，后沿离岛台侧翼下的框（x≈-4.66，
  只在 y -3.72~-2.96）约 5 cm（碰撞网格栅格化核对：tools/kosmo/g2m/route_check_move_thermos.py）。
  初始姿态：腰 / 头同 open_the_door（OPEN_THE_DOOR_G2_90D_STATES），手臂换成"收手"：open_the_door 原手臂姿态两只夹爪中心在
  底座前 0.62 m、高 0.85 m，站在水吧台前双手正好压在台面里；G2_STATES_1（固定底盘版）夹爪在前 0.60 m、高 1.12 m，L0 时左手在
  微波炉顶上。收手姿态夹爪中心在底座前 0.38 m、高 1.09 m（台面以上 0.25 m）、手指斜向上 40°。
  抓取站位、搬运位姿、桌前站位、放置点由离线可达扫描选定（tools/kosmo/g2m/reach_move_thermos.py --sweep），写在 PLAN 里。
  路线：岛台（侧翼 + 中段 + 水槽）从 y -3.75 到 +3.75 连成一条，中间不能横穿；水吧台过道只有 0.81–0.92 m 宽（G2 底盘长 0.76 m、
  对角半径 0.50 m），过道里只能朝向 0° 横移。所以一律先沿过道往南走到 y -4.80（卡座区前的大片空地，y -3.9~-6.5），
  在空地上转身，再走到桌子开口端前。T07/T08 走岛台和独立卡座之间的纵向通道 x -7.05（同 G1 版路线）。

在 geniesim4 容器里跑（要 pxr）：python3 $MSS_CTR/tools/kosmo/g2m/build_move_thermos.py
"""
import json
import math
import os
import re
import sys
from pathlib import Path

from pxr import Gf, Sdf

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "kosmo"))
import layouts as LAYOUTS                       # noqa: E402
from bmk.kosmo_layout import bindings_for, surfaces  # noqa: E402

GS = Path(os.environ.get("GS_PKG", "/workspace/source/geniesim_benchmark/src/geniesim_benchmark"))
ASSETS = Path(os.environ.get("GS_ASSETS", "/geniesim_assets"))
WRAP_DIR = ASSETS / "background/kosmo_appliances/genie_g2"
OUT_MANIFEST = Path(os.environ.get("KOSMO_G2M_MANIFEST", str(REPO / "configs/kosmo_g2m/move_thermos.json")))
PLATFORM, ROBOT_CFG, ROBOT_KEY = "g2_crsb_90d", "G2_crsB_90d_wbc.json", "G2_crsB_90d"
MARK = "# kosmo G2m move_thermos"

WALL_Z, KETTLE_OFF = LAYOUTS.WALL_Z, LAYOUTS.KETTLE_OFF
MOVED_YAW = 15.6               # G1 版任务里挪过位置的壶的朝向（kosmo/build_tasks.py）
KETTLE_YAW = {"KettleFrontLeft": 15.6, "KettleFrontRight": 18.0, "KettleRearLeft": -27.7, "KettleRearRight": 66.0}   # 场景原朝向
GRASP_Z = 1.03                 # 捏把手的高度（世界 z）：把手直杆平面碰撞盒 handle_bar_box（物理层 3427b66）世界高 0.992–1.064 的中段
HANDLE_LOCAL = (-0.0714, -0.0281) # 把手直杆平面碰撞盒 handle_bar_box（物理层 3427b66）中心，壶本体系 xy；盒子径向轴相对本体 -x 转了 19.1°（正夹 δ=19.1°）
GRIP_BACK = 0.03               # 盒子中心在夹爪中心（gripper_r_center_link）前 3 cm：genie_sim 里实测（L4 正夹，停在 -0.78、抬起后倾斜 < 3°）；
                               # 6.9 cm（BMK1 固定夹爪测的值）时指头合到底碰不到盒子，1 cm 时指尖顶壶壁把壶推开 3 cm
# 每个布局：手指方向相对壶本体 +x 的转角 δ（19.1° 为正夹；BMK1 实测正夹 ±20° 都夹得住）、站位在壶 +y 侧多远、搬运时沿底座 -x 收回多少。
# 右手必须留在身体右前方（底座 y < 0）：正对把手时手要横到胸前，肘部顶到躯干、到不了位（2026-11-25 本地实测）。
# 离线可达扫描：reach_move_thermos.py
GRIP = {0: (39.0, 0.05, 0.05), 1: (29.0, 0.20, 0.0), 2: (19.1, 0.40, 0.0), 3: (19.1, 0.35, 0.0), 4: (19.1, 0.35, 0.0)}
CARRY_UP = 0.30                # 搬运位姿比抓取点高 0.30 m（壶底 1.135 m）：从微波炉（顶 1.10）和其余壶（顶 1.125）上方过去。
                               # 沿手指方向回收时壶在手里转了 44°（本地实测），所以只竖直抬起（L0 另往回收 5 cm 离开右边那只壶）
GRASP_X = {0: -4.23, 1: -4.23, 2: -4.30, 3: -4.30, 4: -4.25}
STAND_D = 0.48                 # 桌前站位：底座中心离桌边（台面多边形）多远；底盘前沿离桌边 10 cm（离线可达 0.42–0.52 都行）
PLACE_DEPTH = 0.25             # 放置点（壶身中心）进桌边多深（离线可达 0.15–0.30）；横向取 TABLE_GOAL 的目标点
CORRIDOR_Y = -4.80             # 出过道后转身的那条横线（卡座区前的空地）
AISLE_X = -4.23                # 过道里横移时底座中心 x：岛台侧翼下的框（x≈-4.66）与水吧台柜体立面（x≈-3.80）的正中，两边约 5 cm
START_X = {4: -4.25}           # 起点 x：G1 版 -4.15 时 G2 底盘前沿顶进柜体立面约 3 cm，挪到过道中线（y、朝向照 G1）；
                               # L4 处柜体凸出一点（-4.23 时只剩 1.8 cm），用 -4.25
BOOTH_X = -7.05                # 岛台和独立卡座之间的纵向通道（G1 版路线）
TABLE_DESC = {"T11": "the right-hand table of the booths along the far wall",
              "T10": "the middle table of the booths along the far wall",
              "T09": "the left-hand table of the booths along the far wall",
              "T07": "the free-standing booth table across the aisle from the south end of the island",
              "T08": "the free-standing booth table across the aisle from the north end of the island"}
TUCK_R = [-2.328, -1.447, 1.601, -2.299, 0.222, -0.801, -0.001]
# 左臂收到身体左外侧（夹爪中心 (0.29, 0.46, 1.15)），给右手让出身前空间
TUCK_L = [2.328, -1.647, -2.401, -2.299, -0.222, -0.801, 0.001]
STATES_SRC = ("KOSMO_G2M_THERMOS_STATES = {\"body_state\": OPEN_THE_DOOR_G2_90D_STATES[\"body_state\"], "
              "\"head_state\": OPEN_THE_DOOR_G2_90D_STATES[\"head_state\"], "
              f"\"init_arm\": {TUCK_L + TUCK_R}, \"init_hand\": [0.0, 0.0]}}")


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return [round(math.cos(h), 6), 0.0, 0.0, round(math.sin(h), 6)]


def box(center, size):
    return f"{center[0]:.3f},{center[1]:.3f},{center[2]:.3f}|{size[0]:.3f},{size[1]:.3f},{size[2]:.3f}"


def card_steps(hz=30):
    t = float(re.search(r"^t_max:\s*([\d.]+)", (REPO / "specs/tasks/K02.yaml").read_text(), re.M).group(1))
    return int(round(t * hz))


def write_wrapper(i, k, xyz):
    """场景外壳：叠加 genie_g2/background.usda（含 physics 覆盖层、预开的接触报告），挪动的壶写 translate + rotateZ。"""
    path = WRAP_DIR / f"g2m_move_thermos_l{i}.usda"
    if path.exists():
        path.unlink()
    layer = Sdf.Layer.CreateNew(str(path))
    layer.subLayerPaths.append("./background.usda")
    layer.defaultPrim = "World"
    layer.documentation = f"kosmo G2 移动版 移保温壶 L{i}（tools/kosmo/g2m/build_move_thermos.py 生成，摆放照 kosmo/layouts.py）"
    if xyz is not None:
        spec = Sdf.CreatePrimInLayer(layer, f"/World/Objects/{k}")
        spec.specifier = Sdf.SpecifierOver
        Sdf.AttributeSpec(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(*xyz)
        Sdf.AttributeSpec(spec, "xformOp:rotateZ", Sdf.ValueTypeNames.Float).default = float(MOVED_YAW)
    layer.Save()
    return f"background/kosmo_appliances/genie_g2/g2m_move_thermos_l{i}.usda"


def write_task(i, start, scene, k, kxyz, acts_steps, instruction):
    sub = f"kosmo_g2m_move_thermos_l{i}"
    eval_name = f"kosmo_g2m_thermos_l{i}"
    door = json.load(open(GS / "benchmark/config/eval_tasks/open_the_door_g2_90d.json"))
    tmpl = json.load(open(GS / "benchmark/config/eval_tasks/kosmo_thermos_g2_op.json"))
    pose = {"position": [start[0], start[1], 0.0], "quaternion": yaw_quat(start[2])}
    tmpl["task"] = eval_name
    tmpl["robot"] = dict(door["robot"])
    tmpl["robot"].pop("robot_init_joints", None)            # 初始关节由 robot_init_states.py 给（KOSMO_G2M_THERMOS_STATES）
    tmpl["robot"]["robot_cfg"] = ROBOT_CFG
    tmpl["robot"]["free_base"] = True
    tmpl["robot"]["robot_init_pose"] = {"workspace_00": pose}
    tmpl["generalization"]["init_base"] = {"enable": True, "num": 0, "poses_by_instance": {"0": pose}, "x_thresh": 0.0, "y_thresh": 0.0}
    tmpl["recording_setting"]["camera_list"] = door["recording_setting"]["camera_list"]
    tmpl["scene"]["scene_usd"] = scene
    tmpl["scene"]["function_space_objects"]["workspace_00"]["position"] = list(kxyz)
    tmpl["stages"][0]["passive"]["object_id"] = k
    json.dump(tmpl, open(GS / f"benchmark/config/eval_tasks/{eval_name}.json", "w"), indent=2)
    (GS / f"config/g2m_manip_kosmo_move_thermos_l{i}.yaml").write_text(
        "app:\n  physics_step: 60\n  enable_rate_limit: true\n  enable_ros: false\nbenchmark:\n"
        f"  task_name: {eval_name}\n  platform: {PLATFORM}\n  sub_task_name: {sub}\n  seed: 1\n  model_arc: corobot\n"
        "  num_episode: 1\n  record: false\n")
    d = GS / "benchmark/config/llm_task" / sub / "0"
    d.mkdir(parents=True, exist_ok=True)
    acts = [{"ActionSetWaitAny": [chk, {"StepOut": so}]} for chk, so, _ in acts_steps]
    acts.append({"StepOut": card_steps()})       # 只等：判定卡（BMK_CARD_END）判完才结束，见 tools/kosmo/build_g2_layouts.py
    steps = [{"checker": chk, "instruction": ins, "step_out": so} for chk, so, ins in acts_steps]
    json.dump({"problem1": {"Acts": [{"ActionList": acts}], "Init": [], "Objects": [], "Problem": "move_thermos"}},
              open(d / "problems.json", "w"), indent=2)
    json.dump({"instructions": [{"instruction": instruction}], "subtask_steps": steps, "task_id": sub}, open(d / "instructions.json", "w"), indent=2)
    for f in ("scene.usda", "scene_info.json"):   # 物体都在背景里：空前景
        if (d / f).exists():
            (d / f).unlink()
    layer = Sdf.Layer.CreateNew(str(d / "scene.usda"))
    layer.defaultPrim = "World"
    w = Sdf.CreatePrimInLayer(layer, "/World"); w.specifier = Sdf.SpecifierDef
    o = Sdf.CreatePrimInLayer(layer, "/World/Objects"); o.specifier = Sdf.SpecifierDef
    layer.Save()
    json.dump({"layout": {}, "relations": {"graph": {"directed": True, "graph": {"rankdir": "LR"}, "links": [], "multigraph": False,
               "nodes": [{"id": "root_scene_kosmo"}]}}, "scene_id": f"kosmo_appliances_{sub}", "seed": 1},
              open(d / "scene_info.json", "w"), indent=2)
    return f"g2m_manip_kosmo_move_thermos_l{i}", sub


def table_stand(table, goal_xy):
    """桌子开口端：T09–T11（沿墙卡座）朝 -y 走近，T07/T08（独立卡座）朝 180° 走近（同 G1 版）。返回 (站位 x, y, yaw), 放置点 xy。"""
    yaw = -90.0 if table in ("T09", "T10", "T11") else 180.0
    f = (math.cos(math.radians(yaw)), math.sin(math.radians(yaw)))
    lat = (-f[1], f[0])
    poly = surfaces()[table]["polygon"]
    edge = min(f[0] * p[0] + f[1] * p[1] for p in poly)          # 桌边沿前进方向的坐标
    g_lat = lat[0] * goal_xy[0] + lat[1] * goal_xy[1]
    stand = (f[0] * (edge - STAND_D) + lat[0] * g_lat, f[1] * (edge - STAND_D) + lat[1] * g_lat, yaw)
    place = (f[0] * (edge + PLACE_DEPTH) + lat[0] * g_lat, f[1] * (edge + PLACE_DEPTH) + lat[1] * g_lat)
    return tuple(round(v, 3) for v in stand), tuple(round(v, 3) for v in place)


def route(i, grasp, stand):
    """抓取站位 → 桌前站位的底座路点 [x, y, yaw]：过道里只横移（朝向 0°），出过道到 y -4.80 后转身。"""
    gx, gy, gyaw = grasp
    sx, sy, syaw = stand
    pts = [[AISLE_X, gy, 0.0], [AISLE_X, CORRIDOR_Y, 0.0]]        # 先回到过道中线再往南横移
    if syaw == -90.0:                                            # 沿墙卡座：在空地上右转 90°，横移到桌前，再前进
        pts += [[AISLE_X, CORRIDOR_Y, -90.0], [sx, CORRIDOR_Y, -90.0], [sx, sy, -90.0]]
    else:                                                        # 独立卡座：左转 180°（分两步，固定转向），到纵向通道，北上，前进
        pts += [[AISLE_X, CORRIDOR_Y, 90.0], [AISLE_X, CORRIDOR_Y, 180.0], [BOOTH_X, CORRIDOR_Y, 180.0], [BOOTH_X, sy, 180.0], [sx, sy, 180.0]]
    return pts


def main():
    manifest, subs = [], []
    for i, L in enumerate(LAYOUTS.MOVE_THERMOS):
        k = L["thermos"]
        moved = L["thermos_xy"] is not None
        kx, ky = L["thermos_xy"] or LAYOUTS.KETTLES[k]
        kz = WALL_Z + KETTLE_OFF
        scene = write_wrapper(i, k, (kx, ky, kz) if moved else None)
        start = (START_X.get(i, AISLE_X), L["robot_xy"][1], L["robot_yaw_deg"])     # G1 版起点，x 挪到过道中线
        table = L["table"]
        stand, place = table_stand(table, L["goal_xy"])
        b = bindings_for(L, "move_thermos_to_table")
        poly = b["geo"]["goal_polygon"]; gz = b["geo"]["goal_top_z"]
        xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
        gbox = box(((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, gz + 0.008), (max(xs) - min(xs), max(ys) - min(ys), 0.06))
        V = f"/World/Objects/{k}/Model/Links/vessel"
        # genie 自带检查链（同固定底盘版 build_g2_layouts 的保温壶，InBBox 换成目标卡座桌台面的外接框）
        acts = [({"Follow": f"{V}|[0.3,0.3,0.3]|right_gripper"}, 900, "Go to the thermos on the bar counter."),
                ({"PickUpOnGripper": f"{V}|right_gripper"}, 900, "Pick up the thermos."),
                ({"InBBox": f"{V}|{gbox}"}, 3600, f"Carry the thermos to {table} and put it down on the table.")]
        instr = f"Pick up the thermos on the bar counter and put it on booth table {table} ({TABLE_DESC[table]})."
        task, sub = write_task(i, start, scene, k, (kx, ky, kz), acts, instr)
        delta, dy, back = GRIP[i]
        grasp = (GRASP_X[i], round(ky + dy, 3), 0.0)
        kyaw = MOVED_YAW if moved else KETTLE_YAW[k]
        dl = (math.cos(math.radians(delta)), math.sin(math.radians(delta)))
        cl = (HANDLE_LOCAL[0] - GRIP_BACK * dl[0], HANDLE_LOCAL[1] - GRIP_BACK * dl[1])   # 夹爪中心（壶本体系）
        c, sn = math.cos(math.radians(kyaw)), math.sin(math.radians(kyaw))
        gw = (kx + c * cl[0] - sn * cl[1], ky + sn * cl[0] + c * cl[1])                   # 抓取点（世界）
        carry_b = (round(gw[0] - grasp[0] - back, 3), round(gw[1] - grasp[1], 3), round(GRASP_Z + CARRY_UP, 3))
        plan = {"start": list(start), "grasp_stance": list(grasp), "kettle": [kx, ky, MOVED_YAW if moved else None],
                "grasp_z": GRASP_Z, "grip": {"delta": delta, "handle_local": list(HANDLE_LOCAL), "back": GRIP_BACK}, "carry_b": list(carry_b), "route": route(i, grasp, stand), "stand": list(stand),
                "place_xy": list(place)}
        manifest.append({"task": task, "kosmo_task": "move_thermos_to_table", "layout": L["name"], "spec": "specs/tasks/K02.yaml",
                         "platform": PLATFORM, "bindings": b, "robot": list(start), "instruction": instr, "plan": plan,
                         "note": L["note"] + f"；G2 移动版：起点同 G1，目标 {table}，桌前站位 {list(stand)}"})
        subs.append(sub)
    p = GS / "benchmark/config/robot_init_states.py"
    s = p.read_text()
    keep, skip = [], False
    for ln in s.split("\n"):               # 只删自己那一段（标记行开头，到下一个空行为止）
        if ln.startswith(MARK):
            skip = True
            continue
        if skip:
            if ln.strip() == "":
                skip = False
            continue
        keep.append(ln)
    s = "\n".join(keep).rstrip() + "\n"
    s += ("\n" + MARK + "（tools/kosmo/g2m/build_move_thermos.py 生成；腰 / 头同 open_the_door，手臂收在胸前，见脚本说明）\n"
          + STATES_SRC + "\nTASK_INFO_DICT.update({\n"
          + "".join(f'    "{x}": {{"{ROBOT_KEY}": KOSMO_G2M_THERMOS_STATES}},\n' for x in subs) + "})\n")
    p.write_text(s)
    OUT_MANIFEST.parent.mkdir(parents=True, exist_ok=True)
    json.dump(manifest, open(OUT_MANIFEST, "w"), indent=1, ensure_ascii=False)
    for m in manifest:
        P = m["plan"]
        print(f"{m['task']:36s} {m['layout']} 起点 {P['start']} 抓取站位 {P['grasp_stance']} → {m['bindings']['goal_table']} "
              f"桌前站位 {P['stand']} 放置点 {P['place_xy']}")
    print("manifest ->", OUT_MANIFEST)


if __name__ == "__main__":
    main()
