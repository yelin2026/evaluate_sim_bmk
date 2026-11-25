"""kosmo K02 v0.2"把橘子拿到卡座桌上"→ genie_sim 移动底盘 G2（g2crsb90d：平台 g2_crsb_90d，G2_crsB_90d_wbc.json，free_base）的 5 个布局。

生成（每个布局 i = 0..4）：
  genie_sim 任务 g2m_manip_kosmo_move_orange_l<i>（sub_task kosmo_g2m_move_orange_l<i>）：
    config/g2m_manip_kosmo_move_orange_l<i>.yaml、benchmark/config/eval_tasks/kosmo_g2m_orange_l<i>.json、
    benchmark/config/llm_task/kosmo_g2m_move_orange_l<i>/0/（橘子在场景外壳里，前景为空）、
    robot_init_states.py 里"# kosmo G2m move_orange"那一段（初始姿态 KOSMO_G2M_ORANGE_STATES）
  场景外壳 genie_sim_assets/background/kosmo_appliances/genie_g2/g2m_move_orange_l<i>.usda（叠加 genie_g2/background.usda，
    加橘子 /World/Objects/Orange，壶都不动）
  判定绑定 + 参考解路线 → configs/kosmo_g2m/move_orange.json（字段同 configs/kosmo_g2m/move_thermos.json）

布局（G2 的例外只写在这里，不改 kosmo/layouts.py 和判定卡）：
  橘子 = kosmo_appliances/assets/fruit/orange/orange.usd，挂在 /World/Objects/Orange（资产根 /orange 就是刚体，原点在球心，
  底面在原点下 0.0325 m），放在水吧台台面上，底面离台面 1 mm（同 G1 版 kosmo/build_tasks.py）。
  y 照 G1 版 MOVE_ORANGE（原来被抓的那只壶的前方 / G1 版挪壶用过的空位），x 统一 -3.70（离台边 -3.839 约 14 cm，离前排壶约 9 cm；
  G1 版 -3.66 / -3.68）：G2 站在过道中线 -4.23 时橘子在底座前 0.53 m，离线可达扫描（reach_move_orange.py --sweep）里能留出关节余量的就这一档。
  目标桌 = g2m 原 K02（move_thermos）各布局的目标桌 = layouts.py 的 MOVE_ORANGE 目标桌（L0 T11、L1 T10、L2 T09、L3 T07、L4 T08）。
  起点 = 抓取站位 = (过道中线 x -4.23，橘子 y，朝向 0°)：站位 y = 橘子 y + 0.10。G2 底盘前沿在 -4.15 时顶进水吧台柜体（见 README_move_thermos.md），
  L4 处柜体凸出一点，用 -4.25。
  初始姿态同 move_thermos（腰 / 头 = open_the_door，手臂收手）。
  抓法：竖直向下抓（手指朝下、两指水平开合），夹爪中心在橘子球心下方 2.4 cm、往前 1 cm（参考解按橘子实际位置修正）；站位比橘子偏左 0.10 m（橘子在底座前 0.53 m、右 0.10 m）。
  抬 10 cm 后斜着收到搬运位姿（比抓取点高 0.25 m、沿底座 -x 收回 0.20 m：橘子在过道上方 x ≈ -3.90，避开水吧台南端的立面）。
  手臂规划（reach_move_orange.py 和参考解共用 orange_ik.py）：右肘不能收进躯干（仿真实测 y > -0.15 m 就顶到），
  水平侧抓在肘部在外的分支下抬起 / 收回无解，所以竖直向下抓。
  桌前：底座中心离桌边 STAND_D（0.44，T08 0.46），放置点横向照 TABLE_GOAL 的目标点、进桌边 PLACE_DEPTH（0.10，T08 0.09），
  放置点再往右挪 SIDE（放下时橘子也在底座前约 0.54 m、右 0.10 m；
  站位横移的话 T09 / T08 桌前底盘贴到卡座，路线核对间隙 0–2 mm）。
  路线：同 move_thermos（过道里只横移，出过道到 y -4.80 的空地转身；T07/T08 走纵向通道 x -7.05）。

在 geniesim4 容器里跑（要 pxr）：python3 $MSS_CTR/tools/kosmo/g2m/build_move_orange.py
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
OUT_MANIFEST = Path(os.environ.get("KOSMO_G2M_MANIFEST", str(REPO / "configs/kosmo_g2m/move_orange.json")))
PLATFORM, ROBOT_CFG, ROBOT_KEY = "g2_crsb_90d", "G2_crsB_90d_wbc.json", "G2_crsB_90d"
MARK = "# kosmo G2m move_orange"
TASK = "move_orange_to_table"

WALL_Z, ORANGE_HALF = LAYOUTS.WALL_Z, LAYOUTS.ORANGE_HALF
ORANGE_USD = "../assets/fruit/orange/orange.usd"      # 相对 genie_g2/
ORANGE_X = -3.70               # 橘子 x（G2 统一值，见说明）；y 照 G1 版
ORANGE_Z = round(WALL_Z + ORANGE_HALF + 0.001, 4)     # 0.8695，同 G1 版
# pad：夹爪中心（gripper_r_center_link）在球心上方多少（负 = 下方），grasp_dx：沿底座 x 再往前多少。P110 实测（竖直向下抓）：
#   pad 0（与球心等高）：合爪停在 -0.15，能抬起，但夹持力 4 时搬运途中滑落（L0 / L1），15 时一合就把橘子挤开 5 cm（L3）；
#   pad 0.01 / 0.02：停在 -0.2 ~ -0.44，一抬就滑出；pad 0.032：合到底、没碰到；
#   pad -0.024、grasp_dx 0.01（指腹包住赤道以下）：夹持力 4 和 8 下真正跑起来的 6 个回合全部成功。
# 参考解下抓那段再按橘子实际球心修正（各段台面高 0.832–0.846，橘子实际球心 0.863–0.870）。
GRIP = {"pad": -0.024, "grasp_dx": 0.01, "lift": 0.25, "carry_back": 0.20, "carry_lat": 0.0}
SIDE = 0.10                    # 站位比橘子偏左多少（橘子在底座 y = -SIDE：右手在身体右前方，肘部不收进躯干）
# 桌前站位：底座中心离桌边（台面多边形）多远；放置点（橘子球心）进桌边多深。两者之和 = 橘子球心在底座前多远（离线可达 0.38–0.56）。
# 底盘碰撞核对（route_check_move_thermos.py）：0.44 时 T08 桌前只剩 1.8 cm，T08 用 0.46（2.8 cm）
STAND_D = {"T08": 0.46}
STAND_D_DEFAULT = 0.44
PLACE_DEPTH = {"T08": 0.09}
PLACE_DEPTH_DEFAULT = 0.10
CORRIDOR_Y = -4.80
AISLE_X = -4.23
START_X = {4: -4.25}
BOOTH_X = -7.05
TABLE_DESC = {"T11": "the right-hand table of the booths along the far wall",
              "T10": "the middle table of the booths along the far wall",
              "T09": "the left-hand table of the booths along the far wall",
              "T07": "the free-standing booth table across the aisle from the south end of the island",
              "T08": "the free-standing booth table across the aisle from the north end of the island"}
TUCK_R = [-2.328, -1.447, 1.601, -2.299, 0.222, -0.801, -0.001]
TUCK_L = [2.328, -1.647, -2.401, -2.299, -0.222, -0.801, 0.001]
STATES_SRC = ("KOSMO_G2M_ORANGE_STATES = {\"body_state\": OPEN_THE_DOOR_G2_90D_STATES[\"body_state\"], "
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


def write_wrapper(i, xyz):
    """场景外壳：叠加 genie_g2/background.usda（physics 覆盖层、预开的接触报告），加橘子（预开接触报告：钩子回合开始时再 Apply 会让物理视图失效）。"""
    path = WRAP_DIR / f"g2m_move_orange_l{i}.usda"
    if path.exists():
        path.unlink()
    layer = Sdf.Layer.CreateNew(str(path))
    layer.subLayerPaths.append("./background.usda")
    layer.defaultPrim = "World"
    layer.documentation = f"kosmo G2 移动版 K02 把橘子拿到卡座桌 L{i}（tools/kosmo/g2m/build_move_orange.py 生成）"
    w = Sdf.CreatePrimInLayer(layer, "/World"); w.specifier = Sdf.SpecifierOver
    objs = Sdf.CreatePrimInLayer(layer, "/World/Objects"); objs.specifier = Sdf.SpecifierOver
    o = Sdf.CreatePrimInLayer(layer, "/World/Objects/Orange")
    o.specifier = Sdf.SpecifierDef
    o.typeName = "Xform"
    o.referenceList.Prepend(Sdf.Reference(ORANGE_USD))
    o.SetInfo("apiSchemas", Sdf.TokenListOp.Create(prependedItems=["PhysxContactReportAPI"]))
    Sdf.AttributeSpec(o, "physxContactReport:threshold", Sdf.ValueTypeNames.Float).default = 0.0
    Sdf.AttributeSpec(o, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(*xyz)
    Sdf.AttributeSpec(o, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform).default = ["xformOp:translate"]
    layer.Save()
    return f"background/kosmo_appliances/genie_g2/g2m_move_orange_l{i}.usda"


def write_task(i, start, scene, oxyz, acts_steps, instruction):
    sub = f"kosmo_g2m_move_orange_l{i}"
    eval_name = f"kosmo_g2m_orange_l{i}"
    door = json.load(open(GS / "benchmark/config/eval_tasks/open_the_door_g2_90d.json"))
    tmpl = json.load(open(GS / "benchmark/config/eval_tasks/kosmo_thermos_g2_op.json"))
    pose = {"position": [start[0], start[1], 0.0], "quaternion": yaw_quat(start[2])}
    tmpl["task"] = eval_name
    tmpl["robot"] = dict(door["robot"])
    tmpl["robot"].pop("robot_init_joints", None)            # 初始关节由 robot_init_states.py 给（KOSMO_G2M_ORANGE_STATES）
    tmpl["robot"]["robot_cfg"] = ROBOT_CFG
    tmpl["robot"]["free_base"] = True
    tmpl["robot"]["robot_init_pose"] = {"workspace_00": pose}
    tmpl["generalization"]["init_base"] = {"enable": True, "num": 0, "poses_by_instance": {"0": pose}, "x_thresh": 0.0, "y_thresh": 0.0}
    tmpl["recording_setting"]["camera_list"] = door["recording_setting"]["camera_list"]
    tmpl["scene"]["scene_usd"] = scene
    tmpl["scene"]["function_space_objects"]["workspace_00"]["position"] = list(oxyz)
    tmpl["stages"][0]["passive"]["object_id"] = "Orange"
    json.dump(tmpl, open(GS / f"benchmark/config/eval_tasks/{eval_name}.json", "w"), indent=2)
    (GS / f"config/g2m_manip_kosmo_move_orange_l{i}.yaml").write_text(
        "app:\n  physics_step: 60\n  enable_rate_limit: true\n  enable_ros: false\nbenchmark:\n"
        f"  task_name: {eval_name}\n  platform: {PLATFORM}\n  sub_task_name: {sub}\n  seed: 1\n  model_arc: corobot\n"
        "  num_episode: 1\n  record: false\n")
    d = GS / "benchmark/config/llm_task" / sub / "0"
    d.mkdir(parents=True, exist_ok=True)
    acts = [{"ActionSetWaitAny": [chk, {"StepOut": so}]} for chk, so, _ in acts_steps]
    acts.append({"StepOut": card_steps()})       # 只等：判定卡（BMK_CARD_END）判完才结束
    steps = [{"checker": chk, "instruction": ins, "step_out": so} for chk, so, ins in acts_steps]
    json.dump({"problem1": {"Acts": [{"ActionList": acts}], "Init": [], "Objects": [], "Problem": "move_orange"}},
              open(d / "problems.json", "w"), indent=2)
    json.dump({"instructions": [{"instruction": instruction}], "subtask_steps": steps, "task_id": sub}, open(d / "instructions.json", "w"), indent=2)
    for f in ("scene.usda", "scene_info.json"):   # 物体都在场景外壳里：空前景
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
    return f"g2m_manip_kosmo_move_orange_l{i}", sub


def table_stand(table, goal_xy):
    """桌子开口端：T09–T11（沿墙卡座）朝 -y 走近，T07/T08（独立卡座）朝 180° 走近（同 move_thermos）。返回 (站位 x, y, yaw), 放置点 xy。"""
    yaw = -90.0 if table in ("T09", "T10", "T11") else 180.0
    f = (math.cos(math.radians(yaw)), math.sin(math.radians(yaw)))
    lat = (-f[1], f[0])
    poly = surfaces()[table]["polygon"]
    edge = min(f[0] * p[0] + f[1] * p[1] for p in poly)
    g_lat = lat[0] * goal_xy[0] + lat[1] * goal_xy[1]
    sd, pd = STAND_D.get(table, STAND_D_DEFAULT), PLACE_DEPTH.get(table, PLACE_DEPTH_DEFAULT)
    stand = (f[0] * (edge - sd) + lat[0] * g_lat, f[1] * (edge - sd) + lat[1] * g_lat, yaw)
    p_lat = g_lat - SIDE                                           # 放置点往右挪 SIDE：放下时橘子也在底座 y = -SIDE
    place = (f[0] * (edge + pd) + lat[0] * p_lat, f[1] * (edge + pd) + lat[1] * p_lat)
    return tuple(round(v, 3) for v in stand), tuple(round(v, 3) for v in place)


def route(grasp, stand):
    """抓取站位 → 桌前站位的底座路点 [x, y, yaw]（同 move_thermos）。"""
    gx, gy, gyaw = grasp
    sx, sy, syaw = stand
    pts = [[AISLE_X, gy, 0.0], [AISLE_X, CORRIDOR_Y, 0.0]]
    if syaw == -90.0:
        pts += [[AISLE_X, CORRIDOR_Y, -90.0], [sx, CORRIDOR_Y, -90.0], [sx, sy, -90.0]]
    else:
        pts += [[AISLE_X, CORRIDOR_Y, 90.0], [AISLE_X, CORRIDOR_Y, 180.0], [BOOTH_X, CORRIDOR_Y, 180.0], [BOOTH_X, sy, 180.0], [sx, sy, 180.0]]
    return pts


def main():
    manifest, subs = [], []
    for i, L0 in enumerate(LAYOUTS.MOVE_ORANGE):
        L = dict(L0, orange_xy=(ORANGE_X, L0["orange_xy"][1]))
        ox, oy = L["orange_xy"]
        scene = write_wrapper(i, (ox, oy, ORANGE_Z))
        start = (START_X.get(i, AISLE_X), round(oy + SIDE, 3), 0.0)
        table = L["table"]
        stand, place = table_stand(table, L["goal_xy"])
        b = bindings_for(L, TASK)
        poly = b["geo"]["goal_polygon"]; gz = b["geo"]["goal_top_z"]
        xs = [p[0] for p in poly]; ys = [p[1] for p in poly]
        gbox = box(((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, gz + 0.03), (max(xs) - min(xs), max(ys) - min(ys), 0.06))
        V = "/World/Objects/Orange"
        # genie 自带检查链（同 move_thermos）：Follow → PickUpOnGripper → InBBox（目标卡座桌台面外接框）
        acts = [({"Follow": f"{V}|[0.3,0.3,0.3]|right_gripper"}, 900, "Go to the orange on the bar counter."),
                ({"PickUpOnGripper": f"{V}|right_gripper"}, 900, "Pick up the orange."),
                ({"InBBox": f"{V}|{gbox}"}, 3600, f"Carry the orange to {table} and put it down on the table.")]
        instr = f"Pick up the orange on the bar counter and put it on booth table {table} ({TABLE_DESC[table]})."
        task, sub = write_task(i, start, scene, (ox, oy, ORANGE_Z), acts, instr)
        grasp = start
        plan = {"start": list(start), "grasp_stance": list(grasp), "orange_xy": [ox, oy], "orange_z": ORANGE_Z,
                **GRIP,
                "route": route(grasp, stand), "stand": list(stand), "place_xy": list(place)}
        manifest.append({"task": task, "kosmo_task": TASK, "layout": L["name"], "spec": "specs/tasks/K02.yaml",
                         "platform": PLATFORM, "bindings": b, "robot": list(start), "instruction": instr, "plan": plan,
                         "note": L0["note"] + f"；G2 移动版：橘子 x {ORANGE_X}，起点 = 抓取站位 {list(start)}，目标 {table}，桌前站位 {list(stand)}"})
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
    s += ("\n" + MARK + "（tools/kosmo/g2m/build_move_orange.py 生成；腰 / 头同 open_the_door，手臂收手，同 move_thermos）\n"
          + STATES_SRC + "\nTASK_INFO_DICT.update({\n"
          + "".join(f'    "{x}": {{"{ROBOT_KEY}": KOSMO_G2M_ORANGE_STATES}},\n' for x in subs) + "})\n")
    p.write_text(s)
    OUT_MANIFEST.parent.mkdir(parents=True, exist_ok=True)
    json.dump(manifest, open(OUT_MANIFEST, "w"), indent=1, ensure_ascii=False)
    for m in manifest:
        P = m["plan"]
        print(f"{m['task']:34s} {m['layout']} 橘子 {P['orange_xy']} 起点 {P['start']} → {m['bindings']['goal_table']} "
              f"桌前站位 {P['stand']} 放置点 {P['place_xy']}")
    print("manifest ->", OUT_MANIFEST)


if __name__ == "__main__":
    main()
