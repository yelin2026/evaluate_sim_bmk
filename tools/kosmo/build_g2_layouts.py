"""kosmo 三个任务 × 5 种布局（kosmo/layouts.py L0–L4）→ genie_sim 的 G2（g2op，底盘固定）任务，共 15 个。

物体摆放全部照 layouts.py（已定稿）；机器人换成 G2，站位按 G2 重算（G1 会走路，G2 不会）：
  开微波炉  G2 站在门正前方 0.823 m、面朝门（L0 在仿真里验证过的距离），不做把手侧偏移
  移保温壶  G2 站在壶前、过道中线 x -4.25（过道只有 0.81 m 宽）；目标改成原地够得着的台面：
            L0–L2 身后岛台侧翼（转腰 ~170°），L3/L4 身后 2 m 内没有台面 → 水吧台右侧 0.5 m 处
            （原布局的卡座桌 4–8 m 外，固定底盘够不着，见 tools/kosmo/README 或报告）
  装饮料    G2 站在三瓶中点前、偏左 0.10 m，购物车停在右侧、把手朝机器人，车筐近端贴着台边
            （tools/kosmo/reach_cart.py 的可达结论）；不含推车
每个布局一个 genie_sim 任务（genie_sim 每个评测任务只存一个机器人起始位姿）：
  g2op_manip_kosmo_<task>_l<i>：config/*.yaml、benchmark/config/eval_tasks/kosmo_<t>_l<i>_g2_op.json、
  benchmark/config/llm_task/kosmo_<task>_l<i>/0/、robot_init_states.py 登记；背景外壳 genie_g2/<task>_l<i>.usda
同时写 K01–K03 判定绑定（bmk.kosmo_layout.bindings_for，保温壶目标换成 G2 的台面）到 configs/kosmo_g2/manifest.json。

在 geniesim4 容器里跑（要 pxr 和本仓库）：
  python3 $MSS_CTR/tools/kosmo/build_g2_layouts.py
"""
import json
import math
import os
import sys
from pathlib import Path

from pxr import Gf, Sdf, Usd, UsdGeom

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "kosmo"))
import layouts as LAYOUTS                       # noqa: E402
from bmk.kosmo_layout import bindings_for, surfaces  # noqa: E402

GS = Path(os.environ.get("GS_PKG", "/workspace/source/geniesim_benchmark/src/geniesim_benchmark"))
ASSETS = Path(os.environ.get("GS_ASSETS", "/geniesim_assets"))
KOSMO = ASSETS / "background/kosmo_appliances"
WRAP_DIR = KOSMO / "genie_g2"
OUT_MANIFEST = Path(os.environ.get("KOSMO_G2_MANIFEST", str(REPO / "configs/kosmo_g2/manifest.json")))

MW_STANCE_G2 = 0.823          # G2 底座中心到微波炉中心（沿门法向），L0 实测可开门
AISLE_X = -4.25               # 沿墙过道中线（水吧台边 -3.839，岛台侧翼边 -4.646）
KETTLE_OFF = LAYOUTS.KETTLE_OFF
WALL_Z, ISLAND_Z = LAYOUTS.WALL_Z, LAYOUTS.ISLAND_Z
ISLAND_WING_Z = 1.092
# 移保温壶 L3/L4：目标区中心在壶右侧多远（沿水吧台）、壶的朝向。tools/kosmo/thermos_sweep.py 扫出：
#   L3 原朝向 66°（把手朝侧面）时，捏住把手后沿台面往哪边搬都逆解不通（原 0.5 m 的设置本来就做不到）；转到 40°、
#   站位壶右 0.30 m 时能搬到 0.45–0.65 m，取 0.60。L4（15.6°）站位壶右 0.25 m 时 0.45–0.70 m 都可达，取 0.65。
THERMOS_SIDE_GOAL_D = {3: 0.60, 4: 0.65}
# L2（目标是身后岛台）：原朝向 -27.7° 时捏住把手、转腰后到不了岛台上的放下点（island_place_sweep.py 扫了转腰 150–170°、
#   各放点、站位偏移都不行，参考解实测也是转腰后够不着、壶掉地上）；转到 0°、站位往岛台侧挪 0.10 m 后转腰 170° 可放。
THERMOS_YAW_G2 = {2: 0.0, 3: 40.0}
SURF = surfaces()
# 购物车车筐内部（entity 局部系：长 ±0.369、宽 ±0.199，底板顶面离地 0.484、车沿 0.824）
BASKET_HALF_LEN, BASKET_HALF_W, BASKET_Z = 0.369, 0.199, (0.484, 0.824)
CART_Z = 0.4135
A = "/geniesim_assets/objects/"
DRINK_ASSET = {"GrapeJuice": (A + "genie/beverage_bottle/genie_beverage_bottle_009/Aligned.usda", 0.55),
               "OrangeJuice": (A + "genie/juice/Aligned.usda", 0.55),
               "Cola": (A + "benchmark/beverage_bottle/benchmark_beverage_bottle_001/Aligned.usda", 0.35)}
CART_ASSET = A + "benchmark/shopping_cart/benchmark_shopping_cart_000/Aligned.usda"
EN = {"GrapeJuice": "the grape juice", "OrangeJuice": "the orange juice", "Cola": "the cola"}


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return [round(math.cos(h), 6), 0.0, 0.0, round(math.sin(h), 6)]


def rot(v, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (c * v[0] - s * v[1], s * v[0] + c * v[1])


def box(center, size):
    return f"{center[0]:.3f},{center[1]:.3f},{center[2]:.3f}|{size[0]:.3f},{size[1]:.3f},{size[2]:.3f}"


def write_wrapper(name, overs):
    """背景外壳：叠加 genie_g2/background.usda（含预开的接触报告），再按布局挪物体（translate / rotateZ）。"""
    path = WRAP_DIR / f"{name}.usda"
    if path.exists():
        path.unlink()
    layer = Sdf.Layer.CreateNew(str(path))
    layer.subLayerPaths.append("./background.usda")
    layer.defaultPrim = "World"
    layer.documentation = f"kosmo G2 布局 {name}（tools/kosmo/build_g2_layouts.py 生成，物体摆放照 kosmo/layouts.py）"
    for prim, (xyz, yaw) in overs.items():
        spec = Sdf.CreatePrimInLayer(layer, prim)
        spec.specifier = Sdf.SpecifierOver
        Sdf.AttributeSpec(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(*xyz)
        if yaw is not None:
            Sdf.AttributeSpec(spec, "xformOp:rotateZ", Sdf.ValueTypeNames.Float).default = float(yaw)
    layer.Save()
    return f"background/kosmo_appliances/genie_g2/{name}.usda"


def write_instance(sub, objs, note):
    """llm_task/<sub>/0/：scene.usda（前景物体，挂到 /Workspace/Objects）+ scene_info.json。objs: [(name, asset, xyz, yaw, mass, cart?)]"""
    d = GS / "benchmark/config/llm_task" / sub / "0"
    d.mkdir(parents=True, exist_ok=True)
    out = d / "scene.usda"
    if out.exists():
        out.unlink()
    layer = Sdf.Layer.CreateNew(str(out))
    layer.defaultPrim = "World"
    layer.documentation = note
    w = Sdf.CreatePrimInLayer(layer, "/World"); w.specifier = Sdf.SpecifierDef
    o = Sdf.CreatePrimInLayer(layer, "/World/Objects"); o.specifier = Sdf.SpecifierDef
    for name, asset, (x, y, z), yaw, mass, is_cart in objs:
        spec = Sdf.CreatePrimInLayer(layer, f"/World/Objects/{name}")
        spec.specifier = Sdf.SpecifierDef; spec.typeName = "Xform"
        spec.payloadList.Prepend(Sdf.Payload(asset))
        h = math.radians(yaw) / 2
        Sdf.AttributeSpec(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(x, y, z)
        Sdf.AttributeSpec(spec, "xformOp:orient", Sdf.ValueTypeNames.Quatf).default = Gf.Quatf(math.cos(h), 0, 0, math.sin(h))
        Sdf.AttributeSpec(spec, "xformOp:scale", Sdf.ValueTypeNames.Float3).default = Gf.Vec3f(1, 1, 1)
        Sdf.AttributeSpec(spec, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform).default = \
            ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
        ent = Sdf.CreatePrimInLayer(layer, f"/World/Objects/{name}/entity"); ent.specifier = Sdf.SpecifierOver
        Sdf.AttributeSpec(ent, "physics:mass", Sdf.ValueTypeNames.Float).default = float(mass)
        if is_cart:   # 车筐换简单碰撞体（同 kosmo/build_tasks.py::add_cart_colliders）
            vis = Sdf.CreatePrimInLayer(layer, f"/World/Objects/{name}/entity/body/visual"); vis.specifier = Sdf.SpecifierOver
            Sdf.AttributeSpec(vis, "physics:collisionEnabled", Sdf.ValueTypeNames.Bool).default = False
            fy = 0.47 - 0.41
            boxes = {"floor": ((0.0, fy, 0.0), (0.74, 0.02, 0.40)),
                     "wall_l": ((0.0, (fy + 0.41) / 2, 0.205), (0.76, 0.41 - fy, 0.012)),
                     "wall_r": ((0.0, (fy + 0.41) / 2, -0.205), (0.76, 0.41 - fy, 0.012)),
                     "wall_f": ((0.375, (fy + 0.41) / 2, 0.0), (0.012, 0.41 - fy, 0.40)),
                     "wall_b": ((-0.375, (fy + 0.41) / 2, 0.0), (0.012, 0.41 - fy, 0.40)),
                     "chassis": ((0.0, -0.36, 0.0), (0.70, 0.10, 0.40))}
            sc = Sdf.CreatePrimInLayer(layer, f"/World/Objects/{name}/entity/simple_collision"); sc.specifier = Sdf.SpecifierDef
            for n, (c, s) in boxes.items():
                cs = Sdf.CreatePrimInLayer(layer, f"/World/Objects/{name}/entity/simple_collision/{n}")
                cs.specifier = Sdf.SpecifierDef; cs.typeName = "Cube"
                lo = Sdf.TokenListOp(); lo.prependedItems = ["PhysicsCollisionAPI"]; cs.SetInfo("apiSchemas", lo)
                Sdf.AttributeSpec(cs, "size", Sdf.ValueTypeNames.Double).default = 1.0
                Sdf.AttributeSpec(cs, "purpose", Sdf.ValueTypeNames.Token, variability=Sdf.VariabilityUniform).default = "guide"
                Sdf.AttributeSpec(cs, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(*c)
                Sdf.AttributeSpec(cs, "xformOp:scale", Sdf.ValueTypeNames.Float3).default = Gf.Vec3f(*s)
                Sdf.AttributeSpec(cs, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform).default = \
                    ["xformOp:translate", "xformOp:scale"]
    layer.Save()
    info = {"layout": {n: {"description": {"semantic_name": [n]}, "keywords": [], "tags": [], "usd": a.split("/")[-2],
                           "xyz": list(xyz), "xyzw": [0.0, 0.0, math.sin(math.radians(yw) / 2), math.cos(math.radians(yw) / 2)]}
                       for n, a, xyz, yw, m, c in objs},
            "relations": {"graph": {"directed": True, "graph": {"rankdir": "LR"}, "links": [], "multigraph": False,
                                    "nodes": [{"id": "root_scene_kosmo"}]}},
            "scene_id": f"kosmo_appliances_{sub}", "seed": 1}
    json.dump(info, open(d / "scene_info.json", "w"), indent=2)
    return d


CARD = {"open_microwave": "K01", "move_thermos": "K02", "put_drinks_into_cart": "K03"}


def card_steps(problem, hz=30):
    import re
    t = float(re.search(r"^t_max:\s*([\d.]+)", (REPO / f"specs/tasks/{CARD[problem]}.yaml").read_text(), re.M).group(1))
    return int(round(t * hz))


def write_task(task_key, short, i, robot_xy, robot_yaw, scene_usd, acts_steps, instruction, problem, stage, ws_center):
    sub = f"kosmo_{task_key}_l{i}"
    eval_name = f"kosmo_{short}_l{i}_g2_op"
    tmpl = json.load(open(GS / "benchmark/config/eval_tasks/kosmo_thermos_g2_op.json"))
    tmpl["task"] = eval_name
    tmpl["robot"]["robot_init_pose"] = {"workspace_00": {"position": [robot_xy[0], robot_xy[1], 0.0], "quaternion": yaw_quat(robot_yaw)}}
    tmpl["scene"]["scene_usd"] = scene_usd
    tmpl["scene"]["function_space_objects"]["workspace_00"]["position"] = list(ws_center)
    tmpl["stages"] = [stage]
    json.dump(tmpl, open(GS / f"benchmark/config/eval_tasks/{eval_name}.json", "w"), indent=2)
    yaml = (GS / "config/g2op_manip_kosmo_move_thermos.yaml").read_text()
    yaml = yaml.replace("kosmo_thermos_g2_op", eval_name).replace("sub_task_name: kosmo_move_thermos", f"sub_task_name: {sub}")
    (GS / f"config/g2op_manip_{sub}.yaml").write_text(yaml)
    d = GS / "benchmark/config/llm_task" / sub / "0"
    d.mkdir(parents=True, exist_ok=True)
    acts = [{"ActionSetWaitAny": [chk, {"StepOut": so}]} for chk, so, _ in acts_steps]
    # 最后一段只等：genie_sim 自带检查全过了也不立刻结束回合（2026-11-25 参考解实测：保温壶悬在目标上方时 InBBox 已通过，
    # 回合在放下之前就结束了）。上限 = 判定卡 t_max（控制步）；评测时配 BMK_CARD_END，判定卡判完才到期
    acts.append({"StepOut": card_steps(problem)})
    steps = [{"checker": chk, "instruction": ins, "step_out": so} for chk, so, ins in acts_steps]
    json.dump({"problem1": {"Acts": [{"ActionList": acts}], "Init": [], "Objects": [], "Problem": problem}}, open(d / "problems.json", "w"), indent=2)
    json.dump({"instructions": [{"instruction": instruction}], "subtask_steps": steps, "task_id": sub}, open(d / "instructions.json", "w"), indent=2)
    if not (d / "scene.usda").exists():   # 物体都在背景里：空前景
        layer = Sdf.Layer.CreateNew(str(d / "scene.usda"))
        layer.defaultPrim = "World"
        w = Sdf.CreatePrimInLayer(layer, "/World"); w.specifier = Sdf.SpecifierDef
        o = Sdf.CreatePrimInLayer(layer, "/World/Objects"); o.specifier = Sdf.SpecifierDef
        layer.Save()
        json.dump({"layout": {}, "relations": {"graph": {"directed": True, "graph": {"rankdir": "LR"}, "links": [], "multigraph": False,
                   "nodes": [{"id": "root_scene_kosmo"}]}}, "scene_id": f"kosmo_appliances_{sub}", "seed": 1}, open(d / "scene_info.json", "w"), indent=2)
    return f"g2op_manip_{sub}", sub


manifest = []
subs = []

# ---------------- 开微波炉 ----------------
MW = "/World/Objects/Microwave/Model/Links/cabinet"
for i, L in enumerate(LAYOUTS.OPEN_MICROWAVE):
    mx, my = L["microwave"]["xy"]; mz = L["microwave"]["z"]; myaw = L["microwave"]["yaw"]
    f = LAYOUTS.mw_front(myaw)
    rx, ry = mx + f[0] * MW_STANCE_G2, my + f[1] * MW_STANCE_G2
    ryaw = math.degrees(math.atan2(-f[1], -f[0]))
    scene = write_wrapper(f"open_microwave_l{i}", {"/World/Objects/Microwave": ((mx, my, mz), myaw)})
    chk = {"PushPull": f"{MW}|1.309|1.86|0"}
    task, sub = write_task("open_microwave", "microwave", i, (rx, ry), ryaw, scene, [(chk, 1800, "Open the microwave door fully.")],
                           "Open the microwave door fully.", "open_microwave",
                           {"action": "open", "active": {"object_id": "gripper", "primitive": None}, "extra_params": {},
                            "passive": {"object_id": "Microwave", "primitive": None}}, (mx, my, mz))
    b = bindings_for(L, "open_microwave")
    manifest.append({"task": task, "kosmo_task": "open_microwave", "layout": L["name"], "spec": "specs/tasks/K01.yaml",
                     "bindings": b, "robot": [round(rx, 3), round(ry, 3), round(ryaw, 1)], "note": L["note"]})
    subs.append(sub)

# ---------------- 移保温壶 ----------------
for i, L in enumerate(LAYOUTS.MOVE_THERMOS):
    k = L["thermos"]
    kx, ky = L["thermos_xy"] or LAYOUTS.KETTLES[k]
    overs = {}
    if L["thermos_xy"]:
        overs[f"/World/Objects/{k}"] = ((kx, ky, WALL_Z + KETTLE_OFF), THERMOS_YAW_G2.get(i))
    scene = write_wrapper(f"move_thermos_l{i}", overs) if overs else write_wrapper(f"move_thermos_l{i}", {})
    # 站位沿过道的偏移：缺省壶前 +0.063（L0 实测）；L3 的壶 yaw 66°、把手朝侧面，离线可达图（tools/kosmo/reach_layouts.py）
    # 显示机器人在壶的 -0.25 ~ 0 m 范围内右手才够得着把手，取中间 -0.15
    # L3/L4 目标在同一张水吧台右侧：站位往目标方向挪，让右手既够得着把手、又够得着 0.65 m 外的目标（reach_layouts.py 核对）
    ry_off = {2: 0.063 - 0.10, 3: -0.30, 4: -0.25}.get(i, 0.063)
    rx, ry = AISLE_X, ky + ry_off
    if ky < -2.15:     # 身后是岛台侧翼（y -3.715 ~ -2.065）
        gx, gy = -4.85, max(-3.6, min(-2.18, ry))
        goal_poly = [[-5.20, gy - 0.30], [-4.66, gy - 0.30], [-4.66, min(gy + 0.30, -2.075)], [-5.20, min(gy + 0.30, -2.075)]]
        goal_z, goal_name = ISLAND_WING_Z, "island_wing"
        instr = "Pick up the thermos from the counter and put it on the island counter behind you."
    else:              # 身后 2 m 内没有台面：放到水吧台右侧 0.65 m（原 0.5 m 时目标区边缘离起点只有 0.36 m，
                       # K02 的“拿到目标 0.5 m 内”一抓起就满足，2026-11-25 Opus 批跑发现）
        gx, gy = -3.675, ky - THERMOS_SIDE_GOAL_D[i]
        goal_poly = [[-3.80, gy - 0.15], [-3.55, gy - 0.15], [-3.55, gy + 0.15], [-3.80, gy + 0.15]]
        goal_z, goal_name = WALL_Z, "wall_counter_right"
        instr = f"Pick up the thermos and put it on the counter about {round(THERMOS_SIDE_GOAL_D[i] * 100)} centimeters to your right."
    xs = [p[0] for p in goal_poly]; ys = [p[1] for p in goal_poly]
    gbox = box(((min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, goal_z + 0.008), (max(xs) - min(xs), max(ys) - min(ys), 0.06))
    V = f"/World/Objects/{k}/Model/Links/vessel"
    acts = [({"Follow": f"{V}|[0.3,0.3,0.3]|right_gripper"}, 600, "Reach the thermos."),
            ({"PickUpOnGripper": f"{V}|right_gripper"}, 900, "Pick up the thermos."),
            ({"InBBox": f"{V}|{gbox}"}, 1500, "Put the thermos down on the target surface.")]
    task, sub = write_task("move_thermos", "thermos", i, (rx, ry), 0.0, scene, acts, instr, "move_thermos",
                           {"action": "pick", "active": {"object_id": "gripper", "primitive": None},
                            "extra_params": {"pick_up_direction": "z", "pick_up_distance": 0.12},
                            "passive": {"object_id": k, "primitive": None}}, (kx, ky, WALL_Z + KETTLE_OFF))
    b = bindings_for(L, "move_thermos_to_table")
    b["goal_table"] = goal_name
    b["geo"].update({"goal_table": goal_name, "goal_polygon": goal_poly, "goal_top_z": goal_z, "goal_xy": [gx, gy],
                     "g1_goal_table": L["table"]})
    b["geo"]["furniture"] = [SURF["wall_counter"]["polygon"]] + ([SURF["island_wing"]["polygon"]] if goal_name == "island_wing" else [])
    manifest.append({"task": task, "kosmo_task": "move_thermos_to_table", "layout": L["name"], "spec": "specs/tasks/K02.yaml",
                     "bindings": b, "robot": [rx, round(ry, 3), 0.0], "instruction": instr,
                     "note": L["note"] + f"；G2 版目标改为 {goal_name}（原卡座桌 {L['table']} 够不着）"})
    subs.append(sub)

# ---------------- 装饮料进购物车 ----------------
for i, L in enumerate(LAYOUTS.CART_DRINKS):
    drinks = L["drinks"]
    face = float(L["face_yaw"])
    cx = sum(d[1] for d in drinks) / 3; cy = sum(d[2] for d in drinks) / 3
    # 底座中心到台边（L0：台边 -3.839，底座 -4.25）、相对三瓶中点的侧向偏移（机器人系，左为正）。离线可达图：
    # L2 偏左 0.10 时葡萄汁搬不进车筐，偏左 0.20 才行。L3/L4 自 d79654d 起在卡座桌 T07/T08 桌端（台面 0.75 m，原来在 1.09 m
    # 的岛台上、固定底盘只够得着 2 瓶）：tools/kosmo/reach_island_sweep.py 0.82 0.15 扫出离台边 0.41 m 时右手侧抓的可达窗口是
    # 机器人系 y -0.64 ~ +0.12，三瓶（跨 0.4 m）放在窗口中间 → 站到三瓶中点左侧 0.26 m
    surf_edge_dist = 0.41
    lat = {2: 0.20, 3: 0.26, 4: 0.26}.get(i, 0.10)
    fwd = (math.cos(math.radians(face)), math.sin(math.radians(face)))
    left = (-fwd[1], fwd[0])
    # 台边 x：放饮料的那张台面的轮廓（朝 +x 站时取最小 x，朝 -x 站时取最大 x）
    from bmk.kosmo_layout import surface_at
    poly = SURF[surface_at(drinks[0][1], drinks[0][2])]["polygon"]
    edge = min(q[0] for q in poly) if face == 0.0 else max(q[0] for q in poly)
    rx = edge - fwd[0] * surf_edge_dist
    ry = cy + left[1] * lat
    cart_off = rot((0.18, -0.81), face)                       # 机器人系：前 0.18、右 0.81
    cart = (rx + cart_off[0], ry + cart_off[1], CART_Z)
    cart_yaw = face + 90.0                                    # 车长轴沿侧向，把手（局部 +x）朝机器人
    objs = [(n, DRINK_ASSET[n][0], (x, y, z), yw, DRINK_ASSET[n][1], False) for n, x, y, z, yw in drinks]
    objs.append(("ShoppingCart", CART_ASSET, cart, cart_yaw, 12.0, True))
    write_instance(f"kosmo_cart_drinks_l{i}", objs, f"kosmo G2 装饮料 {L['name']}：{L['note']}（不含推车）")
    hx, hy = (BASKET_HALF_W, BASKET_HALF_LEN) if abs(math.sin(math.radians(cart_yaw))) > 0.7 else (BASKET_HALF_LEN, BASKET_HALF_W)
    bbox = box((cart[0], cart[1], sum(BASKET_Z) / 2), (2 * hx - 0.02, 2 * hy - 0.02, BASKET_Z[1] - BASKET_Z[0]))
    acts = []
    for n, *_ in drinks:
        e = f"/Workspace/Objects/{n}/entity"
        acts += [({"Follow": f"{e}|[0.2,0.2,0.2]|right_gripper"}, 600, f"Reach {EN[n]} on the counter."),
                 ({"PickUpOnGripper": f"{e}|right_gripper"}, 600, f"Pick up {EN[n]}."),
                 ({"InBBox": f"{e}|{bbox}"}, 900, f"Put {EN[n]} into the shopping cart.")]
    names = [d[0] for d in drinks]
    instr = f"Put {EN[names[0]]}, {EN[names[1]]} and {EN[names[2]]} from the counter into the shopping cart one by one."
    task, sub = write_task("cart_drinks", "cart", i, (rx, ry), face, "background/kosmo_appliances/genie_g2/background.usda", acts, instr,
                           "put_drinks_into_cart",
                           {"action": "pick", "active": {"object_id": "gripper", "primitive": None},
                            "extra_params": {"pick_up_direction": "z", "pick_up_distance": 0.12},
                            "passive": {"object_id": names[0], "primitive": None}}, (cx, cy, drinks[0][3]))
    b = bindings_for(L, "cart_drinks_to_cart")
    manifest.append({"task": task, "kosmo_task": "cart_drinks_to_cart", "layout": L["name"], "spec": "specs/tasks/K03.yaml",
                     "bindings": b, "robot": [round(rx, 3), round(ry, 3), face], "cart": [round(v, 3) for v in cart] + [cart_yaw],
                     "instruction": instr, "drinks": [[n, round(x, 3), round(y, 3)] for n, x, y, *_ in drinks],
                     "note": L["note"] + "；G2 版购物车停在右侧，不含推车"})
    subs.append(sub)

# robot_init_states 登记（同 open_door 的初始姿态）
p = GS / "benchmark/config/robot_init_states.py"
s = p.read_text()
marker = "# kosmo G2 布局任务（tools/kosmo/build_g2_layouts.py 生成）"
if marker in s:
    s = s[:s.index(marker)].rstrip() + "\n"
s += "\n" + marker + "\nTASK_INFO_DICT.update({\n" + "".join(f'    "{x}": {{"G2_omnipicker": G2_STATES_1}},\n' for x in subs) + "})\n"
p.write_text(s)

OUT_MANIFEST.parent.mkdir(parents=True, exist_ok=True)
json.dump(manifest, open(OUT_MANIFEST, "w"), indent=1, ensure_ascii=False)
for m in manifest:
    print(f"{m['task']:42s} {m['layout']} robot={m['robot']}  {m.get('cart', '')}")
print("manifest ->", OUT_MANIFEST)
