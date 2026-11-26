"""kosmo K03“推购物车 + 装三瓶饮料”→ genie_sim 移动底盘 G2（g2crsb90d：平台 g2_crsb_90d，G2_crsB_90d_wbc.json，free_base）的 5 个布局。

生成（每个布局 i = 0..4）：
  genie_sim 任务 g2m_manip_kosmo_cart_drinks_l<i>（sub_task kosmo_g2m_cart_drinks_l<i>，和固定底盘版 kosmo_cart_drinks_l<i> 分开）：
    config/g2m_manip_kosmo_cart_drinks_l<i>.yaml、
    benchmark/config/eval_tasks/kosmo_g2m_cart_l<i>.json、benchmark/config/llm_task/kosmo_g2m_cart_drinks_l<i>/0/
    （scene.usda 前景 = 三瓶饮料 + 购物车，物理参数从 kosmo/physics/physics_overrides.usda 拷过来）、
    robot_init_states.py 里“# kosmo G2m cart_drinks”那一段
  判定绑定 + 路线 → configs/kosmo_g2m/cart_drinks.json（字段同 configs/kosmo_g2/manifest.json，另加 platform、route）

布局（G2 的例外只写在这里，不改 kosmo/layouts.py 和判定卡）：
  饮料 5 个布局都在水吧台。L0–L2 照 layouts.py；L3/L4 在水吧台空闲区另选（layouts.py 里 L3/L4 在卡座桌 T07/T08，那是为 G1 定的）。
  推车方式：机器人站在车把手后面（底座中心到把手 0.55 m，到车心 0.935 m），双手从后上方握横杆，底盘沿水吧台过道直推。
  车停的位置：车长轴沿过道、车心 x = -4.17（车侧离台边 10.7 cm），沿过道方向离三瓶中点 0.66 m（同 G1）。
  推完松手、退后、转身朝水吧台，站到三瓶中点前（底座 x -4.25，前沿离台边 3 cm），车在身旁：车在右侧用右手，在左侧用左手。
  为什么 L3/L4 起点不照 layouts.py（卡座区 x≈-7.5）：岛台从 y -3.7 到 +3.7 连成一条、中间没有横通道，水吧台过道只有两个口
  （南口岛台侧翼 -4.646 到台边 -3.839，宽 0.81 m；北口约 0.7 m），G2 底盘 0.75×0.64 m 带着 0.45 m 宽的车要在卡座区转两个
  90° 弯再穿过去，带车原地转向要约 2.9 m 直径、南走廊只有 2.5 m；G2 比 G1 宽，原起点 x -7.52 本身就压着卡座靠背。
  所以 L3/L4 的机器人和购物车都改从水吧台过道里出发：L3 从过道北段往南推 2.5 m（最长），L4 反方向从南往北推、车停在机器人左侧（左手装）。
  L0–L2 购物车起点：L0/L1 同 G1（layouts.py 起点前方 0.66 m），L2 往北挪到离饮料 1.0 m（见 PUSH 的说明）；机器人在车后 1.185 m，
  x 用 -4.25（G2 底盘宽 0.64 m，在 G1 的 -4.15 会擦到台边 / 北头柜子），所以机器人起点比 layouts.py 往后 0.5 m 左右。

在 geniesim4 容器里跑（要 pxr）：python3 $MSS_CTR/tools/kosmo/g2m/build_cart_drinks.py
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
import layouts as LAYOUTS                      # noqa: E402
from bmk.kosmo_layout import bindings_for      # noqa: E402

GS = Path(os.environ.get("GS_PKG", "/workspace/source/geniesim_benchmark/src/geniesim_benchmark"))
OUT_MANIFEST = Path(os.environ.get("KOSMO_G2M_MANIFEST", str(REPO / "configs/kosmo_g2m/cart_drinks.json")))
OVERRIDES = REPO / "kosmo/physics/physics_overrides.usda"
PLATFORM, ROBOT_CFG, ROBOT_KEY = "g2_crsb_90d", "G2_crsB_90d_wbc.json", "G2_crsB_90d"
MARK = "# kosmo G2m cart_drinks"

WALL_Z = LAYOUTS.WALL_Z
CART_Z = 0.4135                 # 购物车资产原点离地高度（同 kosmo/build_tasks.py）
CART_X = -4.17                  # 推车时 / 停车后车心 x（车宽 ±0.224 → 车侧 -3.946，台边 -3.839）
AISLE_X = -4.25                 # 推车时、站位时底座中心 x
HANDLE_FWD = 0.55               # 底座中心 → 把手横杆（离线可达：tools/kosmo/g2m/reach_cart_drinks.py）
HANDLE_LOCAL = 0.385            # 把手横杆在车 entity 局部系的 x（kosmo 物理覆盖层 handle 碰撞盒）
CART_AHEAD = HANDLE_FWD + HANDLE_LOCAL      # 推车时车心在底座前方 0.935 m
APPROACH = 0.25                 # 开局时机器人离推车位还差多远（流程第一步“走到车把手”）
CART_TO_DRINKS = 0.66           # 停车后车心离三瓶中点（沿过道，同 G1）：车心离饮料中心约 0.81 m，K03 的线是 0.9 m
BASKET_HALF_LEN, BASKET_HALF_W, BASKET_Z = 0.359, 0.189, (0.484, 0.824)
A = "/geniesim_assets/objects/"
DRINK_ASSET = {"GrapeJuice": A + "genie/beverage_bottle/genie_beverage_bottle_009/Aligned.usda",
               "OrangeJuice": A + "genie/juice/Aligned.usda",
               "Cola": A + "benchmark/beverage_bottle/benchmark_beverage_bottle_001/Aligned.usda"}
CART_ASSET = A + "benchmark/shopping_cart/benchmark_shopping_cart_000/Aligned.usda"
EN = {"GrapeJuice": "the grape juice", "OrangeJuice": "the orange juice", "Cola": "the cola"}
# G2 的 L3/L4 饮料（水吧台空闲区 x[-3.80,-3.55]，避开 L0–L2 的位置、微波炉 y -2.97~-2.52、水槽 y 1.1~1.5；
# 三瓶间距 0.20、顺序 / 朝向照 layouts.py 的 L3 / L4 风格）
G2M_DRINKS = {
    3: [("GrapeJuice", -3.70, -1.80, 0), ("OrangeJuice", -3.70, -2.00, 20), ("Cola", -3.70, -2.20, 0)],
    4: [("Cola", -3.68, 0.40, 0), ("GrapeJuice", -3.70, 0.20, -60), ("OrangeJuice", -3.68, 0.00, 0)],
}
# 每个布局的推车方向（机器人朝向，世界 yaw）、购物车开局车心 y、机器人开局 x（缺省 AISLE_X）。
# 开局车心离三瓶中点至少 1.0 m：K03 的 cart_at_counter = 车外形离台 ≤ 30 cm 且车心离饮料中心 ≤ 0.9 m，车在水吧台过道里
# 第一项一直成立，第二项近了开局就判达成（2026-11-25 probe 回合 t=1.15 s 就达成；G1 原版 L2 车心离饮料也只有 0.78 m）。
#   L0 / L1：车起点同 G1（layouts.py 起点前方 0.66 m），机器人往后退到车后 1.185 m（G2 手到把手 0.55 m + 走到把手 0.25 m）
#   L2：车再往北挪到离饮料 1.0 m（y 1.66），机器人起点 (-4.95, 2.845)：过道北头 x -4.6~-3.8、y 3.0~3.6 有个箱体，
#       机器人站在 -4.25 会压着它，起点挪到过道西侧，先斜着走到车把手后面
#   L3：车起点在过道北段，离饮料 1.83 m（推 2.47 m）；L4：反方向从南往北推，车起点离饮料 1.06 m
PUSH = {0: (-90.0, 0.54, None), 1: (-90.0, -0.46, None), 2: (-90.0, 1.66, -4.95), 3: (-90.0, -0.23, None), 4: (90.0, -0.75, None)}


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return [round(math.cos(h), 6), 0.0, 0.0, round(math.sin(h), 6)]


def box(center, size):
    return f"{center[0]:.3f},{center[1]:.3f},{center[2]:.3f}|{size[0]:.3f},{size[1]:.3f},{size[2]:.3f}"


def layout(i):
    """G2 移动版布局 i：饮料、车起点 / 终点、机器人起点、推车后站位、用哪只手。"""
    L = LAYOUTS.CART_DRINKS[i]
    drinks = G2M_DRINKS.get(i) or [(n, x, y, yw) for n, x, y, z, yw in L["drinks"]]
    drinks = [(n, x, y, WALL_Z + LAYOUTS.BOTTLE_HALF[n] + 0.001, yw) for n, x, y, yw in drinks]
    cx = sum(d[1] for d in drinks) / 3; cy = sum(d[2] for d in drinks) / 3
    walk, cart_y0, rx0 = PUSH[i]
    s = 1.0 if walk == 90.0 else -1.0                       # 推车方向的 y 符号
    cart_goal = (CART_X, cy + s * CART_TO_DRINKS)
    cart0 = (CART_X, cart_y0)
    robot0 = (rx0 or AISLE_X, round(cart_y0 - s * (CART_AHEAD + APPROACH), 3))
    assert math.hypot(cart0[0] - cx, cart0[1] - cy) >= 0.99, (i, "开局车离饮料太近，cart_at_counter 会白送")
    push_end = (AISLE_X, cart_goal[1] - s * CART_AHEAD)      # 推到位时底座位置
    arm = "right" if s < 0 else "left"                       # 车在机器人右侧（推 -y）/ 左侧（推 +y）
    stance = (AISLE_X, round(cy + (0.12 if arm == "right" else -0.12), 3))   # 底座离车 4.7 cm
    note = L["note"] if i < 3 else {3: "水吧台微波炉左侧（G2 版新位置），从过道北段往南推 2.5 m",
                                     4: "水吧台中段偏水槽（G2 版新位置），饮料顺序打乱，反方向从南往北推、车停左侧"}[i]
    return {"name": L["name"], "note": note, "drinks": drinks, "drinks_xy": (cx, cy),
            "start": robot0, "goal": push_end, "walk_yaw": walk, "face_yaw": 0.0, "final": stance,
            "robot_xy": robot0, "robot_yaw_deg": walk, "cart_start": cart0, "cart_goal": cart_goal,
            "cart_yaw": walk + 180.0, "arm": arm}


# ---------------- 场景实例（前景物体 + kosmo 物理参数） ----------------
def copy_physics(src, dst, name):
    """把覆盖层 /World/Objects/<name> 的整棵 over 拷到实例层；购物车碰撞盒补成 def Cube（覆盖层里一部分只是 over），
    物理材质拷进物体自己下面（/World/PhysicsMaterials 在 genie 的 /Workspace 引用里不存在）。"""
    sp = Sdf.Path(f"/World/Objects/{name}")
    if not src.GetPrimAtPath(sp):
        return
    Sdf.CopySpec(src, sp, dst, sp)
    mats = {}

    def walk(path):
        spec = dst.GetPrimAtPath(path)
        for rel in spec.relationships:
            if rel.name == "material:binding:physics":
                tgts = list(rel.targetPathList.prependedItems) + list(rel.targetPathList.explicitItems)
                new = []
                for t in tgts:
                    if str(t).startswith("/World/PhysicsMaterials/"):
                        mats[t.name] = t
                        new.append(sp.AppendChild("PhysicsMaterials").AppendChild(t.name))
                    else:
                        new.append(t)
                rel.targetPathList.ClearEditsAndMakeExplicit()
                rel.targetPathList.explicitItems = new
        for c in spec.nameChildren:
            walk(c.path)
    walk(sp)
    if mats:
        m = Sdf.CreatePrimInLayer(dst, sp.AppendChild("PhysicsMaterials")); m.specifier = Sdf.SpecifierDef; m.typeName = "Scope"
        for n, t in mats.items():
            Sdf.CopySpec(src, t, dst, sp.AppendChild("PhysicsMaterials").AppendChild(n))
    sc = dst.GetPrimAtPath(sp.AppendPath("entity/simple_collision"))
    if sc:
        sc.specifier = Sdf.SpecifierDef
        for c in sc.nameChildren:
            c.specifier = Sdf.SpecifierDef; c.typeName = "Cube"
            lo = c.GetInfo("apiSchemas") if c.HasInfo("apiSchemas") else Sdf.TokenListOp()
            items = list(lo.prependedItems)
            for api in ("PhysicsCollisionAPI", "MaterialBindingAPI"):
                if api not in items:
                    items.append(api)
            lo.prependedItems = items; c.SetInfo("apiSchemas", lo)
            if "size" not in c.attributes:
                Sdf.AttributeSpec(c, "size", Sdf.ValueTypeNames.Double).default = 1.0
            if "purpose" not in c.attributes:
                Sdf.AttributeSpec(c, "purpose", Sdf.ValueTypeNames.Token, variability=Sdf.VariabilityUniform).default = "guide"
            if "xformOpOrder" not in c.attributes:
                Sdf.AttributeSpec(c, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform).default = \
                    ["xformOp:translate", "xformOp:scale"]


def write_instance(sub, objs, note):
    d = GS / "benchmark/config/llm_task" / sub / "0"
    d.mkdir(parents=True, exist_ok=True)
    out = d / "scene.usda"
    if out.exists():
        out.unlink()
    src = Sdf.Layer.FindOrOpen(str(OVERRIDES))
    layer = Sdf.Layer.CreateNew(str(out))
    layer.defaultPrim = "World"
    layer.documentation = note
    w = Sdf.CreatePrimInLayer(layer, "/World"); w.specifier = Sdf.SpecifierDef
    o = Sdf.CreatePrimInLayer(layer, "/World/Objects"); o.specifier = Sdf.SpecifierDef
    for name, asset, (x, y, z), yaw in objs:
        copy_physics(src, layer, name)
        spec = Sdf.CreatePrimInLayer(layer, f"/World/Objects/{name}")
        spec.specifier = Sdf.SpecifierDef; spec.typeName = "Xform"
        spec.payloadList.Prepend(Sdf.Payload(asset))
        h = math.radians(yaw) / 2
        Sdf.AttributeSpec(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(x, y, z)
        Sdf.AttributeSpec(spec, "xformOp:orient", Sdf.ValueTypeNames.Quatf).default = Gf.Quatf(math.cos(h), 0, 0, math.sin(h))
        Sdf.AttributeSpec(spec, "xformOp:scale", Sdf.ValueTypeNames.Float3).default = Gf.Vec3f(1, 1, 1)
        Sdf.AttributeSpec(spec, "xformOpOrder", Sdf.ValueTypeNames.TokenArray, variability=Sdf.VariabilityUniform).default = \
            ["xformOp:translate", "xformOp:orient", "xformOp:scale"]
    layer.Save()
    info = {"layout": {n: {"description": {"semantic_name": [n]}, "keywords": [], "tags": [], "usd": a.split("/")[-2],
                           "xyz": list(xyz), "xyzw": [0.0, 0.0, math.sin(math.radians(yw) / 2), math.cos(math.radians(yw) / 2)]}
                       for n, a, xyz, yw in objs},
            "relations": {"graph": {"directed": True, "graph": {"rankdir": "LR"}, "links": [], "multigraph": False,
                                    "nodes": [{"id": "root_scene_kosmo"}]}},
            "scene_id": f"kosmo_appliances_{sub}", "seed": 1}
    json.dump(info, open(d / "scene_info.json", "w"), indent=2)
    return d


def card_steps(hz=30):
    t = float(re.search(r"^t_max:\s*([\d.]+)", (REPO / "specs/tasks/K03.yaml").read_text(), re.M).group(1))
    return int(round(t * hz))


def write_task(i, L, acts_steps, instruction):
    sub = f"kosmo_g2m_cart_drinks_l{i}"
    eval_name = f"kosmo_g2m_cart_l{i}"
    door = json.load(open(GS / "benchmark/config/eval_tasks/open_the_door_g2_90d.json"))
    tmpl = json.load(open(GS / "benchmark/config/eval_tasks/kosmo_cart_g2_op.json"))
    pose = {"position": [L["start"][0], L["start"][1], 0.0], "quaternion": yaw_quat(L["walk_yaw"])}
    tmpl["task"] = eval_name
    tmpl["robot"] = dict(door["robot"])
    tmpl["robot"].pop("robot_init_joints", None)            # 初始关节由 robot_init_states.py 给（G2_STATES_1，同固定底盘版）
    tmpl["robot"]["robot_cfg"] = ROBOT_CFG
    tmpl["robot"]["free_base"] = True
    tmpl["robot"]["robot_init_pose"] = {"workspace_00": pose}
    tmpl["generalization"]["init_base"] = {"enable": True, "num": 0, "poses_by_instance": {"0": pose}, "x_thresh": 0.0, "y_thresh": 0.0}
    tmpl["recording_setting"]["camera_list"] = door["recording_setting"]["camera_list"]
    tmpl["scene"]["function_space_objects"]["workspace_00"]["position"] = [L["drinks_xy"][0], L["drinks_xy"][1], L["drinks"][0][3]]
    tmpl["stages"][0]["passive"]["object_id"] = L["drinks"][0][0]
    json.dump(tmpl, open(GS / f"benchmark/config/eval_tasks/{eval_name}.json", "w"), indent=2)
    (GS / f"config/g2m_manip_kosmo_cart_drinks_l{i}.yaml").write_text(
        "app:\n  physics_step: 60\n  enable_rate_limit: true\n  enable_ros: false\nbenchmark:\n"
        f"  task_name: {eval_name}\n  platform: {PLATFORM}\n  sub_task_name: {sub}\n  seed: 1\n  model_arc: corobot\n"
        "  num_episode: 1\n  record: false\n")
    d = GS / "benchmark/config/llm_task" / sub / "0"
    acts = [{"ActionSetWaitAny": [chk, {"StepOut": so}]} for chk, so, _ in acts_steps]
    acts.append({"StepOut": card_steps()})       # 只等：判定卡（BMK_CARD_END）判完才结束，见 tools/kosmo/build_g2_layouts.py
    steps = [{"checker": chk, "instruction": ins, "step_out": so} for chk, so, ins in acts_steps]
    json.dump({"problem1": {"Acts": [{"ActionList": acts}], "Init": [], "Objects": [], "Problem": "put_drinks_into_cart"}},
              open(d / "problems.json", "w"), indent=2)
    json.dump({"instructions": [{"instruction": instruction}], "subtask_steps": steps, "task_id": sub}, open(d / "instructions.json", "w"), indent=2)
    return f"g2m_manip_kosmo_cart_drinks_l{i}", sub


def main():
    manifest, subs = [], []
    for i in range(5):
        L = layout(i)
        sub = f"kosmo_g2m_cart_drinks_l{i}"
        objs = [(n, DRINK_ASSET[n], (x, y, z), yw) for n, x, y, z, yw in L["drinks"]]
        objs.append(("ShoppingCart", CART_ASSET, (L["cart_start"][0], L["cart_start"][1], CART_Z), L["cart_yaw"]))
        write_instance(sub, objs, f"kosmo G2 移动版 推车装饮料 {L['name']}：{L['note']}（tools/kosmo/g2m/build_cart_drinks.py 生成）")
        gx, gy = L["cart_goal"]
        # genie 自带检查链：车推到位（车心在终点 ±0.25 m 内）→ 每瓶 Follow / PickUp / 进车筐（按车终点算的车筐，四周放宽 3 cm）
        cart_box = box((gx, gy, CART_Z), (0.5, 0.5, 0.4))
        bbox = box((gx, gy, sum(BASKET_Z) / 2), (2 * BASKET_HALF_W + 0.06, 2 * BASKET_HALF_LEN + 0.06, BASKET_Z[1] - BASKET_Z[0]))
        g = f"{L['arm']}_gripper"
        acts = [({"InBBox": f"/Workspace/Objects/ShoppingCart/entity|{cart_box}"}, 1800, "Push the shopping cart to the bar counter.")]
        for n, *_ in L["drinks"]:
            e = f"/Workspace/Objects/{n}/entity"
            acts += [({"Follow": f"{e}|[0.2,0.2,0.2]|{g}"}, 600, f"Reach {EN[n]} on the counter."),
                     ({"PickUpOnGripper": f"{e}|{g}"}, 600, f"Pick up {EN[n]}."),
                     ({"InBBox": f"{e}|{bbox}"}, 900, f"Put {EN[n]} into the shopping cart.")]
        names = [d[0] for d in L["drinks"]]
        instr = (f"Push the shopping cart to the bar counter, then put {EN[names[0]]}, {EN[names[1]]} and {EN[names[2]]} "
                 "into the shopping cart one by one.")
        task, sub = write_task(i, L, acts, instr)
        b = bindings_for({"name": L["name"], "drinks": [list(d) for d in L["drinks"]]}, "cart_drinks_to_cart")
        r3 = lambda p: [round(v, 3) for v in p]
        manifest.append({
            "task": task, "kosmo_task": "cart_drinks_to_cart", "layout": L["name"], "spec": "specs/tasks/K03.yaml",
            "platform": PLATFORM, "bindings": b,
            "robot": r3(L["start"]) + [L["walk_yaw"]],
            "cart": r3(L["cart_start"]) + [CART_Z, L["cart_yaw"]],
            "instruction": instr, "drinks": [[n, round(x, 3), round(y, 3)] for n, x, y, *_ in L["drinks"]],
            "route": {"arm": L["arm"], "push_yaw": L["walk_yaw"], "cart_goal": r3(L["cart_goal"]), "push_end": r3(L["goal"]),
                      "stance": list(L["final"]) + [0.0], "handle_fwd": HANDLE_FWD, "cart_ahead": CART_AHEAD},
            "note": L["note"]})
        subs.append(sub)
    p = GS / "benchmark/config/robot_init_states.py"
    s = p.read_text()
    lines = s.split("\n")
    keep, skip = [], False
    for ln in lines:                       # 只删自己那一段（标记行开头，到下一个空行为止）
        if ln.startswith(MARK):
            skip = True
            continue
        if skip:
            if ln.strip() == "":
                skip = False
            continue
        keep.append(ln)
    s = "\n".join(keep).rstrip() + "\n"
    s += "\n" + MARK + "（tools/kosmo/g2m/build_cart_drinks.py 生成，初始姿态同固定底盘版 G2_STATES_1）\nTASK_INFO_DICT.update({\n" + \
        "".join(f'    "{x}": {{"{ROBOT_KEY}": G2_STATES_1}},\n' for x in subs) + "})\n"
    p.write_text(s)
    OUT_MANIFEST.parent.mkdir(parents=True, exist_ok=True)
    json.dump(manifest, open(OUT_MANIFEST, "w"), indent=1, ensure_ascii=False)
    for m in manifest:
        print(f"{m['task']:38s} {m['layout']} robot={m['robot']} cart={m['cart'][:2]}→{m['route']['cart_goal']} "
              f"arm={m['route']['arm']} stance={m['route']['stance'][:2]} drinks={m['drinks']}")
    print("manifest ->", OUT_MANIFEST)


if __name__ == "__main__":
    main()
