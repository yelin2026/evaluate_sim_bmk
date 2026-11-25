"""kosmo 开微波炉 × 5 个布局 → genie_sim 移动版 G2（g2crsb90d：平台 g2_crsb_90d，robot_cfg G2_crsB_90d_wbc.json，free_base）任务。

布局（微波炉位姿、站位、起点）在 tools/kosmo/g2m/mw_geom.py。与固定底盘版（tools/kosmo/build_g2_layouts.py）的区别：
  - 微波炉 5 个布局都在水吧台上（用户为智元 G2 定的例外；kosmo/layouts.py 的 L1–L4 在卡座桌上，是照顾宇树 G1 的），
    并且物理固定：场景外壳给柜体加一个连到世界的固定关节（柜体是铰接根，固定关节让它变成固定基座铰接体，门照常转）；
    门轴静摩擦 1.5 N·m（同 kosmo/build_tasks.py 5d692b7：资产原值 0.654 时门会自己飘开 4–9°）
  - 机器人起点在沿墙过道上、离操作站位 2–3 m（G1 版一开局就站在门前），要先走过去
每个布局一个 genie_sim 任务：
  g2m_manip_kosmo_open_microwave_l<i>：config/*.yaml、benchmark/config/eval_tasks/kosmo_microwave_l<i>_g2m.json、
  benchmark/config/llm_task/kosmo_g2m_open_microwave_l<i>/0/、robot_init_states.py 里 "# kosmo G2m open_microwave" 一段；
  场景外壳 genie_g2/g2m_open_microwave_l<i>.usda；判定绑定 → configs/kosmo_g2m/open_microwave.json

在 geniesim4 容器里跑（要 pxr 和本仓库）：
  python3 $MSS_CTR/tools/kosmo/g2m/build_open_microwave.py [--check]     # --check：先核对微波炉和场景物体不重叠（约 1 分钟）
"""
import argparse
import json
import math
import os
import re
import sys
from pathlib import Path

import numpy as np
from pxr import Gf, Sdf, Usd, UsdGeom

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
sys.path.insert(0, str(REPO))
sys.path.insert(0, str(REPO / "kosmo"))
sys.path.insert(0, str(HERE))
import layouts as LAYOUTS                          # noqa: E402
import mw_geom as G                                # noqa: E402
from bmk.kosmo_layout import bindings_for          # noqa: E402

GS = Path(os.environ.get("GS_PKG", "/workspace/source/geniesim_benchmark/src/geniesim_benchmark"))
ASSETS = Path(os.environ.get("GS_ASSETS", "/geniesim_assets"))
KOSMO = ASSETS / "background/kosmo_appliances"
WRAP_DIR = KOSMO / "genie_g2"
OUT_MANIFEST = REPO / "configs/kosmo_g2m/open_microwave.json"
MARKER = "# kosmo G2m open_microwave（tools/kosmo/g2m/build_open_microwave.py 生成）"
MW = "/World/Objects/Microwave"
CAB = MW + "/Model/Links/cabinet"
SCAN_COLLIDERS = ["/World/Aligned/Collision/Mesh", "/World/Aligned/Collision/WallCounterSurface",
                  "/World/Aligned/Collision/ExposedCountertop", "/World/Aligned/Collision/KettleCountertopSupport"]
INSTR = "Go to the microwave on the counter and open its door fully."   # 0.1.3：写明 fully（判定要 60°，只说 open 时 Opus 开到四五十度就停）


def surface_z(xy):
    """水吧台台面高度：free_space.json 射线探测（2 cm 格）在微波炉前半部分（吊柜挡不住的地方）的 95 分位 + 1 mm，
    不低于 L0 原位的 0.8367（扫描台面略倾斜：L0 一带前沿 0.831、后面 0.837；中段 0.837–0.840）。柜体宁可悬空几毫米，不压进台面。"""
    d = json.load(open(KOSMO / "tasks/free_space.json"))["wall_counter"]
    H = np.array(d["hits"]); x0, y0, s = d["x0"], d["y0"], d["step"]
    i0, i1 = int((xy[0] - 0.15 - x0) / s), int((xy[0] - x0) / s)
    j0, j1 = int((xy[1] - 0.15 - y0) / s), int((xy[1] + 0.15 - y0) / s)
    v = H[max(i0, 0):i1, j0:j1].ravel()
    v = v[(v > 0.80) & (v < 0.87)]
    return max(float(np.percentile(v, 95)) + 0.001, 0.8367) if v.size else 0.8367


# ---------------- 重叠核对 ----------------
def occupancy(z0=0.85, z1=1.15, step=0.02, box=(-3.95, -3.0, -3.7, 2.2)):
    """场景网格（扫描碰撞体 + 前景物体，不含微波炉）在台面上方 z0–z1 的占用栅格：三角形上均匀撒点。"""
    X0, X1, Y0, Y1 = box
    occ = np.zeros((int((X1 - X0) / step) + 1, int((Y1 - Y0) / step) + 1), bool)
    st = Usd.Stage.Open(str(WRAP_DIR / "background.usda"))
    xc = UsdGeom.XformCache(0)
    rng = np.random.default_rng(0)
    for p in st.Traverse():
        if not p.IsA(UsdGeom.Mesh) or str(p.GetPath()).startswith(MW):
            continue
        m = UsdGeom.Mesh(p)
        pts = m.GetPointsAttr().Get()
        if not pts:
            continue
        T = np.array(xc.GetLocalToWorldTransform(p))
        P = (np.c_[np.array(pts, float), np.ones(len(pts))] @ T)[:, :3]
        lo, hi = P.min(0), P.max(0)
        if hi[0] < X0 or lo[0] > X1 or hi[1] < Y0 or lo[1] > Y1 or hi[2] < z0 or lo[2] > z1:
            continue
        cnt = np.array(m.GetFaceVertexCountsAttr().Get()); idx = np.array(m.GetFaceVertexIndicesAttr().Get())
        tris, k = [], 0
        for c in cnt:
            tris += [(idx[k], idx[k + t], idx[k + t + 1]) for t in range(1, c - 1)]
            k += c
        tris = np.array(tris)
        A, B, C = P[tris[:, 0]], P[tris[:, 1]], P[tris[:, 2]]
        L = np.maximum(np.linalg.norm(B - A, axis=1), np.linalg.norm(C - A, axis=1))
        rep = np.repeat(np.arange(len(tris)), np.clip((L / 0.01).astype(int) ** 2, 1, 400))
        u, v = rng.random(len(rep)), rng.random(len(rep)); f = u + v > 1; u[f] = 1 - u[f]; v[f] = 1 - v[f]
        Q = np.r_[A[rep] + u[:, None] * (B[rep] - A[rep]) + v[:, None] * (C[rep] - A[rep]), P]
        Q = Q[(Q[:, 0] >= X0) & (Q[:, 0] <= X1) & (Q[:, 1] >= Y0) & (Q[:, 1] <= Y1) & (Q[:, 2] >= z0) & (Q[:, 2] <= z1)]
        occ[((Q[:, 0] - X0) / step).astype(int), ((Q[:, 1] - Y0) / step).astype(int)] = True
    return occ, X0, Y0, step


def check_footprint(lay, occ, margin=0.01):
    """微波炉占地（+余量）和开门扫过的区域（门轴为圆心、半径 0.36、0–90°，只算台面以内）里有没有场景物体；占地不出台面前沿 2 cm 以上。"""
    grid, X0, Y0, s = occ
    def hits(P):
        i = np.floor((P[:, 0] - X0) / s).astype(int); j = np.floor((P[:, 1] - Y0) / s).astype(int)
        ok = (i >= 0) & (i < grid.shape[0]) & (j >= 0) & (j < grid.shape[1])
        return int(grid[i[ok], j[ok]].sum())
    hx, hy = G.MW_HALF_X + margin, G.MW_HALF_Y + margin
    g = np.mgrid[-hx:hx:0.01, -hy:hy:0.01].reshape(2, -1).T
    P = np.array([G.local_to_world(lay, [x, y, 0])[:2] for x, y in g])
    hinge_l = G.rz(-G.MW0_YAW).apply(G.HINGE0 - G.MW0)[:2]
    door = [hinge_l + r * np.array([math.cos(t), -math.sin(t)]) + [0, -0.02]
            for t in np.radians(np.arange(0, 91, 5)) for r in np.arange(0.02, 0.36, 0.02)]
    D = np.array([G.local_to_world(lay, [x, y, 0])[:2] for x, y in door])
    D = D[D[:, 0] > G.COUNTER_EDGE]
    return {"overhang_cm": round(max(0.0, G.COUNTER_EDGE - P[:, 0].min() - margin) * 100, 1),
            "body_hits": hits(P), "door_hits": hits(D)}


# ---------------- 场景外壳 ----------------
def write_wrapper(i, lay):
    """genie_g2/g2m_open_microwave_l<i>.usda：叠加 background.usda（接触报告、物理覆盖层），挪微波炉、固定柜体、门轴静摩擦。"""
    name = f"g2m_open_microwave_l{i}"
    path = WRAP_DIR / f"{name}.usda"
    if path.exists():
        path.unlink()
    layer = Sdf.Layer.CreateNew(str(path))
    layer.subLayerPaths.append("./background.usda")
    layer.defaultPrim = "World"
    layer.documentation = (f"kosmo 移动版 G2 开微波炉 {lay['name']}（tools/kosmo/g2m/build_open_microwave.py 生成）：{lay['note']}。"
                           "微波炉柜体用固定关节连到世界（物理固定，门照常能开）；门轴静摩擦 1.5 N·m（同 kosmo/build_tasks.py 5d692b7）；微波炉与扫描台面 / 扫描网格不互碰（扫描里有 L0 原位的影子微波炉）。")
    c = G.mw_center(lay, lay["surface_z"])
    spec = Sdf.CreatePrimInLayer(layer, MW)
    spec.specifier = Sdf.SpecifierOver
    Sdf.AttributeSpec(spec, "xformOp:translate", Sdf.ValueTypeNames.Double3).default = Gf.Vec3d(*map(float, c))
    Sdf.AttributeSpec(spec, "xformOp:rotateZ", Sdf.ValueTypeNames.Float).default = float(lay["yaw"])
    # 微波炉三个连杆与水吧台一带的扫描碰撞体互不碰撞：扫描网格里本身就有一台 L0 原位的“影子微波炉”，柜体固定后
    # 门和影子 / 台面重叠会被弹开（2026-11-25 P110 ref_20261125_125626：L0 开局 0.5 s 门甩到 106° 限位，L3/L4 开局漂 2–6°）。
    # 柜体已用固定关节钉住，不需要台面托着；门在台面以上转，不碰台面
    for link in ("cabinet", "door", "turntable"):
        ls = Sdf.CreatePrimInLayer(layer, f"{MW}/Model/Links/{link}")
        ls.specifier = Sdf.SpecifierOver
        ops = Sdf.TokenListOp(); ops.prependedItems = ["PhysicsFilteredPairsAPI"]; ls.SetInfo("apiSchemas", ops)
        rel = Sdf.RelationshipSpec(ls, "physics:filteredPairs")
        for c in SCAN_COLLIDERS:
            rel.targetPathList.Prepend(Sdf.Path(c))
    hinge = Sdf.CreatePrimInLayer(layer, MW + "/Model/Joints/door_hinge")
    hinge.specifier = Sdf.SpecifierOver
    Sdf.AttributeSpec(hinge, "physxJointAxis:angular:staticFrictionEffort", Sdf.ValueTypeNames.Float).default = 1.5
    layer.Save()
    # 柜体在世界系的位姿（挪过之后）→ 固定关节 localPos0/localRot0（body0 不填 = 世界）
    st = Usd.Stage.Open(str(path))
    T = UsdGeom.Xformable(st.GetPrimAtPath(CAB)).ComputeLocalToWorldTransform(0)
    pos = T.ExtractTranslation(); rot = T.ExtractRotationQuat()
    j = Sdf.CreatePrimInLayer(layer, MW + "/Model/Joints/g2m_fix_cabinet")
    j.specifier = Sdf.SpecifierDef; j.typeName = "PhysicsFixedJoint"
    r1 = Sdf.RelationshipSpec(j, "physics:body1"); r1.targetPathList.Prepend(Sdf.Path(CAB))
    Sdf.AttributeSpec(j, "physics:localPos0", Sdf.ValueTypeNames.Point3f).default = Gf.Vec3f(*pos)
    Sdf.AttributeSpec(j, "physics:localRot0", Sdf.ValueTypeNames.Quatf).default = Gf.Quatf(rot.GetReal(), Gf.Vec3f(rot.GetImaginary()))
    Sdf.AttributeSpec(j, "physics:localPos1", Sdf.ValueTypeNames.Point3f).default = Gf.Vec3f(0, 0, 0)
    Sdf.AttributeSpec(j, "physics:localRot1", Sdf.ValueTypeNames.Quatf).default = Gf.Quatf(1, 0, 0, 0)
    Sdf.AttributeSpec(j, "physics:excludeFromArticulation", Sdf.ValueTypeNames.Bool).default = False
    layer.Save()
    return f"background/kosmo_appliances/genie_g2/{name}.usda", [round(float(v), 4) for v in pos]


def card_steps(hz=30):
    t = float(re.search(r"^t_max:\s*([\d.]+)", (REPO / "specs/tasks/K01.yaml").read_text(), re.M).group(1))
    return int(round(t * hz))


def yaw_quat(deg):
    h = math.radians(deg) / 2
    return [round(math.cos(h), 6), 0.0, 0.0, round(math.sin(h), 6)]


def write_task(i, lay, scene_usd):
    sub = f"kosmo_g2m_open_microwave_l{i}"
    task = f"g2m_manip_{sub.replace('kosmo_g2m_', 'kosmo_')}"          # g2m_manip_kosmo_open_microwave_l<i>
    eval_name = f"kosmo_microwave_l{i}_g2m"
    door = json.load(open(GS / "benchmark/config/eval_tasks/open_the_door_g2_90d.json"))
    sx, sy, syaw = lay["start"]
    c = G.mw_center(lay, lay["surface_z"])
    tmpl = {
        "generalization": {},                                        # 不用 open_the_door 的 init_base（会覆盖起点）
        "objects": {"constraints": None, "extra_objects": [], "fix_objects": [], "task_related_objects": []},
        "problem_instance": 0,
        "recording_setting": dict(door["recording_setting"], num_of_episode=1),
        "robot": dict(door["robot"], robot_init_pose={"workspace_00": {"position": [sx, sy, door["robot"]["robot_init_pose"]["workspace_00"]["position"][2]],
                                                                       "quaternion": yaw_quat(syaw)}}),
        "scene": {"function_space_objects": {"workspace_00": {"material_obj_prim": {}, "position": [float(v) for v in c],
                                                              "quaternion": [1.0, 0.0, 0.0, 0.0], "size": [0, 0, 0]}},
                  "scene_id": "workspace_00", "scene_info_dir": "background/kosmo_appliances/genie_g2", "scene_usd": scene_usd},
        "stages": [{"action": "open", "active": {"object_id": "gripper", "primitive": None}, "extra_params": {},
                    "passive": {"object_id": "Microwave", "primitive": None}}],
        "task": eval_name,
    }
    json.dump(tmpl, open(GS / f"benchmark/config/eval_tasks/{eval_name}.json", "w"), indent=2)
    yaml = (GS / "config/g2crsb90d_wbc_open_the_door.yaml").read_text()
    yaml = yaml.replace("task_name: open_the_door_g2_90d", f"task_name: {eval_name}") \
               .replace("sub_task_name: open_the_door", f"sub_task_name: {sub}") \
               .replace("num_instances: 10", "num_instances: 1").replace("seed: 0", "seed: 1") \
               .replace("record_video_dir: /geniesim/main/output/eval_video\n", "")
    assert eval_name in yaml and sub in yaml, yaml
    (GS / f"config/{task}.yaml").write_text(yaml)
    d = GS / "benchmark/config/llm_task" / sub / "0"
    d.mkdir(parents=True, exist_ok=True)
    chk = {"PushPull": f"{CAB}|1.309|1.86|0"}
    # 最后一段只等：genie_sim 自带检查过了也不立刻结束回合，回合长度由判定卡（BMK_CARD_END）决定
    acts = [{"ActionSetWaitAny": [chk, {"StepOut": card_steps()}]}, {"StepOut": card_steps()}]
    json.dump({"problem1": {"Acts": [{"ActionList": acts}], "Init": [], "Objects": [], "Problem": "open_microwave"}},
              open(d / "problems.json", "w"), indent=2)
    json.dump({"instructions": [{"instruction": INSTR}],
               "subtask_steps": [{"checker": chk, "instruction": INSTR, "step_out": card_steps()}], "task_id": sub},
              open(d / "instructions.json", "w"), indent=2)
    for f in ("scene.usda", "scene_info.json"):
        if (d / f).exists():
            (d / f).unlink()
    layer = Sdf.Layer.CreateNew(str(d / "scene.usda"))                # 物体都在背景里：空前景
    layer.defaultPrim = "World"
    w = Sdf.CreatePrimInLayer(layer, "/World"); w.specifier = Sdf.SpecifierDef
    o = Sdf.CreatePrimInLayer(layer, "/World/Objects"); o.specifier = Sdf.SpecifierDef
    layer.Save()
    json.dump({"layout": {}, "relations": {"graph": {"directed": True, "graph": {"rankdir": "LR"}, "links": [], "multigraph": False,
               "nodes": [{"id": "root_scene_kosmo"}]}}, "scene_id": f"kosmo_appliances_{sub}", "seed": 1}, open(d / "scene_info.json", "w"), indent=2)
    return task, sub


def register_init_states(subs):
    """robot_init_states.py：只增删自己那一段（标记行到下一个空行），写之前重读文件（K02/K03 的会话也在改这个文件）。"""
    p = GS / "benchmark/config/robot_init_states.py"
    s = p.read_text()
    if MARKER in s:
        a0 = s.index(MARKER)
        a1 = s.index("})\n", a0) + 3
        s = s[:a0].rstrip("\n") + "\n" + s[a1:].lstrip("\n")
    block = MARKER + "\nTASK_INFO_DICT.update({\n" + "".join(
        f'    "{x}": {{"G2_crsB_90d": OPEN_THE_DOOR_G2_90D_STATES, "G2_90d": OPEN_THE_DOOR_G2_90D_STATES}},\n' for x in subs) + "})\n"
    s = s.rstrip("\n") + "\n\n" + block
    p.write_text(s)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="核对微波炉 / 开门区域与场景物体不重叠")
    a = ap.parse_args()
    occ = occupancy() if a.check else None
    manifest, subs, bad = [], [], []
    for i, lay in enumerate(G.LAYOUTS):
        lay = dict(lay, surface_z=surface_z(lay["xy"]) if i else 0.8367)
        if occ is not None:
            chk = check_footprint(lay, occ)
            ok = i == 0 or (chk["body_hits"] == 0 and chk["door_hits"] == 0 and chk["overhang_cm"] <= 2.0)
            print(f"L{i} 重叠核对：{chk} {'通过' if ok else '不通过'}" + ("（L0 = 扫描原位，扫描网格里有它自己）" if i == 0 else ""))
            bad += [] if ok else [lay["name"]]
        st = G.stance(lay)
        assert G.stance_free(st), f"L{i} 站位底盘碰台面 / 岛台：{st}"
        assert lay["start"] and G.stance_free(lay["start"]), f"L{i} 起点底盘碰台面 / 岛台：{lay['start']}"
        scene, cab = write_wrapper(i, lay)
        task, sub = write_task(i, lay, scene)
        subs.append(sub)
        # 判定绑定：layouts.py 同名布局的绑定，几何换成水吧台上的新位置（appliance / 铰链名不变）
        L = dict(LAYOUTS.OPEN_MICROWAVE[i])
        L["microwave"] = {"xy": tuple(lay["xy"]), "z": lay["surface_z"] + G.MW_HALF_H, "yaw": lay["yaw"]}
        L["robot_xy"] = tuple(st[:2]); L["robot_yaw_deg"] = st[2]
        b = bindings_for(L, "open_microwave")
        dist = math.hypot(lay["start"][0] - st[0], lay["start"][1] - st[1])
        manifest.append({"task": task, "kosmo_task": "open_microwave", "layout": lay["name"], "spec": "specs/tasks/K01.yaml",
                         "bindings": b, "robot": [round(v, 3) for v in lay["start"]], "stance": [round(v, 3) for v in st],
                         "microwave": {"xy": list(lay["xy"]), "yaw": lay["yaw"], "z": round(lay["surface_z"] + G.MW_HALF_H, 4),
                                       "cabinet_world": cab, "fixed": True},
                         "platform": "g2_crsb_90d", "robot_cfg": "G2_crsB_90d_wbc.json", "instruction": INSTR,
                         "note": f"{lay['note']}；起点离操作站位 {dist:.1f} m（G1 版开局就在门前），微波炉柜体物理固定"})
    register_init_states(subs)
    OUT_MANIFEST.parent.mkdir(parents=True, exist_ok=True)
    json.dump(manifest, open(OUT_MANIFEST, "w"), indent=1, ensure_ascii=False)
    for m in manifest:
        print(f"{m['task']:40s} {m['layout']} 微波炉 {m['microwave']['xy']} yaw {m['microwave']['yaw']}  起点 {m['robot']}  站位 {m['stance']}")
    print("manifest ->", OUT_MANIFEST)
    if bad:
        sys.exit(f"重叠核对不通过：{bad}")


if __name__ == "__main__":
    main()
