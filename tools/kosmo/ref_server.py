"""kosmo 家电店两个任务的参考解（读仿真真值的闭环脚本，只用来验证资产 + 判定链路，不是策略）。

  open_microwave：左手捏住门上的竖杆把手 silver_pull，绕门轴走圆弧把门拉开到 85°，松手、退出。
                  门轴在机器人左侧（+y），开到 80° 以上时把手在左前方、手指朝右，左臂比右臂顺手。
  move_thermos：  右手从侧面捏住保温壶的把手，抬起、收回胸前、转腰 ~170°，放到身后岛台侧翼上，松手、退出。
                  转腰期间两臂改发 JOINT_ABS 保持关节角不动（发 EEF_ABS 会让逆解和腰部转动互相抵消）。

路点都写在世界系（几何取自资产碰撞体，见 contracts/placeholder_geniesim.yaml 的 kosmo 条目），每次推理按钩子写的
目标文件（BMK_TARGET_FILE：底座世界位姿、夹爪中心位置 / 姿态，base_link 系）换算到 base_link 下，按 EEF_ABS 发。
夹爪中心系（gripper_*_center_link）：+z = 手指伸出方向，x = 两指开合方向。

  python3 tools/kosmo/ref_server.py --task open_microwave --port 18995 --targets-file <目标文件>

G2 的 15 个布局（可行性检查用，tools/kosmo/p110_a2a_batch.sh 的 POLICY=ref）：--manifest-task <genie_sim 任务名> 从
configs/kosmo_g2/manifest.json 读机器人站位、目标台面、购物车位置，再按 kosmo/layouts.py 的物体摆放换算路点：
  open_microwave：L0 的把手 / 门轴几何按微波炉位姿平移旋转
  move_thermos：  把手位置按壶的位置和朝向（G2 外壳可能改过朝向）换算；目标是岛台侧翼（L0–L2）时转腰 170° 放到身后，
                  目标在同一张水吧台右侧（L3/L4）时抬起平移过去放下
  cart_drinks：   右手按 d1、d2、d3 的顺序逐瓶侧面抓（手指朝机器人前方）→ 抬 12 cm → 车筐近端上方松手
"""
import argparse
import json
import time

import msgpack
import numpy as np
from scipy.spatial.transform import Rotation as R
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--task", choices=["open_microwave", "move_thermos", "cart_drinks", "idle"], default=None)
ap.add_argument("--manifest-task", default="", help="G2 布局任务名（g2op_manip_kosmo_*_l<i>）：几何按 manifest + layouts.py 换算")
ap.add_argument("--manifest", default="", help="configs/kosmo_g2/manifest.json（缺省按本文件位置找）")
ap.add_argument("--port", type=int, default=18995)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--closed", type=float, default=0.0)
ap.add_argument("--open", type=float, default=-0.785)
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.3)
ap.add_argument("--gain", type=float, default=0.8)
ap.add_argument("--max-step", type=float, default=0.04)
ap.add_argument("--max-rot-deg", type=float, default=8.0, help="每次推理姿态最多转多少度")
ap.add_argument("--open-deg", type=float, default=85.0, help="open_microwave：门拉到多少度")
ap.add_argument("--waist-deg", type=float, default=170.0, help="move_thermos：转腰角度（腰 yaw 限位 ±174.75°）")
ap.add_argument("--place", default="-4.80,-3.0", help="move_thermos：保温壶（杯底中心）放到岛台上的世界 xy")
ap.add_argument("--grasp-z", type=float, default=0.99, help="move_thermos：捏把手的高度（世界 z）")
ap.add_argument("--tuck-r", type=float, default=0.50, help="move_thermos：转腰前手在底座前方多远（m，base 系）")
ap.add_argument("--tuck-z", type=float, default=1.30, help="move_thermos：转腰前手的高度（m）")
ap.add_argument("--waist-rate", type=float, default=0.12, help="move_thermos：转腰每次推理转多少弧度（0.06 时 170° 要约 9 s，PLACE.ON 的 15 s 时限不够）")
ap.add_argument("--carry-step", type=float, default=0.03, help="move_thermos：拿着壶移动时每次推理最多走多少米")
ap.add_argument("--log", default="")
a = ap.parse_args()

import math, os, sys                                    # noqa: E401,E402
_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
M = None
if a.manifest_task:
    M = next(m for m in json.load(open(a.manifest or os.path.join(_REPO, "configs/kosmo_g2/manifest.json"))) if m["task"] == a.manifest_task)
    if not M.get("kosmo_task"):   # 不是 kosmo 任务（如 generative-sim-bmk 生成的）：没有 kosmo 几何，只能 --task idle（站着不动）
        if a.task != "idle":
            ap.error(f"{a.manifest_task} 不是 kosmo 任务，参考解只能 --task idle")
        M = None
    else:
        a.task = {"open_microwave": "open_microwave", "move_thermos_to_table": "move_thermos", "cart_drinks_to_cart": "cart_drinks"}[M["kosmo_task"]]
        sys.path.insert(0, os.path.join(_REPO, "kosmo"))
        import layouts as LAY                                # noqa: E402
        LI = int(M["layout"][1])
if a.task is None:
    ap.error("要给 --task 或 --manifest-task")
if M is not None and a.waist_rate == 0.12:
    a.waist_rate = 0.06          # 15 个布局的可行性检查：K02 时限 180 s 足够，慢转腰减小保温壶在手里的摆动


def rz(deg):
    return R.from_euler("z", deg, degrees=True)


def frame(z, x):
    """由手指方向 z、开合方向 x（世界系）组出夹爪中心姿态。"""
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(x, float)
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def mv(pos, rot, grip, tol=0.012, steps=30, step=None, flip_ok=True):
    return {"kind": "move", "pos": np.asarray(pos, float), "rot": rot, "grip": grip, "tol": tol, "steps": steps,
            "step": step, "flip_ok": flip_ok}


def grip(g, n=8):
    return {"kind": "grip", "grip": g, "n": n}


def waist(index, delta_deg, grip_state):
    return {"kind": "waist", "index": index, "delta": np.radians(delta_deg), "grip": grip_state}


def plan_microwave():
    # 把手竖杆 silver_pull：x -3.625~-3.602，y -2.862~-2.846，z 0.901~1.068（中心取 z 0.985）
    # 门轴（door_hinge 在世界系的位置，cabinet 局部 (-0.217,-0.17,0.135) 换算）：x -3.604，y -2.527，竖直
    hinge = np.array([-3.604, -2.527, 0.985])
    h0 = np.array([-3.6135, -2.854, 0.985])
    Ry = rz(0)
    if M is not None:                # 其他布局：L0 几何（微波炉中心 MW0、yaw -90°）按该布局的微波炉位姿换算
        mw0 = np.array([-3.427, -2.745, 0.968])
        L = LAY.OPEN_MICROWAVE[LI]
        c = np.array([*L["microwave"]["xy"], L["microwave"]["z"]])
        Ry = rz(L["microwave"]["yaw"] + 90.0)
        hinge, h0 = c + Ry.apply(hinge - mw0), c + Ry.apply(h0 - mw0)
    r = h0 - hinge

    def at(th):                      # 门开 th 度时把手位置与夹爪姿态（门绕 z 转 -th）
        q = rz(-th) * Ry
        return hinge + rz(-th).apply(r), frame(q.apply([1, 0, 0]), q.apply([0, 1, 0]))

    p0, R0 = at(0)
    steps = [mv(p0 - R0.apply([0, 0, 0.12]), R0, "open", steps=40),
             mv(p0 - R0.apply([0, 0, 0.005]), R0, "open", tol=0.008, step=0.015),
             grip("closed", 8)]
    for th in np.arange(5, a.open_deg + 0.1, 5):
        p, Rt = at(th)
        steps.append(mv(p, Rt, "closed", tol=0.015, steps=12, step=0.02, flip_ok=False))
    p, Rt = at(a.open_deg)
    steps += [grip("open", 6), mv(p - Rt.apply([0, 0, 0.10]), Rt, "open", steps=20, flip_ok=False)]
    return "left", steps


def plan_thermos():
    # 把手 fixed_handle：x -3.574~-3.503，y -3.176~-3.12，z 0.949~1.107；壶身中心 (-3.486,-3.111)，杯底 z 0.835
    # 2026-11-24 第一版：抬起后收到胸前 z 1.35 → 逆解不收敛（右手在 base 系 x 0.44 m 处最高约 1.30 m）。
    # 第二版：收到 base 系 (0.25,-0.08,1.105) 仍不收敛。改为先离线算可达图（tools/kosmo/reach.py），在可达区里选路点；
    # 捏把手偏下的位置（z --grasp-z），让后面各路点低 4 cm。
    body = np.array([-3.486, -3.111])
    hc = np.array([-3.538, -3.148, a.grasp_z])
    if M is not None:
        return plan_thermos_layout()
    d = np.r_[body - hc[:2], 0.0]
    d /= np.linalg.norm(d)                      # 从把手指向壶身（水平）
    Rg = frame(d, np.cross([0, 0, 1.0], d))     # 手指水平指向壶身，两指水平开合（垂直于把手所在的竖直面）
    up = hc[2] - 0.835                          # 捏的位置比杯底高多少
    base = np.array([-4.259, -3.047, 0.0])      # G2 底座（实测）
    island_z = 1.092
    # 收手位姿取自离线可达图（tools/kosmo/reach.py）：此姿态下右手 z 1.30 时 base 系 x ≥ 0.45 才解得出；
    # 杯底在岛台面以上 ~5 cm，转腰时壶从岛台上方扫过。转 170° 后手在世界 (-4.52,-2.90,1.46)（腰轴不在底座原点、躯干前倾）
    tuck = base + np.array([a.tuck_r, -0.08, a.tuck_z])
    px, py = (float(v) for v in a.place.split(","))
    q = rz(a.waist_deg)
    off = q.apply(np.r_[hc[:2] - body, 0.0])    # 转腰后把手相对壶身的偏移也转过去了
    Rp = q * Rg
    above = np.array([px, py, island_z + 0.035 + up]) + off
    down = np.array([px, py, island_z + 0.006 + up]) + off
    steps = [mv(hc - Rg.apply([0, 0, 0.12]), Rg, "open", steps=40),
             mv(hc - Rg.apply([0, 0, 0.01]), Rg, "open", tol=0.008, step=0.015),
             grip("closed", 8),
             mv(hc + [0, 0, 0.06], Rg, "closed", step=0.015, flip_ok=False),
             mv(tuck, Rg, "closed", step=a.carry_step, steps=40, flip_ok=False),
             waist(4, a.waist_deg, "closed"),
             mv(above, Rp, "closed", step=a.carry_step, steps=40, flip_ok=False),
             mv(down, Rp, "closed", tol=0.01, step=0.012, steps=25, flip_ok=False),
             grip("open", 6),
             mv(down - Rp.apply([0, 0, 0.10]) + [0, 0, 0.03], Rp, "open", steps=25, flip_ok=False)]
    return "right", steps


def kettle_pose():
    """该布局保温壶的世界 xy 与朝向：位置按 layouts.py，朝向读 G2 外壳（可能被 build_g2_layouts 改过）。"""
    L = LAY.MOVE_THERMOS[LI]; k = L["thermos"]
    xy = L["thermos_xy"] or LAY.KETTLES[k]
    try:
        from pxr import Usd, UsdGeom
        st_ = Usd.Stage.Open(f"/geniesim_assets/background/kosmo_appliances/genie_g2/move_thermos_l{LI}.usda")
        T = np.array(UsdGeom.Xformable(st_.GetPrimAtPath(f"/World/Objects/{k}")).ComputeLocalToWorldTransform(0))
        yaw = math.degrees(math.atan2(T[0, 1], T[0, 0])); xy = (T[3, 0], T[3, 1])
    except Exception:
        yaw = 15.6
    return np.array(xy, float), yaw


def plan_thermos_layout():
    body, kyaw = kettle_pose()
    off = rz(kyaw - 15.6).apply([-0.052, -0.037, 0.0])        # 把手相对壶身（L0 实测 (-0.052,-0.037) @ 15.6°）
    hc = np.array([body[0] + off[0], body[1] + off[1], a.grasp_z])
    d = np.r_[-off[:2], 0.0]; d /= np.linalg.norm(d)
    Rg = frame(d, np.cross([0, 0, 1.0], d))
    up = hc[2] - 0.835
    rb = np.array([M["robot"][0], M["robot"][1], 0.0])
    g = M["bindings"]["geo"]; gx, gy = g["goal_xy"]; gz = g["goal_top_z"]
    steps = [mv(hc - Rg.apply([0, 0, 0.12]), Rg, "open", steps=40),
             mv(hc - Rg.apply([0, 0, 0.01]), Rg, "open", tol=0.008, step=0.015),
             grip("closed", 8),
             mv(hc + [0, 0, 0.06], Rg, "closed", step=0.015, flip_ok=False)]
    if g["goal_table"] == "island_wing":                       # 身后岛台：收手 → 转腰 → 放
        q = rz(a.waist_deg); o2 = q.apply(off); Rp = q * Rg
        above = np.array([gx, gy, gz + 0.035 + up]) + o2
        down = np.array([gx, gy, gz + 0.006 + up]) + o2
        steps += [mv(rb + [a.tuck_r, -0.08, a.tuck_z], Rg, "closed", step=a.carry_step, steps=40, flip_ok=False),
                  waist(4, a.waist_deg, "closed"),
                  mv(above, Rp, "closed", step=a.carry_step, steps=40, flip_ok=False)]
    else:                                                      # 同一张水吧台右侧：抬起平移
        Rp = Rg
        above = np.array([gx, gy, gz + 0.05 + up]) + off
        down = np.array([gx, gy, gz + 0.006 + up]) + off
        steps += [mv(hc + [0, 0, 0.08], Rg, "closed", step=0.015, flip_ok=False),
                  mv(above, Rp, "closed", step=a.carry_step, steps=60, flip_ok=False)]
    # 放下前两段按真值闭环：壶捏着把手会在手里转（转腰时实测甩开 17 cm、放到岛台边上掉下去），按壶身实际位置修正手的目标
    # 搬运段开环；到目标上方后再小步闭环对准（搬运途中就闭环会和壶的摆动互相放大，2026-11-25 实测越修越偏、掉地）
    th = M["bindings"]["thermos"]
    # 壶底高度也按真值闭环：壶在手里倾斜时（实测转腰后斜 30°）按直立算的下放高度会让壶底穿进 2 cm 厚的台面碰撞体、松手后掉下去
    steps += [grip("closed", 15),                                       # 原地停一下，让壶的摆动停下来
              dict(mv(above, Rp, "closed", tol=0.012, step=0.01, steps=30, flip_ok=False), place=(th, (gx, gy), gz + 0.04)),
              dict(mv(down, Rp, "closed", tol=0.01, step=0.008, steps=50, flip_ok=False), place=(th, (gx, gy), gz + 0.008)),
              grip("open", 6),
              mv(down - Rp.apply([0, 0, 0.10]) + [0, 0, 0.03], Rp, "open", steps=25, flip_ok=False)]
    return "right", steps


def plan_cart():
    """右手逐瓶侧面抓（手指朝机器人前方、两指水平开合）→ 抬 12 cm → 车筐近端上方（机器人系 (0.30,-0.61,0.96)）→ 松手。"""
    L = LAY.CART_DRINKS[LI]
    over = {d[0]: d[1:3] for d in M.get("drinks") or []}
    rx, ry, yaw = M["robot"]
    fwd = rz(yaw).apply([1.0, 0, 0]); left = rz(yaw).apply([0, 1.0, 0])
    Rg = frame(fwd, left)
    base = np.array([rx, ry, 0.0])
    drop = base + rz(yaw).apply([0.30, -0.61, 0.96])
    zc = {n: z for n, x, y, z, yw in L["drinks"]}
    b = M["bindings"]
    steps = []
    for key in ("d1", "d2", "d3"):
        n = b[key]
        x, y = over.get(n) or next((dx, dy) for dn, dx, dy, *_ in L["drinks"] if dn == n)
        g = np.array([x, y, zc[n] - 0.015])
        steps += [mv(g - 0.12 * fwd + [0, 0, 0.04], Rg, "open", steps=40),
                  mv(g - 0.12 * fwd, Rg, "open", step=0.03),
                  mv(g - 0.005 * fwd, Rg, "open", tol=0.008, step=0.015),
                  grip("closed", 8),
                  mv(g + [0, 0, 0.12], Rg, "closed", step=0.02, flip_ok=False),
                  mv(drop + [0, 0, 0.06], Rg, "closed", step=a.carry_step, steps=60, flip_ok=False),
                  mv(drop, Rg, "closed", tol=0.015, step=0.015, steps=20, flip_ok=False),
                  grip("open", 10),
                  mv(drop + [0, 0, 0.10] - 0.10 * fwd, Rg, "open", steps=20, flip_ok=False),
                  # 回到开局手位再去抓下一瓶：从车筐直接移向下一瓶时逆解会落到差的分支、够不着（2026-11-25 参考解实测
                  # 第 2 / 3 瓶预抓取点差 24–57 cm）；离线可达核对也是每瓶都从开局姿态出发
                  {"kind": "home", "grip": "open", "tol": 0.02, "steps": 40}]
    return "right", steps


ARM, PLAN = {"open_microwave": plan_microwave, "move_thermos": plan_thermos, "cart_drinks": plan_cart,
             "idle": lambda: ("right", [])}[a.task]()
LOG = open(a.log, "a") if a.log else None


def log(**kw):
    line = json.dumps(kw, ensure_ascii=False, default=lambda o: np.round(np.asarray(o, float), 4).tolist())
    print(line, flush=True)
    if LOG:
        LOG.write(line + "\n")
        LOG.flush()


def new_state():
    return {"i": 0, "n": 0, "q0": None, "flip": None, "joints": None, "waist_goal": None, "grip": a.open}


st = new_state()


def read_targets():
    try:
        with open(a.targets_file) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def q2R(q):
    return R.from_quat(list(q))          # end_pose 四元数 xyzw（scripted_pick_server 实测）


def hold(cur, joints=None):
    res = {}
    if joints is not None:
        h = len(joints) // 2
        res["left_arm"] = {"values": [joints[:h]] * a.chunk, "kind": "JOINT_ABS"}
        res["right_arm"] = {"values": [joints[h:]] * a.chunk, "kind": "JOINT_ABS"}
    else:
        for s in ("left", "right"):
            res[f"{s}_arm"] = {"values": [list(cur[s][0]) + list(st["q0"][s])] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
    for s in ("left", "right"):
        res[f"{s}_effector"] = [[st["grip"] if s == ARM else a.open]] * a.chunk
    return res


def step(req):
    time.sleep(a.latency)
    p = req.get("params", {})
    S = p.get("states", {})
    ee = (S.get("end_pose") or {}).get("base_link", {})
    cur = {s: (np.array(ee[f"{s}_arm"]["position"], float), list(ee[f"{s}_arm"]["orientation"])) for s in ("left", "right")}
    if st["q0"] is None:
        st["q0"] = {s: cur[s][1] for s in cur}
    tg = read_targets()
    if st["i"] >= len(PLAN) or not tg or "base" not in tg or ARM not in tg.get("gripper_center", {}):
        if st["i"] >= len(PLAN) and st["n"] == 0:
            log(event="plan_done")
            st["n"] = 1
        return hold(cur, st["joints"])
    w = PLAN[st["i"]]
    bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
    hand_b = np.array(tg["gripper_center"][ARM])
    Rc_b = R.from_matrix(np.array(tg["gripper_rot"][ARM]))
    Ree = q2R(cur[ARM][1])
    st["n"] += 1
    adv = False
    res = None
    if "home_q" not in st and S.get("arm_joint_states"):
        st["home_q"] = list(S["arm_joint_states"])
    if w["kind"] == "home":
        # 关节空间回到开局关节角（不经逆解）：末端直线回开局手位时中途逆解不收敛、卡在半路（2026-11-25 参考解实测差 26 cm），
        # 之后去抓下一瓶也落在差的分支上。每次推理每个关节最多转 0.12 rad
        q = np.array(S.get("arm_joint_states") or st["home_q"], float); qh = np.array(st["home_q"], float)
        dq = np.clip(qh - q, -0.12, 0.12)
        st["grip"] = a.open
        res = hold(cur, list(q + dq))
        err = float(np.max(np.abs(qh - q)))
        adv = err < 0.03 or st["n"] >= w["steps"]
        info = {"joint_err_rad": err}
        log(event="step", i=st["i"], kind="home", n=st["n"], **info)
        if adv:
            log(event="waypoint_done", i=st["i"], kind="home", n=st["n"], **info)
            st["i"] += 1
            st["n"] = 0
            st["q0"] = {s_: cur[s_][1] for s_ in cur}
        return res
    if w["kind"] == "grip":
        st["grip"] = a.closed if w["grip"] == "closed" else a.open
        st["joints"] = None
        res = hold(cur)
        res[f"{ARM}_arm"] = {"values": [list(cur[ARM][0]) + list(cur[ARM][1])] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        adv = st["n"] >= w["n"]
        info = {}
    elif w["kind"] == "waist":
        ws = list(S.get("waist_joint_states") or [])
        if st["waist_goal"] is None:
            st["joints"] = list(S.get("arm_joint_states"))
            st["waist_goal"] = list(ws)
            st["waist_goal"][w["index"]] += w["delta"]
            st["waist_from"] = list(ws)
        k = w["index"]
        u = min(1.0, st["n"] * a.waist_rate / abs(w["delta"]))   # 每次推理转 waist_rate 弧度
        cmd = list(st["waist_from"])
        cmd[k] = st["waist_from"][k] + (st["waist_goal"][k] - st["waist_from"][k]) * u
        res = hold(cur, st["joints"])
        res["waist"] = {"values": [cmd] * a.chunk, "kind": "JOINT_ABS"}
        err = abs(ws[k] - st["waist_goal"][k]) if ws else 0.0
        adv = (u >= 1.0 and err < np.radians(2)) or st["n"] >= 120
        info = {"waist": ws[k] if ws else None, "goal": st["waist_goal"][k], "err_deg": float(np.degrees(err))}
        if adv:
            st["joints"] = None
            st["q0"] = {s: cur[s][1] for s in cur}
            st["waist_hold"] = cmd
    else:
        if w.get("place") and w["place"][0] in (tg.get("objects") or {}):
            # 闭环放置：目标的 xy = 手现在的位置 + (放置点 − 物体实际中心)，z 照路点
            obj_w = bp + Rb.apply(np.array(tg["objects"][w["place"][0]], float))
            hand_w = bp + Rb.apply(hand_b)
            corr = np.array(w["place"][1], float) - obj_w[:2]
            if np.linalg.norm(corr) > 0.15:                  # 修正量封顶，避免壶还在晃时一下拉太远
                corr *= 0.15 / np.linalg.norm(corr)
            z = w["pos"][2]
            if len(w["place"]) > 2 and w["place"][0] in (tg.get("objects_size") or {}):
                bottom = obj_w[2] - 0.5 * float(tg["objects_size"][w["place"][0]][2])
                z = hand_w[2] + float(np.clip(w["place"][2] - bottom, -0.05, 0.05))
            w = dict(w, pos=np.array([hand_w[0] + corr[0], hand_w[1] + corr[1], z]))
        goal_b = Rb.inv().apply(w["pos"] - bp)
        Rg_b = Rb.inv() * w["rot"]
        if w["flip_ok"] and st["flip"] is None:
            # 开合方向正负两种都行：选离当前姿态近的那个，之后整段沿用
            alt = Rg_b * R.from_euler("z", 180, degrees=True)
            st["flip"] = (alt * Rc_b.inv()).magnitude() < (Rg_b * Rc_b.inv()).magnitude()
        if st["flip"]:
            Rg_b = Rg_b * R.from_euler("z", 180, degrees=True)
        d = goal_b - hand_b
        err = float(np.linalg.norm(d))
        lim = w["step"] or a.max_step
        move = a.gain * d
        if np.linalg.norm(move) > lim:
            move *= lim / np.linalg.norm(move)
        dR = Rg_b * Rc_b.inv()
        ang = np.degrees(dR.magnitude())
        frac = min(1.0, a.max_rot_deg / ang) if ang > 1e-6 else 1.0
        Rcmd = R.from_rotvec(dR.as_rotvec() * frac) * Rc_b
        off = Ree.inv() * Rc_b                       # 末端 → 夹爪中心（姿态）
        o = Ree.inv().apply(hand_b - cur[ARM][0])    # 夹爪中心在末端系里的位置
        Ree_cmd = Rcmd * off.inv()
        ee_cmd = (hand_b + move) - Ree_cmd.apply(o)
        res = hold(cur)
        res[f"{ARM}_arm"] = {"values": [list(ee_cmd) + list(Ree_cmd.as_quat())] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        adv = (err < w["tol"] and ang < 3.0) or st["n"] >= w["steps"]
        info = {"err_cm": err * 100, "ang_deg": ang}
    if "waist_hold" in st and "waist" not in res:
        res["waist"] = {"values": [st["waist_hold"]] * a.chunk, "kind": "JOINT_ABS"}
    log(event="step", i=st["i"], kind=w["kind"], n=st["n"], **info)
    if adv:
        log(event="waypoint_done", i=st["i"], kind=w["kind"], n=st["n"], **info)
        st["i"] += 1
        st["n"] = 0
    return res


def handle(ws):
    global st
    st = new_state()
    log(event="connect", task=a.task, arm=ARM, waypoints=len(PLAN))
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        log(event="closed", error=f"{type(e).__name__}: {e}")


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[kosmo-ref] {a.task} listening on {a.port}", flush=True)
    server.serve_forever()
