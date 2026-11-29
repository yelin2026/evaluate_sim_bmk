"""K03 移动版 G2（g2crsb90d）推购物车 + 装三瓶饮料的参考解：读仿真真值的闭环脚本，只用来验证 BMK 可行，不是策略。
核心（EEF_ABS 闭环、夹爪中心换算、关节空间回开局姿态）从 tools/kosmo/ref_server.py 复制，加了底盘和双臂：

  底盘：每次推理发 wheels（POSE_DELTA，相对本 chunk 开始时的底座位姿 [dx, dy, dyaw]，genie_sim pi_env 的接口），
        目标是世界系位姿，按钩子目标文件（BMK_TARGET_FILE）里的底座真值闭环；手臂动作期间底盘也闭环停在原地
        （不发 wheels 时手臂伸出的反作用会把自由底盘推走）。
  流程：走到车把手后 → 双手从后上方握横杆（手指朝前下、上下合拢）→ 手臂按关节锁住，底盘推到台前 → 松手、手退回开局姿态
        → 底盘后退、侧移到宽处、原地转身朝水吧台 → 走到三瓶前的站位 → 逐瓶：侧面抓（手指朝前）→ 抬 12 cm →
        车筐近端（把手那头）上方松手 → 关节空间回开局姿态。车在右侧用右手，在左侧用左手（L4）。
  车筐落点按购物车当前真值位姿算（推车有几厘米误差）。

  python3 tools/kosmo/g2m/ref_cart_drinks.py --manifest-task g2m_manip_kosmo_cart_drinks_l0 --port 18995 --targets-file <目标文件>
  --mode full（缺省）| push（只推到台前）| bottle:<k>（推车后只装第 k 瓶，k=1..3）| probe（夹爪 / 底盘探测）
"""
import argparse
import json
import math
import os
import time

import msgpack
import numpy as np
from scipy.spatial.transform import Rotation as R
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--manifest-task", required=True)
ap.add_argument("--manifest", default="")
ap.add_argument("--mode", default="full")
ap.add_argument("--port", type=int, default=18995)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--grip-open", type=float, default=0.0, help="夹爪张开的指令值（G2_crsB_90d 直接透传到手指关节：0 全开、-0.909 合死，见 genie benchmark/hooks/pregrasp.py）")
ap.add_argument("--grip-closed", type=float, default=-0.909)
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.0)
ap.add_argument("--gain", type=float, default=0.8)
ap.add_argument("--max-step", type=float, default=0.06)
ap.add_argument("--max-rot-deg", type=float, default=8.0)
# genie_sim 对自由底盘任务每次观测前等机器人到位（关节到指令、底盘到目标 2 mm / 0.1°），最多等 2 s 仿真时间：
# 每次推理发 2 s 内走得到的大步长，等待会提前结束；步长小反而每步都等满 2 s（2026-11-25 第一轮实测推车前就用掉 130 s）
ap.add_argument("--base-step", type=float, default=0.25, help="底盘每次推理最多走多少米（不带车）")
ap.add_argument("--push-step", type=float, default=0.12, help="推车时每次推理最多走多少米")
ap.add_argument("--yaw-step-deg", type=float, default=30.0)
ap.add_argument("--home-steps", type=int, default=40, help="回开局姿态最多几次推理")
ap.add_argument("--home-dq", type=float, default=0.3, help="回开局姿态每次推理每个关节最多转多少弧度")
ap.add_argument("--handle-dy", type=float, default=0.13, help="两手握横杆的位置离车中线多远")
ap.add_argument("--carry-step", type=float, default=0.05)
ap.add_argument("--log", default="")
a = ap.parse_args()

_REPO = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
M = next(m for m in json.load(open(a.manifest or os.path.join(_REPO, "configs/kosmo_g2m/cart_drinks.json"))) if m["task"] == a.manifest_task)
RT = M["route"]
# 诊断层 D3 / O2 开局把购物车平移过（p110_a2a_episode.sh 设 BMK_OBJ_SHIFT="ShoppingCart:dx,dy"）：记的原位跟着挪，
# 否则 “走到推车位” 会走回清单里的老位置
for _it in os.environ.get("BMK_OBJ_SHIFT", "").split(";"):
    if _it.startswith("ShoppingCart:"):
        _dx, _dy = (float(v) for v in _it.split(":")[1].split(","))
        M["cart"] = [M["cart"][0] + _dx, M["cart"][1] + _dy] + list(M["cart"][2:])
ARM = RT["arm"]
OTHER = "left" if ARM == "right" else "right"
SIDE_SIGN = -1.0 if ARM == "right" else 1.0          # 车在机器人哪一侧（机器人系 y 的符号）
HANDLE_Z = 0.4135 + 0.385                             # 横杆高度（车原点离地 + 局部 y）
LOG = open(a.log, "a") if a.log else None


def log(**kw):
    line = json.dumps(kw, ensure_ascii=False, default=lambda o: np.round(np.asarray(o, float), 4).tolist())
    print(line, flush=True)
    if LOG:
        LOG.write(line + "\n")
        LOG.flush()


def rz(deg):
    return R.from_euler("z", deg, degrees=True)


def frame(z, x):
    z = np.asarray(z, float) / np.linalg.norm(z)
    x = np.asarray(x, float)
    x = x - (x @ z) * z
    x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


# 90d 夹爪（G2_crsB_90d）：两指沿夹爪中心系 y 轴开合（张开时指面间距约 9 cm），指面在中心点前方 0.6~7.5 cm
# （机器人 USD 里 gripper_r_support_link1/2 在 gripper_r_center_link 系的包围盒）。和固定底盘版 omnipicker（x 轴开合）不同；
# 第二轮按 x 轴开合抓瓶，两指从瓶身上下滑过、合空（2026-11-25）
DROP_S = 0.28       # 落点在车心往把手方向 0.28 m（车筐半长 0.359，瓶半径 ≤ 0.04）
PAD = 0.03          # 物体中心放在中心点前方 3 cm（指面中段）


def grip_frame(z, open_dir):
    """手指方向 z、两指开合方向 open_dir（世界系）→ 夹爪中心姿态（中心系 y = 开合方向）。"""
    z = np.asarray(z, float) / np.linalg.norm(z)
    o = np.asarray(open_dir, float)
    return frame(z, np.cross(o - (o @ z) * z, z))


# ---------------- 逆解（关节空间移动用：从开局关节角出发解目标，再按关节插值过去） ----------------
_IK = {}


def ik_solve(side, pos_b, R_b, waist, seed):
    """夹爪中心目标（base_link 系）→ 14 维臂关节角；genie_sim HardIK + 腰部链，同 reach_cart_drinks.py。"""
    import contextlib, io, sys
    if not _IK:
        sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
        with contextlib.redirect_stdout(io.StringIO()):
            from geniesim_benchmark.utils.hard_ik import HardIKFKSolver
            from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
            sv = HardIKFKSolver(robot_cfg="G2_crsB_90d")
        # 默认收敛阈值 1e-5 m / 1e-4 rad：车筐上方（侧向 0.6 m）SDK 解差 2~7 mm 就判不收敛、不返回（2026-11-25 第四轮 L1
        # 搬运逆解全失败，手停在半路张开，可乐掉地）。放宽到 3 mm / 0.01 rad，关节指令本来就有毫米级跟踪误差
        sv.position_tolerance_m, sv.rotation_tolerance_rad = 0.003, 0.01
        u = str(sv.urdf_path)
        _IK.update(sv=sv, wc=WaistChain(_parse_chain(u)),
                   e2c={k: WaistChain(_parse_chain(u, f"arm_{k[0]}_end_link", f"gripper_{k[0]}_center_link")).transform({}) for k in ("left", "right")})
    sv, wc = _IK["sv"], _IK["wc"]
    Tab = wc.transform(dict(zip(wc.actuated_joint_names, waist)))
    Tc = np.eye(4); Tc[:3, :3] = R_b.as_matrix(); Tc[:3, 3] = pos_b
    Te = np.linalg.inv(Tab) @ (Tc @ np.linalg.inv(_IK["e2c"][side]))
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(list(seed))

    def cur(k):
        qq = e[k][3:]
        return np.r_[e[k][:3], R.from_quat([qq[1], qq[2], qq[3], qq[0]]).as_euler("xyz")]
    tgt = np.r_[Te[:3, 3], R.from_matrix(Te[:3, :3]).as_euler("xyz")]
    row = np.r_[tgt if side == "left" else cur("left"), tgt if side == "right" else cur("right"), 0, 0]
    with contextlib.redirect_stdout(io.StringIO()):
        return list(sv.eef_actions_to_joint([row], list(seed), [])[0][:14])


def fk_center(side, q, waist):
    """14 维臂关节角 → 夹爪中心在 base_link 系的 (位置, 姿态)。"""
    import contextlib, io
    sv, wc = _IK["sv"], _IK["wc"]
    Tab = wc.transform(dict(zip(wc.actuated_joint_names, waist)))
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(list(q))
    qq = e[side][3:]
    T = np.eye(4); T[:3, :3] = R.from_quat([qq[1], qq[2], qq[3], qq[0]]).as_matrix(); T[:3, 3] = e[side][:3]
    T = Tab @ T @ _IK["e2c"][side]
    return T[:3, 3], R.from_matrix(T[:3, :3])


def cart_path(side, p0, R0, p1, R1, waist, seed, home=None, dl=0.04, dang=10.0, jump=0.6):
    """base_link 系里夹爪中心从 (p0, R0) 直线走到 (p1, R1)（姿态球面插值），逐点求逆解 → 关节角序列。
    关节插值的路径会下垂、前冲：2026-11-25 第三轮 L4 从开局姿态插值到预抓取点，手比目标低 13 cm、靠前 8 cm，把可乐碰倒；
    L1/L3 手腕转 2.5 rad 时把瓶扫下台。按笛卡尔直线走，手就在开局点和目标点连线上。
    先解终点（当前关节角、开局关节角两个初值），中间点用「起点→终点关节插值」作初值、不行再用上一点的解：
    只用上一点作初值时，车筐上方（侧向 0.6 m）会卡在工作空间边缘差几毫米（第四轮 L1）。"""
    from scipy.spatial.transform import Slerp
    q0 = np.asarray(seed, float)
    h = len(q0) // 2
    part = slice(0, h) if side == "left" else slice(h, 2 * h)
    qg, err = None, None
    for sd in [q0] + ([np.asarray(home, float)] if home is not None else []):
        try:
            qg = np.array(ik_solve(side, p1, R1, waist, list(sd)), float)
            break
        except Exception as e:
            err = e
    if qg is None:
        raise err
    n = int(max(2, np.ceil(np.linalg.norm(p1 - p0) / dl), np.ceil(np.degrees((R1 * R0.inv()).magnitude()) / dang)))
    sl = Slerp([0, 1], R.concatenate([R0, R1]))
    out, q = [], q0
    for i in range(1, n):
        u = i / n
        qn = None
        for sd in (q0 + u * (qg - q0), q):
            try:
                qn = np.array(ik_solve(side, p0 + u * (p1 - p0), sl([u])[0], waist, list(sd)), float)
                if np.abs(qn[part] - q[part]).max() <= jump:
                    break
                qn = None
            except Exception as e:
                err = e
        if qn is None:
            raise RuntimeError(f"直线路径第 {i}/{n} 点解不出或分支跳变：{err}")
        out.append(qn)
        q = qn
    if np.abs(qg[part] - q[part]).max() > jump:
        raise RuntimeError("终点分支跳变")
    out.append(qg)
    return out


# ---------------- 路点 ----------------
def base(x, y, yaw, step=None, tol=0.015, tol_deg=2.0, steps=200, lock=False, grip=None, name="", cart_goal=None):
    """底盘走到世界位姿；lock=True 时两臂按进入时的关节角锁住（推车）。
    cart_goal=(x, y)：推车时按购物车真值闭环——沿推车方向的目标 = 当前底座 + (车终点 − 车当前位置)（握把手时车常被顶出几厘米）。"""
    return {"kind": "base", "goal": (x, y, yaw), "step": step or a.base_step, "tol": tol, "tol_deg": tol_deg,
            "steps": steps, "lock": lock, "grip": grip, "name": name, "cart_goal": cart_goal}


def move(arms, tol=0.012, steps=40, step=None, flip_ok=True, name=""):
    """arms: {side: (世界系夹爪中心位置 或 函数(tg)→位置, 姿态)}"""
    return {"kind": "move", "arms": arms, "tol": tol, "steps": steps, "step": step, "flip_ok": flip_ok, "name": name}


def jmove(arms, steps=40, name="", joint_fallback=False):
    """关节指令走笛卡尔直线：arms = {side: ([候选目标位置 或 函数(tg), ...], 姿态)}。进入时从当前夹爪位姿到目标沿直线逐点解逆解
    （cart_path），按关节指令一步步发；候选目标由高到低取第一个解得通的。开合方向（绕手指轴 0° / 180°）取离当前手腕近的，
    定下后 move 沿用到回开局姿态为止。"""
    return {"kind": "jmove", "arms": arms, "steps": steps, "name": name, "joint_fallback": joint_fallback}


def grip(sides, g, n=8):
    return {"kind": "grip", "sides": sides, "grip": g, "n": n}


def home(steps=None):
    return {"kind": "home", "steps": steps or a.home_steps}


# 目标位置可以是函数：按当前真值（购物车位姿）算
def cart_pose(tg):
    """购物车 entity 在世界系的中心 xy 和把手方向（局部 +x，单位向量）。"""
    bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
    c = bp + Rb.apply(np.array(tg["objects"]["ShoppingCart"], float))
    Rc = Rb * R.from_matrix(np.array(tg["objects_rot"]["ShoppingCart"], float))
    hx = Rc.apply([1.0, 0, 0]); hx[2] = 0.0; hx /= np.linalg.norm(hx)
    return c, hx


def plan():
    yaw_p = RT["push_yaw"]
    fwd = rz(yaw_p).apply([1.0, 0, 0]); left = rz(yaw_p).apply([0, 1.0, 0])
    cx0, cy0 = M["cart"][0], M["cart"][1]
    ahead = RT["cart_ahead"]
    bx = RT["push_end"][0]
    # 走到推车位：底座在车心后方 0.935 m（x 用过道线 -4.25，车心 -4.17，两手握横杆偏一侧）
    grasp_base = np.array([bx, cy0, 0.0]) - ahead * fwd * np.array([0, 1, 0]) + np.array([0, 0, 0])
    grasp_base = np.array([bx, cy0 - ahead * fwd[1], 0.0])
    Rh = grip_frame(fwd + np.array([0, 0, -0.3]), [0, 0, 1.0])   # 手指朝前下，两指上下合拢夹住横杆

    def bar(side, back=0.0, up=0.0):
        def f(tg):
            c, hx = cart_pose(tg)
            lat = np.array([-hx[1], hx[0], 0.0])                  # 横杆方向（车局部 z 在水平面上）
            s = 1.0 if side == "left" else -1.0
            # 机器人左手在机器人左侧：机器人 left 向量与 lat 同向时取 +
            sgn = s * (1.0 if lat @ left > 0 else -1.0)
            p = c + hx * 0.385 + lat * sgn * a.handle_dy
            p[2] = HANDLE_Z
            p = p - PAD * Rh.apply([0, 0, 1.0])                    # 横杆落在指面中段
            return p - back * fwd + np.array([0, 0, up])
        return f

    steps = [base(*grasp_base[:2], yaw_p, name="approach"),
             jmove({s: ([bar(s, 0.12, dz) for dz in (0.20, 0.14, 0.08)], Rh) for s in ("left", "right")}, name="jpre_handle", joint_fallback=True),
             move({s: (bar(s, 0.12, 0.08), Rh) for s in ("left", "right")}, steps=40, name="pre_handle"),
             move({s: (bar(s, 0.0, 0.0), Rh) for s in ("left", "right")}, tol=0.01, step=0.015, steps=40, name="handle"),
             grip(("left", "right"), "closed", 4),
             base(RT["push_end"][0], RT["push_end"][1], yaw_p, step=a.push_step, lock=True, steps=400, tol=0.01, name="push",
                  cart_goal=RT["cart_goal"]),
             grip(("left", "right"), "closed", 3)]            # 停稳（cart_at_counter 松手后也一直成立）
    if a.mode == "push":
        return steps
    pe = np.array(RT["push_end"][:2])
    back = pe - 0.25 * fwd[:2]
    wide = np.array([-4.45, back[1]])
    st_x, st_y = RT["stance"][0], RT["stance"][1]
    # 松手：张开后指尖仍包着横杆，先沿夹爪自身轴线（朝前下 17°）直线退 15 cm 脱开，再抬高，最后回开局姿态。
    # 2026-11-25 第一轮：直接斜向后上方退（约 40°）时下指把车把手端抬起 6.5 cm，回开局姿态时手还挂着横杆，把车拖偏 30 cm
    ax = Rh.apply([0, 0, 1.0])
    steps += [grip(("left", "right"), "open", 4),
              move({s: (lambda tg, s=s: bar(s)(tg) - 0.15 * ax, Rh) for s in ("left", "right")}, step=0.03, steps=30,
                   flip_ok=False, name="release"),
              move({s: (lambda tg, s=s: bar(s)(tg) - 0.15 * ax + [0, 0, 0.15], Rh) for s in ("left", "right")}, steps=20,
                   flip_ok=False, name="release_up"),
              # 推完车面朝 -y（L4 +y）时一只手在水吧台那侧：原地按关节插值回开局姿态会沿台边扫过，
              # 2026-11-25 第五轮 L1 左手把车终点旁的葡萄汁扫倒。先锁住手臂、底盘后退并横移到宽处（离台边再远 20 cm），再回开局姿态
              base(*back, yaw_p, lock=True, name="back_off"),
              base(*wide, yaw_p, lock=True, name="to_wide"),
              home(),
              base(*wide, 0.0, name="turn"),
              base(st_x, st_y, 0.0, name="stance")]
    fw = np.array([1.0, 0, 0])
    Rg = grip_frame(fw, [0, 1.0, 0])                             # 侧面抓：手指朝前（+x，水吧台方向），两指水平合拢
    # 放瓶：底座面朝购物车（右手 -90°、左手 +90°），站在车心外 0.88 m、x -4.45；转身点在车心外 1.0 m（底座对角线 0.5 m 转身时不碰台边和车）。
    # x 不能再往台边靠：面朝车时空着的那只手在水吧台一侧，开局姿态下肘部（link3/4）伸到底座侧方 0.59 m、最低 0.99 m，
    # 2026-11-25 第五轮 L3 底座在 x -4.20 时肘部压在饮料排上方（x -3.61），把橙汁碰倒。x -4.45 时肘部在台边外 2 cm。
    # 车在拿瓶手的另一侧 0.28 m，手绕竖直轴朝车转 40° 才解得出（离线 dbg_drop2）
    cgx, cgy = RT["cart_goal"]
    hsg = -1.0 if fwd[1] > 0 else 1.0                            # 车把手端在车心的哪一侧（y 符号）
    yaw_d = SIDE_SIGN * 90.0
    hd = rz(yaw_d).apply([1.0, 0, 0])
    Rd = rz(yaw_d - SIDE_SIGN * 40.0) * Rg
    turn_pt = (-4.45, cgy + hsg * 1.0)
    drop_base = (-4.45, cgy + hsg * 0.88)

    def drop(dz=0.0):
        def f(tg):
            c, hx = cart_pose(tg)
            p = c + hx * DROP_S                                    # 车筐靠把手那半边（离机器人近）
            p[2] = 0.96 + dz
            return p
        return f

    zc = {d[0]: None for d in M["drinks"]}
    from_layout = {n: (x, y) for n, x, y in M["drinks"]}
    order = [M["bindings"][k] for k in ("d1", "d2", "d3")]
    if a.mode.startswith("bottle:"):
        order = [order[int(a.mode.split(":")[1]) - 1]]
    half = {"GrapeJuice": 0.0855, "OrangeJuice": 0.0855, "Cola": 0.0580}
    for n in order:
        x, y = from_layout[n]
        # 抓瓶身中心上方 1 cm：再低的话手到预抓取点（退 12 cm）时肘 / 腕碰台边（第一轮 L4 卡在 3.7 cm）
        g = np.array([x, y, 0.836 + half[n] + 0.001 + 0.01])
        steps += [jmove({ARM: ([g - 0.12 * fw + [0, 0, dz] for dz in (0.12, 0.08, 0.04)], Rg)}, name=f"jpre_{n}"),
                  move({ARM: (g - 0.12 * fw + [0, 0, 0.04], Rg)}, steps=30, name=f"pre_{n}"),
                  move({ARM: (g - 0.12 * fw, Rg)}, step=0.03, name=f"pre2_{n}"),
                  move({ARM: (g - PAD * fw, Rg)}, tol=0.008, step=0.015, name=f"grasp_{n}"),
                  grip((ARM,), "closed", 4),
                  move({ARM: (g + [0, 0, 0.12], Rg)}, step=0.02, flip_ok=False, name=f"lift_{n}"),
                  move({ARM: (g + [0, 0, 0.20], Rg)}, step=0.04, flip_ok=False, name=f"lift2_{n}"),
                  # 拿着瓶子不靠手臂横移去车筐：手臂按关节锁住，底盘后退到宽处、转身面朝购物车、侧移到放瓶位，
                  # 车筐落点就在正前方 0.6 m（和抓瓶同一片工作空间）。2026-11-25 第四轮 L1：手指朝前时车筐在机器人侧方 0.6 m，
                  # 直线搬运逆解全失败，手停在半路张开、可乐掉地；离线扫描（sweep_drop）只有面朝购物车的站位解得出
                  base(*turn_pt, 0.0, lock=True, name=f"back_{n}"),
                  base(*turn_pt, yaw_d, lock=True, name=f"face_cart_{n}"),
                  base(*drop_base, yaw_d, lock=True, tol=0.01, name=f"drop_stance_{n}"),
                  jmove({ARM: ([drop(dz) for dz in (0.12, 0.08, 0.06)], Rd)}, name=f"jcarry_{n}"),
                  move({ARM: (drop(0.06), Rd)}, step=a.carry_step, steps=30, flip_ok=False, name=f"carry_{n}"),
                  move({ARM: (drop(0.0), Rd)}, tol=0.015, step=0.015, steps=20, flip_ok=False, name=f"over_cart_{n}"),
                  grip((ARM,), "open", 5),
                  move({ARM: (lambda tg, d=drop: d(0.10)(tg) - 0.10 * hd, Rd)}, steps=20, flip_ok=False, name=f"retreat_{n}"),
                  jmove({ARM: ("home", None)}, name=f"jhome_{n}"),
                  home(),
                  base(*turn_pt, yaw_d, name=f"leave_cart_{n}"),
                  base(*turn_pt, 0.0, name=f"turn_back_{n}"),
                  base(st_x, st_y, 0.0, name=f"stance_{n}")]
    return steps[:-3]          # 最后一瓶放完就停在放瓶位（再走回站位离车只有 3 cm，可能碰车）


def plan_probe():
    """夹爪开合 + 底盘前后左右转：看状态里夹爪关节值、底盘跟踪误差。"""
    x, y, yaw = M["robot"]
    f = rz(yaw).apply([1.0, 0, 0]); l = rz(yaw).apply([0, 1.0, 0])
    return [grip(("left", "right"), "closed", 15), grip(("left", "right"), "open", 15),
            base(x + 0.2 * f[0], y + 0.2 * f[1], yaw, name="fwd"), base(x + 0.2 * f[0] + 0.1 * l[0], y + 0.2 * f[1] + 0.1 * l[1], yaw, name="left"),
            base(x, y, yaw + 30, name="rot"), base(x, y, yaw, name="back")]


PLAN = plan_probe() if a.mode == "probe" else plan()


def new_state():
    return {"i": 0, "n": 0, "grip": {"left": a.grip_open, "right": a.grip_open}, "flip": {}, "lock_q": None,
            "hold_base": None, "home_q": None, "ee_hold": None, "t0": time.time()}


st = new_state()


def read_targets():
    try:
        with open(a.targets_file) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


def yaw_of(Rb):
    v = Rb.apply([1.0, 0, 0])
    return math.atan2(v[1], v[0])


def wheels(tg, goal, lin, ang_deg):
    """世界系目标位姿 → 相对当前底座的 [dx, dy, dyaw]（限幅）。"""
    bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
    yaw = yaw_of(Rb)
    d = np.array(goal[:2]) - bp[:2]
    c, s = math.cos(yaw), math.sin(yaw)
    db = np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1]])
    n = np.linalg.norm(db)
    if n > lin:
        db *= lin / n
    dyaw = (math.radians(goal[2]) - yaw + math.pi) % (2 * math.pi) - math.pi
    lim = math.radians(ang_deg)
    dyaw_c = max(-lim, min(lim, dyaw))
    return [float(db[0]), float(db[1]), float(dyaw_c)], float(n), float(math.degrees(abs(dyaw)))


def step(req):
    if a.latency:
        time.sleep(a.latency)
    p = req.get("params", {})
    S = p.get("states", {})
    ee = (S.get("end_pose") or {}).get("base_link", {})
    cur = {s: (np.array(ee[f"{s}_arm"]["position"], float), np.array(ee[f"{s}_arm"]["orientation"], float)) for s in ("left", "right")}
    q = list(S.get("arm_joint_states") or [])
    if st["home_q"] is None and q:
        st["home_q"] = list(q)
        log(event="init", home_q=q, gripper=S.get("gripper_states"), state_keys=sorted(S))
    if st["ee_hold"] is None:
        st["ee_hold"] = {s: cur[s] for s in cur}
    tg = read_targets()
    res = {}

    def arms_eef(cmd):
        for s in ("left", "right"):
            pos, quat = cmd.get(s, st["ee_hold"][s])
            res[f"{s}_arm"] = {"values": [list(pos) + list(quat)] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}

    def arms_joint(qv):
        h = len(qv) // 2
        res["left_arm"] = {"values": [qv[:h]] * a.chunk, "kind": "JOINT_ABS"}
        res["right_arm"] = {"values": [qv[h:]] * a.chunk, "kind": "JOINT_ABS"}

    def finish(info):
        for s in ("left", "right"):
            res[f"{s}_effector"] = [[st["grip"][s]]] * a.chunk
        if tg and "base" in tg:
            if st["hold_base"] is None:
                bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
                st["hold_base"] = (bp[0], bp[1], math.degrees(yaw_of(Rb)))
            if "wheels" not in res:
                d, _, _ = wheels(tg, st["hold_base"], 0.03, 3.0)
                res["wheels"] = {"values": [d] * a.chunk, "kind": "POSE_DELTA"}
        return res

    if st["i"] >= len(PLAN) or not tg or "base" not in tg or "ShoppingCart" not in (tg.get("objects") or {}):
        if st["i"] >= len(PLAN) and st["n"] == 0:
            log(event="plan_done", t=tg and tg.get("t"))
            st["n"] = 1
        if st["lock_q"] is not None:
            arms_joint(st["lock_q"])
        else:
            arms_eef({})
        return finish({})
    w = PLAN[st["i"]]
    st["n"] += 1
    adv, info = False, {}
    bp, Rb = np.array(tg["base"]["pos"]), R.from_matrix(np.array(tg["base"]["rot"]))
    if w["kind"] == "home":
        qh = np.array(st["home_q"], float); qc = np.array(q, float)
        if st["n"] == 1:
            st["home_cmd"] = qc.copy()
        # 指令从上一步的指令出发（不是从实测值）：实测值被碰撞 / 重力拖住时，从实测值出发每步只走一小段、永远到不了
        st["home_cmd"] = st["home_cmd"] + np.clip(qh - st["home_cmd"], -a.home_dq, a.home_dq)
        arms_joint(list(st["home_cmd"]))
        err = np.abs(qh - qc)
        st["lock_q"] = None
        adv = float(err.max()) < 0.03 or st["n"] >= w["steps"]
        info = {"joint_err_rad": float(err.max()), "worst_joint": int(err.argmax())}
        if adv:
            info["joint_err_all"] = np.round(qh - qc, 3).tolist()
            st["ee_hold"] = None
            st["flip"] = {}
    elif w["kind"] == "jmove":
        qc = np.array(q, float)
        if st["n"] == 1:
            waist = list(S.get("waist_joint_states") or [])
            paths = {}
            for side, (pws, Rw) in w["arms"].items():
                p0 = np.array(tg["gripper_center"][side], float); R0 = R.from_matrix(np.array(tg["gripper_rot"][side], float))
                path = None
                if pws == "home":           # 沿直线回开局姿态的夹爪位姿（关节插值回去会下垂到车筐沿以下）
                    try:
                        ik_solve(side, p0, R0, waist, list(qc)) if not _IK else None
                        ph, Rh_ = fk_center(side, st["home_q"], waist)
                        path = cart_path(side, p0, R0, ph, Rh_, waist, qc, st["home_q"])
                        paths[side] = path
                        log(event="ik_ok", name=w.get("name"), side=side, n=len(path))
                    except Exception as e:
                        log(event="ik_fail", name=w.get("name"), side=side, error=f"{type(e).__name__}: {e}"[:160])
                    continue
                # 候选目标由高到低；每个候选先试开合方向和当前手腕姿态更近的那一个（另一种要多转 180°）。
                # 已经定了方向（手里拿着瓶子）就不再换
                for k, pw in enumerate(pws if isinstance(pws, list) else [pws]):
                    pos = pw(tg) if callable(pw) else np.asarray(pw, float)
                    goal_b = Rb.inv().apply(pos - bp); Rg_b = Rb.inv() * Rw
                    flips = [st["flip"][side]] if side in st["flip"] else sorted(
                        (False, True), key=lambda f: ((Rg_b * rz(180 if f else 0)) * R0.inv()).magnitude())
                    for flip in flips:
                        R1 = Rg_b * rz(180 if flip else 0)
                        try:
                            path = cart_path(side, p0, R0, goal_b, R1, waist, qc, st["home_q"])
                            st["flip"][side] = flip
                            log(event="ik_ok", name=w.get("name"), side=side, candidate=k, flip=flip, n=len(path))
                            break
                        except Exception as e:
                            log(event="ik_fail", name=w.get("name"), side=side, candidate=k, flip=flip, error=f"{type(e).__name__}: {e}"[:160])
                    if path is not None:
                        break
                if path is None and w.get("joint_fallback"):
                    # 直线路径中途解不出（右手去车把手，第 7 轮 L2）：只解终点、按关节插值过去。
                    # 只给推车前的预抓取用：这时周围没有瓶子，下垂不会碰倒东西。
                    for k, pw in enumerate(pws if isinstance(pws, list) else [pws]):
                        pos = pw(tg) if callable(pw) else np.asarray(pw, float)
                        goal_b = Rb.inv().apply(pos - bp); Rg_b = Rb.inv() * Rw
                        for flip in (False, True):
                            for sd in (qc, np.asarray(st["home_q"], float)):
                                try:
                                    path = [np.array(ik_solve(side, goal_b, Rg_b * rz(180 if flip else 0), waist, list(sd)), float)]
                                    break
                                except Exception:
                                    path = None
                            if path is not None:
                                st["flip"][side] = flip
                                log(event="ik_ok", name=w.get("name"), side=side, candidate=k, flip=flip, n=1, joint_fallback=True)
                                break
                        if path is not None:
                            break
                if path is not None:
                    paths[side] = path
            # 两只手的路径对齐到同样长度，再按每步每关节最多 home_dq 细分
            h = len(qc) // 2
            n = max([len(v) for v in paths.values()] or [1])
            rows = []
            for i in range(n):
                r = qc.copy()
                for side, v in paths.items():
                    sl = slice(0, h) if side == "left" else slice(h, 2 * h)
                    r[sl] = v[min(i, len(v) - 1)][sl]
                rows.append(r)
            seq, prev = [], qc
            for r in rows:
                m = max(1, int(np.ceil(np.abs(r - prev).max() / a.home_dq)))
                seq += [prev + (r - prev) * (j + 1) / m for j in range(m)]
                prev = r
            st["jseq"], st["jgoal"] = seq, rows[-1]
        k = min(st["n"] - 1, len(st["jseq"]) - 1)
        arms_joint(list(st["jseq"][k]))
        err = np.abs(st["jgoal"] - qc)
        st["lock_q"] = None
        adv = (st["n"] >= len(st["jseq"]) and float(err.max()) < 0.03) or st["n"] >= len(st["jseq"]) + w["steps"]
        info = {"joint_err_rad": float(err.max()), "worst_joint": int(err.argmax()), "k": k, "of": len(st["jseq"])}
        if adv:
            st["ee_hold"] = None
    elif w["kind"] == "grip":
        for s in w["sides"]:
            st["grip"][s] = a.grip_closed if w["grip"] == "closed" else a.grip_open
        if st["lock_q"] is not None:
            arms_joint(st["lock_q"])
        else:
            arms_eef({s: cur[s] for s in w["sides"]})
        adv = st["n"] >= w["n"]
        info = {"grip_state": S.get("gripper_states"), "contacts": tg.get("gripper_contacts")}
    elif w["kind"] == "base":
        if st["n"] == 1:
            if w["lock"]:
                st["lock_q"] = list(q)
            st["hold_base"] = None
        if st["lock_q"] is not None and w["lock"]:
            arms_joint(st["lock_q"])
        elif q and st["lock_q"] is None:
            if st.get("base_q") is None or st["n"] == 1:
                st["base_q"] = list(q)
            arms_joint(st["base_q"])                 # 底盘移动时两臂按关节保持（EEF 保持会随底盘晃）
        goal = w["goal"]
        if w.get("cart_goal"):
            c, _ = cart_pose(tg)
            f = np.array([math.cos(math.radians(goal[2])), math.sin(math.radians(goal[2]))])
            along = float((np.array(w["cart_goal"]) - c[:2]) @ f)
            gxy = bp[:2] + along * f
            perp = np.array([-f[1], f[0]])                      # 横向仍按计划的推车线
            gxy = gxy + perp * float((np.array(goal[:2]) - gxy) @ perp)
            goal = (gxy[0], gxy[1], goal[2])
        d, dist, dyaw = wheels(tg, goal, w["step"], a.yaw_step_deg)
        res["wheels"] = {"values": [d] * a.chunk, "kind": "POSE_DELTA"}
        adv = (dist < w["tol"] and dyaw < w["tol_deg"]) or st["n"] >= w["steps"]
        c, _ = cart_pose(tg)
        info = {"dist_cm": dist * 100, "dyaw_deg": dyaw, "base": [round(bp[0], 3), round(bp[1], 3), round(math.degrees(yaw_of(Rb)), 1)],
                "cart": np.round(c, 3).tolist(), "contacts": tg.get("gripper_contacts")}
        if adv:
            st["hold_base"] = goal
            st["base_q"] = None
            if not w["lock"]:
                st["ee_hold"] = None
    else:   # move
        cmd = {}
        errs, angs = [], []
        for s, (pw, Rw) in w["arms"].items():
            pos = pw(tg) if callable(pw) else np.asarray(pw, float)
            if st["n"] == 1:
                w.setdefault("_goal", {})[s] = pos          # 函数目标只在进入路点时算一次（购物车被碰动也不追）
            pos = w["_goal"][s]
            goal_b = Rb.inv().apply(pos - bp)
            Rg_b = Rb.inv() * Rw
            hand_b = np.array(tg["gripper_center"][s]); Rc_b = R.from_matrix(np.array(tg["gripper_rot"][s]))
            if w["flip_ok"] and s not in st["flip"]:
                alt = Rg_b * R.from_euler("z", 180, degrees=True)
                st["flip"][s] = (alt * Rc_b.inv()).magnitude() < (Rg_b * Rc_b.inv()).magnitude()
            if st["flip"].get(s):
                Rg_b = Rg_b * R.from_euler("z", 180, degrees=True)
            d = goal_b - hand_b
            err = float(np.linalg.norm(d))
            lim = w["step"] or a.max_step
            mvec = a.gain * d
            if np.linalg.norm(mvec) > lim:
                mvec *= lim / np.linalg.norm(mvec)
            dR = Rg_b * Rc_b.inv()
            ang = np.degrees(dR.magnitude())
            frac = min(1.0, a.max_rot_deg / ang) if ang > 1e-6 else 1.0
            Rcmd = R.from_rotvec(dR.as_rotvec() * frac) * Rc_b
            Ree = R.from_quat(list(cur[s][1]))
            off = Ree.inv() * Rc_b
            o = Ree.inv().apply(hand_b - cur[s][0])
            Ree_cmd = Rcmd * off.inv()
            ee_cmd = (hand_b + mvec) - Ree_cmd.apply(o)
            cmd[s] = (ee_cmd, Ree_cmd.as_quat())
            errs.append(err); angs.append(ang)
        st["lock_q"] = None
        arms_eef(cmd)
        e, g_ = max(errs), max(angs)
        adv = (e < w["tol"] and g_ < 3.0) or st["n"] >= w["steps"]
        info = {"err_cm": e * 100, "ang_deg": g_, "contacts": tg.get("gripper_contacts")}
        if adv:
            for s in w["arms"]:
                st["ee_hold"][s] = cur[s]
    log(event="step", i=st["i"], kind=w["kind"], name=w.get("name", ""), n=st["n"], **info)
    if adv:
        log(event="waypoint_done", i=st["i"], kind=w["kind"], name=w.get("name", ""), n=st["n"], t=tg.get("t"), **info)
        st["i"] += 1
        st["n"] = 0
    return finish(info)


def handle(ws):
    global st
    # 仿真端客户端会在回合中途静默重连（P110 第 6 轮 5 个布局都出现过）。每个服务进程只跑一个回合，
    # 所以已经有进度时沿用原状态继续，不要从头再来（否则手臂回 home、把手里的瓶子甩掉）。
    resumed = st["i"] > 0 or st["n"] > 0
    if not resumed:
        st = new_state()
    log(event="connect", task=a.manifest_task, mode=a.mode, arm=ARM, waypoints=len(PLAN), resumed=resumed, at=st["i"])
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        import traceback
        log(event="closed", error=f"{type(e).__name__}: {e}", tb=traceback.format_exc()[-1500:])


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[kosmo-g2m-ref] {a.manifest_task} {a.mode} listening on {a.port}", flush=True)
    server.serve_forever()
