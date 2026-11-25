"""移动底盘 G2（g2crsb90d，G2_crsB_90d）"移保温壶" 5 个布局的离线可达核对（只用 CPU）：genie_sim HardIK + 腰部链，
与运行时 EEF_ABS 同一套逆解；腰部 / 手臂初始姿态 = robot_init_states 的 OPEN_THE_DOOR_G2_90D_STATES（任务用的那套）。

两段，每段都从初始手臂姿态出发、2 cm 一步（上一步解为初值）走完，全程收敛才算可达：
  抓取站位：预抓取（沿手指方向退 12 cm）→ 捏把手 → 抬 6 cm → 收到搬运位姿（底座系，走路时保持不动）
  放置站位：搬运位姿 → 放置点上方 5 cm → 放下（壶底离台面 0.8 cm）→ 松手后沿手指方向退 10 cm
  （转身后壶和夹爪一起转了 Δyaw = 站位朝向 − 抓取朝向，把手相对壶身的偏移也跟着转）

  # 核对 manifest 里的站位（build_move_thermos.py 生成后）
  docker exec -u isaac-sim geniesim4 bash -lc "PYTHONPATH=$MSS_CTR/kosmo python3 $MSS_CTR/tools/kosmo/g2m/reach_move_thermos.py $MSS_CTR/configs/kosmo_g2m/move_thermos.json"
  # 扫描：抓取站位沿过道的偏移 / 桌前站位离桌边距离 × 侧偏 × 放置深度（选值写进 build_move_thermos.py）
  ... reach_move_thermos.py --sweep
"""
import contextlib
import io
import json
import math
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    sv = HardIKFKSolver(robot_cfg="G2_crsB_90d")

urdf = str(sv.urdf_path)
wc = WaistChain(_parse_chain(urdf))
names = wc.actuated_joint_names
E2C = {s: WaistChain(_parse_chain(urdf, f"arm_{s[0]}_end_link", f"gripper_{s[0]}_center_link")).transform({}) for s in ("left", "right")}
# 腰 / 头 = genie_sim robot_init_states 的 OPEN_THE_DOOR_G2_90D_STATES；手臂换成"收手"姿态（build_move_thermos.py 写进
# robot_init_states 的 KOSMO_G2M_THERMOS_STATES）：open_the_door 原手臂姿态夹爪中心在底座前 0.62 m、高 0.85 m，站在水吧台前
# 双手正好压在台面里（台面 0.836 m、伸到 x -3.839）。收手姿态夹爪中心在底座前 0.38 m、高 1.09 m，手指斜向上 40°
BODY = [-0.6981123166979405, 1.3523379066598955, -0.6, 0, 0]
TUCK_R = [-2.328, -1.447, 1.601, -2.299, 0.222, -0.801, -0.001]
TUCK_L = [2.328, -1.647, -2.401, -2.299, -0.222, -0.801, 0.001]   # 左臂收到身体左外侧，给右手让出身前空间
INIT = TUCK_L + TUCK_R
Tab = wc.transform(dict(zip(names, BODY)))
CARRY_DROP = 0.24       # 桌前先把手从搬运高度降多少（搬运位姿比抓取点高 0.30）
GRASP_Z = 1.03          # 捏把手的高度（世界 z；把手直杆平面盒 0.992–1.064）
HANDLE_LOCAL = (-0.073, -0.028)   # 把手直杆露出壶身那一段的中心（壶本体系 xy）
GRIP_DELTA = 25.0                 # 手指方向相对本体 +x 的转角（度，正 = 从壶的右前方夹）
GRIP_BACK = 0.045                 # 夹爪中心在把手中心前多少（90d 指腹在中心前 0.6–7.5 cm，开合方向是中心系 y 轴）
UP = GRASP_Z - 0.835    # 夹爪中心比壶底高多少


def frame(z, x):
    z = np.asarray(z, float); z /= np.linalg.norm(z); x = np.asarray(x, float); x = x - (x @ z) * z; x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def rotz(v, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])


def solve(side, c, Rc, seed):
    Tc = np.eye(4); Tc[:3, :3] = Rc.as_matrix(); Tc[:3, 3] = c
    Te = np.linalg.inv(Tab) @ (Tc @ np.linalg.inv(E2C[side]))
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(seed)

    def cur(s):
        q = e[s][3:]
        return np.r_[e[s][:3], R.from_quat([q[1], q[2], q[3], q[0]]).as_euler("xyz")]
    tgt = np.r_[Te[:3, 3], R.from_matrix(Te[:3, :3]).as_euler("xyz")]
    row = np.r_[tgt if side == "left" else cur("left"), tgt if side == "right" else cur("right"), 0, 0]
    with contextlib.redirect_stdout(io.StringIO()):
        return list(sv.eef_actions_to_joint([row], seed, [])[0][:14])


def march(p0, p1, Rc, seed, step=0.02, R0=None):
    """直线走 p0 → p1，每步 2 cm、上一步解为初值；给了 R0 时姿态从 R0 球面插值到 Rc（同运行时：位置、姿态一起逐步逼近）。"""
    q = seed
    n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step)))
    if R0 is not None:
        n = max(n, int(np.ceil(np.degrees((Rc * R0.inv()).magnitude()) / 6.0)))
        from scipy.spatial.transform import Slerp
        sl = Slerp([0, 1], R.concatenate([R0, Rc]))
    for k in range(1, n + 1):
        q = solve("right", p0 + (p1 - p0) * k / n, sl(k / n) if R0 is not None else Rc, q)
    return q


def tuck_pose():
    """收手姿态下右手夹爪中心（底座系）位置、姿态。"""
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(INIT)
    p = e["right"][:3]; qq = e["right"][3:]
    T = np.eye(4); T[:3, :3] = R.from_quat([qq[1], qq[2], qq[3], qq[0]]).as_matrix(); T[:3, 3] = p
    C = Tab @ T @ E2C["right"]
    return C[:3, 3], R.from_matrix(C[:3, :3])


TUCK_C, TUCK_ROT = tuck_pose()
FLIP = R.from_euler("z", 180, degrees=True)


def pick_flip(Rc):
    """开合方向正负都行：选离收手姿态近的（同参考解 flip_ok）。"""
    alt = Rc * FLIP
    return alt if (alt * TUCK_ROT.inv()).magnitude() < (Rc * TUCK_ROT.inv()).magnitude() else Rc


def path_ok(pts, Rc):
    """pts：底座系点列，同一姿态 Rc；从收手姿态位置 + 姿态一起插值走到第 1 个点，再逐段走。"""
    try:
        q = march(TUCK_C, pts[0], Rc, INIT, R0=TUCK_ROT)
        for a, b in zip(pts[:-1], pts[1:]):
            q = march(a, b, Rc, q)
        return True
    except IKConvergenceError:
        return False


def to_base(st, p):
    x, y, yaw = st
    d = np.array([p[0] - x, p[1] - y, 0.0])
    return np.r_[rotz(d, -yaw)[:2], p[2]]


def kettle(L, LAY):
    """壶的世界 xy、yaw：位置照 layouts.py；朝向同 G1 版任务（kosmo/build_tasks.py：挪过位置的壶朝向设为 15.6°，没挪的保持场景原朝向）。"""
    k = L["thermos"]
    if L["thermos_xy"]:
        return np.array(L["thermos_xy"], float), 15.6
    return np.array(LAY.KETTLES[k], float), {"KettleFrontLeft": 15.6, "KettleFrontRight": 18.0, "KettleRearLeft": -27.7,
                                             "KettleRearRight": 66.0}[k]


def grasp_geo(kxy, kyaw):
    """夹爪中心（世界）、夹爪中心相对壶身的偏移、手指方向。把手碰撞体在壶本体系里 x -0.083~-0.021、y -0.042~-0.002、
    z -0.031~0.127（沿本体 -x 伸出，厚 4 cm），壶身表面在本体 x≈-0.053，露出的一段中心约 HANDLE_LOCAL。
    手指方向 = 本体 +x 再转 GRIP_DELTA（从壶的右前方斜着夹，右手留在身体右前方：正对把手时手要横到胸前，
    肘部顶到躯干，2026-11-25 本地实测）；夹爪中心在把手中心沿手指方向后退 GRIP_BACK（指腹中段压在把手上）。"""
    dl = np.array([math.cos(math.radians(GRIP_DELTA)), math.sin(math.radians(GRIP_DELTA)), 0.0])
    cl = np.r_[HANDLE_LOCAL, 0.0] - GRIP_BACK * dl
    off = rotz(cl, kyaw)
    h = np.array([kxy[0] + off[0], kxy[1] + off[1], GRASP_Z])
    d = rotz(dl, kyaw)
    return h, off, d


def check_grasp(stance, kxy, kyaw, carry_b):
    """抓取站位：预抓取点上方 → 预抓取 → 把手 → 抬 6 cm → 搬运位姿（底座系 carry_b）。返回 (可达?, 夹爪底座系姿态)。"""
    h, off, d = grasp_geo(kxy, kyaw)
    hb = to_base(stance, h)
    zb = rotz(d, -stance[2])
    Rg = pick_flip(frame(zb, [0, 0, 1.0]))                     # x 竖直 → 开合方向 y 水平
    g = hb
    pts = [g - 0.12 * zb + [0, 0, 0.06], g - 0.12 * zb, g, g + [0, 0, 0.06]]   # 先到预抓取点上方 6 cm，竖直下来再水平伸进去
    ok1 = path_ok(pts, Rg)
    ok2 = ok1 and path_ok(pts + [np.asarray(carry_b, float)], Rg)
    return ok1, ok2, Rg


def check_place(stand, place_xy, top_z, off_w, Rg_b, carry_b):
    """放置站位：搬运位姿 → 上方 → 放下 → 退开。off_w：放置时把手相对壶身的世界系偏移（已转过 Δyaw）。"""
    ow = off_w
    above = to_base(stand, [place_xy[0] + ow[0], place_xy[1] + ow[1], top_z + 0.05 + UP])
    down = to_base(stand, [place_xy[0] + ow[0], place_xy[1] + ow[1], top_z + 0.008 + UP])
    back = down - Rg_b.apply([0, 0, 0.10]) + [0, 0, 0.03]
    low = np.asarray(carry_b, float) - [0, 0, CARRY_DROP]           # 先在桌前把手降下来（同参考解）
    return path_ok([np.asarray(carry_b, float), low, above, down, back], Rg_b)


def table_frame(table_poly, approach_yaw):
    """桌子开口端的桌边：朝 approach_yaw 走向桌子时，桌边在前进方向上的坐标（世界）。"""
    f = np.array([math.cos(math.radians(approach_yaw)), math.sin(math.radians(approach_yaw))])
    return min(float(np.dot(f, p)) for p in table_poly), f


def main():
    sys.path.insert(0, "/workspace/output/maxinsights_sim_self/kosmo")
    import layouts as LAY   # noqa: E402
    if "--sweep" in sys.argv:
        sweep(LAY)
        return
    man = json.load(open(sys.argv[1]))
    all_ok = True
    for m in man:
        L = LAY.MOVE_THERMOS[int(m["layout"][1])]
        kxy, kyaw = kettle(L, LAY)
        P = m["plan"]
        global GRIP_DELTA, HANDLE_LOCAL, GRIP_BACK
        GRIP_DELTA, HANDLE_LOCAL, GRIP_BACK = P["grip"]["delta"], tuple(P["grip"]["handle_local"]), P["grip"]["back"]
        g = P["grasp_stance"]; s = P["stand"]; carry = P["carry_b"]
        ok1, ok2, Rg = check_grasp(g, kxy, kyaw, carry)
        off_w = rotz(grasp_geo(kxy, kyaw)[1], s[2] - g[2])
        ok3 = check_place(s, P["place_xy"], m["bindings"]["geo"]["goal_top_z"], off_w, Rg, carry)
        all_ok &= ok1 and ok2 and ok3
        print(f"{m['task']}  抓取站位 {g}: 捏把手+抬起 {'OK' if ok1 else '不可达'}，收到搬运位姿 {'OK' if ok2 else '不可达'}；"
              f"桌前站位 {s} 放到 {P['place_xy']}: {'OK' if ok3 else '不可达'}")
    print("全部可达" if all_ok else "有不可达的")


def sweep(LAY):
    surf = json.load(open("/workspace/output/maxinsights_sim_self/specs/kosmo/surfaces.json"))
    carries = [(0.42, -0.22, 1.05), (0.45, -0.25, 1.05), (0.40, -0.30, 1.05), (0.48, -0.20, 1.08), (0.38, -0.25, 1.00)]
    for i, L in enumerate(LAY.MOVE_THERMOS):
        kxy, kyaw = kettle(L, LAY)
        res = []
        for dy in np.arange(-0.40, 0.31, 0.05):
            st = (-4.25, round(float(kxy[1] + dy), 3), 0.0)
            ok1, _, _ = check_grasp(st, kxy, kyaw, carries[0])
            if not ok1:
                continue
            for c in carries:
                ok1, ok2, Rg = check_grasp(st, kxy, kyaw, c)
                if ok2:
                    res.append((round(float(dy), 2), c))
        print(f"L{i} 壶 {kxy} yaw {kyaw}: 抓取站位 dy（相对壶 y）+ 搬运位姿可达：{res}", flush=True)
        if not res:
            continue
        # 桌前站位：G1 版的桌前朝向（T09–T11 朝 -y，T07/T08 朝 180°）
        tbl = L["table"]
        ayaw = -90.0 if tbl in ("T09", "T10", "T11") else 180.0
        edge, f = table_frame(surf[tbl]["polygon"], ayaw)
        lat_dir = np.array([-f[1], f[0]])
        gxy = np.array(L["goal_xy"])
        g_lat = float(np.dot(lat_dir, gxy)); g_depth = float(np.dot(f, gxy)) - edge
        found = []
        dy, c = res[len(res) // 2]
        st = (-4.25, round(float(kxy[1] + dy), 3), 0.0)
        _, _, Rg = check_grasp(st, kxy, kyaw, c)
        off_w = rotz(grasp_geo(kxy, kyaw)[1], ayaw - 0.0)
        for s_d in (0.42, 0.47, 0.52):
            for lat in (0.0, -0.10, 0.10, -0.20, 0.20):
                for depth in (0.30, 0.25, 0.20, 0.15):
                    pxy = f * (edge + depth) + lat_dir * g_lat
                    sxy = f * (edge - s_d) + lat_dir * (g_lat + lat)
                    if check_place((round(float(sxy[0]), 3), round(float(sxy[1]), 3), ayaw), pxy, surf[tbl]["top_z"], off_w, Rg, c):
                        found.append((s_d, lat, depth))
                        break
        print(f"L{i} {tbl}: 目标点深 {g_depth:.2f} m；用 dy={dy} carry={c}，可行 (站位离桌边, 侧偏, 放置深度)：{found}", flush=True)


if __name__ == "__main__":
    main()
