"""K02 橘子（移动版 G2，G2_crsB_90d 右臂）的手臂规划：reach_move_orange.py（离线核对）和 ref_move_orange.py（参考解）共用，
保证运行时走的就是离线核对过的那条关节轨迹。逆解 = genie_sim HardIK + 腰部链（同 EEF_ABS）。

两条从仿真里学到的约束（2026-11-25 本地 L0 实测）：
1. 逆解不管自碰撞。从收手姿态连续求解，伸到身前时总落到"肘部内收"的分支（右肘 arm_r_link4 在底座系 y ≈ -0.09），
   仿真里肘部在 y ≈ -0.15 处顶到躯干、2 号关节卡在 -1.85（指令 -2.06），手比目标低 12 cm。
   → 每个逆解点都要求右肘 y ≤ ELBOW_Y_MAX；抓取位姿用多组随机初值求解，选肘部在外的分支。
2. 末端闭环（EEF_ABS 每步从实测姿态出发）跟不上大幅转腕的路径（收手 → 预抓取姿态差停在 13°）。
   → 预先解好关节轨迹，按 JOINT_ABS 执行。
抓法：竖直向下抓（手指朝下、两指水平开合）。水平侧抓在肘部在外的分支下抬起 / 收回逆解不收敛（离线扫描），
且夹爪壳体（gripper_*_base_link，半径 3.8 cm，在夹爪中心后 5.8–18.5 cm）会压在台面上方 1 cm 处。
"""
import contextlib
import io
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp

sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    _SV = HardIKFKSolver(robot_cfg="G2_crsB_90d")

_URDF = str(_SV.urdf_path)
_WC = WaistChain(_parse_chain(_URDF))
_E2C = WaistChain(_parse_chain(_URDF, "arm_r_end_link", "gripper_r_center_link")).transform({})
_ELB = WaistChain(_parse_chain(_URDF, "base_link", "arm_r_link4"))
_ARM_R = [f"idx6{k}_arm_r_joint{k}" for k in range(1, 8)]
LO = np.array([-3.0718, -2.0595, -3.0718, -2.4959, -3.0718, -1.0123, -1.5359])
HI = np.array([3.0718, 2.0595, 3.0718, 1.0123, 3.0718, 1.0123, 1.5359])
ELBOW_Y_MAX = -0.17        # 右肘离躯干：仿真里 -0.15 处顶到，留 2 cm（-0.20 时竖直向下抓在这个腰部姿态下无解）
JOINT_MARGIN = 0.05        # 关节离限位至少多少弧度（竖直向下抓时 5–7 号腕关节都靠近限位，0.15 时无解）
WAIST_OPEN_THE_DOOR = [-0.6981123166979405, 1.3523379066598955, -0.6, 0, 0]
TUCK_R = [-2.328, -1.447, 1.601, -2.299, 0.222, -0.801, -0.001]
TUCK_L = [2.328, -1.647, -2.401, -2.299, -0.222, -0.801, 0.001]


class PlanError(Exception):
    pass


def frame(z, x):
    z = np.asarray(z, float); z = z / np.linalg.norm(z)
    x = np.asarray(x, float); x = x - (x @ z) * z; x = x / np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def grip_down(yaw_deg=0.0):
    """底座系夹爪姿态：手指竖直朝下，中心系 x 朝底座 yaw_deg 方向（两指沿与之垂直的水平方向开合）。"""
    c, s = np.cos(np.radians(yaw_deg)), np.sin(np.radians(yaw_deg))
    return frame([0, 0, -1.0], [c, s, 0.0])


class Arm:
    def __init__(self, waist=None):
        self.waist = list(waist) if waist is not None and len(waist) == 5 else list(WAIST_OPEN_THE_DOOR)
        self.Tab = _WC.transform(dict(zip(_WC.actuated_joint_names, self.waist)))

    def solve(self, c, Rc, seed):
        """右手夹爪中心目标（base_link 系）→ 14 维关节角（左臂取 seed）。不收敛抛 IKConvergenceError。"""
        Tc = np.eye(4); Tc[:3, :3] = Rc.as_matrix(); Tc[:3, 3] = c
        Te = np.linalg.inv(self.Tab) @ (Tc @ np.linalg.inv(_E2C))
        with contextlib.redirect_stdout(io.StringIO()):
            e = _SV.compute_eef(list(seed))
        qq = e["left"][3:]
        left = np.r_[e["left"][:3], R.from_quat([qq[1], qq[2], qq[3], qq[0]]).as_euler("xyz")]
        row = np.r_[left, Te[:3, 3], R.from_matrix(Te[:3, :3]).as_euler("xyz"), 0, 0]
        with contextlib.redirect_stdout(io.StringIO()):
            return np.array(_SV.eef_actions_to_joint([row], list(seed), [])[0][:14], float)

    def fk(self, q):
        """夹爪中心（底座系）位置、姿态。"""
        with contextlib.redirect_stdout(io.StringIO()):
            e = _SV.compute_eef(list(q))
        p = e["right"][:3]; qq = e["right"][3:]
        T = np.eye(4); T[:3, :3] = R.from_quat([qq[1], qq[2], qq[3], qq[0]]).as_matrix(); T[:3, 3] = p
        C = self.Tab @ T @ _E2C
        return C[:3, 3], R.from_matrix(C[:3, :3])

    def elbow_y(self, q):
        js = dict(zip(_WC.actuated_joint_names, self.waist)); js.update(dict(zip(_ARM_R, q[7:14])))
        return float(_ELB.transform(js)[1, 3])

    def ok(self, q):
        r = np.asarray(q[7:14])
        return self.elbow_y(q) <= ELBOW_Y_MAX and np.all(r > LO + JOINT_MARGIN) and np.all(r < HI - JOINT_MARGIN)

    def march(self, p0, p1, R1, seed, R0=None, step=0.02):
        """直线 p0 → p1（姿态从 R0 球面插值到 R1），2 cm / 6° 一步，上一步解为初值。返回关节点列；不收敛或违反约束抛 PlanError。"""
        R0 = R1 if R0 is None else R0
        n = max(1, int(np.ceil(np.linalg.norm(np.subtract(p1, p0)) / step)), int(np.ceil(np.degrees((R1 * R0.inv()).magnitude()) / 6.0)))
        sl = Slerp([0, 1], R.concatenate([R0, R1]))
        q, out = np.asarray(seed, float), []
        for k in range(1, n + 1):
            try:
                q = self.solve(np.asarray(p0) + (np.subtract(p1, p0)) * k / n, sl(k / n), q)
            except IKConvergenceError as e:
                raise PlanError(f"逆解不收敛 @{k}/{n}: {e}"[:160])
            if not self.ok(q):
                raise PlanError(f"肘部 / 关节限位 @{k}/{n}: elbow_y {self.elbow_y(q):.3f}, q {np.round(q[7:], 2).tolist()}")
            out.append(q.copy())
        return out

    def chain(self, seed, pts, Rc):
        """依次经过 pts（同一姿态 Rc）。返回关节点列。"""
        out, q = [], np.asarray(seed, float)
        for p0, p1 in zip(pts[:-1], pts[1:]):
            seg = self.march(p0, p1, Rc, q)
            out += seg; q = seg[-1]
        return out

    def branches(self, g, Rc, back_pts, home, n=240, rng_seed=0):
        """抓取位姿 g 的逆解分支：随机初值求解，留下满足约束、且能沿 back_pts（g → 预抓取 → …）连续解出的，按进入点离 home
        （14 维）的最大关节距离排序（去重）。每个是 [back_pts[-1] → … → g] 的关节点列（第一个点即进入点）。"""
        rng = np.random.default_rng(rng_seed)
        out, seen = [], set()
        for _ in range(n):
            seed = np.array(home, float); seed[7:] = rng.uniform(LO, HI)
            try:
                q = self.solve(g, Rc, seed)
            except IKConvergenceError:
                continue
            key = tuple(np.round(q[7:], 1))
            if key in seen or not self.ok(q):
                continue
            seen.add(key)
            try:
                seg = self.chain(q, [g] + list(back_pts), Rc)
            except PlanError:
                continue
            path = ([q] + seg)[::-1]
            out.append((float(np.abs(path[0][7:] - np.asarray(home)[7:]).max()), path))
        out.sort(key=lambda v: v[0])
        return [p for _, p in out]

    def interp(self, q0, q1, max_dq=0.06):
        """关节空间直线插值（每点每个关节最多 max_dq）；途中检查肘部约束。"""
        q0, q1 = np.asarray(q0, float), np.asarray(q1, float)
        n = max(1, int(np.ceil(np.abs(q1 - q0).max() / max_dq)))
        out = [q0 + (q1 - q0) * k / n for k in range(1, n + 1)]
        for q in out:
            if self.elbow_y(q) > ELBOW_Y_MAX + 0.05:   # 插值途中放宽 5 cm（仍在躯干外）
                raise PlanError(f"关节插值途中肘部 y {self.elbow_y(q):.3f}")
        return out


HALF = 0.0325              # 橘子球心到底面
YAWS = (0.0, 90.0, 45.0, -45.0)   # 竖直向下抓时夹爪绕竖直轴的朝向候选（球形，哪个方向开合都行），选离收手姿态近的


def plan_all(arm, o_b, home, P, place, release_dz=0.005):
    """整条手臂规划。o_b：抓取站位底座系的橘子球心；place = (x, y, 台面高)：桌前站位底座系的放置点。
    P：pad（夹爪中心在球心上方多少，负 = 下方）、grasp_dx（沿底座 x 再往前多少）、lift / carry_back / carry_lat（搬运位姿 = 抓取点 + (-carry_back, carry_lat, lift)）。
    抓取分支按离收手姿态的关节距离从近到远试，抓取 → 搬运 → 放下整条都解得出才用（抓取段能解、放置段贴关节限位的分支不少）。
    返回 {"yaw", "Rc", "g", "carry", "gd", 以及关节点列 "approach"（收手姿态 → 预抓取，关节插值）、"descend"（预抓取 → 抓取）、
    "lift"（抓取 → 抬 10 cm → 搬运位姿）、"above"（降 15 cm → 放置点上方 6 cm）、"down"、"retreat"}。"""
    g = np.asarray(o_b, float) + [P.get("grasp_dx", 0.0), 0, P["pad"]]
    pre = g + [0, 0, 0.12]
    carry = g + [-P["carry_back"], P["carry_lat"], P["lift"]]
    gd = np.array([place[0], place[1], place[2] + HALF + release_dz + P["pad"]])
    cands = []
    for yaw in YAWS:
        Rc = grip_down(yaw)
        cands += [(float(np.abs(p[0][7:] - np.asarray(home)[7:]).max()), yaw, Rc, p) for p in arm.branches(g, Rc, [pre], home)]
    cands.sort(key=lambda v: v[0])
    err = []
    for cost, yaw, Rc, path in cands:
        try:
            lift = arm.chain(path[-1], [g, g + [0, 0, 0.10], carry], Rc)
            above = arm.chain(lift[-1], [carry, carry - [0, 0, 0.15], gd + [0, 0, 0.06]], Rc)
            down = arm.chain(above[-1], [gd + [0, 0, 0.06], gd], Rc)
            retreat = arm.chain(down[-1], [gd, gd + [0, 0, 0.10]], Rc)
            approach = arm.interp(home, path[0])
        except PlanError as e:
            err.append(str(e)[:80])
            continue
        return {"yaw": yaw, "Rc": Rc, "g": g, "carry": carry, "gd": gd, "approach": approach, "descend": path, "lift": lift,
                "above": above, "down": down, "retreat": retreat, "n_cands": len(cands)}
    raise PlanError(f"{len(cands)} 个抓取分支都走不完整条链：" + "; ".join(err[:3]))
