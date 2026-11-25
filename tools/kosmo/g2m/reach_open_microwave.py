"""移动版 G2（G2_crsB_90d，开门初始姿态）开微波炉的离线可达核对（只用 CPU）：genie_sim HardIK + 腰部链，与运行时 EEF_ABS 同一套逆解。
对每个布局：机器人站在给定站位（或在站位附近扫一圈），夹爪中心从预抓取点（把手前 12 cm）→ 捏把手 → 沿门弧 30/60/85°，
每步 2 cm、上一步解为初值；报告左 / 右手是否全程可达。
  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/g2m/reach_open_microwave.py            # 核对 build_open_microwave 的站位
  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/g2m/reach_open_microwave.py --sweep    # 在站位附近扫
"""
import argparse, io, contextlib, math, os, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    sv = HardIKFKSolver(robot_cfg="G2_crsB_90d")
import mw_geom as G   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--sweep", action="store_true")
ap.add_argument("--base-z", type=float, default=0.0, help="base_link 离地高度（世界 z）")
ap.add_argument("--only", default="", help="只核对这些布局，如 1,2")
ap.add_argument("--cand", default="", help="候选微波炉位姿（代替 LAYOUTS）：x,y,yaw;x,y,yaw…（站位按缺省规则）")
a = ap.parse_args()

urdf = str(sv.urdf_path)
wc = WaistChain(_parse_chain(urdf)); names = wc.actuated_joint_names
E2C = {s: WaistChain(_parse_chain(urdf, f"arm_{s[0]}_end_link", f"gripper_{s[0]}_center_link")).transform({}) for s in ("left", "right")}
Tab = wc.transform(dict(zip(names, G.BODY)))


def frame(z, x):
    z = np.asarray(z, float); z /= np.linalg.norm(z); x = np.asarray(x, float); x = x - (x @ z) * z; x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def solve(side, c, Rc, seed):
    Tc = np.eye(4); Tc[:3, :3] = Rc.as_matrix(); Tc[:3, 3] = c
    Te = np.linalg.inv(Tab) @ (Tc @ np.linalg.inv(E2C[side]))
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(seed)
    def cur(s):
        q = e[s][3:]; return np.r_[e[s][:3], R.from_quat([q[1], q[2], q[3], q[0]]).as_euler("xyz")]
    tgt = np.r_[Te[:3, 3], R.from_matrix(Te[:3, :3]).as_euler("xyz")]
    row = np.r_[tgt if side == "left" else cur("left"), tgt if side == "right" else cur("right"), 0, 0]
    with contextlib.redirect_stdout(io.StringIO()):
        return list(sv.eef_actions_to_joint([row], seed, [])[0][:14])


def march(side, p0, p1, Rc, seed, step=0.02):
    q = seed; n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step)))
    for k in range(1, n + 1):
        q = solve(side, p0 + (p1 - p0) * k / n, Rc, q)
    return q


def to_base(robot, p):
    x, y, yaw = robot
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    d = np.asarray(p[:2]) - [x, y]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], p[2] - a.base_z])


def dir_base(robot, v):
    c, s = math.cos(math.radians(robot[2])), math.sin(math.radians(robot[2]))
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])


def path_for(lay, robot, ths=(0, 15, 30, 45, 60, 75, 85)):
    """世界系把手轨迹（G.door_pose）→ base 系路点和夹爪姿态。第 1 个是预抓取点（沿手指方向退 12 cm）。"""
    pts, Rs = [], []
    for k, th in enumerate((0,) + tuple(ths)):
        p, Rw = G.door_pose(lay, th)
        Rb = R.from_matrix(np.array([dir_base(robot, Rw.as_matrix()[:, i]) for i in range(3)]).T)
        pb = to_base(robot, p)
        if k == 0:
            pb = pb - 0.12 * Rb.as_matrix()[:, 2]
        pts.append(pb); Rs.append(Rb)
    return pts, Rs


def try_side(side, pts, Rs):
    """返回能走到第几个路点（len(pts) = 全程）"""
    try:
        q = solve(side, pts[0], Rs[0], G.INIT_ARM)
    except IKConvergenceError:
        return 0
    for k, (p0, p1, Rc) in enumerate(zip(pts[:-1], pts[1:], Rs[1:])):
        try:
            q = march(side, p0, p1, Rc, q)
        except IKConvergenceError:
            return k + 1
    return len(pts)


def check(lay, robot):
    pts, Rs = path_for(lay, robot)
    return {s: try_side(s, pts, Rs) for s in ("left", "right")}, len(pts), pts


LAYS = [{"name": f"C{k}", "xy": tuple(map(float, c.split(',')[:2])), "yaw": float(c.split(',')[2]), "stance": None}
        for k, c in enumerate(a.cand.split(';'))] if a.cand else G.LAYOUTS
for i, lay in enumerate(LAYS):
    if a.only and str(i) not in a.only.split(","):
        continue
    st = G.stance(lay)
    res, n, pts = check(lay, st)
    print(f"L{i} 微波炉 ({lay['xy'][0]:.3f},{lay['xy'][1]:.3f}) yaw {lay['yaw']:.0f}  站位 {np.round(st, 3).tolist()}  "
          f"把手 base{np.round(pts[1], 2).tolist()}  路点 {n}：左 {res['left']} 右 {res['right']}", flush=True)
    if not a.sweep:
        continue
    good = []
    for dx in np.arange(-0.40, 0.126, 0.025):
        for dy in np.arange(-0.30, 0.301, 0.05):
            for dyaw in range(-30, 31, 10):
                rb = (st[0] + dx, st[1] + dy, st[2] + dyaw)
                if not G.stance_free(rb):
                    continue
                r, n, _ = check(lay, rb)
                if max(r.values()) == n:
                    good.append((round(float(rb[0]), 3), round(float(rb[1]), 3), round(float(rb[2]), 1), ''.join(s[0] for s in r if r[s] == n)))
    print(f"   全程可达的站位（x, y, yaw°, 哪只手 l/r）：{good}", flush=True)
