"""K03 移动版 G2 的离线可达核对（只用 CPU）：genie_sim HardIK + 腰部链（robot_cfg G2_crsB_90d、开局腰 / 臂角同 G2_STATES_1），
与运行时 EEF_ABS 同一套逆解。按 configs/kosmo_g2m/cart_drinks.json 的路线核对：
  握把手：推车位（车心在底座前方 0.935 m）两手从后上方握横杆（预抓取点 → 横杆，2 cm 一步）
  三瓶：推完车后的站位，和参考解同一个分段：
    抓取段：以开局关节角为初值解预抓取点（退 12 cm、高 4 cm）→ 2 cm 一步走到退 12 cm → 抓取点 → 抬 12 cm
    搬运段：参考解拿着瓶先按关节空间插值到“以开局关节角为初值解出的车筐上方 6 cm”，再直线下到落点；这里核对后一段
    （从开局姿态整条连续走过去，逆解在两指水平合拢的姿态下转不过来，离线严格判不通，所以参考解改成关节空间移动）
  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/g2m/reach_cart_drinks.py [manifest]
"""
import contextlib
import io
import json
import math
import os
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    sv = HardIKFKSolver(robot_cfg="G2_crsB_90d")
urdf = str(sv.urdf_path)
wc = WaistChain(_parse_chain(urdf))
E2C = {s: WaistChain(_parse_chain(urdf, f"arm_{s[0]}_end_link", f"gripper_{s[0]}_center_link")).transform({}) for s in ("left", "right")}
BODY = [-0.83423, 1.2172, -0.18151424220741028, 0.0, 0.0]          # G2_STATES_1
INIT = [0.739033, -0.717023, -1.524419, -1.537612, 0.27811, -0.925845, -0.839257,
        -0.739033, -0.717023, 1.524419, -1.537612, -0.27811, -0.925845, 0.839257]
Tab = wc.transform(dict(zip(wc.actuated_joint_names, BODY)))
HANDLE_Z, CART_Z = 0.4135 + 0.385, 0.4135


def frame(z, x):
    z = np.asarray(z, float); z /= np.linalg.norm(z); x = np.asarray(x, float); x = x - (x @ z) * z; x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def grip_frame(z, open_dir):
    """90d 夹爪：中心系 y = 两指开合方向（同 ref_cart_drinks.py）"""
    z = np.asarray(z, float) / np.linalg.norm(z); o = np.asarray(open_dir, float)
    return frame(z, np.cross(o - (o @ z) * z, z))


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


def path_ok(side, pts, Rc, step=0.02):
    try:
        q = solve(side, pts[0], Rc, INIT)
        for p0, p1 in zip(pts[:-1], pts[1:]):
            n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step)))
            for k in range(1, n + 1):
                q = solve(side, p0 + (p1 - p0) * k / n, Rc, q)
        return True
    except IKConvergenceError:
        return False


def to_base(robot, p):
    x, y, yaw = robot
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    d = np.asarray(p[:2], float) - [x, y]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], p[2]])


man = json.load(open(sys.argv[1] if len(sys.argv) > 1 else
                     os.path.join(os.path.dirname(__file__), "../../../configs/kosmo_g2m/cart_drinks.json")))
half = {"GrapeJuice": 0.0855, "OrangeJuice": 0.0855, "Cola": 0.0580}
allok = True
for m in man:
    rt = m["route"]; arm = rt["arm"]
    # 握把手：推车位的底座系里横杆在 (0.55, 车心横向偏移 ± 0.13, 0.80)
    pe = rt["push_end"]; py = rt["push_yaw"]; cg = rt["cart_goal"]
    rb = (pe[0], pe[1], py)
    c_b = to_base(rb, [cg[0], cg[1], 0])
    Rh = grip_frame([1.0, 0, -0.3], [0, 0, 1.0])
    hand = {}
    for side, s in (("left", 1), ("right", -1)):
        g = np.array([rt["handle_fwd"], c_b[1] + s * 0.13, HANDLE_Z]) - 0.03 * Rh.apply([0, 0, 1.0])
        hand[side] = path_ok(side, [g + [-0.12, 0, 0.08], g], Rh)
    # 三瓶：站位（朝 +x）
    rs = tuple(rt["stance"])
    hx = np.array([0, 1.0 if py == -90.0 else -1.0])               # 购物车把手方向（世界），朝机器人
    drop_w = np.array([cg[0] + 0.18 * hx[0], cg[1] + 0.18 * hx[1], 0.96])
    drop = to_base(rs, drop_w)
    Rg = grip_frame([1.0, 0, 0], [0, 1.0, 0])
    res = []
    for n, x, y in m["drinks"]:
        g = to_base(rs, [x, y, 0.836 + half[n] + 0.001 + 0.01])
        ok1 = path_ok(arm, [g + [-0.12, 0, 0.04], g - [0.12, 0, 0], g - [0.03, 0, 0], g + [-0.03, 0, 0.12]], Rg)
        ok2 = path_ok(arm, [drop + [0, 0, 0.06], drop], Rg)
        allok &= ok1 and ok2
        res.append(f"{n}@base({g[0]:.2f},{g[1]:+.2f}) 抓取{'✓' if ok1 else '✗'} 落点{'✓' if ok2 else '✗'}")
    allok &= all(hand.values())
    print(f"{m['task']} {m['layout']} 握把手 左{'✓' if hand['left'] else '✗'} 右{'✓' if hand['right'] else '✗'} | 站位{rs[:2]} {arm}手 "
          f"落点base({drop[0]:.2f},{drop[1]:+.2f},{drop[2]:.2f}) | " + "  ".join(res))
print("全部可达" if allok else "有不可达")
