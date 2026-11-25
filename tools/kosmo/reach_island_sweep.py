"""装饮料（G2 固定底盘）离线可达扫描：缺省岛台水槽侧（瓶心 1.15–1.18 m）；给参数可扫别的台面（如卡座桌：0.82 0.15）。（只用 CPU）：G2 固定底盘，找三瓶都能抓起、搬进车筐的站位与瓶距。
对每个站位（离台边距离 d、侧向偏移 lat），沿台边扫瓶子 y（相对站位，机器人系左为正），两种抓法：
  side：手指水平朝前（机器人 +x）抓瓶身；top：手指朝下抓瓶顶
每个 y：预抓取 → 抓取 → 抬 12 cm → 车筐上方落点，全程逆解收敛才算可达。输出每个站位的可达 y 窗口。
  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/reach_island_sweep.py
"""
import contextlib
import io
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    sv = HardIKFKSolver(robot_cfg="G2_omnipicker")
urdf = str(sv.urdf_path)
wc = WaistChain(_parse_chain(urdf)); names = wc.actuated_joint_names
E2C = WaistChain(_parse_chain(urdf, "arm_r_end_link", "gripper_r_center_link")).transform({})
BODY = [-0.83423, 1.2172, -0.18151424220741028, 0.0, 0.0]
INIT = [0.739033, -0.717023, -1.524419, -1.537612, 0.27811, -0.925845, -0.839257,
        -0.739033, -0.717023, 1.524419, -1.537612, -0.27811, -0.925845, 0.839257]
Tab = wc.transform(dict(zip(names, BODY)))


def frame(z, x):
    z = np.asarray(z, float); z /= np.linalg.norm(z); x = np.asarray(x, float); x = x - (x @ z) * z; x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def solve(c, Rc, seed):
    Tc = np.eye(4); Tc[:3, :3] = Rc.as_matrix(); Tc[:3, 3] = c
    Te = np.linalg.inv(Tab) @ (Tc @ np.linalg.inv(E2C))
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(seed)
    q = e["left"][3:]
    left = np.r_[e["left"][:3], R.from_quat([q[1], q[2], q[3], q[0]]).as_euler("xyz")]
    row = np.r_[left, Te[:3, 3], R.from_matrix(Te[:3, :3]).as_euler("xyz"), 0, 0]
    with contextlib.redirect_stdout(io.StringIO()):
        return list(sv.eef_actions_to_joint([row], seed, [])[0][:14])


def march(p0, p1, Rc, seed, step=0.02):
    q = seed; n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step)))
    for k in range(1, n + 1):
        q = solve(p0 + (p1 - p0) * k / n, Rc, q)
    return q


SIDE = frame([1, 0, 0], [0, 1, 0])
TOP = frame([0, 0, -1], [0, 1, 0])
# 岛台：台边在机器人前方 d 处；瓶心高 1.18（果汁）/ 1.153（可乐）；瓶顶约高 0.09
# 参数：python3 reach_island_sweep.py [瓶心抓取高度 m] [瓶子在台边内多深 m]；缺省岛台（1.165、0.18）
Z_BODY = float(sys.argv[1]) if len(sys.argv) > 1 else 1.165
INSET = float(sys.argv[2]) if len(sys.argv) > 2 else 0.18
Z_TOP = Z_BODY + 0.105
# 车筐（build_g2_layouts：车心在机器人系 前 0.18、右 0.81，车筐沿口 0.824）：落点取车筐近端上方
DROPS = [np.array([0.30, -0.61, 0.96]), np.array([0.25, -0.70, 0.98]), np.array([0.35, -0.55, 1.00])]


def reach(g, mode):
    try:
        if mode == "side":
            pre = g - [0.12, 0, 0]; Rg = SIDE
        else:
            g = g.copy(); g[2] = Z_TOP; pre = g + [0, 0, 0.12]; Rg = TOP
        q = march(pre, g, Rg, solve(pre, Rg, INIT))
        up = g + [0, 0, 0.12]
        q = march(g, up, Rg, q)
        for d in DROPS:
            try:
                march(up, d, Rg, q)
                return True
            except IKConvergenceError:
                pass
        return False
    except IKConvergenceError:
        return False


ys = np.round(np.arange(-0.64, 0.13, 0.04), 2)
for d in (0.36, 0.41, 0.46, 0.51):
    for mode in ("side",):
        ok = [y for y in ys if reach(np.array([d + INSET, y, Z_BODY]), mode)]
        win = f"{min(ok):+.2f} ~ {max(ok):+.2f}（{len(ok)} 点）" if ok else "无"
        print(f"离台边 {d:.2f} m  {mode:4s}  可达 y：{win}   {ok}", flush=True)
