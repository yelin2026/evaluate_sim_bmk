"""离线可达性：G2 右臂（Genie Sim HardIK + 腰部链），夹爪中心按 move_thermos 的姿态，
从抓把手的位姿出发、每步 2 cm 以上一步解为初值走到候选点，能走到即可达（与运行时 EEF_ABS 同一套逆解）。
在 geniesim4 容器里：python3 $MSS_CTR/tools/kosmo/reach.py（先在宿主机 mss_sync）"""
import io, contextlib, sys, json
import numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain, urdf_path_for
    sv = HardIKFKSolver(robot_cfg="G2_omnipicker")
urdf = str(sv.urdf_path)
waist_chain = WaistChain(_parse_chain(urdf))
names = waist_chain.actuated_joint_names
end2c = WaistChain(_parse_chain(urdf, "arm_r_end_link", "gripper_r_center_link")).transform({})
BODY = [-0.83423, 1.2172, -0.18151424220741028, 0.0, 0.0]
INIT = [0.739033, -0.717023, -1.524419, -1.537612, 0.27811, -0.925845, -0.839257,
        -0.739033, -0.717023, 1.524419, -1.537612, -0.27811, -0.925845, 0.839257]
base = np.array([-4.259, -3.047, 0.0])
body_xy, hc_xy = np.array([-3.486, -3.111]), np.array([-3.538, -3.148])
gz = float(sys.argv[1]) if len(sys.argv) > 1 else 0.99
d = np.r_[body_xy - hc_xy, 0.0]; d /= np.linalg.norm(d)
x = np.cross([0, 0, 1.0], d)

def frame(z, x):
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))

def T_ab(yaw):
    b = list(BODY); b[4] = yaw
    return waist_chain.transform(dict(zip(names, b)))

def solve(center_b, Rc_b, yaw, seed):
    """夹爪中心（base 系）→ 右臂关节；不收敛抛 IKConvergenceError。"""
    Tc = np.eye(4); Tc[:3, :3] = Rc_b.as_matrix(); Tc[:3, 3] = center_b
    Tee = Tc @ np.linalg.inv(end2c)
    Tab = T_ab(yaw)
    Tee_a = np.linalg.inv(Tab) @ Tee
    rpy = R.from_matrix(Tee_a[:3, :3]).as_euler("xyz")
    left = sv.compute_eef(seed) if False else None
    row = np.r_[np.zeros(6), Tee_a[:3, 3], rpy, 0, 0]
    # 左臂保持不动：用它当前位姿当目标
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(seed)
    lp = np.array(e["left"][:3]); lq = e["left"][3:]
    row[:3] = lp; row[3:6] = R.from_quat([lq[1], lq[2], lq[3], lq[0]]).as_euler("xyz")
    with contextlib.redirect_stdout(io.StringIO()):
        out = sv.eef_actions_to_joint([row], seed, [])
    return list(out[0][:14])

def march(p0, p1, Rc, yaw, seed, step=0.02):
    n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step)))
    q = seed
    for k in range(1, n + 1):
        q = solve(p0 + (p1 - p0) * k / n, Rc, yaw, q)
    return q

Rg = frame(d, x)
grasp = np.r_[hc_xy, gz] - base
res = {}
try:
    qg = march(grasp - Rg.apply([0, 0, 0.12]) + [0, 0, 0], grasp, Rg, 0.0, solve(grasp - Rg.apply([0, 0, 0.12]), Rg, 0.0, INIT))
    print("抓取位姿可达", np.round(grasp, 3))
except IKConvergenceError as e:
    print("抓取位姿不可达", e); sys.exit()
lift = grasp + [0, 0, 0.06]
ql = march(grasp, lift, Rg, 0.0, qg)
print("== 腰 0°：从抬起位姿（base 系", np.round(lift, 3), "）走到各点（y=-0.08）")
ok0 = {}
for z in np.arange(0.95, 1.46, 0.05):
    row = []
    for xx in np.arange(0.15, 0.76, 0.05):
        try:
            march(lift, np.array([xx, -0.08, z]), Rg, 0.0, ql); row.append("#"); ok0[(round(xx, 2), round(z, 2))] = True
        except IKConvergenceError:
            row.append(".")
    print(f"  z={z:.2f} " + "".join(row) + "   (x 0.15→0.75)")

# ---- 转腰：关节不动，腰 yaw 0 → W，手跟着转；再从那里走到岛台上的放置位姿 ----
W = np.radians(float(sys.argv[2]) if len(sys.argv) > 2 else 170.0)
tuck = np.array([float(v) for v in (sys.argv[3] if len(sys.argv) > 3 else "0.50,-0.08,1.30").split(",")])
try:
    qt = march(lift, tuck, Rg, 0.0, ql)
except IKConvergenceError as e:
    print("收手位姿不可达", tuck, e); sys.exit()
M = T_ab(W) @ np.linalg.inv(T_ab(0.0))
Tc = np.eye(4); Tc[:3, :3] = Rg.as_matrix(); Tc[:3, 3] = tuck
Tc2 = M @ Tc
p_rot, R_rot = Tc2[:3, 3], R.from_matrix(Tc2[:3, :3])
print(f"== 转腰 {np.degrees(W):.0f}° 后手在 base 系 {np.round(p_rot, 3)}（世界 {np.round(p_rot + base, 3)}）")
q_rot = solve(p_rot, R_rot, W, qt)   # 应与 qt 一致
off = R.from_rotvec([0, 0, W]).apply(np.r_[hc_xy - body_xy, 0.0])
up = gz - 0.835
print("   放置（杯底中心世界 x，y=-3.0）：above=岛台面+3.5cm、down=+0.6cm；# 两段都可达")
for px in np.arange(-4.70, -4.96, -0.05):
    row = []
    for py in np.arange(-3.30, -2.69, 0.10):
        above = np.array([px, py, 1.092 + 0.035 + up]) + off - base
        down = np.array([px, py, 1.092 + 0.006 + up]) + off - base
        try:
            qa = march(p_rot, above, R_rot, W, q_rot)
            march(above, down, R_rot, W, qa)
            row.append("#")
        except IKConvergenceError:
            row.append(".")
    print(f"  x={px:.2f} " + "".join(row) + "   (y -3.30→-2.70)")
