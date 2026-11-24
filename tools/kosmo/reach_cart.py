"""离线可达（只用 CPU）：g2op_manip_kosmo_cart_drinks，G2 底座 (-4.259,-0.337) 朝 +x，右臂三瓶侧抓（手指水平朝前）→ 抬起 → 搬到车筐近端上方。
第一版布局（底座 y -0.437、车心 (-4.10,-1.25)）葡萄汁抓不到、车筐上方大多不可达；按可达图把车靠到水台边、往机器人挪 10 cm 后三瓶都可达（2026-11-24）。
  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/reach_cart.py"""
import io, contextlib, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    sv = HardIKFKSolver(robot_cfg="G2_omnipicker")
urdf = str(sv.urdf_path)
wc = WaistChain(_parse_chain(urdf)); names = wc.actuated_joint_names
end2c = WaistChain(_parse_chain(urdf, "arm_r_end_link", "gripper_r_center_link")).transform({})
BODY = [-0.83423, 1.2172, -0.18151424220741028, 0.0, 0.0]
INIT = [0.739033, -0.717023, -1.524419, -1.537612, 0.27811, -0.925845, -0.839257,
        -0.739033, -0.717023, 1.524419, -1.537612, -0.27811, -0.925845, 0.839257]
base = np.array([-4.259, -0.337, 0.0])
Tab = wc.transform(dict(zip(names, BODY)))
def frame(z, x):
    z = np.asarray(z, float); z /= np.linalg.norm(z); x = np.asarray(x, float); x -= (x @ z) * z; x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))
def solve(c, Rc, seed):
    Tc = np.eye(4); Tc[:3, :3] = Rc.as_matrix(); Tc[:3, 3] = c
    Te = np.linalg.inv(Tab) @ (Tc @ np.linalg.inv(end2c))
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(seed)
    lq = e["left"][3:]
    row = np.r_[e["left"][:3], R.from_quat([lq[1], lq[2], lq[3], lq[0]]).as_euler("xyz"), Te[:3, 3], R.from_matrix(Te[:3, :3]).as_euler("xyz"), 0, 0]
    with contextlib.redirect_stdout(io.StringIO()):
        return list(sv.eef_actions_to_joint([row], seed, [])[0][:14])
def march(p0, p1, Rc, seed, step=0.02):
    q = seed; n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step)))
    for k in range(1, n + 1):
        q = solve(p0 + (p1 - p0) * k / n, Rc, q)
    return q
side = frame([1, 0, 0], [0, 1, 0])
drops = [np.array(p) for p in ((-3.91, -0.95, 1.00), (-3.95, -1.05, 0.97), (-3.95, -0.90, 0.97))]
for name, y, zc in (("GrapeJuice", -0.24, 0.92), ("OrangeJuice", -0.44, 0.92), ("Cola", -0.64, 0.895)):
    g = np.array([-3.70, y, zc]) - base
    try:
        pre = g - [0.12, 0, 0]
        q = march(pre, g, side, solve(pre, side, INIT)); q = march(g, g + [0, 0, 0.12], side, q)
        res = []
        for d in drops:
            try: march(g + [0, 0, 0.12], d - base, side, q); res.append(f"{tuple(d)} 可达")
            except IKConvergenceError: res.append(f"{tuple(d)} 不可达")
        print(f"{name:12s} 抓取 base{np.round(g, 3)} 可达；放车筐：" + "，".join(res))
    except IKConvergenceError as ex:
        print(f"{name:12s} 抓取 base{np.round(g, 3)} 不可达")
