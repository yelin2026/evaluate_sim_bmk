"""离线逆解测某条放置路径能不能走通（夹爪中心路点 + 姿态，按 2 cm / 5° 插值）。依赖 reach_map.py 先写出的 /tmp/arm_base_T.json。
  docker exec geniesim4 python3 /tmp/reach_path_test.py <state 日志> <起点请求号 n>
"""
import json, sys, io, contextlib, numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.eef_control import eef_poses_to_joints
    sv = HardIKFKSolver(robot_cfg="G2_omnipicker")
T = np.array(json.load(open("/tmp/arm_base_T.json")))
L = [json.loads(l) for l in open(sys.argv[1]) if '"state"' in l]
st = next(s for s in L if s["n"] == int(sys.argv[2]))
q0 = np.array(st["arm"], float)
lp = [st["end_pose"]["left_arm"]["position"] + st["end_pose"]["left_arm"]["orientation"]]
ee0 = np.array(st["end_pose"]["right_arm"]["position"]); R0 = R.from_quat(st["end_pose"]["right_arm"]["orientation"])
OFF = 0.148
c0 = ee0 + R0.apply([0, 0, OFF])
print("起点：末端", np.round(ee0, 3).tolist(), "夹爪中心", np.round(c0, 3).tolist(), "手指方向", np.round(R0.apply([0, 0, 1]), 2).tolist())
TOP = R.from_quat([0, 1, 0, 0])
FWD = R.from_euler("y", -90, degrees=True) * TOP

def run(name, waypoints):
    """waypoints: [(夹爪中心, 姿态)]，相邻两点之间按 2 cm / 5° 插值，逐点逆解、以上一解为初值。"""
    q = q0.copy(); c, r = c0, R0
    for cw, rw in waypoints:
        n = int(max(np.linalg.norm(cw - c) / 0.02, np.degrees((rw * r.inv()).magnitude()) / 5, 1))
        sl = Slerp([0, 1], R.concatenate([r, rw]))
        for i in range(1, n + 1):
            u = i / n
            ci, ri = c + (cw - c) * u, sl([u])[0]
            ee = ci - ri.apply([0, 0, OFF])
            try:
                with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    q = np.array(eef_poses_to_joints(sv, lp, [list(ee) + list(ri.as_quat())], q, "base_link", T)[-1])
            except IKConvergenceError:
                print(f"  {name}: 卡在 夹爪中心 {np.round(ci, 3).tolist()}，手指方向 {np.round(ri.apply([0,0,1]), 2).tolist()}")
                return
        c, r = cw, rw
    print(f"  {name}: 全程可达，到 {np.round(c, 3).tolist()}")

G = np.array([0.74, 0.0, 1.13])
run("A 边伸边转（现在的做法）", [(G, FWD)])
run("B 原地先转腕再前伸", [(c0, FWD), (G, FWD)])
run("C 先降到 1.13 再转腕再前伸", [(np.array([c0[0], c0[1], 1.13]), R0), (np.array([c0[0], c0[1], 1.13]), FWD), (G, FWD)])
run("D 先收近（x0.50）降到 1.13，转腕，再前伸", [(np.array([0.50, 0.0, 1.13]), R0), (np.array([0.50, 0.0, 1.13]), FWD), (G, FWD)])
for gx in (0.70, 0.78, 0.82, 0.86):
    run(f"D 前伸到 x{gx}", [(np.array([0.50, 0.0, 1.13]), R0), (np.array([0.50, 0.0, 1.13]), FWD), (np.array([gx, 0.0, 1.13]), FWD)])
print("--- 按运行时：先抬到 1.09（顶抓姿态），再边伸边转到不同高度")
lift = (np.array([c0[0], c0[1], 1.09]), R0)
for gz in (1.18, 1.13, 1.10, 1.08):
    for gx in (0.74, 0.80):
        run(f"抬起后 → x{gx} z{gz}", [lift, (np.array([gx, 0.0, gz]), FWD)])
