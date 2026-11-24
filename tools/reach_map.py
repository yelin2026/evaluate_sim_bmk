"""离线可达范围图：用 Genie Sim 自带的 HardIKFKSolver（geniesim_benchmark.utils.hard_ik，robot_cfg=G2_omnipicker）
和 eef_control.eef_poses_to_joints（仿真里 EEF_ABS 走的同一条逆解）。在 geniesim4 容器里跑：

  docker cp tools/reach_map.py geniesim4:/tmp/ && docker exec geniesim4 python3 /tmp/reach_map.py /workspace/output/maxinsights_sim_self/tools/data/fk_states_g2op.jsonl

输入：agent_server 记的 state 事件（关节角 14 + 末端位姿 base_link，每 10 次请求一条）。
1. 用腰没动的样本，把 compute_eef 的正解（arm_base_link 系，四元数 wxyz）和仿真报的 base_link 末端位姿做刚体拟合，
   得 arm_base_link→base_link 的 4×4（写 /tmp/arm_base_T.json）；残差位置 <1.3 mm、姿态 0.1°。
2. 从抓起后的关节角出发，像运行时一样每步 ≤5 cm、以上一步解为初值逐点逆解；抛 IKConvergenceError 即不可达
   （Hard IK 自己的收敛阈值，日志里报 position=…m rotation=…rad），记录沿 +x 最远到哪。
注意：末端是 arm_*_end_link，夹爪中心在其 z 方向 0.148 m（URDF），手指朝前时中心比末端再往前 0.148 m。
"""
import json, sys, io, contextlib, numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.eef_control import eef_poses_to_joints
    sv = HardIKFKSolver(robot_cfg="G2_omnipicker")
L = [json.loads(l) for l in open(sys.argv[1]) if '"state"' in l]
L = [s for s in L if abs(s["waist"][1] - L[0]["waist"][1]) < 1e-3]          # 只用腰没动的样本
A, B, QA, QB = [], [], [], []
for s in L:
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(s["arm"])
    for side in ("left", "right"):
        A.append(e[side][:3]); B.append(s["end_pose"][f"{side}_arm"]["position"])
        QA.append(e[side][3:]); QB.append(s["end_pose"][f"{side}_arm"]["orientation"])
A, B = np.array(A), np.array(B)
ca, cb = A.mean(0), B.mean(0)
U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
Rm = Vt.T @ D @ U.T
t = cb - Rm @ ca
res = np.linalg.norm((A @ Rm.T + t) - B, axis=1)
print("位置拟合残差 mm：", np.round(res * 1000, 2).tolist())
# 姿态：fk 四元数顺序试 xyzw / wxyz
for order in ("xyzw", "wxyz"):
    errs = []
    for qa, qb in zip(QA, QB):
        qa = np.array(qa) if order == "xyzw" else np.roll(qa, -1)
        errs.append(np.degrees((R.from_matrix(Rm) * R.from_quat(qa) * R.from_quat(qb).inv()).magnitude()))
    print("姿态残差°", order, np.round(errs, 2).tolist())
T = np.eye(4); T[:3, :3] = Rm; T[:3, 3] = t
json.dump(T.tolist(), open("/tmp/arm_base_T.json", "w"))
seed = np.array(L[1]["arm"], dtype=float)       # 抓起后的姿态当初值（运行时的初值也是当前关节角）
cur_l = L[1]["end_pose"]["left_arm"]

def reach(goal, quat, start, steps=0.05):
    """像运行时一样从 start 每次走 ≤5 cm、以上一步解为初值；返回到达的最远点和是否到达。"""
    q = seed.copy(); p = np.array(start, float)
    lp = [cur_l["position"] + cur_l["orientation"]]
    while True:
        d = goal - p; n = np.linalg.norm(d)
        nxt = goal if n <= steps else p + d / n * steps
        try:
            with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                out = eef_poses_to_joints(sv, lp, [list(nxt) + list(quat)], q, "base_link", T)
            q = np.array(out[-1], float)
            p = nxt
        except IKConvergenceError:
            return p, False
        except Exception as ex:
            return p, f"err {type(ex).__name__}: {ex}"[:80]
        if n <= steps:
            return p, True

TOP = R.from_quat([0, 1, 0, 0])                                 # 实测顶抓时末端姿态（xyzw）
SIDE = R.from_euler("y", 90, degrees=True) * R.from_euler("z", 90, degrees=True)   # 手指水平朝前，两指水平合拢
start = np.array(L[1]["end_pose"]["right_arm"]["position"])

def reach2(y, z, rot):
    """先在近处（x=0.45）到达 (y, z) 并换好姿态，再沿 x 往前伸。"""
    global seed
    p0, ok = reach(np.array([0.45, y, z]), rot.as_quat(), start)
    if ok is not True:
        return f"近处到不了({p0[0]:.2f},{p0[1]:.2f},{p0[2]:.2f})"
    # 从近处那一点继续：重放一遍得到那里的关节角当初值
    q_save = seed.copy()
    p, ok = reach_from(np.array([0.45, y, z]), np.array([0.95, y, z]), rot.as_quat(), start)
    return f"{p[0]:.2f}" + ("+" if ok is True else "")

def reach_from(mid, goal, quat, start, steps=0.05):
    q = seed.copy(); p = np.array(start, float)
    lp = [cur_l["position"] + cur_l["orientation"]]
    for target in (mid, goal):
        while True:
            d = target - p; n = np.linalg.norm(d)
            nxt = target if n <= steps else p + d / n * steps
            try:
                with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
                    out = eef_poses_to_joints(sv, lp, [list(nxt) + list(quat)], q, "base_link", T)
                q = np.array(out[-1], float); p = nxt
            except IKConvergenceError:
                return p, False
            if n <= steps:
                break
    return p, True

ZS = (1.00, 1.05, 1.10, 1.15, 1.20)
FWD_V = R.from_euler("y", -90, degrees=True) * TOP          # 顶抓后把手指转成朝前：两指上下合拢
FWD_H = SIDE                                                 # 侧抓：两指水平合拢
FWD_V2 = R.from_euler("x", 90, degrees=True) * FWD_V         # 同一朝前方向，绕手指方向再转 90°（= 两指水平）
print("末端沿 x 往前最远（base_link 系，米）；夹爪中心 = 末端 + 0.148 m（沿手指方向）")
for name, rot in (("朝前·两指上下", FWD_V), ("朝前·两指水平", FWD_H), ("朝前·另一滚转", FWD_V2)):
    print(name, "手指方向", np.round(rot.apply([0, 0, 1.0]), 2).tolist(), "两指方向", np.round(rot.apply([1.0, 0, 0]), 2).tolist())
    for y in (0.10, 0.0, -0.15, -0.35):
        print(f"   y{y:+.2f}  " + "  ".join(f"z{z:.2f}:{reach2(y, z, rot)}" for z in ZS))
