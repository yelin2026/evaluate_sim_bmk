"""移保温壶 L0–L2（目标是身后岛台侧翼）离线可达扫描（只用 CPU）：捏住把手、收手到胸前后转腰 w 度，
手的姿态跟着转（rz(w) · 抓取姿态），看能否从转完的位置移到岛台上方放下点（壶底离台面 3.5 cm）。
扫转腰角度 w 和放下点（岛台侧翼内，相对机器人的 x、y），输出每个布局可行的组合。
  docker exec -u isaac-sim geniesim4 bash -lc "PYTHONPATH=$MSS_CTR/kosmo python3 $MSS_CTR/tools/kosmo/island_place_sweep.py"
"""
import contextlib
import io
import json
import math
import sys

import numpy as np
from scipy.spatial.transform import Rotation as R

sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    sv = HardIKFKSolver(robot_cfg="G2_omnipicker")
from pxr import Usd, UsdGeom
import layouts as LAY   # noqa: E402

urdf = str(sv.urdf_path)
wc = WaistChain(_parse_chain(urdf)); names = wc.actuated_joint_names
E2C = WaistChain(_parse_chain(urdf, "arm_r_end_link", "gripper_r_center_link")).transform({})
BODY = [-0.83423, 1.2172, -0.18151424220741028, 0.0, 0.0]
INIT = [0.739033, -0.717023, -1.524419, -1.537612, 0.27811, -0.925845, -0.839257,
        -0.739033, -0.717023, 1.524419, -1.537612, -0.27811, -0.925845, 0.839257]
ISLAND_Z = 1.092


def frame(z, x):
    z = np.asarray(z, float); z /= np.linalg.norm(z); x = np.asarray(x, float); x = x - (x @ z) * z; x /= np.linalg.norm(x)
    return R.from_matrix(np.column_stack([x, np.cross(z, x), z]))


def solve(Tab, c, Rc, seed):
    Tc = np.eye(4); Tc[:3, :3] = Rc.as_matrix(); Tc[:3, 3] = c
    Te = np.linalg.inv(Tab) @ (Tc @ np.linalg.inv(E2C))
    with contextlib.redirect_stdout(io.StringIO()):
        e = sv.compute_eef(seed)
    q = e["left"][3:]
    left = np.r_[e["left"][:3], R.from_quat([q[1], q[2], q[3], q[0]]).as_euler("xyz")]
    row = np.r_[left, Te[:3, 3], R.from_matrix(Te[:3, :3]).as_euler("xyz"), 0, 0]
    with contextlib.redirect_stdout(io.StringIO()):
        return list(sv.eef_actions_to_joint([row], seed, [])[0][:14])


def march(Tab, p0, p1, Rc, seed, step=0.02):
    q = seed; n = max(1, int(np.ceil(np.linalg.norm(p1 - p0) / step)))
    for k in range(1, n + 1):
        q = solve(Tab, p0 + (p1 - p0) * k / n, Rc, q)
    return q


def rz(deg):
    return R.from_euler("z", deg, degrees=True)


man = {m["task"]: m for m in json.load(open(sys.argv[1]))}
CASES = [(i, None, 0.0) for i in (0, 1, 2)]
if len(sys.argv) > 2 and sys.argv[2] == "l2":       # L2 备选：壶朝向 × 站位沿过道偏移
    CASES = [(2, y, o) for y in (-27.7, 0.0, 15.6) for o in (0.0, -0.10, -0.20)]
for i, yaw_set, ry_off in CASES:
    m = man[f"g2op_manip_kosmo_move_thermos_l{i}"]
    lay = LAY.MOVE_THERMOS[i]; k = lay["thermos"]
    st = Usd.Stage.Open(f"/geniesim_assets/background/kosmo_appliances/genie_g2/move_thermos_l{i}.usda")
    T = np.array(UsdGeom.Xformable(st.GetPrimAtPath(f"/World/Objects/{k}")).ComputeLocalToWorldTransform(0))
    kyaw = math.degrees(math.atan2(T[0, 1], T[0, 0])) if yaw_set is None else yaw_set; body = T[3, :2]
    off = rz(kyaw - 15.6).apply([-0.052, -0.037, 0.0])
    d = np.r_[-off[:2], 0.0]; d /= np.linalg.norm(d)
    Rg = frame(d, np.cross([0, 0, 1.0], d))
    rb = np.array([m["robot"][0], m["robot"][1] + ry_off, 0.0])
    hb = np.array([body[0] + off[0], body[1] + off[1], 0.99]) - rb
    try:                                                    # 先看捏把手够不够得着
        march(wc.transform(dict(zip(names, BODY))), hb - 0.12 * d, hb, Rg, solve(wc.transform(dict(zip(names, BODY))), hb - 0.12 * d, Rg, INIT))
    except IKConvergenceError:
        print(f"L{i} 壶 yaw {kyaw:.1f} 站位偏移 {ry_off:+.2f}：捏把手不可达", flush=True); continue
    tuck = np.array([0.50, -0.08, 1.30])                   # base 系（与 ref_server 的 --tuck-r / --tuck-z 一致）
    up = 0.99 - 0.835
    ok = []
    for w in (150, 160, 170):
        Tab = wc.transform(dict(zip(names, BODY[:4] + [math.radians(w)])))
        Tab0 = wc.transform(dict(zip(names, BODY)))
        try:
            q = solve(Tab0, tuck, Rg, INIT)                # 转腰前收手
        except IKConvergenceError:
            print(f"L{i} 收手不可达"); break
        Rp = rz(w) * Rg
        o2 = rz(w).apply(off)
        # 转完腰：关节不动，手在 base 系的新位置 = 腰链变换后的位置；从这里出发
        start = (Tab @ np.linalg.inv(Tab0) @ np.r_[tuck, 1.0])[:3]
        for dx in (-0.50, -0.60, -0.70):
            for dy in (-0.20, -0.10, 0.0, 0.10, 0.20):
                gx, gy = rb[0] + dx, rb[1] + dy
                if not (-6.10 < gx < -4.70 and -3.65 < gy < -2.12):      # 岛台侧翼内、离边 5 cm
                    continue
                above = np.array([gx, gy, ISLAND_Z + 0.035 + up]) + o2 - rb
                try:
                    q2 = march(Tab, start, above, Rp, solve(Tab, start, Rp, q))
                    march(Tab, above, above - [0, 0, 0.03], Rp, q2)
                    ok.append((w, dx, dy))
                except IKConvergenceError:
                    pass
    print(f"L{i} 壶 yaw {kyaw:.1f} 站位偏移 {ry_off:+.2f}  可行（转腰°, 放点相对底座 dx, dy）：{ok or '无'}", flush=True)
