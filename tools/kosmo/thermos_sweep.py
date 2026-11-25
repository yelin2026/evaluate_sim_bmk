"""移保温壶 L3/L4（目标在同一张水吧台右侧）离线可达扫描（只用 CPU）：站位沿过道偏移 × 目标距离。
右手从侧面捏把手 → 抬 8 cm → 平移到目标区中心上方，全程逆解收敛才算可达（与 reach_layouts.py 同一套逆解和把手几何）。
  docker exec -u isaac-sim geniesim4 bash -lc "PYTHONPATH=$MSS_CTR/kosmo python3 $MSS_CTR/tools/kosmo/thermos_sweep.py"
"""
import contextlib
import io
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
Tab = wc.transform(dict(zip(names, BODY)))
AISLE_X, WALL_Z = -4.25, 0.836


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


def rotz(v, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg)); return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])


st = Usd.Stage.Open("/geniesim_assets/background/kosmo_appliances/scene.usda")
for i, sgn, kyaw_set in [(3, -1, y) for y in (50.0, 40.0, 30.0)]:
    lay = LAY.MOVE_THERMOS[i]; k = lay["thermos"]
    T = np.array(UsdGeom.Xformable(st.GetPrimAtPath(f"/World/Objects/{k}")).ComputeLocalToWorldTransform(0))
    kyaw = kyaw_set
    kx, ky = lay["thermos_xy"]
    off = rotz(np.array([-0.052, -0.037, 0]), kyaw - 15.6)
    h = np.array([kx + off[0], ky + off[1], 0.99])
    dvec = -off / np.linalg.norm(off[:2])
    for ry_off in (-0.10, -0.20, -0.30):
        rb = np.array([AISLE_X, ky + ry_off, 0.0])
        hb = h - rb; Rg = frame(dvec, np.cross([0, 0, 1.0], dvec))
        try:
            q = march(hb - 0.12 * dvec, hb, Rg, solve(hb - 0.12 * dvec, Rg, INIT))
            q = march(hb, hb + [0, 0, 0.08], Rg, q)
        except IKConvergenceError:
            print(f"L{i} 站位偏移 {ry_off:+.2f}：捏把手不可达", flush=True)
            continue
        ok = []
        for D in (0.45, 0.50, 0.55, 0.60, 0.65, 0.70):
            above = np.array([-3.675 + off[0], ky + sgn * D + off[1], WALL_Z + 0.155 + 0.05]) - rb
            try:
                march(hb + [0, 0, 0.08], above, Rg, q); ok.append(D)
            except IKConvergenceError:
                pass
        print(f"L{i} 壶 yaw {kyaw:.0f} 目标在{'左' if sgn > 0 else '右'} 站位偏移 {ry_off:+.2f}：捏把手可达，目标距离可达 {ok or '无'}", flush=True)
