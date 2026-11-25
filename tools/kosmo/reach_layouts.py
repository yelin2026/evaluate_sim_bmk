"""15 个 G2 布局的离线可达核对（只用 CPU）：genie_sim HardIK + 腰部链，与运行时 EEF_ABS 同一套逆解。
每个关键位姿：从初始姿态到预抓取点、再按 2 cm 一步走到目标（上一步解为初值），两只手各试一次，报告哪只手够得着。
  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/reach_layouts.py /workspace/output/kosmo_g2_manifest.json
"""
import io, contextlib, json, math, sys
import numpy as np
from scipy.spatial.transform import Rotation as R
sys.path.insert(0, "/workspace/source/geniesim_benchmark/src")
with contextlib.redirect_stdout(io.StringIO()):
    from geniesim_benchmark.utils.hard_ik import HardIKFKSolver, IKConvergenceError
    from geniesim_benchmark.utils.waist_kinematics import WaistChain, _parse_chain
    sv = HardIKFKSolver(robot_cfg="G2_omnipicker")
from pxr import Usd, UsdGeom

urdf = str(sv.urdf_path)
wc = WaistChain(_parse_chain(urdf)); names = wc.actuated_joint_names
E2C = {s: WaistChain(_parse_chain(urdf, f"arm_{s[0]}_end_link", f"gripper_{s[0]}_center_link")).transform({}) for s in ("left", "right")}
BODY = [-0.83423, 1.2172, -0.18151424220741028, 0.0, 0.0]
INIT = [0.739033, -0.717023, -1.524419, -1.537612, 0.27811, -0.925845, -0.839257,
        -0.739033, -0.717023, 1.524419, -1.537612, -0.27811, -0.925845, 0.839257]
Tab = wc.transform(dict(zip(names, BODY)))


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
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], p[2]])


def dir_base(robot, v):
    c, s = math.cos(math.radians(robot[2])), math.sin(math.radians(robot[2]))
    return np.array([c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]])


def try_path(path, Rlist):
    """path: 基座系的点列（第 1 个是预抓取点），Rlist: 每段的夹爪姿态；返回哪只手全程可达"""
    ok = []
    for side in ("right", "left"):
        try:
            q = solve(side, path[0], Rlist[0], INIT)
            for a, b, Rc in zip(path[:-1], path[1:], Rlist[1:]):
                q = march(side, a, b, Rc, q)
            ok.append(side)
        except IKConvergenceError:
            pass
    return ok


st = Usd.Stage.Open("/geniesim_assets/background/kosmo_appliances/scene.usda")
def xform_of(p):
    pr = st.GetPrimAtPath(p)
    return np.array(UsdGeom.Xformable(pr).ComputeLocalToWorldTransform(0))
# L0 原位的把手几何（世界系），换算到物体局部系
MW0 = np.array([-3.427, -2.745, 0.968]); MW0_YAW = -90.0
HANDLE0 = np.array([-3.6135, -2.854, 0.985])
def rotz(v, deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg)); return np.array([c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]])
H_LOCAL = rotz(HANDLE0 - MW0, -MW0_YAW)
HINGE_LOCAL = rotz(np.array([-3.604, -2.527, 0.985]) - MW0, -MW0_YAW)

man = json.load(open(sys.argv[1]))
import layouts as LAY   # noqa: E402  (sys.path 由调用方保证：$MSS_CTR/kosmo)
for m in man:
    rb = m["robot"]; t = m["kosmo_task"]; L = m["layout"]; i = int(L[1])
    if t == "open_microwave":
        lay = LAY.OPEN_MICROWAVE[i]
        c = np.array([*lay["microwave"]["xy"], lay["microwave"]["z"]]); yw = lay["microwave"]["yaw"]
        h = c + rotz(H_LOCAL, yw); hinge = c + rotz(HINGE_LOCAL, yw)
        f = np.array([*LAY.mw_front(yw), 0.0])                     # 门朝外
        pts, Rs = [], []
        for th in (0, 0, 30, 60, 85):                               # 第 1 个是预抓取点（退后 12 cm）
            q = R.from_euler("z", -th, degrees=True) if yw == -90.0 else R.from_euler("z", -th, degrees=True)
            r = h - hinge; hp = hinge + rotz(r, -th); fz = rotz(-f, -th)
            pb = to_base(rb, hp); zb = dir_base(rb, fz)
            Rc = frame(zb, np.cross([0, 0, 1.0], zb))
            pts.append(pb - (0.12 * zb if not pts else 0)); Rs.append(Rc)
        grasp_ok = try_path(pts[:2], Rs[:2])
        arc_ok = try_path(pts, Rs)
        print(f"{m['task']:40s} 把手 base{np.round(to_base(rb, h), 2)}  捏把手可达:{grasp_ok or '无'}  拉到 85°:{arc_ok or '无'}")
    elif t == "move_thermos_to_table":
        lay = LAY.MOVE_THERMOS[i]; k = lay["thermos"]
        stw = Usd.Stage.Open(f"/geniesim_assets/background/kosmo_appliances/genie_g2/move_thermos_l{i}.usda")   # G2 外壳可能改了朝向
        T = np.array(UsdGeom.Xformable(stw.GetPrimAtPath(f"/World/Objects/{k}")).ComputeLocalToWorldTransform(0))
        kyaw = math.degrees(math.atan2(T[0, 1], T[0, 0]))
        kxy = lay["thermos_xy"] or LAY.KETTLES[k]
        # 把手相对壶身（L0 前左那只实测：中心偏 (-0.052,-0.037) @ yaw 15.6°，z 0.99）
        off = rotz(np.array([-0.052, -0.037, 0]), kyaw - 15.6)
        h = np.array([kxy[0] + off[0], kxy[1] + off[1], 0.99])
        dvec = -off / np.linalg.norm(off[:2])                       # 手指从把手指向壶身
        hb = to_base(rb, h); zb = dir_base(rb, dvec); Rg = frame(zb, np.cross([0, 0, 1.0], zb))
        grasp_ok = try_path([hb - 0.12 * zb, hb], [Rg, Rg])
        g = m["bindings"]["geo"]; gx, gy = g["goal_xy"]
        if g["goal_table"] == "wall_counter_right":                 # 拿起后平移到右侧台面上方再放下（不转腰）
            above = to_base(rb, [gx + off[0], gy + off[1], g["goal_top_z"] + 0.155 + 0.05])
            place_ok = try_path([hb - 0.12 * zb, hb, hb + [0, 0, 0.08], above], [Rg] * 4)
        else:
            place_ok = "转腰放岛台（L0 仿真里已跑通；此处不重复）"
        print(f"{m['task']:40s} 壶 yaw {kyaw:6.1f}° 把手 base{np.round(hb, 2)} 朝向{np.round(zb[:2], 2)}  捏把手:{grasp_ok or '无'}  放目标:{place_ok or '无'}")
    else:
        lay = LAY.CART_DRINKS[i]
        Rs_ = frame(np.array([1.0, 0, 0]), [0, 1.0, 0])
        # 车筐近端上方的落点（机器人系；购物车按 build_g2_layouts 停在机器人右前方，前 0.18、右 0.81），三个里有一个够得着就算
        drops = [np.array(d) for d in ((0.30, -0.61, 0.96), (0.25, -0.70, 0.98), (0.35, -0.55, 1.00))]
        res = []
        over = {d[0]: d[1:3] for d in m.get("drinks") or []}      # G2 版可能改过瓶位（L3/L4 收拢）
        for n, x, y, z, yw in lay["drinks"]:
            x, y = over.get(n, (x, y))
            gb = to_base(rb, [x, y, z])
            ok = sorted({sd for d in drops for sd in try_path([gb - [0.12, 0, 0], gb, gb + [0, 0, 0.12], d], [Rs_] * 4)})
            res.append(f"{n}:{ok or '无'}")
        print(f"{m['task']:40s} " + "  ".join(res))
