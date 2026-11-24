"""Task 3 showcase: G1 pushes the shopping cart to the bar counter, then puts grape juice,
orange juice and cola into the cart one by one (scripted motion, PhysX running).

    /isaac-sim/python.sh render_task3.py <cart_drinks_to_cart.usda> <out_dir> --mode check|video

How the motion is made (honest summary, also printed into the video captions):
  * pelvis is a fixed-base root; walking = pelvis pose moved along the path + leg joint gait
    animation (no balance controller), cart moved with the robot while pushed;
  * right arm: analytic FK built from the USD joint frames + damped-least-squares IK, per frame;
  * Dex3 fingers driven closed/open; while "held" the drink follows the palm (attached),
    on release it is dynamic again and PhysX drops it into the cart.
"""
import argparse
import math
import os

ap = argparse.ArgumentParser()
ap.add_argument("task_usda")
ap.add_argument("out_dir")
ap.add_argument("--mode", default="check")
ap.add_argument("--w", type=int, default=960)
ap.add_argument("--h", type=int, default=540)
args = ap.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True, "renderer": "RayTracedLighting", "width": args.w, "height": args.h})

import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdPhysics  # noqa: E402
from scipy.spatial.transform import Rotation as Rot  # noqa: E402

from isaacsim.core.api import SimulationContext  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleRigidPrim, SingleXFormPrim  # noqa: E402

os.makedirs(args.out_dir, exist_ok=True)
omni.usd.get_context().open_stage(args.task_usda)
for _ in range(30):
    app.update()
stage = omni.usd.get_context().get_stage()
RB = "/World/Robot"
import json  # noqa: E402
import sys  # noqa: E402
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from layouts import CART_DRINKS  # noqa: E402
LAYOUT = json.loads(stage.GetRootLayer().customLayerData.get("layout_json", "{}")) or CART_DRINKS[0]
DRINK_ORDER = [d[0] for d in LAYOUT["drinks"]]
FACE_YAW, WALK_YAW = float(LAYOUT["face_yaw"]), float(LAYOUT["walk_yaw"])
PLAN_PATH = os.path.splitext(args.task_usda)[0] + "_plan.json"


def in_face_frame(origin, dx, dy, z):
    a = math.radians(FACE_YAW)
    return (origin[0] + dx * math.cos(a) - dy * math.sin(a), origin[1] + dx * math.sin(a) + dy * math.cos(a), z)
PELVIS_Z = 0.793

# ------------------------------------------------------------------ FK / IK from the USD joints
CHAIN = ["waist_yaw_joint", "waist_roll_joint", "waist_pitch_joint",
         "right_shoulder_pitch_joint", "right_shoulder_roll_joint", "right_shoulder_yaw_joint",
         "right_elbow_joint", "right_wrist_roll_joint", "right_wrist_pitch_joint", "right_wrist_yaw_joint"]
ARM = CHAIN[3:]
AXIS = {"X": np.array([1.0, 0, 0]), "Y": np.array([0, 1.0, 0]), "Z": np.array([0, 0, 1.0])}


def quat_to_m(q):  # Gf.Quatf -> 3x3
    im = q.GetImaginary()
    return Rot.from_quat([im[0], im[1], im[2], q.GetReal()]).as_matrix()


JP = {}
for jn in CHAIN:
    j = UsdPhysics.RevoluteJoint(stage.GetPrimAtPath(f"{RB}/joints/{jn}"))
    T = np.eye(4)
    T[:3, :3] = quat_to_m(j.GetLocalRot0Attr().Get())
    T[:3, 3] = np.array(j.GetLocalPos0Attr().Get(), dtype=float)
    JP[jn] = dict(T0=T, axis=AXIS[j.GetAxisAttr().Get()],
                  lo=math.radians(j.GetLowerLimitAttr().Get()), hi=math.radians(j.GetUpperLimitAttr().Get()))
PALM = np.eye(4)
PALM[:3, 3] = [0.0415, -0.003, 0.0]


def fk(q):  # q: dict joint->rad; returns palm 4x4 in pelvis frame
    T = np.eye(4)
    for jn in CHAIN:
        R = np.eye(4)
        R[:3, :3] = Rot.from_rotvec(JP[jn]["axis"] * q.get(jn, 0.0)).as_matrix()
        T = T @ JP[jn]["T0"] @ R
    return T @ PALM


def ik(T_target, q0, iters=60, w_rot=0.35, lam=0.03):
    q = dict(q0)
    for _ in range(iters):
        T = fk(q)
        ep = T_target[:3, 3] - T[:3, 3]
        er = Rot.from_matrix(T_target[:3, :3] @ T[:3, :3].T).as_rotvec() * w_rot
        e = np.r_[ep, er]
        if np.linalg.norm(ep) < 1e-4 and np.linalg.norm(er) < 1e-3:
            break
        J = np.zeros((6, len(ARM)))
        for k, jn in enumerate(ARM):
            dq = dict(q)
            dq[jn] += 1e-4
            T2 = fk(dq)
            J[:3, k] = (T2[:3, 3] - T[:3, 3]) / 1e-4
            J[3:, k] = Rot.from_matrix(T2[:3, :3] @ T[:3, :3].T).as_rotvec() / 1e-4 * w_rot
        dqv = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        for k, jn in enumerate(ARM):
            q[jn] = float(np.clip(q[jn] + dqv[k], JP[jn]["lo"], JP[jn]["hi"]))
    return q, np.linalg.norm(T_target[:3, 3] - fk(q)[:3, 3])


def pose_m(xyz, yaw_deg=0.0, R=None):
    T = np.eye(4)
    T[:3, :3] = R if R is not None else Rot.from_euler("z", yaw_deg, degrees=True).as_matrix()
    T[:3, 3] = xyz
    return T


# ------------------------------------------------------------------ cameras
def set_look(path, eye, target):
    xf = UsdGeom.Xformable(stage.GetPrimAtPath(path))
    m = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse()
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(m)


def look_at_cam(path, eye, target, focal=18.0):
    cam = UsdGeom.Camera.Define(stage, path)
    cam.CreateFocalLengthAttr(focal)
    cam.CreateHorizontalApertureAttr(20.955)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.02, 200))
    set_look(path, eye, target)
    return path


CAMS = {
    # behind the final stance, to the robot's right (cart side): sees aisle, cart and counter
    "third": look_at_cam("/World/ShowCams/third", in_face_frame(LAYOUT["final"], -1.5, -1.11, 1.95),
                         in_face_frame(LAYOUT["final"], 0.1, 0.29, 0.85 + (LAYOUT["drinks"][0][3] - 0.92)), focal=16.0),
    "head": f"{RB}/d435_link/head_cam",
}
if args.mode == "check":
    CAMS["near"] = look_at_cam("/World/ShowCams/near", (-4.75, 0.35, 1.45), (-3.75, -0.55, 0.85))
    CAMS["cartcam"] = look_at_cam("/World/ShowCams/cartcam", (-5.4, 0.9, 1.6), (-4.15, 0.6, 0.6))
annots = {}
for name, path in CAMS.items():
    rp = rep.create.render_product(path, (args.w, args.h))
    an = rep.AnnotatorRegistry.get_annotator("rgb")
    an.attach([rp])
    annots[name] = an

# ------------------------------------------------------------------ sim
sim = SimulationContext(physics_dt=1 / 120, rendering_dt=1 / 30, stage_units_in_meters=1.0)
sim.initialize_physics()
sim.play()
robot = SingleArticulation(RB)
robot.initialize()
DOF = list(robot.dof_names)
IDX = {n: i for i, n in enumerate(DOF)}
init_deg = stage.GetRootLayer().customLayerData.get("init_joint_positions_deg", {})
Q = np.zeros(len(DOF))
for n, v in init_deg.items():
    Q[IDX[n]] = math.radians(v)
Q_READY = Q.copy()

drinks = {n: SingleRigidPrim(f"/World/Objects/{n}/entity") for n in ("GrapeJuice", "OrangeJuice", "Cola")}
cart = SingleRigidPrim("/World/Objects/ShoppingCart/entity")
for p in list(drinks.values()) + [cart]:
    p.initialize()
palm_prim = SingleXFormPrim(f"{RB}/right_hand_palm_link")
# each asset's rigid "entity" carries its own local rotation (y-up -> z-up); keep it when we pose things
REL = {}
for n in ("GrapeJuice", "OrangeJuice", "Cola", "ShoppingCart"):
    Tw = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/Objects/{n}")).ComputeLocalToWorldTransform(0)).T
    Te = np.array(UsdGeom.Xformable(stage.GetPrimAtPath(f"/World/Objects/{n}/entity")).ComputeLocalToWorldTransform(0)).T
    REL[n] = np.linalg.inv(Tw) @ Te

FINGERS_CLOSED = {"right_hand_index_0_joint": 0.9, "right_hand_index_1_joint": 0.9,
                  "right_hand_middle_0_joint": 0.9, "right_hand_middle_1_joint": 0.9,
                  "right_hand_thumb_0_joint": 0.0, "right_hand_thumb_1_joint": -0.5, "right_hand_thumb_2_joint": -0.9}

state = dict(base=np.array(LAYOUT["start"], dtype=float), yaw=WALK_YAW, cart_follow=True, held=None, rel=None, frame=0,
             palm_off=np.zeros(3))
CART_AHEAD = 0.66  # cart centre ahead of pelvis while pushing


def base_T():
    return pose_m([state["base"][0], state["base"][1], PELVIS_Z], state["yaw"])


def apply_robot():
    yaw = math.radians(state["yaw"])
    robot.set_world_pose(position=np.array([state["base"][0], state["base"][1], PELVIS_Z]),
                         orientation=np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]))
    robot.set_joint_positions(Q)
    robot.set_joint_velocities(np.zeros(len(DOF)))
    from isaacsim.core.utils.types import ArticulationAction
    robot.apply_action(ArticulationAction(joint_positions=Q))


def cart_pose_world():
    yaw = math.radians(state["yaw"])
    c = state["base"] + CART_AHEAD * np.array([math.cos(yaw), math.sin(yaw)])
    return np.array([c[0], c[1], 0.4135]), yaw


def set_rigid(prim, T):
    q = Rot.from_matrix(T[:3, :3]).as_quat()  # x y z w
    prim.set_world_pose(position=T[:3, 3], orientation=np.array([q[3], q[0], q[1], q[2]]))
    prim.set_linear_velocity(np.zeros(3))
    prim.set_angular_velocity(np.zeros(3))


def palm_world():
    p, q = palm_prim.get_world_pose()
    T = np.eye(4)
    T[:3, :3] = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
    T[:3, 3] = p
    return T


def rigid_world(prim):
    p, q = prim.get_world_pose()
    T = np.eye(4)
    T[:3, :3] = Rot.from_quat([q[1], q[2], q[3], q[0]]).as_matrix()
    T[:3, 3] = p
    return T


def substep_hooks():
    if state["cart_follow"]:
        c, yaw = cart_pose_world()
        set_rigid(cart, pose_m(c, math.degrees(yaw) + 180.0) @ REL["ShoppingCart"])  # handle towards the robot
    if state["held"] is not None:
        set_rigid(drinks[state["held"]], palm_world() @ state["rel"])


def grab_frame(save=True):
    if args.mode == "dry":
        return
    sim.render()  # refresh cameras without stepping physics (orchestrator.step advanced physics an extra rendering_dt; found by BMK6)
    if save:
        for name, an in annots.items():
            img = an.get_data()
            if img is None or img.size == 0:
                continue
            d = os.path.join(args.out_dir, name)
            os.makedirs(d, exist_ok=True)
            Image.fromarray(np.asarray(img)[..., :3]).save(os.path.join(d, f"{state['frame']:05d}.png"))
        state["frame"] += 1


PHASE = {"name": "init", "ref": None}


def set_phase(name):
    PHASE["name"] = name
    PHASE["ref"] = {n: p.get_world_pose()[0].copy() for n, p in drinks.items()}


def check_disturb():
    if PHASE["ref"] is None:
        return
    for n, p in drinks.items():
        if n == state["held"] or n in state.get("done", ()):
            continue
        d = np.linalg.norm(p.get_world_pose()[0] - PHASE["ref"][n])
        if d > 0.01:
            print(f"   !! {n} disturbed by {d:.3f} m during phase {PHASE['name']}", flush=True)
            PHASE["ref"][n] = p.get_world_pose()[0].copy()


def frames(n, fn=None, save=True):
    check_disturb()
    for k in range(n):
        state["last_q"] = None
        if fn:
            fn(k / max(1, n - 1), k)
        apply_robot()
        for _ in range(4):
            substep_hooks()
            sim.step(render=False)
        grab_frame(save)


def smooth(t):
    return t * t * (3 - 2 * t)


def gait(phase, amp=1.0):
    """leg joint angles for a walking-in-place cycle, phase in radians"""
    for side, ph in (("left", phase), ("right", phase + math.pi)):
        s = math.sin(ph)
        Q[IDX[f"{side}_hip_pitch_joint"]] = -0.28 * s * amp - 0.05
        Q[IDX[f"{side}_knee_joint"]] = (0.10 + 0.55 * max(0.0, s)) * amp
        Q[IDX[f"{side}_ankle_pitch_joint"]] = (-0.05 - 0.30 * max(0.0, s)) * amp + 0.28 * s * amp * 0.3


def legs_stand():
    for side in ("left", "right"):
        for j in ("hip_pitch", "knee", "ankle_pitch"):
            Q[IDX[f"{side}_{j}_joint"]] = 0.0


def set_q(qd):
    for n, v in qd.items():
        Q[IDX[n]] = v


def q_now():
    return {n: float(Q[IDX[n]]) for n in CHAIN}


def log(tag):
    msg = f"[{tag}] base {np.round(state['base'], 3)} yaw {state['yaw']:.1f}"
    for n, p in drinks.items():
        msg += f" {n} {np.round(p.get_world_pose()[0], 3)}"
    msg += f" cart {np.round(cart.get_world_pose()[0], 3)}"
    print(msg, flush=True)


# ------------------------------------------------------------------ choreography
import sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from g1_kin import TUCK  # noqa: E402
R_GRASP = np.eye(3)   # palm frame in pelvis frame for a side grasp: fingers +X (forward), palm normal +Y, Z up
G_NOM = np.array([0.075, 0.045, 0.0])  # drink centre in palm frame when grasped
FINAL_BASE = np.array(LAYOUT["final"], dtype=float)
SLOTS = [np.array([-4.12, -0.84]), np.array([-4.22, -0.92]), np.array([-4.12, -1.00])]
apply_robot()
for _ in range(30):
    substep_hooks()
    sim.step(render=False)
for _ in range(20):
    grab_frame(False)
log("start")

if args.mode == "check":
    grab_frame(True)  # frame 0: start layout
    state["cart_follow"] = False
    state["base"], state["yaw"] = FINAL_BASE.copy(), 0.0
    W2P = np.linalg.inv(base_T())
    c = rigid_world(drinks["GrapeJuice"])[:3, 3]
    Tt = W2P @ pose_m(c) @ np.linalg.inv(pose_m(G_NOM))
    Tt[:3, :3] = R_GRASP
    qs, err = ik(Tt, q_now())
    print("ik err", err, {k: round(math.degrees(v), 1) for k, v in qs.items()}, flush=True)
    set_q(qs)
    set_q(FINGERS_CLOSED)
    frames(20, save=False)
    Tp_sim = W2P @ palm_world()
    print("fk vs sim palm pos err", np.linalg.norm(Tp_sim[:3, 3] - fk(qs)[:3, 3]),
          "rot err deg", math.degrees(np.linalg.norm(Rot.from_matrix(Tp_sim[:3, :3] @ fk(qs)[:3, :3].T).as_rotvec())), flush=True)
    grab_frame(True)  # frame 1: grasp pose
    log("check")
else:
    # 0) idle with hands on the cart
    frames(45)
    # 1) push the cart along the aisle
    start = state["base"].copy()
    goal = np.array(LAYOUT["goal"], dtype=float)
    n = 165

    def walk(t, k):
        state["base"] = start + (goal - start) * smooth(t)
        gait(k * 2 * math.pi / 22, amp=min(1.0, 4 * t, 4 * (1 - t)))
    frames(n, walk)
    legs_stand()
    log("pushed")
    frames(15)
    # 2) let go of the cart (parked: held still / kinematic), tuck both arms, turn to the counter and step in
    state["cart_follow"] = False
    stage.GetPrimAtPath("/World/Objects/ShoppingCart/entity").CreateAttribute(
        "physics:kinematicEnabled", Sdf.ValueTypeNames.Bool).Set(True)
    TUCK_BOTH = {f"{s}_{j}_joint": v for s, sg in (("left", 1), ("right", -1)) for j, v in
            (("shoulder_pitch", 0.15), ("shoulder_roll", 0.12 * sg), ("shoulder_yaw", 0.0), ("elbow", 1.45),
             ("wrist_roll", 0.0), ("wrist_pitch", 0.0), ("wrist_yaw", 0.0))}
    READY = {n: float(Q_READY[IDX[n]]) for n in TUCK_BOTH}

    def arms_to(a, b, n):
        def f(t, k):
            s_ = smooth(t)
            set_q({j: a[j] + (b[j] - a[j]) * s_ for j in a})
        frames(n, f)
    arms_to(READY, TUCK_BOTH, 25)
    b0 = state["base"].copy()

    PLAN = json.load(open(PLAN_PATH))
    HIGH = bool(PLAN.get("high_counter"))
    # high counter (island, 1.09 m): the tucked hands would be inside the counter at the final stance,
    # so turn 0.18 m further back, raise the hands above the counter, then step in
    fyr = math.radians(FACE_YAW)
    TURN_END = FINAL_BASE - (0.18 * np.array([math.cos(fyr), math.sin(fyr)]) if HIGH else 0.0)

    def turn(t, k):
        state["yaw"] = WALK_YAW + (FACE_YAW - WALK_YAW) * smooth(t)
        state["base"] = b0 + (TURN_END - b0) * smooth(t)
        gait(k * 2 * math.pi / 22, amp=min(1.0, 4 * t, 4 * (1 - t)) * 0.7)
    frames(75, turn)
    legs_stand()
    frames(10)
    log("at_counter")
    import json
    assert np.allclose(PLAN["base"], FINAL_BASE), "plan was made for another robot base"
    def joint_move(qa, qb, n, fingers=None, tag=""):
        """smooth joint-space interpolation between two keyframes (arm + waist yaw)"""
        keys = [k for k in qb if k in IDX and k != "waist_roll_joint" and k != "waist_pitch_joint"]

        def f(t, k):
            s_ = smooth(t)
            set_q({j: qa.get(j, float(Q[IDX[j]])) + (qb[j] - qa.get(j, float(Q[IDX[j]]))) * s_ for j in keys})
            if fingers is not None:
                for jn, v in FINGERS_CLOSED.items():
                    Q[IDX[jn]] = v * (s_ if fingers == "close" else 1 - s_)
        set_phase(f"{state.get('cur', '')}:{tag}")
        frames(n, f)
        check_disturb()

    from scipy.spatial.transform import Slerp

    def cart_move(qa, qb, n, tag=""):
        """straight-line palm motion between two keyframes (IK every frame, waist held at qb's value):
        joint-space interpolation curved the approach enough to hit the can on the high island counter"""
        Ta, Tb = fk(qa), fk(qb)
        rots = Slerp([0, 1], Rot.from_matrix(np.stack([Ta[:3, :3], Tb[:3, :3]])))
        cur = dict(qa)
        cur["waist_yaw_joint"] = qb.get("waist_yaw_joint", 0.0)

        def f(t, k):
            s_ = smooth(t)
            p = Ta[:3, 3] + (Tb[:3, 3] - Ta[:3, 3]) * s_
            q, res = ik(pose_m(p, R=rots([s_]).as_matrix()[0]), cur, iters=30)
            cur.update(q)
            set_q({j: v for j, v in q.items() if j in IDX})
            state["res"] = res
        set_phase(f"{state.get('cur', '')}:{tag}")
        frames(n, f)
        check_disturb()

    HOME = dict(TUCK)
    HOME.update({"waist_yaw_joint": 0.0})
    if HIGH:
        b1 = state["base"].copy()
        joint_move(HOME, PLAN["home_up"], 30, tag="raise_above_counter")

        def step_in(t, k):
            state["base"] = b1 + (FINAL_BASE - b1) * smooth(t)
            gait(k * 2 * math.pi / 22, amp=min(1.0, 4 * t, 4 * (1 - t)) * 0.5)
        frames(30, step_in)
        legs_stand()
        frames(5)
        HOME = dict(PLAN["home_up"])

    cart0 = cart.get_world_pose()[0].copy()
    prev = {j: HOME[j] for j in HOME}
    for name in DRINK_ORDER:
        kf = PLAN["drinks"][name]
        state["cur"] = name
        joint_move(prev, PLAN["home_up"], 25, tag="raise")
        joint_move(PLAN["home_up"], kf["pre_high"], 30, tag="to_pre_high")
        joint_move(kf["pre_high"], kf["pre"], 20, tag="descend_pre")
        cart_move(kf["pre"], kf["grasp"], 25, tag="approach")
        joint_move(kf["grasp"], kf["grasp"], 18, fingers="close", tag="close")
        state["rel"] = np.linalg.inv(palm_world()) @ rigid_world(drinks[name])
        state["held"] = name
        print(f"   grasped {name}: drink centre in palm frame {np.round(state['rel'][:3, 3], 3)} (planned {PLAN['g_nom']})", flush=True)
        joint_move(kf["grasp"], kf["lift"], 30, tag="lift")
        joint_move(kf["lift"], kf["above"], 45, tag="carry")
        joint_move(kf["above"], kf["place"], 20, tag="lower")
        log(f"over_cart_{name}")
        # open the fingers while the drink is still attached (it sits ~2 cm inside the fingers' collision
        # after the grasp; detaching first made PhysX de-penetrate and fling it), then let it drop
        joint_move(kf["place"], kf["place"], 18, fingers="open", tag="open_fingers")
        state["held"] = None
        frames(6)
        frames(20)
        joint_move(kf["place"], kf["above"], 20, tag="retreat")
        joint_move(kf["above"], PLAN["home_up"], 35, tag="back_up")
        joint_move(PLAN["home_up"], HOME, 25, tag="home")
        prev = HOME
        state.setdefault("done", []).append(name)
        log(f"placed_{name}")
    print(f"   cart moved {np.linalg.norm(cart.get_world_pose()[0] - cart0):.3f} m during picking", flush=True)
    frames(60)
    log("end")

for name in CAMS:
    d = os.path.join(args.out_dir, name)
    print("frames", name, len(os.listdir(d)) if os.path.isdir(d) else 0, flush=True)
sim.stop()
app.close()
