"""BMK-2 reference solution (oracle) for open_microwave: G1 right hand grabs the door bar and pulls the
door open along the hinge arc. Physics-only (no rendering).

    /isaac-sim/python.sh oracle_open_microwave.py <tasks/open_microwave/Lk.usda> --out result.json [--target 90]

Motion (see oracle_sim.py for what is scripted vs physical):
  1. left arm lowered to the side (out of the door's swing), short scripted step from the layout stance to
     the planned stance (the layout stance 0.87 m from the microwave is out of arm reach of the handle);
  2. right hand: tuck -> pre-grasp (8 cm in front of the bar) -> grasp, fingers hook the bar;
  3. AttachGrasp(kind='spherical') at the bar centre (hand may roll about the bar, like a real grip);
  4. palm follows the hinge arc 0 -> target deg (IK keyframes every 3 deg, waist yaw/pitch used);
  5. release; the hand stays put (--retreat: move off the door and tuck); let the door settle 1.5 s.
Success: door_hinge >= 60 deg after settling, no explosive contact (microwave cabinet moved < 5 cm and never
faster than 0.5 m/s; its displacement is reported), door within 12 deg of the commanded arc while pulling (no blocking contact).
"""
import argparse
import json
import math
import os
import sys
import time

ap = argparse.ArgumentParser()
ap.add_argument("task_usda")
ap.add_argument("--out", default="")
ap.add_argument("--target", type=float, default=70.0)
ap.add_argument("--plan", default="", help="plan json cache (written if missing)")
ap.add_argument("--retreat", action="store_true", help="retreat + tuck after releasing (off by default)")
args = ap.parse_args()

import builtins  # noqa: E402

LOG = []  # every oracle print also goes into the result json (stdout is lost on some runners)


def print(*a, **k):  # noqa: A001
    builtins.print(*a, **k)
    LOG.append(" ".join(str(x) for x in a))


from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g1_kin as K  # noqa: E402
import oracle_plan as OP  # noqa: E402
from oracle_sim import LEFT_DOWN, FollowGrasp, Monitor, Rig, T_of  # noqa: E402

t_wall = time.time()
rig = Rig(app, args.task_usda, start=False)  # grasp joint is authored before play
stage = rig.stage
jp = K.load(stage)
g = OP.mw_geometry(stage)
L = g["layout"]
name = os.path.splitext(os.path.basename(args.task_usda))[0]
res = {"task": "open_microwave", "layout": name, "target_deg": args.target, "ok": False}

# ------------------------------------------------------------------ offline plan (stance + arc keyframes)
t0 = time.time()
plan = OP.plan_cached(args.plan, lambda: OP.mw_plan(jp, g, args.target) or OP.mw_plan(jp, g, args.target - 5.0)
                      or {"fail": "no stance reaches the arc"})  # 65 deg fallback (L1: the arm runs out near 70)
res["plan_s"] = round(time.time() - t0, 1)
if "fail" in plan:
    res["fail"] = plan["fail"]
    res["log"] = LOG[-80:]
    print(json.dumps(res), flush=True)
    if args.out:
        json.dump(res, open(args.out, "w"), indent=1)
    app.close()
    sys.exit(0)
plan["base"], plan["Wi"] = np.array(plan["base"]), np.array(plan["Wi"])
res["tilt"] = plan.get("tilt")
res["target_deg"] = plan["arc"][-1][0]
plan["arc"] = [(float(th), q) for th, q in plan["arc"]]
res["stance"] = {"d": plan["d"], "s": plan["s"], "xy": plan["base"][:2].round(3).tolist(), "yaw": plan["yaw"]}
print(f"[plan] stance d={plan['d']:.2f} s={plan['s']:.2f} base {plan['base'][:2].round(3)} yaw {plan['yaw']:.1f}"
      f" arc pts {len(plan['arc'])} max res {plan['max_res']:.4f} ({res['plan_s']} s)", flush=True)

rig.start()

# ------------------------------------------------------------------ sim handles
mw = SingleArticulation("/World/Objects/Microwave/Model/Links/cabinet")
mw.initialize()
DOOR_I = list(mw.dof_names).index("door_hinge")


def door_deg():
    return math.degrees(float(mw.get_joint_positions()[DOOR_I]))


DOOR = "/World/Objects/Microwave/Model/Links/door"
door_prim = SingleXFormPrim(DOOR)
T_door0 = g["door_T"]
handle_local = np.linalg.inv(T_door0) @ np.r_[g["handle"], 1.0]
mon = Monitor(rig, ["/World/Objects/Microwave/Model/Links/cabinet"], speed_warn=0.5)
grasp = FollowGrasp(rig, "/World/Objects/Microwave/Model/Links/cabinet", kind="door",
                    door=dict(dof=DOOR_I, hinge=g["hinge"], e=g["e"], n=g["n"], max_deg=105.0))
rig.finger_scale = 0.0  # fingers stay straight in the door plane (curling pressed them into the door)

# clearance between robot links and the door slab (2D, while the door is inside the link's height range)
LINKS = ["torso_link", "left_elbow_link", "left_wrist_yaw_link", "left_hand_palm_link", "right_elbow_link",
         "pelvis", "left_shoulder_roll_link"]
link_prims = {ln: SingleXFormPrim(f"/World/Robot/{ln}") for ln in LINKS if stage.GetPrimAtPath(f"/World/Robot/{ln}").IsValid()}
clear = {"min": 9.0, "link": None, "deg": None}
lag = {"max": 0.0, "at": None}
cmd = {"deg": None}
z_lo, z_hi = g["handle_z"] - 0.13, g["handle_z"] + 0.11


def track(r):
    th = door_deg()
    Td = T_of(*door_prim.get_world_pose())
    a = Td[:3, 3][:2]
    _, e_t, _ = OP.mw_handle_at(g, th)
    b = a + 0.345 * e_t[:2]
    for ln, p in link_prims.items():
        x = p.get_world_pose()[0]
        if not (z_lo - 0.05 < x[2] < z_hi + 0.05):
            continue
        t = np.clip((x[:2] - a) @ (b - a) / ((b - a) @ (b - a)), 0, 1)
        dd = float(np.linalg.norm(x[:2] - (a + t * (b - a))))
        if dd < clear["min"]:
            clear.update(min=dd, link=ln, deg=round(th, 1))
    if cmd["deg"] is not None and grasp.holding:
        lg = abs(th - cmd["deg"])
        if lg > lag["max"]:
            lag.update(max=lg, at=round(cmd["deg"], 1))


rig.frame_hooks.append(track)
dlog = {"last": None, "phase": None}


def door_log(r):
    d = door_deg()
    if dlog["last"] is None or abs(d - dlog["last"]) > 3.0 or r.phase != dlog["phase"]:
        if r.phase != dlog["phase"] or not grasp.holding:
            print(f"   [door] phase {r.phase:12s} {d:6.1f} deg", flush=True)
        dlog.update(last=d, phase=r.phase)


rig.frame_hooks.append(door_log)
HAND = ["right_hand_palm_link", "right_hand_index_1_link", "right_hand_middle_1_link", "right_hand_thumb_2_link",
        "right_wrist_yaw_link"]
hand_prims = {ln: SingleXFormPrim(f"/World/Robot/{ln}") for ln in HAND}
hlog = {"phase": None}


def hand_dump(tag):
    """hand links in the (current) door frame: out = along the door normal from the door front plane,
    lat = from the hinge axis towards the free edge (door 0..0.345, bar at ~0.327), z rel. to the bar centre"""
    th = door_deg()
    _, e_t, n_t = OP.mw_handle_at(g, th)
    msg = f"   [hand] {tag:10s} door {th:5.1f}:"
    for ln, p in hand_prims.items():
        x = p.get_world_pose()[0] - g["hinge"]
        msg += f" {ln.replace('right_', '').replace('_link', '')} out {x @ n_t:+.3f} lat {x @ e_t:+.3f} z {x[2] + g['hinge'][2] - g['handle_z']:+.3f};"
    print(msg, flush=True)


def hand_log(r):
    if r.phase != hlog["phase"]:
        hand_dump(f"start:{r.phase}")
        hlog["phase"] = r.phase


rig.frame_hooks.append(hand_log)

# ------------------------------------------------------------------ choreography
rig.set_base(L["robot_xy"], L["robot_yaw_deg"])
rig.phase = "settle"
rig.frames(30)
th_start = door_deg()
rig.phase = "left_arm_down"
rig.move_q(LEFT_DOWN, 25)
rig.phase = "step_in"
rig.step_to(plan["base"][:2])
rig.turn_to(plan["yaw"])
rig.phase = "reach_far"
rig.move_q(plan["q_far"], 40)            # hand 25 cm in front of the bar
rig.phase = "approach"
rig.follow_q(plan["approach"], 3)        # straight line onto the bar (no contact: palm 8.5 cm out)
rig.phase = "hook"
rig.frames(8)
hand_dump("pre-attach")
P_plan, _ = OP.mw_palm_target(g, 0.0)
print(f"   [hand] planned palm out {(P_plan - g['hinge']) @ g['n']:+.3f} lat {(P_plan - g['hinge']) @ g['e']:+.3f}", flush=True)
anchor = (T_of(*door_prim.get_world_pose()) @ handle_local)[:3]
grasp.attach(anchor_world=anchor)  # hinge angle now follows the bar point held in the hand
d_grasp = door_deg()
print(f"[grasp] door {d_grasp:.1f} deg, palm-anchor {np.linalg.norm(rig.palm_world()[:3, 3] - anchor):.3f} m", flush=True)
rig.phase = "pull"
log_every = 15.0
nxt = log_every
for th, q in plan["arc"][1:]:
    cmd["deg"] = th
    rig.move_lin(q, 5)  # 3 deg per 5 frames = 18 deg/s
    if th >= nxt:
        print(f"   pull cmd {th:5.1f} door {door_deg():5.1f}", flush=True)
        nxt += log_every
rig.phase = "hold"
rig.frames(15)
d_hold = door_deg()
rig.phase = "release"
rig.move_q(rig.get_q(list(OP.VARS)), 12, fingers="open")
grasp.release()
cmd["deg"] = None
rig.phase = "retreat"
if args.retreat:
    rig.follow_q(plan["retreat"], 4)     # off the door face and past its free edge
else:
    # default: the released hand stays put. Every retreat motion tried (straight out, down, sliding past the
    # free edge) nudged the open door shut by 2-18 deg (L2: 63 -> 45) through the arm wrapped round its edge.
    rig.frames(10)
if args.retreat and plan.get("tuck_after", True):
    rig.move_q({**K.TUCK, "waist_yaw_joint": 0.0, "waist_pitch_joint": 0.0}, 40)
elif args.retreat:  # no collision-free way back to the tuck from beside the open door: the arm stays out
    print("   [retreat] arm stays at the retreat pose (tuck would sweep the elbow past the door)", flush=True)
rig.phase = "settle_end"
rig.frames(45)
d_end = door_deg()
summ = mon.summary()["/World/Objects/Microwave/Model/Links/cabinet"]
max_v = max([v for (ph, p), v in mon.max_speed.items()] + [0.0])
res.update(door_start=round(th_start, 2), door_at_grasp=round(d_grasp, 2), door_hold=round(d_hold, 2),
           door_end=round(d_end, 2), cabinet_disp=round(summ["disp"], 4), cabinet_max_speed=round(max_v, 3),
           door_lag_max=round(lag["max"], 1), door_lag_at=lag["at"],
           robot_door_clearance=round(clear["min"], 3), clearance_link=clear["link"], clearance_at_deg=clear["deg"],
           events=[(ph, round(v, 2)) for ph, _, v in mon.events][:10],
           sim_s=round(rig.t, 1), wall_s=round(time.time() - t_wall, 1))
fails = []
if d_end < 60.0:
    fails.append(f"door {d_end:.1f} < 60")
if summ["disp"] > 0.05 or max_v > 0.5:  # explosive contact; slow slides below 5 cm are reported, not failed
    fails.append(f"microwave pushed (explosive contact: {summ['disp'] * 100:.1f} cm, {max_v:.2f} m/s)")
if lag["max"] > 12.0:
    fails.append(f"door lagged the arc by {lag['max']:.1f} deg (blocked)")
res["phase_disp"] = mon.phase_disp
res["ok"] = not fails
res["fail"] = "; ".join(fails)
res["log"] = LOG[-80:]
print("RESULT " + json.dumps(res), flush=True)
if args.out:
    json.dump(res, open(args.out, "w"), indent=1)
rig.sim.stop()
app.close()
