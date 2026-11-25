"""BMK-2 reference solution (oracle) for move_orange_to_table (K02 0.2.0): pick the orange on the wall counter,
walk (scripted pelvis path + gait) to the booth table of the layout, put it on the table. Physics-only.

    /isaac-sim/python.sh oracle_move_orange.py <tasks/move_orange_to_table/Lk.usda> --out result.json [--plan p.json]

Motion (see oracle_sim.py for what is scripted vs physical):
  1. short step from the layout start to the planned grasp base at the counter;
  2. right hand, palm down: over the counter edge -> straight above the orange -> straight down until the orange
     is under the palm, between the open fingers and the thumb -> FollowGrasp (the orange follows the palm) ->
     lift 20 cm, pull straight back 20 cm, carry pose;
  3. back off the counter, walk the aisle route to the table's open end, face the table;
  4. above -> lower until the orange's bottom is 4 mm over the top -> release -> hand straight up, tuck;
  5. step back, settle 2.5 s.
Judge = K02 0.2.0 (specs/tasks/K02.yaml), evaluated here every frame:
  grasp (held) -> lifted >= 5 cm while held -> carried (held, >= 25 cm from the start, <= 0.5 m from the goal
  polygon) -> placed (centre inside the goal polygon, bottom within 2 cm of the top, released) for >= 1 s;
  success = placed true for the last >= 2 s; fatal: other object tilted > 30 deg or dropped > 5 cm, orange on
  the floor; counted: other objects pushed > 2 cm; pelvis within 10 cm of the furniture polygons.
Also logged: orange roll in the 2 s after release.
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
ap.add_argument("--plan", default="", help="plan json cache (written if missing)")
args = ap.parse_args()

import builtins  # noqa: E402

LOG = []


def print(*a, **k):  # noqa: A001
    builtins.print(*a, **k)
    LOG.append(" ".join(str(x) for x in a))


from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
from pxr import Usd, UsdPhysics  # noqa: E402
from isaacsim.core.prims import SingleXFormPrim  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(HERE))
import g1_kin as K  # noqa: E402
import oracle_plan as OP  # noqa: E402
from oracle_sim import FollowGrasp, Monitor, Rig, T_of, tilt_deg  # noqa: E402
from bmk.kosmo_layout import point_in_polygon, polygon_dist  # noqa: E402

t_wall = time.time()
rig = Rig(app, args.task_usda, start=False)
stage = rig.stage
jp = K.load(stage)
g = OP.or_geometry(stage, args.task_usda)
L = g["layout"]
geo = g["geo"]
name = os.path.splitext(os.path.basename(args.task_usda))[0]
res = {"task": "move_orange_to_table", "spec": "K02 0.2.0", "layout": name, "table": L["table"], "ok": False}


def finish():
    res["log"] = LOG[-80:]
    print("RESULT " + json.dumps(res), flush=True)
    if args.out:
        json.dump(res, open(args.out, "w"), indent=1)
    if hasattr(rig, "sim"):
        rig.sim.stop()
    app.close()
    sys.exit(0)


t0 = time.time()
plan = OP.plan_cached(args.plan, lambda: (lambda p: p[0] if p[0] else {"fail": p[1]})(OP.or_plan(jp, g)))
res["plan_s"] = round(time.time() - t0, 1)
if "fail" in plan:
    res["fail"] = "plan: " + plan["fail"]
    finish()
print(f"[plan] grasp base {np.round(plan['grasp_base'], 3)} yaw {plan['grasp_yaw']} res {plan['grasp_res']:.4f};"
      f" stand {np.round(plan['stand'], 3)} yaw {plan['stand_yaw']} place {np.round(plan['place_xy'], 3)}"
      f" {plan['place_prm']} ({res['plan_s']} s)", flush=True)

ORANGE = "/World/Objects/Orange"
rig.start()
grasp = FollowGrasp(rig, ORANGE, kind="rigid", body=True)
orange = SingleXFormPrim(ORANGE)
others = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Objects"))
          if p.HasAPI(UsdPhysics.RigidBodyAPI) and not str(p.GetPath()).startswith(ORANGE)]
mon = Monitor(rig, others + [ORANGE], speed_warn=0.8)
mon.exclude.add(ORANGE)
rig.finger_scale = 0.0   # open hand: the orange sits under the palm, inside the open fingers
POLY, TOP = geo["goal_polygon"], geo["goal_top_z"]
FURN = geo["furniture"]


def opos():
    return np.array(orange.get_world_pose()[0], dtype=float)


# ------------------------------------------------------------------ per-frame K02 judge
J = dict(start=None, grasp=None, lifted=None, carried=None, placed_since=None, placed=None, goal_since=None,
         lost_after_grasp=False, floor=False, furn_min=9.0, furn_hits=0, released_t=None, roll_ref=None, roll=None,
         vlog_phase=None, vlog_ref=None, vlog_told=False)


def on_polygon(p):
    return point_in_polygon(p[0], p[1], POLY) and abs((p[2] - OP.OR_HALF) - TOP) <= 0.02


def judge(r):
    p = opos()
    t = r.t
    if J["start"] is None:
        return
    held = grasp.holding
    if held and J["grasp"] is None:
        J["grasp"] = t
    if held and J["lifted"] is None and p[2] - J["start"][2] >= 0.05:
        J["lifted"] = t
    if held and J["carried"] is None and np.linalg.norm(p[:2] - J["start"][:2]) >= 0.25 \
            and polygon_dist(p[0], p[1], POLY) <= 0.5:
        J["carried"] = t
    placed_now = on_polygon(p) and not held and J["grasp"] is not None
    if placed_now:
        J["placed_since"] = J["placed_since"] if J["placed_since"] is not None else t
        if J["placed"] is None and t - J["placed_since"] >= 1.0:
            J["placed"] = t
    else:
        J["placed_since"] = None
    J["goal_since"] = J["placed_since"]
    if J["grasp"] is not None and J["placed"] is None and not held and not placed_now and p[2] < TOP - 0.05:
        J["lost_after_grasp"] = True
    if p[2] < 0.15:
        J["floor"] = True
    d = min(polygon_dist(float(r.base[0]), float(r.base[1]), f) for f in FURN)
    J["furn_min"] = min(J["furn_min"], d)
    if d < 0.10:
        J["furn_hits"] += 1
    if J["released_t"] is not None and J["roll"] is None and t - J["released_t"] >= 2.0:
        J["roll"] = float(np.linalg.norm(p[:2] - J["roll_ref"][:2]))
    # pre-grasp push log
    if r.phase != J["vlog_phase"]:
        J.update(vlog_phase=r.phase, vlog_ref=p.copy(), vlog_told=False)
    if not held and not J["vlog_told"] and np.linalg.norm(p - J["vlog_ref"]) > 0.005:
        print(f"   [pushed] orange moved {np.linalg.norm(p - J['vlog_ref']):.3f} m in phase {r.phase}:"
              f" d {np.round(p - J['vlog_ref'], 3)} orange {np.round(p, 3)} palm {np.round(r.palm_world()[:3, 3], 3)} t {r.t:.2f}", flush=True)
        J["vlog_told"] = True


rig.frame_hooks.append(judge)
TUCK = {**K.TUCK, "waist_yaw_joint": 0.0, "waist_pitch_joint": 0.0}
qp = plan["q_place"]

# ------------------------------------------------------------------ pick
rig.set_base(L["robot_xy"], L["robot_yaw_deg"])
rig.phase = "settle"
rig.frames(30)
J["start"] = opos()
rig.phase = "step_to_counter"
rig.step_to(plan["grasp_base"])
rig.phase = "raise"
rig.move_q(plan["q_up"], 40)          # hand up next to the body
rig.phase = "reach"
rig.follow_q(plan["path_reach"], 4)   # straight over the counter edge
rig.phase = "approach"
rig.follow_q(plan["path_in"], 4)
rig.frames(5)
p_pre = opos()
grasp.attach()
J["pre_push"] = float(np.linalg.norm(p_pre - J["start"]))
print(f"[pre-grasp] orange d {np.round(p_pre - J['start'], 3)}", flush=True)
print(f"[grasp] palm {np.round(rig.palm_world()[:3, 3], 3)} planned {np.round(plan['palm_grasp'], 3)};"
      f" orange moved {np.linalg.norm(p_pre - J['start']):.3f} m before the grasp", flush=True)
rig.phase = "lift"
rig.follow_q(plan["path_out"], 4)
print(f"[lifted] orange z {opos()[2]:.3f} (was {J['start'][2]:.3f})", flush=True)
rig.phase = "to_carry"
rig.move_q(plan["q_carry"], 40)
# ------------------------------------------------------------------ walk
rig.phase = "back_off"
rig.step_to((OP.AISLE_X, rig.base[1]))
rig.phase = "walk"
rig.walk_path(plan["route"], final_yaw=plan["stand_yaw"])
print(f"[at_table] base {np.round(rig.base, 3)} yaw {rig.yaw:.1f} orange {np.round(opos(), 3)}", flush=True)
# ------------------------------------------------------------------ place
rig.phase = "to_above"
rig.move_q(qp["above"], 40)
rig.phase = "lower"
rig.move_q(qp["place"], 30)
rig.frames(5)
rig.phase = "release"
grasp.release()
J["released_t"], J["roll_ref"] = rig.t, opos()
p_rel = opos()
rig.frames(15)
rig.phase = "retreat"
rig.move_q(qp["retreat"], 25)
rig.move_q(TUCK, 35)
rig.phase = "step_back"
yaw = math.radians(rig.yaw)
rig.step_to(rig.base - 0.25 * np.array([math.cos(yaw), math.sin(yaw)]))
rig.phase = "settle_end"
rig.frames(75)   # 2.5 s: the K02 success hold is 2 s

# ------------------------------------------------------------------ judge
p = opos()
summ = mon.summary(exclude=(ORANGE,))
pushed = {k.replace("/World/Objects/", ""): round(s["disp"], 3) for k, s in summ.items() if s["disp"] > 0.02}
knocked = {k.replace("/World/Objects/", ""): {kk: round(v, 3) for kk, v in s.items()}
           for k, s in summ.items() if s["dtilt"] > 30 or s.get("drop", 0.0) > 0.05}
hold = rig.t - J["goal_since"] if J["goal_since"] is not None else 0.0
steps = {k: (round(J[k], 2) if J[k] is not None else None) for k in ("grasp", "lifted", "carried", "placed")}
res.update(steps=steps, pre_grasp_push=round(J["pre_push"], 4), progress=sum(v is not None for v in steps.values()) / 4.0,
           orange_xyz=p.round(3).tolist(), bottom_dz=round(float(p[2] - OP.OR_HALF - TOP), 4),
           inside_goal=bool(point_in_polygon(p[0], p[1], POLY)), edge_dist=round(OP.edge_dist(p[0], p[1], POLY), 3),
           goal_hold_s=round(hold, 2), roll_2s=round(J["roll"], 4) if J["roll"] is not None else None,
           roll_end=round(float(np.linalg.norm(p[:2] - p_rel[:2])), 4), drop_mm=round(float((p_rel[2] - p[2]) * 1000), 1),
           pushed_gt_2cm=pushed, knocked=knocked, max_other_disp=round(max([s["disp"] for s in summ.values()] + [0.0]), 4),
           pelvis_furniture_min=round(J["furn_min"], 3), furniture_hit_frames=J["furn_hits"],
           sim_s=round(rig.t, 1), wall_s=round(time.time() - t_wall, 1))
fails = []
if J["pre_push"] > 0.02:
    fails.append(f"hand pushed the orange {J['pre_push']:.3f} m before the grasp")
if J["placed"] is None:
    fails.append("placed not reached")
if hold < 2.0:
    fails.append(f"goal held {hold:.2f} s < 2")
if knocked:
    fails.append("knock_over: " + ",".join(knocked))
if J["floor"]:
    fails.append("orange on the floor")
if rig.t > 180:
    fails.append(f"t {rig.t:.0f} s > t_max 180")
tags = []
if pushed:
    tags.append("others_disturbed")
if J["furn_hits"]:
    tags.append("robot_hit_furniture")
if J["lost_after_grasp"]:
    tags.append("dropped_in_transit")
res["failure_tags"] = tags
res["phase_disp"] = mon.phase_disp
res["ok"] = not fails
res["fail"] = "; ".join(fails)
print(f"[judge] steps {steps} hold {hold:.2f}s roll2s {res['roll_2s']} pushed {pushed} tags {tags}", flush=True)
finish()
