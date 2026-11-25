"""BMK-2 reference solution (oracle) for move_thermos_to_table: pick the thermos at the bar counter, walk
(scripted pelvis path + gait) to the booth table of the layout, place it upright. Physics-only (no rendering).

    /isaac-sim/python.sh oracle_move_thermos.py <tasks/move_thermos_to_table/Lk.usda> --out result.json [--plan p.json]

Motion (see oracle_sim.py for what is scripted vs physical):
  1. short step from the layout start to the planned grasp base at the counter;
  2. right hand: tuck -> via point above the neighbouring kettles -> straight down to the pre-grasp (8 cm off
     the body, below the handle) -> grasp; fingers close, AttachGrasp(kind='fixed') on the vessel link;
     lift 30 cm (above the neighbours), pull straight back 20 cm, carry pose;
  3. back off the counter, walk the aisle route to the table's open end, face the table;
  4. above place -> lower until the bottom is 4 mm over the top -> open fingers, release -> retreat, tuck;
  5. step back, settle 1.5 s.
Success (task spec): thermos upright (tilt < 15 deg), bottom within 2 cm of the table top, body axis xy inside
the table top, nothing else knocked over (every other rigid body moved < 3 cm, tilted < 10 deg).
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

LOG = []  # every oracle print also goes into the result json (stdout is lost on some runners)


def print(*a, **k):  # noqa: A001
    builtins.print(*a, **k)
    LOG.append(" ".join(str(x) for x in a))


from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})

import numpy as np  # noqa: E402
from pxr import Usd, UsdPhysics  # noqa: E402
from isaacsim.core.prims import SingleXFormPrim  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import g1_kin as K  # noqa: E402
import oracle_plan as OP  # noqa: E402
from oracle_sim import FollowGrasp, Monitor, Rig, T_of, tilt_deg  # noqa: E402

t_wall = time.time()
rig = Rig(app, args.task_usda, start=False)  # grasp joint is authored before play
stage = rig.stage
jp = K.load(stage)
g = OP.th_geometry(stage)
L = g["layout"]
name = os.path.splitext(os.path.basename(args.task_usda))[0]
res = {"task": "move_thermos_to_table", "layout": name, "thermos": g["target"], "table": L["table"], "ok": False}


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
plan = OP.plan_cached(args.plan, lambda: (lambda p: p[0] if p[0] else {"fail": p[1]})(OP.th_plan(jp, g)))
res["plan_s"] = round(time.time() - t0, 1)
if "fail" in plan:
    res["fail"] = "plan: " + plan["fail"]
    finish()
print(f"[plan] grasp base {np.round(plan['grasp_base'], 3)} yaw {plan['grasp_yaw']} res {plan['grasp_res']:.4f}"
      f" clear {plan['grasp_clear']:.3f}; stand {np.round(plan['stand'], 3)} yaw {plan['stand_yaw']}"
      f" place {np.round(plan['place_xy'], 3)} ({res['plan_s']} s)", flush=True)

VESSEL = f"/World/Objects/{g['target']}/Model/Links/vessel"
rig.start()
grasp = FollowGrasp(rig, VESSEL, kind="rigid")  # thermos follows the palm while held
VESSEL = f"/World/Objects/{g['target']}/Model/Links/vessel"
vessel = SingleXFormPrim(VESSEL)
# every other rigid body under /World/Objects is watched for "knocked over"
others = [str(p.GetPath()) for p in Usd.PrimRange(stage.GetPrimAtPath("/World/Objects"))
          if p.HasAPI(UsdPhysics.RigidBodyAPI) and not str(p.GetPath()).startswith(f"/World/Objects/{g['target']}/")]
mon = Monitor(rig, others + [VESSEL], speed_warn=0.8)
mon.exclude.add(VESSEL)
rig.finger_scale = 0.0  # the 15 cm body is wider than the Dex3 grip; curling the fingers pushed it
vlog = {"phase": None, "ref": None}


def vessel_log(r):
    """print once per phase when the (not yet held) thermos is pushed"""
    x = vessel.get_world_pose()[0]
    if r.phase != vlog["phase"]:
        vlog.update(phase=r.phase, ref=x.copy(), told=False)
    if not grasp.holding and not vlog["told"] and np.linalg.norm(x - vlog["ref"]) > 0.005:
        print(f"   [pushed] thermos moved {np.linalg.norm(x - vlog['ref']):.3f} m in phase {r.phase} (palm {np.round(rig.palm_world()[:3, 3], 3)})", flush=True)
        vlog["told"] = True


rig.frame_hooks.append(vessel_log)
TUCK = {**K.TUCK, "waist_yaw_joint": 0.0, "waist_pitch_joint": 0.0}
qp = plan["q_place"]

# ------------------------------------------------------------------ pick
rig.set_base(L["robot_xy"], L["robot_yaw_deg"])
rig.phase = "settle"
rig.frames(30)
v0 = T_of(*vessel.get_world_pose())
rig.phase = "step_to_counter"
rig.step_to(plan["grasp_base"])
rig.phase = "reach"
rig.move_q(plan["q_home"], 40)          # hand raised over the counter edge (not over the kettles)
rig.phase = "approach"
rig.follow_q(plan["path_in"], 4)        # Cartesian: over the kettles' tops, down to pre-grasp, in to grasp
rig.phase = "close"
rig.move_q(plan["path_in"][-1], 15, fingers="close")
Tv = T_of(*vessel.get_world_pose())
grasp.attach()
print(f"[pre-attach] palm {np.round(rig.palm_world()[:3, 3], 3)} planned {np.round(plan.get('palm_grasp', [0, 0, 0]), 3)}", flush=True)
print(f"[grasp] thermos moved {np.linalg.norm(Tv[:3, 3] - v0[:3, 3]):.3f} m before attach, tilt {tilt_deg(Tv):.1f}", flush=True)
rig.frames(5)
print(f"[attached] thermos moved {np.linalg.norm(T_of(*vessel.get_world_pose())[:3, 3] - Tv[:3, 3]):.3f} m", flush=True)
rig.phase = "lift"
rig.follow_q(plan["path_out"], 4)       # Cartesian: lift above the neighbours, pull straight back
Tl = T_of(*vessel.get_world_pose())
if Tl[2, 3] - v0[2, 3] < 0.15:
    print("[ATTACH FAILED] the thermos did not follow the lift", flush=True)
print(f"[lifted] thermos z {Tl[2, 3]:.3f} (was {v0[2, 3]:.3f}), palm-thermos {np.linalg.norm(rig.palm_world()[:3, 3] - Tl[:3, 3]):.3f} m, holding {grasp.holding}", flush=True)
rig.phase = "to_carry"
rig.move_q(plan["q_carry"], 40)
# ------------------------------------------------------------------ walk
rig.phase = "back_off"
rig.step_to((OP.AISLE_X, rig.base[1]))
rig.phase = "walk"
rig.walk_path(plan["route"], final_yaw=plan["stand_yaw"])
Tv = T_of(*vessel.get_world_pose())
print(f"[at_table] base {np.round(rig.base, 3)} yaw {rig.yaw:.1f} thermos {np.round(Tv[:3, 3], 3)} tilt {tilt_deg(Tv):.1f}", flush=True)
# ------------------------------------------------------------------ place
rig.phase = "to_above"
rig.move_q(qp["above"], 40)
rig.phase = "lower"
rig.move_q(qp["place"], 30)
rig.frames(5)
rig.phase = "open"
rig.move_q(qp["place"], 12, fingers="open")
grasp.release()
rig.frames(10)
rig.phase = "retreat"
rig.move_q(qp["retreat"], 20)
rig.move_q(qp["retreat_up"], 20)
rig.move_q(TUCK, 35)
rig.phase = "step_back"
yaw = math.radians(rig.yaw)
rig.step_to(rig.base - 0.25 * np.array([math.cos(yaw), math.sin(yaw)]))
rig.phase = "settle_end"
rig.frames(45)

# ------------------------------------------------------------------ judge
Tv = T_of(*vessel.get_world_pose())
x0, x1, y0, y1 = OP.TABLE_RECT[L["table"]]
ax = (Tv @ np.linalg.inv(v0) @ np.r_[g["kettles"][g["target"]]["axis"], v0[2, 3], 1.0])[:3]  # body axis at the bottom
tilt = tilt_deg(Tv)
dz = float(Tv[2, 3] - L["goal_z"])
inside = bool(x0 <= ax[0] <= x1 and y0 <= ax[1] <= y1)
summ = mon.summary(exclude=(VESSEL,))
knocked = {p.replace("/World/Objects/", ""): {k: round(v, 3) for k, v in s.items()}
           for p, s in summ.items() if s["disp"] > 0.03 or s["dtilt"] > 10}
res.update(thermos_xyz=Tv[:3, 3].round(3).tolist(), axis_xy=ax[:2].round(3).tolist(), tilt_deg=round(tilt, 2),
           bottom_dz=round(dz, 4), inside_table=inside, table_rect=[x0, x1, y0, y1], knocked=knocked,
           max_other_disp=round(max([s["disp"] for s in summ.values()] + [0.0]), 4),
           events=[(ph, p.replace("/World/Objects/", ""), round(v, 2)) for ph, p, v in mon.events][:10],
           sim_s=round(rig.t, 1), wall_s=round(time.time() - t_wall, 1))
fails = []
if tilt >= 15:
    fails.append(f"tilt {tilt:.1f}")
if abs(dz) > 0.02:
    fails.append(f"bottom dz {dz:.3f}")
if not inside:
    fails.append("outside table")
if knocked:
    fails.append("knocked: " + ",".join(knocked))
res["phase_disp"] = mon.phase_disp
res["ok"] = not fails
res["fail"] = "; ".join(fails)
finish()
