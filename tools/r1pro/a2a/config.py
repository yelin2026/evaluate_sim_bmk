"""Agent2Act config for the R1 Pro at the runner's control rate (same job as Agent2FootAct's agent2footact.config).

The runner executes one action row per control step (30 Hz by default, tools/r1pro/run_episode.py --control-hz).
Agent2Act's robot.dt_s must equal that row period, otherwise every planned speed and duration is off by the ratio.
Step counts in the template (execute_steps, body_execute_steps, complete_hold_steps) are kept in seconds, i.e.
rescaled with dt_s, and the paths of the URDF and the embodiment file are resolved next to the template.

    python3 tools/r1pro/a2a/config.py --template r1pro_wuji_gemini_argon --control-hz 30 \
        --llm-port 18990 --out a2a_config.json
"""
from __future__ import annotations

import argparse
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

ROBOTS = Path(__file__).resolve().parent / "robots"
STEP_KEYS = ("execute_steps", "body_execute_steps", "complete_hold_steps")
# R1 Pro base, as the runner drives it (tools/r1pro/run_episode.py --base-v 0.6 m/s, --base-w 90 deg/s, with
# acceleration limits): the planner sizes a base_move chunk from these, the bridge then also waits for arrival.
BASE_CONTROL = {"max_translation_m": 2.0, "max_rotation_rad": math.pi, "linear_speed_m_s": 0.45,
                "angular_speed_rad_s": 1.2, "min_duration_s": 1.0, "settle_s": 1.0}
# longest base_move: 2.0 m / 0.45 + pi / 1.2 + 1 s = 8.1 s -> 243 rows at 30 Hz
MAX_CHUNK_S = 12.0


def template_path(name, robot="r1pro_wuji"):
    p = Path(name)
    if p.suffix == ".json" and p.exists():
        return p
    return ROBOTS / robot / (name if name.endswith(".json") else name + ".json")


# the IK keeps this distance to the URDF limits; same value as bridge.py --arm-limit-margin. Solving up to the limit and
# pulling the target back afterwards moved the hand by several cm (2026-12-15)
ARM_LIMIT_MARGIN = 0.05


def arm_limits(urdf, joints, margin=ARM_LIMIT_MARGIN):
    lim = {j.get("name"): j.find("limit") for j in ET.parse(urdf).getroot().iter("joint")}
    return [[float(lim[n].get("lower")) + margin, float(lim[n].get("upper")) - margin] for n in joints]


def planner_endpoint(planner, llm_port):
    if planner.get("type") == "gemini":
        return f"http://127.0.0.1:{llm_port}/v1beta/models/{planner['model']}:generateContent"
    return f"http://127.0.0.1:{llm_port}/v1/messages"


def build(template, *, control_hz, llm_port=None, robot="r1pro_wuji", base_control=None, urdf=None):
    tp = template_path(template, robot)
    c = json.loads(tp.read_text(encoding="utf-8"))
    rd = tp.parent
    c["motion_backend"]["path"] = str(urdf or (rd / Path(c["motion_backend"]["path"]).name))
    c["embodiment"]["path"] = str(rd / Path(c["embodiment"]["path"]).name)
    if Path(c["motion_backend"]["path"]).exists():
        c["robot"]["joint_limits"] = arm_limits(c["motion_backend"]["path"],
                                                c["robot"]["left_joints"] + c["robot"]["right_joints"])
    old_dt, new_dt = float(c["robot"]["dt_s"]), 1.0 / float(control_hz)
    c["robot"]["dt_s"] = new_dt
    ex = c["execution"]
    for k in STEP_KEYS:
        if k in ex:
            ex[k] = max(1, round(ex[k] * old_dt / new_dt))
    c["robot"]["max_chunk_steps"] = max(int(c["robot"].get("max_chunk_steps", 256)), round(256 * old_dt / new_dt),
                                        math.ceil(MAX_CHUNK_S / new_dt))
    c["motion_backend"]["base_control"] = dict(BASE_CONTROL, **(c["motion_backend"].get("base_control") or {}),
                                               **(base_control or {}))
    if llm_port is not None:
        c["planner"]["endpoint"] = planner_endpoint(c["planner"], llm_port)
    return c


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--template", required=True, help="name in robots/<robot>/ or a json path")
    ap.add_argument("--robot", default="r1pro_wuji")
    ap.add_argument("--control-hz", type=float, required=True)
    ap.add_argument("--llm-port", type=int)
    ap.add_argument("--urdf", help="override the kinematics URDF path written into the config")
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    c = build(a.template, control_hz=a.control_hz, llm_port=a.llm_port, robot=a.robot, urdf=a.urdf)
    Path(a.out).write_text(json.dumps(c, indent=1, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
