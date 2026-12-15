"""Torso bending for the R1 Pro on Agent2Act's motion track: a waypoint field `torso: [lower_m, lean_rad]`.

Agent2Act's urdf_joint backend carries every torso joint through FK, IK and the issued action, but offers the model one
field only, waist_yaw. A robot that starts upright then can never bend: the R1 Pro's right hand pointing down reaches
0.3 m ahead at table height and nothing lower (2026-12-15, hotel_tidy). This module adds the missing field in this
process; the Agent2Act / genie_sim sources are not changed (same practice as tools/g1/a2a/g1_skill_serve.py).

    lower_m    how far the waist comes down from standing upright, m (0 = upright .. LOWER_MAX)
    lean_rad   forward lean of the trunk, rad (the head camera and the shoulders lean with it)

posture() turns the pair into torso_joint1..3 (knee, hip, waist pitch): the waist stays above its upright position and
moves forward only when the waist pitch joint would otherwise run out of range. Arm poses in the same waypoint are solved
at the new posture, exactly like waist_yaw.

Run (instead of scripts/serve_llm.py):  torso.py <serve_llm.py> --config ... --port ...
"""
from __future__ import annotations

import math
import runpy
import sys

L1, L2 = 0.4, 0.3                 # torso_joint1 -> 2 -> 3, m (r1pro_original_mirror.urdf)
J_LIMITS = ((-1.1345, 1.8326), (-2.7925, 2.5307), (-1.8326, 1.5708))
MARGIN = 0.03                     # rad kept to every torso limit
LOWER_MAX, LEAN_MIN, LEAN_MAX = 0.5, -0.2, 1.0
FORWARD_MAX = 0.2                 # m the waist may move forward to make a lean possible
SPEED = 0.8                       # rad/s peak per torso joint
FIELD = "torso"


def posture(lower, lean):
    """(lower_m, lean_rad) -> [torso_joint1, torso_joint2, torso_joint3]; ValueError when out of range"""
    if not 0.0 <= lower <= LOWER_MAX or not LEAN_MIN <= lean <= LEAN_MAX:
        raise ValueError(f"torso [{lower}, {lean}] is outside lower_m 0..{LOWER_MAX}, lean_rad {LEAN_MIN}..{LEAN_MAX}")
    z = L1 + L2 - lower
    for i in range(int(FORWARD_MAX / 0.01) + 1):
        x = 0.01 * i
        r = math.hypot(x, z)
        if r > L1 + L2 + 1e-9 or r < abs(L1 - L2):
            continue
        # knee forward, hip back: a1 / a2 = lean of the two leg links from the vertical
        a1 = math.atan2(x, z) + math.acos(max(-1.0, min(1.0, (L1 * L1 + r * r - L2 * L2) / (2 * L1 * r))))
        a2 = math.atan2(x - L1 * math.sin(a1), z - L1 * math.cos(a1))
        q = [a1, a2 - a1, a2 - lean]
        if all(lo + MARGIN <= v <= hi - MARGIN for v, (lo, hi) in zip(q, J_LIMITS)):
            return q
    raise ValueError(f"torso [{lower}, {lean}]: the waist pitch joint cannot lean that far at this height; "
                     "lower less or lean less")


def measured(q):
    """torso joints -> (lower_m, lean_rad), the inverse of posture()"""
    a1, a2 = q[0], q[0] + q[1]
    return L1 + L2 - L1 * math.cos(a1) - L2 * math.cos(a2), a2 - q[2]


DESCRIPTION = {
    "waypoint_field": FIELD,
    "units": "[lower_m, lean_rad], absolute",
    "limits": {"lower_m": [0.0, LOWER_MAX], "lean_rad": [LEAN_MIN, LEAN_MAX]},
    "state": "states.torso_posture = measured [lower_m, lean_rad]",
    "meaning": "lower_m brings the waist, shoulders and head camera down from standing upright; lean_rad leans the trunk "
    "forward, moving the shoulders forward and down and pitching the head camera down by the same angle.",
}

INSTRUCTIONS = """

TORSO BENDING
context.execution.waist_control.torso_bend is present: a waypoint may add torso: [lower_m, lean_rad], the ABSOLUTE
torso posture. lower_m is how far the body comes down from standing upright, lean_rad how far the trunk leans forward;
[0, 0] stands upright. states.torso_posture is the measured posture. Shoulders, both arms and the head camera move with
the torso; base_link does not. Bend whenever a target is too low or too far ahead for the arm, when the object you work
on falls below the head image, or when local IK reports no solution at the current posture: lean forward to reach over
and look down at a table, lower the body for low shelves. An arm pose in the same waypoint is solved at the new posture;
an omitted arm keeps its joint angles and rides along. Like a waist turn the motion is not a straight line: bend with
the hand and any carried object clear of furniture, then use a separate decision for the precise approach. Omit torso to
keep the current posture; it is held while the base drives. Stand up again before driving when the bent trunk or the
extended arm could hit furniture. After a bend the first reach may need another
elbow posture and swing the whole arm widely: make it a high pose clear of furniture, then come down. torso and waist_yaw
may be combined; a base_move waypoint accepts neither.
"""


def _replace(src, pairs):
    for a, b in pairs:
        if src.count(a) != 1:
            raise RuntimeError(f"Agent2Act changed, torso.py no longer fits ({src.count(a)}x): {a[:80]!r}")
        src = src.replace(a, b)
    return src


def patch_generate():
    """UrdfJointMotion.generate with one more waypoint field; everything after the target posture is unchanged"""
    import inspect
    import textwrap

    import agent2act.adapters.motion.urdf_joint as U
    cls = U.UrdfJointMotion
    src = _replace(textwrap.dedent(inspect.getsource(cls.generate)), [
        ('            "waist_yaw",\n        }:', '            "waist_yaw",\n            "torso",\n        }:'),
        ('        target_grips = (\n',
         '        if "torso" in waypoint:\n'
         '            lower, lean = vector(waypoint["torso"], 2, "waypoint torso")\n'
         '            try:\n'
         '                target_body[:3] = _torso_posture(lower, lean)\n'
         '            except ValueError as exc:\n'
         '                raise ContractError(str(exc)) from exc\n'
         '        target_grips = (\n'),
        ('        limits = (\n',
         '        bend = max((abs(b - a) for a, b in zip(body[:3], target_body[:3])), default=0.0)\n'
         '        steps = max(steps, math.ceil(peak * bend / (_torso_speed * dt) - 1e-9))\n'
         '        limits = (\n'),
    ])
    U._torso_posture, U._torso_speed = posture, SPEED
    ns = {}
    exec(compile(src, "<r1pro torso.py: UrdfJointMotion.generate>", "exec"), U.__dict__, ns)
    cls.generate = ns["generate"]
    describe = cls.describe

    def describe_torso(self):
        out = describe(self)
        if "waist_control" in out:
            out["waist_control"]["torso_bend"] = dict(DESCRIPTION)
        return out

    cls.describe = describe_torso


# Arm postures the search may start from when it finds nothing near the current one (right arm; the left mirrors joint 2).
# A bent R1 Pro reaches a table with the elbow raised (joint 2 near -pi, joint 4 near -1.9, the branch the reference
# solutions use); from the tucked arm the local search never gets there although the target is well inside the reach.
IK_SEEDS = [[j1, -3.0, 0.0, j4, 0.0, j6, 0.0] for j1 in (0.0, 0.8) for j4, j6 in ((-1.9, -0.75), (-1.3, -0.3))] + [
    [j1, -0.15, 0.0, j4, 0.0, j6, 0.0] for j1 in (-0.6, 0.3) for j4, j6 in ((-1.6, 0.0), (-2.0, -0.6))]


def patch_ik():
    """NumericalIK.solve: when the search around the current arm fails, start again from IK_SEEDS and take the solution
    with the smallest joint change. Targets the plain search solves are unaffected."""
    import agent2act.adapters.kinematics.numerical as N
    solve = N.NumericalIK.solve

    def solve_more(self, target, joints, body, side):
        try:
            return solve(self, target, joints, body, side)
        except N.LocalIKConvergenceError:
            idx, best = self.indices[side], None
            for arm in IK_SEEDS:
                seed = list(joints)
                for k, (i, v) in enumerate(zip(idx, arm)):
                    lo, hi = self.bounds[i]
                    seed[i] = min(hi, max(lo, -v if side == "left" and k == 1 else v))
                q, error, _ = self._search(target, seed, body, side)
                if self._converged(error):
                    change = max(abs(q[i] - joints[i]) for i in idx)
                    if best is None or change < best[0]:
                        best = (change, q)
            if best is None:
                raise
            return best[1]

    N.NumericalIK.solve = solve_more


# states the bridge sends that Agent2Act's motion projection would drop before the request is built
NORMALIZE = "_normalize_motion_decision"                # responses.py: drops null waypoint fields
KEEP_STATES = ("torso_posture", "base_goal_err", "base_goal_done", "base_blocked")


def patch_prompt():
    import agent2act.adapters.planners.motion_context as M
    import agent2act.adapters.planners.responses as P

    P.WAIST_INSTRUCTIONS = P.WAIST_INSTRUCTIONS + INSTRUCTIONS
    P.BASE_INSTRUCTIONS = P.BASE_INSTRUCTIONS + (
        "After a drive, states.base_goal_done is 1 when the base arrived and states.base_goal_err is what is left,\n"
        "[forward_m, left_m, yaw_rad]. states.base_blocked 1 means an obstacle stopped the base, often one outside the\n"
        "camera image: do not repeat the same move, drive around it. The carried object and the extended arm sweep a wide\n"
        "circle when the base turns; pull the arm in first.\n")
    keep = M._with_waist_control

    def with_states(result, execution):
        states = dict(result["states"])
        out = keep(result, execution)
        out["states"].update({k: states[k] for k in KEEP_STATES if k in states})
        return out

    M._with_waist_control = with_states
    drop = NORMALIZE
    normalize = getattr(P, drop)

    def normalize_torso(data, *a, **k):                       # "torso": null = field omitted, like the other fields
        motion = data.get("motion") if isinstance(data, dict) else None
        for field in ("candidates", "waypoints"):
            for w in (motion.get(field) or []) if isinstance(motion, dict) and isinstance(motion.get(field), list) else []:
                if isinstance(w, dict) and w.get(FIELD, 0) is None:
                    w.pop(FIELD)
        return normalize(data, *a, **k)

    setattr(P, drop, normalize_torso)


def install():
    patch_generate()
    patch_ik()
    patch_prompt()


if __name__ == "__main__":
    install()
    target = sys.argv[1]
    sys.argv = sys.argv[1:]
    runpy.run_path(target, run_name="__main__")
