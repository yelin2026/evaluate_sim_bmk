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

# Interface facts only, no advice on how to solve a task: every model under evaluation must get the same neutral text, and
# what works is for the model to find out (2026-12-16).
INSTRUCTIONS = """

TORSO BENDING
context.execution.waist_control.torso_bend is present: a waypoint may add torso: [lower_m, lean_rad], the ABSOLUTE
torso posture. lower_m is how far the body comes down from standing upright, lean_rad how far the trunk leans forward;
[0, 0] stands upright. states.torso_posture is the measured posture. Shoulders, both arms and the head camera move with
the torso; base_link does not. An arm pose in the same waypoint is solved at the new posture; an omitted arm keeps its
joint angles and rides along. Like a waist turn the motion is not a straight line. Omitting torso keeps the current
posture; it is held while the base drives. torso and waist_yaw may be combined; a base_move waypoint accepts neither.
A target may need another elbow posture; the hand then leaves the straight line to it. Such a swing of more than
0.25 m is rejected when that gripper is closed, when start and target are less than 0.25 m apart, or when the hand would
pass more than 0.03 m below both ends.
"""


def _replace(src, pairs):
    for a, b in pairs:
        if src.count(a) != 1:
            raise RuntimeError(f"Agent2Act changed, torso.py no longer fits ({src.count(a)}x): {a[:80]!r}")
        src = src.replace(a, b)
    return src


# The IK may answer with another elbow posture. The joints are then interpolated straight to it and the hand leaves the
# straight line by up to 0.9 m (hotel_tidy 2026-12-16: "descend 9 cm" swept the handbag off the table from the side).
SWING_MAX = 0.25                  # m the hand may leave the straight line between its start and its target
SWING_SHORT = 0.25                # m: a move shorter than this is an adjustment next to the object, it never needs a swing
SWING_DIP = 0.03                  # m the hand may pass below both ends during a swing
SWING_HINT = ("the arm would need another elbow posture for this target and the {side} hand would swing {off:.2f} m off "
              "the straight path{why}; no motion issued.")


def swing(fk, q0, q1, body0, body1, side, n=24):
    """(largest distance of the hand from the straight line start -> target, how far it passes below both ends,
    distance start -> target), m, for a joint-space interpolation"""
    pts = [fk.poses([a + (b - a) * i / n for a, b in zip(q0, q1)],
                    [a + (b - a) * i / n for a, b in zip(body0, body1)])[side][:3] for i in range(n + 1)]
    s, e = pts[0], pts[-1]
    d = [b - a for a, b in zip(s, e)]
    ll = sum(v * v for v in d)

    def off(p):
        u = max(0.0, min(1.0, sum((x - y) * w for x, y, w in zip(p, s, d)) / ll)) if ll > 1e-9 else 0.0
        return math.dist(p, [y + u * w for y, w in zip(s, d)])
    return max(map(off, pts)), min(s[2], e[2]) - min(p[2] for p in pts), math.sqrt(ll)


def check_swing(fk, q0, q1, body0, body1, grips0, grips1, waypoint, error):
    """raise error(...) for a swing that can hit something: object in the hand, short adjustment, or passing low"""
    for k, side in enumerate(("left", "right")):
        if side + "_pose" not in waypoint:
            continue
        off, dip, net = swing(fk, q0, q1, body0, body1, side)
        if off <= SWING_MAX:
            continue
        why = " with the gripper closed on something" if min(grips0[k], grips1[k]) > 0.3 else \
            f" during a {net:.2f} m adjustment" if net < SWING_SHORT else \
            f" and {dip:.2f} m below both ends" if dip > SWING_DIP else None
        if why:
            raise error(SWING_HINT.format(side=side, off=off, why=why))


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
        ('        duration = number(waypoint.get("duration_s", dt)',
         '        _check_swing(self.fk, q, target_q, body, target_body, grips, target_grips, waypoint, _swing_error)\n'
         '        duration = number(waypoint.get("duration_s", dt)'),
        ('        limits = (\n',
         '        bend = max((abs(b - a) for a, b in zip(body[:3], target_body[:3])), default=0.0)\n'
         '        steps = max(steps, math.ceil(peak * bend / (_torso_speed * dt) - 1e-9))\n'
         '        limits = (\n'),
    ])
    from agent2act.domain.errors import LocalIKConvergenceError
    U._torso_posture, U._torso_speed = posture, SPEED
    U._check_swing, U._swing_error = check_swing, LocalIKConvergenceError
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
    on whose way the hand strays least from the straight line. Targets the plain search solves are unaffected."""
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
                    off = swing(self.fk, joints, q, body, body, side)[0]
                    if best is None or off < best[0]:
                        best = (off, q)
            if best is None:
                raise
            return best[1]

    N.NumericalIK.solve = solve_more


# states the bridge sends that Agent2Act's motion projection would drop before the request is built
NORMALIZE = "_normalize_motion_decision"                # responses.py: drops null waypoint fields
KEEP_STATES = ("torso_posture", "base_goal_err", "base_goal_done", "base_blocked", "arm_blocked")


def patch_prompt():
    import agent2act.adapters.planners.motion_context as M
    import agent2act.adapters.planners.responses as P

    P.WAIST_INSTRUCTIONS = P.WAIST_INSTRUCTIONS + INSTRUCTIONS
    P.BASE_INSTRUCTIONS = P.BASE_INSTRUCTIONS + (
        "After a drive, states.base_goal_done is 1 when the base arrived and states.base_goal_err is what is left,\n"
        "[forward_m, left_m, yaw_rad]. states.base_blocked 1 means an obstacle stopped the base; it may be outside the\n"
        "camera image. The base drives slower while a gripper is closed.\n"
        "states.arm_blocked [left, right] is 1 when that arm stopped short of its last target because it presses against\n"
        "something: an object, furniture or a wall; it may be outside the camera image.\n")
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
