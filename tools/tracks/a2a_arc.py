"""给 Agent2Act 加一个动作“绕轴转动” arc：手沿一段圆弧连续走完，用来开关绕铰链转的门、盖子。所有模型、所有机型同一份，
由 a2a_replan_fix.py 装上；Agent2Act 的源码不动。（2026-12-16，用户定）

A2A_ARC=1 才装：提示里写了“受阻 / 滑脱会提前停”，要机型的桥执行 StopRule 才成立。R1 Pro 的 episode.sh 默认打开（设 0 复现旧成绩）；
G1 / G2 的桥还没接，默认关。技能轨（TRACK=A）有自己的开门技能，不用这个。

为什么加：原来一次只能给一个目标点，两点之间按关节插值，走大了就偏离把手的圆弧，把手滑脱。模型只能一小步一小步拉，取热饮
9 个回合里开关门占模型时间的 74%。

分工：轴在哪、往哪边转、转多少、手跟着转多少，全由模型看图给出；程序只负责把这段圆弧走平滑，不知道场景里有没有铰链，也不知道
门的真实角度。轴看错了照样拉不动或滑脱。回给模型的是它自己的手绕这根轴转过的角度（由关节角算），不是门的角度。

提前停（由各机型的桥执行，见 StopRule）：手臂跟不上 = 被挡住；夹爪里的东西没了 = 滑脱。手臂够不到后半段时只走够得到的那一段。
"""
from __future__ import annotations

import math
import os

FIELD = "arc"
KEYS = {"arm", "axis_point", "axis", "angle_rad", "hand_angle_rad"}
SPEED, TURN_SPEED = 0.12, 0.5      # 手沿圆弧的速度 m/s、绕轴的角速度上限 rad/s（参考解拉门也是 0.12 m/s）
RAMP_S, SETTLE_S = 0.4, 0.3        # 起停各 0.4 s 缓变；走完停 0.3 s 再拍照
MAX_ANGLE, MAX_RADIUS = math.pi, 1.5
SUB_M, SUB_RAD = 0.01, 0.035       # IK 点距：手每走 1 cm 或转 2 度解一次
MAX_JUMP = 0.25                    # 相邻两点关节角最多差这么多（rad），再大就是换了手臂姿态，圆弧断了
AUTO_TURN = (1.0, 0.6, 0.3, 0.0)   # 模型没给 hand_angle_rad 时依次试手跟着转的比例，取走得最远的（能走完就取最先的）
MIN_RAD = 0.1                      # 够得到的部分不到这么多（且没走完）就整个退回，给出原因
COMPILER = "hinge_arc"
STOP = {"done": 0, "blocked": 1, "slipped": 2, "reach": 3}

INSTRUCTIONS = f"""

ARC MOTION (turning about a hinge)
A waypoint may be {{"arc": {{"arm":"left"|"right", "axis_point":[x,y,z], "axis":[ax,ay,az], "angle_rad":a}}}},
optionally with grippers; it accepts no pose, torso, waist_yaw or base_move field. The hand moves from its measured pose along
a circle about the line through axis_point with direction axis, both in base_link, by angle_rad (right-hand rule: about
[0,0,1] positive is counterclockwise seen from above). How far the hand's orientation turns about the same axis on the way
is chosen by the controller between 0 and angle_rad: the turn with which the arm gets furthest along the circle. An optional
field hand_angle_rad (radians, same sign rule) sets it instead; a large turn brings the wrist to its limits sooner.
The hand moves at up to {SPEED} m/s; one arc can be at most {MAX_ANGLE:.2f} rad and about 0.9 m of hand travel, and it is issued whole,
regardless of execute_steps. The other arm, the torso and the base hold still. The circle is exactly the one you give: the
controller does not know where any hinge is. The arc ends early when the arm is held back by something, or when a
gripper that was closed on something closes completely. If the arm can follow only the first part, that part is issued.
After an arc, states.arc_result is [commanded_rad, reached_rad], the angle the hand itself turned about your axis (not a door
angle), and states.arc_stop is 0 finished, 1 held back by something, 2 the closed gripper lost what it held, 3 the rest was
out of the arm's reach (states.arc_limit says why). For ranked candidates, the alternatives may be arcs with different axis_point, angle or hand_angle_rad.
"""

_tool = {}                         # 夹爪中心相对末端连杆的偏移（机型配置给的），圆弧由模型看到的那个点来走
_last = {}                         # 最近一次下发的动作若是 arc：轴、起点、角度；只给紧接着的那次决策用


def enabled():
    return os.environ.get("A2A_ARC", "0") == "1"


# ---------------------------------------------------------------- geometry
def _unit(v):
    n = math.sqrt(sum(x * x for x in v))
    return [x / n for x in v]


def _cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def _dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def rotate(v, k, th):
    """v turned by th about the unit axis k"""
    c, s, kv, d = math.cos(th), math.sin(th), _cross(k, v), _dot(k, v) * (1 - math.cos(th))
    return [x * c + y * s + z * d for x, y, z in zip(v, kv, k)]


def quat_turn(q, k, th):
    """xyzw orientation q turned by th about the unit axis k (base frame)"""
    s = math.sin(th / 2)
    x1, y1, z1, w1 = k[0] * s, k[1] * s, k[2] * s, math.cos(th / 2)
    x2, y2, z2, w2 = q
    return [w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2, w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2, w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2]


def pose_at(start, arc, f):
    """hand pose after the fraction f of the arc"""
    p, k = arc["axis_point"], arc["axis"]
    r = rotate([a - b for a, b in zip(start[:3], p)], k, arc["angle_rad"] * f)
    return [a + b for a, b in zip(p, r)] + quat_turn(start[3:7], k, arc["hand_angle_rad"] * f)


def tool_shift(pose, side, back=False):
    """end-effector link pose <-> pose of the point the model sees as the hand (gripper centre)"""
    tc = _tool.get("centre")
    return list(pose) if tc is None else list(tc.convert(list(pose), side, inverse=back))


def radius(start, arc):
    d = [a - b for a, b in zip(start[:3], arc["axis_point"])]
    h = _dot(d, arc["axis"])
    return math.sqrt(sum((a - h * k) ** 2 for a, k in zip(d, arc["axis"])))


def turned(start, now, arc):
    """angle (rad) the point moved about the axis, on the side of the commanded direction when it passed half a turn"""
    k, p = arc["axis"], arc["axis_point"]

    def flat(q):
        d = [a - b for a, b in zip(q[:3], p)]
        h = _dot(d, k)
        return [a - h * b for a, b in zip(d, k)]
    u, v = flat(start), flat(now)
    if _dot(u, u) < 1e-6 or _dot(v, v) < 1e-6:
        return 0.0
    th = math.atan2(_dot(_cross(u, v), k), _dot(u, v))
    if arc["angle_rad"] * th < 0 and abs(arc["angle_rad"]) + abs(th) > math.pi:
        th += math.copysign(2 * math.pi, arc["angle_rad"])
    return th


def profile(length_s):
    """s(t) in 0..1 for a move of length_s at full speed, with RAMP_S constant-acceleration ends -> (duration, function)"""
    ramp = min(RAMP_S, length_s)
    total = length_s + ramp

    def s(t):
        t = min(max(t, 0.0), total)
        v = 1.0 / length_s
        if t < ramp:
            return v * t * t / (2 * ramp)
        if t > total - ramp:
            return 1.0 - v * (total - t) ** 2 / (2 * ramp)
        return v * (t - ramp / 2)
    return total, s


# ---------------------------------------------------------------- compiler
def parse(raw):
    from agent2act.domain.models import ContractError, number, vector
    if not isinstance(raw, dict) or set(raw) - KEYS or not {"arm", "axis_point", "axis", "angle_rad"} <= set(raw):
        raise ContractError("arc needs arm, axis_point, axis, angle_rad and optionally hand_angle_rad")
    if raw["arm"] not in ("left", "right"):
        raise ContractError("arc.arm must be left or right")
    axis = vector(raw["axis"], 3, "arc.axis")
    if _dot(axis, axis) < 1e-6:
        raise ContractError("arc.axis must not be zero")
    angle = number(raw["angle_rad"], "arc.angle_rad")
    hand = raw.get("hand_angle_rad")
    hand = None if hand is None else number(hand, "arc.hand_angle_rad")
    if not 1e-3 < abs(angle) <= MAX_ANGLE + 1e-9 or abs(hand or 0.0) > MAX_ANGLE + 1e-9:
        raise ContractError(f"arc.angle_rad must be nonzero, and both arc angles within {MAX_ANGLE:.3f} rad")
    return {"arm": raw["arm"], "axis_point": vector(raw["axis_point"], 3, "arc.axis_point"), "axis": _unit(axis),
            "angle_rad": angle, "hand_angle_rad": hand}


def follow(self, arc, start, q, body, travel):
    """joint knots along the arc as far as the arm gets -> (knots, number of steps of the whole arc, why it ended)"""
    side = arc["arm"]
    turn = max(abs(arc["angle_rad"]), abs(arc["hand_angle_rad"]))
    n = max(2, math.ceil(travel / SUB_M), math.ceil(turn / SUB_RAD))
    knots, why = [list(q)], ""
    for i in range(1, n + 1):
        got, error, _ = self.ik._search(tool_shift(pose_at(start, arc, i / n), side, True), list(knots[-1]), body, side)
        if not self.ik._converged(error):
            at = [f"{side}_arm_joint{k}" for k, j in enumerate(self.ik.indices[side], 1)
                  if min(got[j] - self.ik.bounds[j][0], self.ik.bounds[j][1] - got[j]) < 1e-3]
            why = "the arm cannot reach the next part of the circle in this hand orientation" + (
                f" (joints at their limits: {', '.join(at)})" if at else "")
            break
        if max(abs(a - b) for a, b in zip(got, knots[-1])) > MAX_JUMP:
            why = "the arm would have to change its elbow posture on the way"
            break
        knots.append(list(got))
    return knots, n, why


def compile_arc(self, observation, waypoint, motion_frame):
    """self: UrdfJointMotion"""
    from agent2act.adapters.telemetry import record_artifact
    from agent2act.domain.actions import hold_chunk
    from agent2act.domain.errors import LocalIKConvergenceError
    from agent2act.domain.models import ContractError, vector
    from agent2act.domain.validation import ActionValidator
    if motion_frame != self.fk.frame:
        raise ContractError("local IK requires the configured frame")
    extra = set(waypoint) - {FIELD, "grippers", "duration_s"}
    if extra:
        raise ContractError(f"an arc waypoint accepts only grippers besides arc, not {sorted(extra)}")
    arc = parse(waypoint[FIELD])
    self.fk.check_observation(observation)
    q, _ = self._bounded_start(observation)
    template = hold_chunk(observation, self.spec, steps=1)
    body = list(template.body[0]) if template.body else list(observation.body or [])
    side, dt = arc["arm"], self.spec.dt_s
    start = tool_shift(self.fk.poses(q, body)[side], side)
    r = radius(start, arc)
    if r > MAX_RADIUS:
        raise ContractError(f"arc.axis_point is {r:.2f} m from the {side} hand; at most {MAX_RADIUS} m")
    travel = r * abs(arc["angle_rad"])
    best = None
    for hand in ([arc["hand_angle_rad"]] if arc["hand_angle_rad"] is not None else [arc["angle_rad"] * v for v in AUTO_TURN]):
        got = follow(self, {**arc, "hand_angle_rad": hand}, start, q, body, travel)
        if best is None or (len(got[0]) - 1) / got[1] > (len(best[0]) - 1) / best[1] + 0.02:
            best, chosen = got, hand
        if len(got[0]) - 1 == got[1]:
            break
    knots, n, why = best
    arc = {**arc, "hand_angle_rad": chosen, "hand_angle_chosen": arc["hand_angle_rad"] is None}
    turn = max(abs(arc["angle_rad"]), abs(chosen))
    m = len(knots) - 1
    reachable = arc["angle_rad"] * m / n
    if m < n and abs(reachable) < min(MIN_RAD, 0.5 * abs(arc["angle_rad"])):
        raise LocalIKConvergenceError(f"arc: only {abs(reachable):.2f} of {abs(arc['angle_rad']):.2f} rad is possible with the {side} arm: "
                                      f"{why}; no motion issued")
    if m == 0:
        raise LocalIKConvergenceError(f"arc: {why}; no motion issued")
    f = m / n
    total, s = profile(max(travel * f / SPEED, turn * f / TURN_SPEED, dt))
    steps, settle = math.ceil(total / dt - 1e-9), math.ceil(SETTLE_S / dt - 1e-9)
    if steps + settle > self.spec.max_chunk_steps:
        raise ContractError(f"arc of {travel * f:.2f} m hand travel takes {total:.1f} s, more than the "
                            f"{self.spec.max_chunk_steps * dt:.1f} s one action may last; split it")
    chunk = hold_chunk(observation, self.spec, steps=steps + settle)
    nl = len(self.spec.left_joints)
    for k in range(steps + settle):
        u = s((k + 1) * dt) * m
        i = min(int(u), m - 1)
        row = [a + (b - a) * (u - i) for a, b in zip(knots[i], knots[i + 1])]
        chunk.left_arm[k], chunk.right_arm[k] = row[:nl], row[nl:]
    chunk.kind, chunk.frame = "JOINT_ABS", self.fk.frame
    if waypoint.get("grippers") is not None:
        g = list(vector(waypoint["grippers"], 2, "waypoint grippers"))
        chunk.grippers = [list(g) for _ in range(steps + settle)]
    chunk.metadata.update(
        compiler=COMPILER, motion_steps=steps, target_hold_steps=settle,
        arc={**arc, "start": list(start), "radius_m": round(r, 4), "issued_rad": round(reachable, 4),
             "limited": why if m < n else ""})
    ActionValidator(self.spec).validate(chunk, observation)
    record_artifact("motion-arc", {"arc": chunk.metadata["arc"], "steps": steps, "waypoint": dict(waypoint)})
    return chunk


# ---------------------------------------------------------------- early stop, used by the bridges
class StopRule:
    """Watches one arc while its rows are played. check() gets, after each short part, the largest |target - measured| joint
    angle of the moving arm and the gripper closure (0 open .. 1 closed), and returns None / "blocked" / "slipped"."""
    LAG = 0.03                     # rad; 12-16 微波炉门：正常拉门（含拉开门闩）最大 0.007，顶住东西时 100 N 以上的中位数是 0.016 并继续涨
    PARTS = 2                      # in a row
    FULL, HELD = 0.985, 0.96       # closure: nothing between the fingers / something was

    def __init__(self, closed):
        self.closed, self.held, self.lag_n, self.full_n, self.max_lag = closed, False, 0, 0, 0.0

    def check(self, lag, closure):
        self.max_lag = max(self.max_lag, lag)
        self.lag_n = self.lag_n + 1 if lag > self.LAG else 0
        if self.closed:
            self.held = self.held or closure < self.HELD
            self.full_n = self.full_n + 1 if self.held and closure > self.FULL else 0
        return "blocked" if self.lag_n >= self.PARTS else "slipped" if self.full_n >= self.PARTS else None


# ---------------------------------------------------------------- wiring
def result_state(end_pose, stop):
    """states for the decision right after an arc; end_pose: the measured states.end_pose"""
    if not _last:
        return {}
    arc, side = _last, _last["arm"]
    node = (end_pose or {}).get("base_link", end_pose or {})
    node = node.get(side + "_arm") or node.get(side)
    pos = node.get("position") if isinstance(node, dict) else node
    if not pos:
        return {}
    code = int(stop[0]) if stop else 0
    if code == 0 and arc["limited"]:
        code = STOP["reach"]
    out = {"arc_result": [round(arc["angle_rad"], 3), round(turned(arc["start"], pos, arc), 3)], "arc_stop": [code]}
    return {**out, "arc_limit": arc["limited"]} if code == STOP["reach"] else out


def _patch_compiler():
    """each compiler instance, not the class: tools/r1pro/a2a/torso.py rewrites the class method from its source"""
    import agent2act.adapters.motion.urdf_joint as U
    init = U.UrdfJointMotion.__init__

    def with_arc(self, *a, **k):
        init(self, *a, **k)
        plain = self.generate

        def generate(observation, decision):
            motion = decision.motion
            way = motion.get("waypoints") if isinstance(motion, dict) else None
            if not isinstance(way, list) or not any(isinstance(w, dict) and FIELD in w for w in way):
                return plain(observation, decision)
            if len(way) != 1:
                raise U.ContractError("arc must be the only waypoint of its decision")
            return compile_arc(self, observation, way[0], motion["frame"])
        self.generate = generate

    U.UrdfJointMotion.__init__ = with_arc


def _patch_router():
    """an arc is issued whole: execute_steps would cut it after 1.5 s"""
    import agent2act.application.routing as R
    cls = next(c for c in vars(R).values() if isinstance(c, type) and "step_limit" in vars(c) and "generate" in vars(c))
    limit, gen, reset = cls.step_limit, cls.generate, cls.reset

    def generate(self, observation, decision):
        chunk = gen(self, observation, decision)
        is_arc = chunk.metadata.get("compiler") == COMPILER
        self._arc_steps = chunk.steps if is_arc else 0
        _last.clear()
        if is_arc:
            _last.update(chunk.metadata["arc"])
        return chunk

    def step_limit(self, mode):
        return max(limit(self, mode), getattr(self, "_arc_steps", 0) if mode == "motion" else 0)

    def reset_arc(self):
        _last.clear()
        self._arc_steps = 0
        reset(self)

    cls.generate, cls.step_limit, cls.reset = generate, step_limit, reset_arc


def _patch_prompt():
    import agent2act.adapters.planners.motion_context as M
    import agent2act.adapters.planners.responses as P
    init = P.ResponsesPlanner.__init__

    def with_tool(self, *a, **k):
        init(self, *a, **k)
        _tool["centre"] = self._tool_center

    P.ResponsesPlanner.__init__ = with_tool
    keep, normalize, text = M._with_waist_control, P._normalize_motion_decision, P.ResponsesPlanner._context_instructions

    def with_arc(result, execution):
        states = dict(result["states"])
        out = keep(result, execution)
        kept = {k: states[k] for k in ("arc_result", "arc_stop", "arc_limit") if k in states}
        out["states"].update(kept or result_state(states.get("end_pose"), states.get("arc_stopped")))
        return out

    def drop_null(data, *a, **k):
        motion = data.get("motion") if isinstance(data, dict) else None
        for field in ("candidates", "waypoints"):
            for w in (motion.get(field) or []) if isinstance(motion, dict) and isinstance(motion.get(field), list) else []:
                if isinstance(w, dict) and w.get(FIELD, 0) is None:
                    w.pop(FIELD)
        return normalize(data, *a, **k)

    def instructions(self, *a, **k):
        return (INSTRUCTIONS if self._prompt_profile == "motion" else "") + text(self, *a, **k)

    M._with_waist_control, P._normalize_motion_decision = with_arc, drop_null
    P.ResponsesPlanner._context_instructions = instructions


def install() -> bool:
    if not enabled():
        return False
    _patch_compiler()
    _patch_router()
    _patch_prompt()
    print("a2a_arc: arc motion installed", flush=True)
    return True
