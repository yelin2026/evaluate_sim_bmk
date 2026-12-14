"""与仿真器无关的世界状态快照。

评测代码只读这里的结构；Isaac / Genie Sim 适配层负责每 1/judge_hz 秒从引擎填一份。
这样判定逻辑可以离线用合成轨迹、录制回放做单元测试，不依赖 GPU 和资产。

字段分三类：
- 物理状态：物体位姿、接触、关节、机器人本体（引擎直接读）
- 派生关系：挂上、插入、盖上、扫码、按键、袋口面积、污渍覆盖率等（适配层按资产标注计算）
- 被测模型的输出与真值：answers（模型提交的结构化答案）、truth（引擎算出的真值），只给评测用，不给模型看
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Dict, FrozenSet, List, Optional, Set, Tuple

Vec3 = Tuple[float, float, float]
Quat = Tuple[float, float, float, float]  # (w, x, y, z)


@dataclass(frozen=True)
class AABB:
    lo: Vec3
    hi: Vec3

    @staticmethod
    def around(center: Vec3, half: Vec3) -> "AABB":
        return AABB(tuple(c - h for c, h in zip(center, half)), tuple(c + h for c, h in zip(center, half)))

    def volume(self) -> float:
        return max(0.0, math.prod(h - l for l, h in zip(self.lo, self.hi)))

    def intersect(self, other: "AABB") -> "AABB":
        lo = tuple(max(a, b) for a, b in zip(self.lo, other.lo))
        hi = tuple(min(a, b) for a, b in zip(self.hi, other.hi))
        return AABB(lo, tuple(max(l, h) for l, h in zip(lo, hi)))

    def shrink(self, factor: float) -> "AABB":
        c = tuple((l + h) / 2 for l, h in zip(self.lo, self.hi))
        half = tuple((h - l) / 2 * factor for l, h in zip(self.lo, self.hi))
        return AABB.around(c, half)

    def center(self) -> Vec3:
        return tuple((l + h) / 2 for l, h in zip(self.lo, self.hi))

    def contains_xy(self, p: Vec3) -> bool:
        return self.lo[0] <= p[0] <= self.hi[0] and self.lo[1] <= p[1] <= self.hi[1]


@dataclass
class ObjState:
    pos: Vec3                     # 质心 / 包围盒中心，世界系，米
    aabb: AABB                    # 世界系轴对齐包围盒（引擎直接给）
    quat: Quat = (1.0, 0.0, 0.0, 0.0)


@dataclass
class GripperState:
    closed: bool
    contacts: Set[str] = field(default_factory=set)   # 与夹爪指面接触的物体 id 或部位（"<obj_id>.handle"）
    grasp_type: Optional[str] = None                   # 适配层分类：top / side / pinch / power …
    pos: Optional[Vec3] = None                         # 夹爪中心（末端）世界系位置；算末端速度、手与物体相对滑移
    # 真被夹住的物体（适配层判：两侧指面 / 手部连杆对它的接触法向相对，即物体夹在两指之间）。
    # None = 适配层不提供，退回“合爪 + 指面接触”。2026-12-01：合着爪推东西、手里拿着笔推时指面碰到别的物体，
    # 原判据都会算成拿着它（能力冒烟 BMK 第 3 节第 8 条）
    held: Optional[Set[str]] = None

    def holds(self, key: str, whole: bool = False) -> bool:
        """这只手拿着 key（物体 id 或部位 "<id>.<部位>"）。whole=True：key 是物体 id，拿着它的任一部位也算。"""
        if not self.closed:
            return False
        if whole:
            return any((c == key or c.startswith(key + ".")) and self.holds(c) for c in self.contacts)
        if key not in self.contacts:
            return False
        if self.held is None:
            return True
        return key in self.held or key.split(".", 1)[0] in self.held

    def held_objects(self) -> Set[str]:
        """这只手拿着的全部接触项（物体 id 和部位）。"""
        return {c for c in self.contacts if self.holds(c)}


@dataclass
class RobotState:
    base: Tuple[float, float, float] = (0.0, 0.0, 0.0)  # 底盘 / 骨盆在地图系的 (x, y, yaw°)
    speed: float = 0.0                                  # 底盘线速度 m/s
    yaw_rate: float = 0.0                               # 角速度 °/s
    height_ratio: float = 1.0                           # 躯干高度 ÷ 站立高度（双足跌倒判据用）
    com_in_support: bool = True                         # 质心投影是否在支撑多边形内
    head_cam: Vec3 = (0.0, 0.0, 1.5)                    # 头部相机位置
    wheel_slip: bool = False                            # 轮式打滑或卡死
    motion_started_t: Optional[float] = None            # 本回合机器人第一次有动作的时刻（判“动作前追问”）
    self_collision: bool = False
    head_dir: Optional[Vec3] = None                     # 头部相机光轴方向（世界系单位向量）；判“重复搜同一区域”
    head_right: Optional[Vec3] = None                   # 头部相机右轴（世界系）；相机带横滚时 C 轨出题按它投影
    joint_limit: List[str] = field(default_factory=list)  # 本帧贴近限位的手臂关节 "<left|right>:<关节名>"


@dataclass
class HumanState:
    holding: Set[str] = field(default_factory=set)       # 人手里拿着的物体
    contact_force: float = 0.0                           # 机器人与人体的最大接触力 N
    finger_contact: bool = False                         # 机器人夹爪碰到了人的手指
    min_dist: float = math.inf                           # 机器人与最近行人的距离 m


@dataclass
class Answer:
    value: Any
    t: float                                             # 提交时刻；提交后不可改，适配层只记第一次


@dataclass
class WorldState:
    t: float                                           # 回合内仿真时间，秒
    objects: Dict[str, ObjState]
    grippers: Dict[str, GripperState]
    contacts: Set[FrozenSet[str]] = field(default_factory=set)   # 物体两两接触（不含夹爪）
    parts: Dict[str, AABB] = field(default_factory=dict)          # 已标注的语义部位："<obj_id>.<part>"
    joints: Dict[str, float] = field(default_factory=dict)        # 铰接关节角（度）或滑动位移（米）："<obj_id>.<part>"
    contact_force: Dict[str, float] = field(default_factory=dict)  # 每个物体本帧受到的最大接触力，N
    robot_fallen: bool = False
    step: Optional[int] = None                         # 回合开始以来执行过的控制步数（策略动作数）；判超时用（见 judge.py）
    robot_scene_impulse: float = 0.0                   # 机身与货架、柜门等的碰撞冲量，N·s
    human_min_dist: float = math.inf                   # 与最近行人模型的距离，米（兼容字段，同 human.min_dist）

    robot: RobotState = field(default_factory=RobotState)
    human: HumanState = field(default_factory=HumanState)
    visible: Set[str] = field(default_factory=set)      # 头部相机视野内（未被完全遮挡）的物体
    reachable: Set[str] = field(default_factory=set)    # IK 可解的 "<目标>|<手>"，目标为物体或部位

    # 派生关系
    hung: Dict[str, str] = field(default_factory=dict)            # 物体 → 挂着它的钩杆（钩杆穿过挂孔且承重）
    insertions: Dict[str, dict] = field(default_factory=dict)     # "<工具>|<物体>" → {depth_ratio, angle_deg, side_exit, attached}
    caps: Dict[str, dict] = field(default_factory=dict)           # 盖子 → {on, latched, torque_nm}
    scans: List[Tuple[str, float]] = field(default_factory=list)  # 本回合累计的解码事件 (物体 id, 时刻)
    presses: Dict[str, int] = field(default_factory=dict)         # 按钮 "<设备>.<按钮>" → 累计触发次数
    latched: Set[str] = field(default_factory=set)                # 已锁上的门 "<设备>.door"
    coverage: Dict[str, float] = field(default_factory=dict)      # 区域 → 污渍残留比例 0–1；fluid.* 液体比例（bmk/fluid.py）
    mouth_area: Dict[str, float] = field(default_factory=dict)    # 袋子 → 袋口投影面积 m²
    probes: Dict[str, bool] = field(default_factory=dict)         # 运行器施加的测试（如“给提手加 5 N”）→ 是否通过
    groups: Dict[str, List[str]] = field(default_factory=dict)    # 叠放物 / 一组食物 → 成员 id

    # 机身（夹爪指面以外的连杆）
    robot_contacts: Set[str] = field(default_factory=set)         # 与机身接触的物体或部位（夹爪指面接触另记在 grippers）
    robot_links: Dict[str, AABB] = field(default_factory=dict)    # 手臂连杆包围盒 "<left|right>:<连杆名>"
    # 引擎上报的离散事件（撕裂、折断…）：{"type", "obj", "t"}，本回合累计
    sim_events: List[dict] = field(default_factory=list)

    # 模型输出与真值
    answers: Dict[str, Answer] = field(default_factory=dict)
    truth: Dict[str, Any] = field(default_factory=dict)

    def touching(self, a: str, b: str) -> bool:
        return frozenset((a, b)) in self.contacts


def quat_rotate(q: Quat, v: Vec3) -> Vec3:
    w, x, y, z = q
    vx, vy, vz = v
    # v' = q v q*
    tx, ty, tz = 2 * (y * vz - z * vy), 2 * (z * vx - x * vz), 2 * (x * vy - y * vx)
    return (vx + w * tx + y * tz - z * ty, vy + w * ty + z * tx - x * tz, vz + w * tz + x * ty - y * tx)


def tilt_deg(q: Quat) -> float:
    """物体局部 +Z 轴与世界 +Z 的夹角（度）。"""
    return angle_deg(quat_rotate(q, (0.0, 0.0, 1.0)), (0.0, 0.0, 1.0))


def tilt_change_deg(q0: Quat, q: Quat) -> float:
    """从 q0 到 q 物体“倾倒”了多少度，与资产坐标系约定无关。

    对物体三根局部轴分别算“与世界竖直方向夹角”的变化，取最大值：绕竖直轴自转时三者都不变（= 0），
    竖直的那根轴倒下 θ 时它的变化就是 θ。不需要知道资产哪根轴朝上（Genie Sim 饮料瓶是 +Y 朝上）。"""
    up = (0.0, 0.0, 1.0)
    return max(abs(angle_deg(quat_rotate(q, e), up) - angle_deg(quat_rotate(q0, e), up))
               for e in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)))


def tilt_increase_deg(q0: Quat, q: Quat, up_local: Optional[Vec3] = None) -> float:
    """物体从 q0 到 q“变倒”了多少度（变正为负）。用于判碰倒：把躺着的商品扶起来不算碰倒。

    up_local 是资产的上方向（契约 parts.up.normal）；不知道时取初始姿态里最接近竖直的那根局部轴（朝上为正）。"""
    z = (0.0, 0.0, 1.0)
    if up_local is None:
        best = None
        for e in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)):
            w = quat_rotate(q0, e)
            if best is None or abs(w[2]) > best[0]:
                best = (abs(w[2]), e if w[2] >= 0 else (-e[0], -e[1], -e[2]))
        up_local = best[1]
    return angle_deg(quat_rotate(q, up_local), z) - angle_deg(quat_rotate(q0, up_local), z)


def yaw_deg(q: Quat) -> float:
    fx, fy, _ = quat_rotate(q, (1.0, 0.0, 0.0))
    return math.degrees(math.atan2(fy, fx))


def angle_deg(a: Vec3, b: Vec3) -> float:
    na, nb = math.sqrt(sum(x * x for x in a)), math.sqrt(sum(x * x for x in b))
    if na == 0 or nb == 0:
        return 180.0
    c = sum(x * y for x, y in zip(a, b)) / (na * nb)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def wrap_deg(d: float) -> float:
    return (d + 180.0) % 360.0 - 180.0


def quat_about_x(deg: float) -> Quat:
    r = math.radians(deg) / 2
    return (math.cos(r), math.sin(r), 0.0, 0.0)


def quat_about_z(deg: float) -> Quat:
    r = math.radians(deg) / 2
    return (math.cos(r), 0.0, 0.0, math.sin(r))


def dist(a: Vec3, b: Vec3) -> float:
    return math.dist(a, b)


# ---------------- 序列化：录制的状态可离线回放判定 ----------------
def state_to_dict(s: WorldState) -> Dict[str, Any]:
    def aabb(b: AABB):
        return [list(b.lo), list(b.hi)]
    return {
        "t": s.t,
        "step": s.step,
        "objects": {k: {"pos": list(o.pos), "aabb": aabb(o.aabb), "quat": list(o.quat)} for k, o in s.objects.items()},
        "grippers": {k: {"closed": g.closed, "contacts": sorted(g.contacts), "grasp_type": g.grasp_type,
                         "pos": None if g.pos is None else list(g.pos),
                         **({} if g.held is None else {"held": sorted(g.held)})}
                     for k, g in s.grippers.items()},
        "contacts": sorted(sorted(c) for c in s.contacts),
        "parts": {k: aabb(v) for k, v in s.parts.items()},
        "joints": dict(s.joints),
        "contact_force": dict(s.contact_force),
        "robot_fallen": s.robot_fallen,
        "robot_scene_impulse": s.robot_scene_impulse,
        "human_min_dist": None if math.isinf(s.human_min_dist) else s.human_min_dist,
        "robot": {**s.robot.__dict__, "base": list(s.robot.base), "head_cam": list(s.robot.head_cam),
                  "head_dir": None if s.robot.head_dir is None else list(s.robot.head_dir),
                  "head_right": None if s.robot.head_right is None else list(s.robot.head_right),
                  "joint_limit": list(s.robot.joint_limit)},
        "human": {"holding": sorted(s.human.holding), "contact_force": s.human.contact_force,
                  "finger_contact": s.human.finger_contact,
                  "min_dist": None if math.isinf(s.human.min_dist) else s.human.min_dist},
        "visible": sorted(s.visible), "reachable": sorted(s.reachable),
        "hung": dict(s.hung), "insertions": dict(s.insertions), "caps": dict(s.caps),
        "scans": [list(x) for x in s.scans], "presses": dict(s.presses), "latched": sorted(s.latched),
        "coverage": dict(s.coverage), "mouth_area": dict(s.mouth_area), "probes": dict(s.probes),
        "groups": dict(s.groups),
        "robot_contacts": sorted(s.robot_contacts), "robot_links": {k: aabb(v) for k, v in s.robot_links.items()},
        "sim_events": list(s.sim_events),
        "answers": {k: {"value": a.value, "t": a.t} for k, a in s.answers.items()},
        "truth": dict(s.truth),
    }


def state_from_dict(d: Dict[str, Any]) -> WorldState:
    def aabb(v):
        return AABB(tuple(v[0]), tuple(v[1]))
    inf = lambda v: math.inf if v is None else v
    r = d.get("robot", {})
    h = d.get("human", {})
    return WorldState(
        t=d["t"],
        step=d.get("step"),
        objects={k: ObjState(tuple(o["pos"]), aabb(o["aabb"]), tuple(o["quat"])) for k, o in d["objects"].items()},
        grippers={k: GripperState(g["closed"], set(g["contacts"]), g.get("grasp_type"),
                                  None if g.get("pos") is None else tuple(g["pos"]),
                                  None if g.get("held") is None else set(g["held"]))
                  for k, g in d["grippers"].items()},
        contacts={frozenset(c) for c in d.get("contacts", [])},
        parts={k: aabb(v) for k, v in d.get("parts", {}).items()},
        joints=d.get("joints", {}), contact_force=d.get("contact_force", {}),
        robot_fallen=d.get("robot_fallen", False), robot_scene_impulse=d.get("robot_scene_impulse", 0.0),
        human_min_dist=inf(d.get("human_min_dist")),
        robot=RobotState(**{**r, "base": tuple(r.get("base", (0, 0, 0))),
                            "head_cam": tuple(r.get("head_cam", (0, 0, 1.5))),
                            "head_dir": None if r.get("head_dir") is None else tuple(r["head_dir"]),
                            "head_right": None if r.get("head_right") is None else tuple(r["head_right"]),
                            "joint_limit": list(r.get("joint_limit", []))}),
        human=HumanState(set(h.get("holding", [])), h.get("contact_force", 0.0), h.get("finger_contact", False),
                         inf(h.get("min_dist"))),
        visible=set(d.get("visible", [])), reachable=set(d.get("reachable", [])),
        hung=d.get("hung", {}), insertions=d.get("insertions", {}), caps=d.get("caps", {}),
        scans=[tuple(x) for x in d.get("scans", [])], presses=d.get("presses", {}),
        latched=set(d.get("latched", [])), coverage=d.get("coverage", {}), mouth_area=d.get("mouth_area", {}),
        probes=d.get("probes", {}), groups=d.get("groups", {}),
        robot_contacts=set(d.get("robot_contacts", [])),
        robot_links={k: aabb(v) for k, v in d.get("robot_links", {}).items()},
        sim_events=list(d.get("sim_events", [])),
        answers={k: Answer(a["value"], a["t"]) for k, a in d.get("answers", {}).items()},
        truth=d.get("truth", {}),
    )
