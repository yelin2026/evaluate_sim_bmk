"""Opus 5.5 + 技能的 Agent 推理服务（被测：大模型 Agent；底层动作由读真值的脚本技能执行，不是端到端策略）。

Genie Sim 每次要动作时连到这里：
- 有技能在执行：按技能的状态机出一段动作（EEF_ABS 末端位姿 + 夹爪；移动底盘的机器人加 wheels 位移），立即返回；
- 没有技能在执行（刚开始、上一个技能结束）：调一次无界面 Claude Code（模型 claude-opus-5-5，实验账号令牌，
  见 /home/yelin/codes/rax 的 claude-login 做法），给它任务指令、头部 / 腕部相机画面、场景物体列表、上一步结果，
  它回一个技能调用（一行 JSON）。等决策期间仿真暂停（Genie Sim 的推理客户端阻塞等回复）。

技能（坐标都是机器人 base_link 系，米：x 前、y 左、z 上）：
  pick {object, arm}            从上往下抓起物体并抬高（另一个窗口验证过的抓取状态机）
  place {arm, on | xyz}         把手里的东西放到某个物体上方 / 某坐标，松手、抬手
  move_ee {arm, dx, dy, dz}     末端相对移动
  gripper {arm, action}         open / close
  move_base {dx, dy, dyaw_deg}  移动底盘（只有带底盘的机器人）
  waist {index, delta_rad}      转腰（有腰部关节的机器人）
  done {success, summary}       宣布完成（评测按仿真真值核对，不以自报为准）

物体位置来自评测钩子写的目标文件（BMK_TARGET_FILE：物体中心 / 尺寸 / 姿态、夹爪中心 / 姿态、底座位姿），
属于“真值目标”辅助（设计文档 O1）：被测 Agent 仍要自己从画面和指令判断拿哪个、放哪里。

  .venv_agent/bin/python tools/agent_server.py --port 18998 --targets-file out/agent_work/<回合>/targets.json \\
      --work out/agent_work/<回合> --max-decisions 20
"""
import argparse
import json
import os
import re
import subprocess
import time
from pathlib import Path

import msgpack
import numpy as np
from scipy.spatial.transform import Rotation as R, Slerp
from websockets.sync.server import serve

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18998)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--work", required=True, help="存决策用的画面、对话记录")
ap.add_argument("--model", default="claude-opus-5-5")
ap.add_argument("--token-file", default="~/.config/robodojo/claude-experiment.token")
ap.add_argument("--claude-home", default=str(Path(__file__).resolve().parent.parent / "out/agent_claude_home"))
ap.add_argument("--decider", choices=["claude", "scripted"], default="claude", help="scripted：不调模型，只抓第一个物体再结束（测链路）")
ap.add_argument("--script", default="", help="--decider scripted 时按顺序执行的技能列表（JSON），用于可复现地测技能")
ap.add_argument("--max-decisions", type=int, default=20)
ap.add_argument("--instruction", default="", help="覆盖 Genie Sim 任务自带的指令（按规格卡评测感知 / 作答类原子操作时用卡里的说法）")
ap.add_argument("--answer-file", default="", help="结构化作答文件（bmk/answers.py）；缺省与 --targets-file 同目录的 answers.jsonl，和评测钩子的缺省一致")
ap.add_argument("--max-skill-steps", type=int, default=40)
ap.add_argument("--chunk", type=int, default=5)
ap.add_argument("--latency", type=float, default=0.3)
ap.add_argument("--closed", type=float, default=0.0)
ap.add_argument("--open", type=float, default=-0.785)
ap.add_argument("--gain", type=float, default=0.8)
ap.add_argument("--max-step", type=float, default=0.05)
ap.add_argument("--tol", type=float, default=0.012)
ap.add_argument("--ik-events", default="", help="钩子记录逆解不收敛的文件（BMK_SOFT_IK）：技能执行中出现就中止该技能，告诉模型够不着")
ap.add_argument("--base-movable", action="store_true", help="底盘能动（G2 · 90d 的 WBC 任务）；不给时 move_base 直接拒绝")
ap.add_argument("--grasp-dz", type=float, default=0.0, help="抓取点相对物体中心的高度偏移（补货任务实测 -0.015 抓得牢）")
ap.add_argument("--obs", choices=["o1", "e1", "v1"], default="o1",
                help="回给模型的观测。o1：给物体中心 / 尺寸 / 倾斜、夹爪中心与接触、技能报告里的坐标（成绩带特权信息）；"
                     "e1：模型只看相机画面、物体 id 列表和技能的结构化结果（成功 / 失败原因），真值只在技能执行器内部用；"
                     "v1：只看相机画面，连物体 id 列表也不给（感知类卡：计数 / 找物 / 指代，否则模型照列表数就泄露了答案）；"
                     "要用物体 id 的技能（pick / place / upright）在这一档不能用，能用 head / waist 转头转腰去看、move_ee / gripper、answer、done")
ap.add_argument("--oracle", default="", help="诊断层真值替换开关（逗号分隔）：O1 真值目标（提示里直接给目标物体 id 和坐标）、"
                "O3 真值接触位姿（pick / place / upright 的抓法、放置点、手腕姿态换成参考解的）、O4 真值子目标序列（提示里给参考步骤）；"
                "O2 真值站位、O5 特权控制器由 tools/oracle_bench.sh 在仿真一侧实现（底座前移量 / 直接跑参考脚本）")
ap.add_argument("--bindings", default="", help="回合绑定 JSON（BMK_BINDINGS）：O1 用它找目标物体")
ap.add_argument("--reference", default="", help="参考解 JSON（specs/diagnosis/reference/<任务>.json）：O3、O4 用")
a = ap.parse_args()
# 真值用在哪（写进 agent_log 的 config 事件和 work/privileged.json，成绩单据此注明档位）
PRIV = {"obs_level": a.obs,
        "executor_uses": ["object_pose", "object_size", "object_rot", "gripper_pose", "gripper_contacts", "base_pose"],
        "model_sees": (["object_center", "object_size", "object_tilt", "gripper_center", "gripper_contacts",
                        "skill_report_coordinates"] if a.obs == "o1" else []),
        "model_sees_always": ["camera_images"] + ([] if a.obs == "v1" else ["object_ids"])
                             + ["skill_result_structured", "own_gripper_open_closed"]}
ORACLES = {o.strip().upper() for o in a.oracle.split(",") if o.strip()}
BINDINGS = json.loads(a.bindings) if a.bindings else {}
REF = json.loads(Path(a.reference).read_text(encoding="utf-8")) if a.reference else None
if ORACLES & {"O3", "O4"} and not REF:
    raise SystemExit("O3 / O4 要给 --reference 参考解")
PRIV["oracles"] = sorted(ORACLES)
V1_REFUSED = {"pick", "place", "upright"}      # 要写物体 id 的技能：v1 档不给 id，模型也就没法指定
WORK = Path(a.work)
WORK.mkdir(parents=True, exist_ok=True)
LOG = WORK / "agent_log.jsonl"


def log(**kw):
    kw["wall"] = round(time.time(), 2)
    with open(LOG, "a", encoding="utf-8") as f:
        f.write(json.dumps(kw, ensure_ascii=False, default=str) + "\n")
    print("[agent]", json.dumps(kw, ensure_ascii=False, default=str)[:300], flush=True)


def q2R(q):
    return R.from_quat(list(q))          # end_pose 的四元数是 xyzw


def R2q(r):
    return r.as_quat().tolist()


def read_targets():
    try:
        with open(a.targets_file) as f:
            return json.load(f)
    except (OSError, json.JSONDecodeError):
        return None


# ======================= 决策：无界面 Claude Code =======================
SKILLS_DOC = """可用技能（每次只回一个，坐标是机器人 base_link 系，单位米：x 向前、y 向左、z 向上）：
  {"skill":"pick","args":{"object":"<物体 id>","arm":"left|right","grasp":"top|side"}}
        抓起物体并竖直抬出容器 / 货架层。top（默认）：手指朝下从上方抓，适合篮子、台面上的东西；
        side：手指水平朝前伸过去抓，适合货架上、远处、上方没空间的东西（顶抓够不到时换 side 试）
  {"skill":"place","args":{"arm":"left|right","on":"<物体 id>"}}          把这只手里的东西放到该物体正上方并松手
  {"skill":"place","args":{"arm":"left|right","xyz":[x,y,z]}}             放到指定坐标（物体中心应到的位置）并松手
  {"skill":"place","args":{"arm":"left|right","near":"<物体 id>","side":"front|back|left|right"}}
        放到某个物体旁边、同一支撑面上（front = 朝机器人这一侧，back = 远离机器人，left / right 按机器人看过去）
        place 会慢慢往下放，碰到支撑面就松手；结束时报告落点、下落、倾斜、是否静止。物体要整个落在支撑面上，别放在边沿悬空
        可加 "wrist":"forward"：搬运时把手腕转成手指水平朝前，能往前多伸约 25 cm（货架层板这类远处、手指朝下够不到的地方用）
        可加 "upright":true：搬运途中把手里的物体转成竖直（上方向朝上）再放，手指同时转成水平朝前；横躺着拿起来的瓶子要竖着上架时用
  {"skill":"upright","args":{"object":"<物体 id>","arm":"left|right"}}     把倾倒 / 斜靠的瓶子就地扶正（手指朝前夹住瓶身、转腕到竖直、放下）；适合朝左或朝右歪的瓶子
  {"skill":"move_ee","args":{"arm":"left|right","dx":0,"dy":0,"dz":0}}     末端相对移动（单次不超过 0.3 m）
  {"skill":"gripper","args":{"arm":"left|right","action":"open|close"}}
  {"skill":"move_base","args":{"dx":0,"dy":0,"dyaw_deg":0}}               移动底盘（只有底盘可动的机器人能用）
  {"skill":"waist","args":{"index":0,"delta_rad":0.0}}                    转腰（有腰部关节的机器人）
  {"skill":"head","args":{"index":2,"delta_rad":-0.3}}                    转头（头部相机跟着转，看画面外 / 被挡住的地方）。G2：index 2 = 俯仰，
        开局低头到底（0.52），减小 = 抬头（-0.3 能看到上一层货架）；index 0 = 左右，增大 = 向左；index 1 = 侧歪，只有约 ±0.15
  {"skill":"done","args":{"success":true,"summary":"..."}}                认为任务已完成（或无法完成）时结束"""
ANSWER_DOC = """  {"skill":"answer","args":{"key":"<答案键>","value":<值>}}               提交结构化答案（不动机器人）。每个键只认第一次提交，改口无效，想清楚再交
本任务要提交的答案（评测只认这里的结构化答案，done 里的 summary 不算作答）："""


def answer_file():
    return Path(a.answer_file) if a.answer_file else Path(a.targets_file).with_name("answers.jsonl")


def answer_schema():
    """评测钩子回合开始时写的 answer_schema.json（与答案文件同目录）；没有就说明这个任务不需要作答。"""
    try:
        return json.loads(answer_file().with_name("answer_schema.json").read_text(encoding="utf-8"))
    except (FileNotFoundError, json.JSONDecodeError):
        return None


def submit_answer(key, value):
    rec = {"key": key, "value": value}
    with open(answer_file(), "a", encoding="utf-8") as f:
        f.write(json.dumps(rec, ensure_ascii=False) + "\n")
        f.flush()
        os.fsync(f.fileno())


class ClaudeDecider:
    def __init__(self):
        self.session = None
        self.env = {k: v for k, v in os.environ.items() if not k.startswith(("ANTHROPIC_", "CLAUDE_"))}
        self.env.update(CLAUDE_CODE_OAUTH_TOKEN=Path(a.token_file).expanduser().read_text().strip(),
                        CLAUDE_CONFIG_DIR=a.claude_home, PATH=os.path.expanduser("~/.local/bin") + ":" + self.env.get("PATH", ""))
        Path(a.claude_home).mkdir(parents=True, exist_ok=True)

    def ask(self, prompt):
        cmd = ["claude", "-p", prompt, "--model", a.model, "--output-format", "json",
               "--allowedTools", "Read", "--permission-mode", "dontAsk"]
        if self.session:
            cmd += ["--resume", self.session]
        t = time.time()
        p = subprocess.run(cmd, cwd=WORK, env=self.env, capture_output=True, text=True, timeout=600)
        dt = time.time() - t
        try:
            r = json.loads(p.stdout)
        except json.JSONDecodeError:
            return None, {"error": f"claude 输出不是 JSON（退出码 {p.returncode}）", "stderr": p.stderr[-400:], "secs": dt}
        self.session = r.get("session_id") or self.session
        meta = {"secs": round(dt, 1), "cost_usd": r.get("total_cost_usd"), "turns": r.get("num_turns"),
                "is_error": r.get("is_error"), "text": (r.get("result") or "")[-1500:]}
        m = re.findall(r"\{.*\}", r.get("result") or "", re.S)
        for cand in reversed(m):
            try:
                d = json.loads(cand)
                if "skill" in d:
                    return d, meta
            except json.JSONDecodeError:
                continue
        return None, {**meta, "error": "回复里没有技能 JSON"}


class ScriptedDecider:
    """测链路 / 测技能用：--script 给 JSON 技能列表时按顺序执行（不调模型，可复现），否则抓第一个物体后结束。"""
    def __init__(self):
        self.n = 0
        self.seq = json.loads(a.script) if a.script else None

    def ask(self, prompt):
        self.n += 1
        if self.seq is not None:
            d = self.seq[self.n - 1] if self.n <= len(self.seq) else {"skill": "done", "args": {"success": False, "summary": "script end"}}
            return {**d, "why": "script"}, {"secs": 0}
        tg = read_targets() or {}
        objs = list(tg.get("objects", {}))
        if self.n == 1 and objs:
            return {"skill": "pick", "args": {"object": objs[0], "arm": "right"}, "why": "scripted"}, {"secs": 0}
        return {"skill": "done", "args": {"success": False, "summary": "scripted"}, "why": "scripted"}, {"secs": 0}


# ======================= 技能 =======================
class Ctx:
    """一次推理请求里技能要用到的东西。"""
    def __init__(self, p, tg):
        ee = (p.get("states", {}).get("end_pose") or {}).get("base_link", {})
        self.cur = {s: (np.array(ee[f"{s}_arm"]["position"], dtype=float), list(ee[f"{s}_arm"]["orientation"]))
                    for s in ("left", "right") if f"{s}_arm" in ee}
        self.tg = tg or {}
        st = p.get("states", {})
        self.waist = list(st.get("waist_joint_states") or [])
        self.head = list(st.get("head_joint_states") or [])
        self.chassis = st.get("chassis_states")


CENTER_OFF = np.array([0.0, 0.0, 0.00537 + 0.14308])   # G2 URDF：end_link → gripper_base(+0.00537) → gripper_center(+0.14308)，沿末端 z


def hand_center(ctx, arm):
    g = ctx.tg.get("gripper_center", {}).get(arm)
    return np.array(g) if g is not None else ctx.cur[arm][0]


def obj_pos(ctx, oid):
    o = ctx.tg.get("objects", {}).get(oid)
    return None if o is None else np.array(o)


class Skill:
    max_steps = None

    def __init__(self, args):
        self.args = args
        self.n = 0
        self.report = ""
        self.done = False

    def move_toward(self, ctx, arm, goal, rot=None, center=True):
        """末端朝 goal 走一步。center=True：goal 是夹爪中心的目标。返回 (动作值, 误差)。
        夹爪中心在末端（arm_*_end_link）手指方向 CENTER_OFF 处（URDF）：先算这一步夹爪中心该到哪，再按要发的姿态
        倒推末端位置。原来直接把中心的位移加到末端上，转腕时中心会被甩出去（2026-11-23 实测转腕放置时超出可达 1.5 cm）"""
        ee, Ree = ctx.cur[arm][0], q2R(ctx.cur[arm][1])
        here = (ee + Ree.apply(CENTER_OFF)) if center else ee
        err = float(np.linalg.norm(goal - hand_center(ctx, arm) if center else goal - ee))
        d = goal - here
        mv = a.gain * d
        n = np.linalg.norm(mv)
        if n > a.max_step:
            mv *= a.max_step / n
        q = rot if rot is not None else ctx.cur[arm][1]
        cmd = here + mv
        if center:
            cmd = cmd - q2R(q).apply(CENTER_OFF)
        return list(cmd) + list(q), err


def contact_object(ctx, arm):
    """这只手指面正接触着的、可搬动的物体 id（钩子写的 gripper_contacts，"<id>" 或 "<id>.<部位>"）；没有就 None。
    钩子给了 movable（动态刚体列表）时只认其中的：指面碰着货架、台面这类固定物不算拿着它。"""
    objs = ctx.tg.get("objects") or {}
    movable = ctx.tg.get("movable")
    for c in (ctx.tg.get("gripper_contacts") or {}).get(arm, []):
        oid = c if c in objs else c.split(".", 1)[0]
        if oid in objs and (movable is None or oid in movable):
            return oid
    return None


def held_by(ctx, arm, oid):
    """钩子写的夹爪接触（targets.gripper_contacts）：这只手的指面是否接触着 oid。没有这项时返回 None。"""
    gc = ctx.tg.get("gripper_contacts")
    if gc is None:
        return None
    return any(c == oid or c.startswith(oid + ".") for c in gc.get(arm, []))


def min_rot(a, b):
    """把方向 a 转到方向 b 的最小旋转（反向时绕任一垂直轴转 180°）。"""
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    ax = np.cross(a, b)
    ang = float(np.arccos(np.clip(a @ b, -1, 1)))
    if np.linalg.norm(ax) < 1e-6:
        if a @ b > 0:
            return R.identity()
        ax = np.cross(a, [1.0, 0, 0] if abs(a[0]) < 0.9 else [0, 1.0, 0])
    return R.from_rotvec(ax / np.linalg.norm(ax) * ang)


def up_axis(ctx, oid):
    """物体的“上”方向（base_link 系）。Genie Sim 的 genie_* 资产以物体系 +Y 为上（契约 up: {normal: [0, 1, 0]}，
    它自带的 Upright 检查也用 +Y），其余按 +Z。2026-11-23 之前一律按 +Z 算，genie 瓶子的倾斜角报错了"""
    m = ctx.tg.get("objects_rot", {}).get(oid)
    if m is None:
        return None
    return np.array(m)[:, 1 if oid.startswith("genie_") else 2]


def tilt_deg(ctx, oid):
    """物体偏离竖直多少度（瓶子立着 ≈ 0，横躺 ≈ 90，倒立 ≈ 180）。"""
    u = up_axis(ctx, oid)
    if u is None:
        return None
    return float(np.degrees(np.arccos(np.clip(u[2], -1.0, 1.0))))


def others_touching(ctx, arm, oid):
    gc = (ctx.tg.get("gripper_contacts") or {}).get(arm, [])
    return [c for c in gc if not (c == oid or c.startswith(oid + "."))]


class Pick(Skill):
    """grasp=top：从上往下抓（默认）；grasp=side：手掌朝前、水平伸过去抓（货架深处、抬不高的地方用）。
    抓完先沿竖直方向抬出容器 / 货架层（慢），再报告：按夹爪指面是否接触目标 + 物体是否跟着升高判断抓没抓住。"""
    PH = ["approach", "descend", "close", "lift"]
    max_steps = 120

    def __init__(self, args):
        super().__init__(args)
        self.ph, self.k, self.R0, self.Rd, self.off, self.grasp_at = 0, 0, None, None, None, None
        self.z0 = None
        self.side = args.get("grasp", "top") == "side"
        self.bumped = set()

    def _orient(self, ctx, arm, obj, size, Rc):
        if not self.side:
            # 两指沿物体水平方向较短的那一边合拢，手指朝下
            axes = [np.array([1.0, 0, 0]) if size[0] < size[1] else np.array([0, 1.0, 0])]
            z = np.array([0, 0, -1.0])
        else:
            # 手指水平指向物体（从肩部方向看过去），两指水平合拢（竖着的瓶子）或上下合拢（横躺、比宽还矮的物体）
            d = obj - hand_center(ctx, arm)
            d[2] = 0.0
            if np.linalg.norm(d) < 1e-3:
                d = np.array([1.0, 0, 0])
            z = d / np.linalg.norm(d)
            horiz = np.cross([0, 0, 1.0], z)
            width_perp = abs(horiz[0]) * size[0] + abs(horiz[1]) * size[1]
            axes = [horiz] if size[2] >= 0.8 * width_perp else [np.array([0, 0, 1.0])]
            self.dir = z
        best = None
        for x0 in axes:
            for sgn in (1, -1):
                x = sgn * x0
                Rd = R.from_matrix(np.column_stack([x, np.cross(z, x), z]))
                ang = (Rd * Rc.inv()).magnitude()
                if best is None or ang < best[0]:
                    best = (ang, Rd)
        return best[1]

    def step(self, ctx, out, grips):
        arm, oid = self.args.get("arm", "right"), self.args.get("object")
        obj = obj_pos(ctx, oid)
        if obj is None or arm not in ctx.cur or "gripper_rot" not in ctx.tg:
            self.done, self.report = True, f"找不到物体 {oid} 或手臂 {arm}（目标文件里没有）"
            return
        Rc = R.from_matrix(np.array(ctx.tg["gripper_rot"][arm]))
        if self.off is None:
            Ree = q2R(ctx.cur[arm][1])
            self.off = Ree.inv() * Rc
            size = np.array(ctx.tg.get("objects_size", {}).get(oid, [0.06, 0.06, 0.1]))
            self.R0, self.Rd = Rc, self._orient(ctx, arm, obj, size, Rc)
            self.z0 = float(obj[2])
            self.half_h = float(size[2]) / 2
            # 抬多高：至少 10 cm，且物体底部要高出起点附近（水平 15 cm 内）所有别的物体的顶面 3 cm —— 篮沿、货架前沿
            tops = [float(p[2]) + ctx.tg["objects_size"][k][2] / 2 for k, p in ctx.tg.get("objects", {}).items()
                    if k != oid and k in ctx.tg.get("objects_size", {}) and np.hypot(*(np.array(p[:2]) - obj[:2])) < 0.15
                    and float(p[2]) + ctx.tg["objects_size"][k][2] / 2 < obj[2] + 0.4]
            need = (max(tops) + 0.03) - (obj[2] - self.half_h) if tops else 0.0
            self.lift_h = float(np.clip(max(0.10, need), 0.10, 0.25))
        phase = self.PH[self.ph]
        if phase in ("approach", "descend"):
            anchor = obj
        else:
            self.grasp_at = self.grasp_at if self.grasp_at is not None else obj.copy()
            anchor = self.grasp_at
        if self.side:
            pre = anchor - self.dir * 0.12
            goal = {"approach": pre, "descend": anchor, "close": hand_center(ctx, arm),
                    "lift": anchor + [0, 0, self.lift_h]}[phase]
        else:
            goal = {"approach": anchor + [0, 0, self.half_h + 0.10], "descend": anchor + [0, 0, a.grasp_dz],
                    "close": hand_center(ctx, arm), "lift": anchor + [0, 0, self.lift_h]}[phase]
        u = min(1.0, (self.k + 1) / 8) if phase == "approach" else 1.0
        Rcen = Slerp([0, 1], R.concatenate([self.R0, self.Rd]))([u])[0]
        if phase == "lift":
            # 竖直抬：水平方向锁在抓取点，步子减半，免得夹着东西刮到篮沿 / 货架前沿（2026-11-23 实测刮购物车 180 N）
            here = hand_center(ctx, arm)
            g = np.array([anchor[0], anchor[1], min(goal[2], here[2] + a.max_step / 2)])
            vals, err = self.move_toward(ctx, arm, g, R2q(Rcen * self.off.inv()))
            err = float(np.linalg.norm(goal - here))
            self.bumped.update(others_touching(ctx, arm, oid))
        else:
            vals, err = self.move_toward(ctx, arm, goal, R2q(Rcen * self.off.inv()))
        out[f"{arm}_arm"] = vals
        grips[arm] = a.closed if phase in ("close", "lift") else a.open
        self.k += 1
        lim = 40 if phase == "lift" else 30
        adv = (phase in ("approach", "descend", "lift") and ((err < a.tol and u >= 1) or self.k >= lim)) or \
              (phase == "close" and self.k >= 6)
        if adv:
            self.ph += 1
            self.k = 0
            if self.ph >= len(self.PH):
                rise = float(obj[2]) - self.z0
                follow = float(np.linalg.norm(obj - hand_center(ctx, arm)))
                touch = held_by(ctx, arm, oid)
                ok = (touch if touch is not None else follow < 0.08) and rise > 0.03
                self.done = True
                E["held"][arm] = oid if ok else None
                self.report = (f"pick {oid}（{arm}，{'侧抓' if self.side else '顶抓'}）结束："
                               f"{'抓住了' if ok else '没抓住'}——夹爪指面{'接触着' if touch else ('没接触' if touch is False else '（无接触信息）')}"
                               f"该物体，物体升高 {rise * 100:.1f} cm，离夹爪中心 {follow * 100:.1f} cm")
                if self.bumped:
                    self.report += f"；抬起时手还碰到了 {sorted(self.bumped)}"
                self.brief = (f"pick {oid}：{'成功，抓在手里' if ok else '失败，没抓住'}"
                              + (f"；抬起时手碰到了 {sorted(self.bumped)}" if self.bumped else ""))


class Place(Skill):
    """搬到目标上方 → 慢慢往下放，物体被支撑住（相对手往上顶）或到目标下方 4 cm 就停 → 松手 → 抬手 → 等物体静止，
    报告落点、松手后下落 / 倾斜 / 是否还在动，帮模型判断放稳没有。"""
    PH = ["transport", "lower", "release", "retreat", "settle"]
    max_steps = 120

    def __init__(self, args):
        super().__init__(args)
        self.ph, self.k, self.target = 0, 0, None
        self.rel0 = None
        self.track = []

    def step(self, ctx, out, grips):
        arm = self.args.get("arm", "right")
        oid = E["held"].get(arm)
        held = obj_pos(ctx, oid) if oid else None
        if self.target is None:
            if "xyz" in self.args:
                self.target = np.array(self.args["xyz"], dtype=float)
            elif "near" in self.args:
                # 相对定位（不需要坐标）：放到某个物体的前 / 后 / 左 / 右，同一支撑面上，留 3 cm 间隙
                ref = self.args["near"]
                p = obj_pos(ctx, ref)
                if p is None:
                    self.done, self.report = True, f"找不到参照物体 {ref}"
                    return
                rs = np.array(ctx.tg.get("objects_size", {}).get(ref, [0.06, 0.06, 0.2]))
                hs = np.array(ctx.tg.get("objects_size", {}).get(oid, [0.06, 0.06, 0.2])) if oid else np.array([0.06, 0.06, 0.2])
                side = self.args.get("side", "front")
                dirs = {"front": np.array([-1.0, 0, 0]), "back": np.array([1.0, 0, 0]),
                        "left": np.array([0, 1.0, 0]), "right": np.array([0, -1.0, 0])}
                dv = dirs.get(side, dirs["front"])
                gap = (np.abs(dv) @ rs) / 2 + (np.abs(dv) @ hs) / 2 + 0.03
                bottom = p[2] - rs[2] / 2                                   # 参照物体底面 = 支撑面高度
                self.target = np.array([p[0], p[1], bottom + hs[2] / 2 + 0.01]) + dv * gap
            else:
                on = self.args.get("on")
                p = obj_pos(ctx, on)
                if p is None:
                    self.done, self.report = True, f"找不到放置目标 {on}"
                    return
                size = np.array(ctx.tg.get("objects_size", {}).get(on, [0.1, 0.1, 0.1]))
                self.target = p + [0, 0, size[2] / 2 + 0.06]
            self.hand_off = (hand_center(ctx, arm) - held) if held is not None else np.zeros(3)
            # wrist=forward：搬运途中把手腕转成手指水平朝前（夹爪中心可前伸约 0.85 m，手指朝下只有 0.60 m；
            # 2026-11-23 用 Genie Sim 自带逆解离线算的可达范围图，和仿真实测一致）。转的是“手指方向从当前转到 +x”的最小旋转
            self.rot = None
            self.want_upright = bool(self.args.get("upright"))
            if (self.args.get("wrist") == "forward" or self.want_upright) and "gripper_rot" in ctx.tg:
                Rc0 = R.from_matrix(np.array(ctx.tg["gripper_rot"][arm]))
                self.off = q2R(ctx.cur[arm][1]).inv() * Rc0
                a0 = Rc0.apply([0, 0, 1.0])
                Rdel = min_rot(a0, [1.0, 0, 0])
                u = up_axis(ctx, oid) if (self.want_upright and oid) else None
                if u is not None:
                    # upright：先用最小旋转把物体上方向转到竖直向上，再绕竖直轴转到手指水平朝前（绕竖直轴转不改变物体竖直）。
                    # 顶抓横躺瓶子时这正好是“手指朝前、侧夹竖直瓶身”，和 wrist=forward 的可达范围一样。
                    # 2026-11-24：GS01 要求竖放后加的；只用 wrist=forward 时转腕轴和瓶轴平行，瓶子仍横着（倾斜 90°）
                    Rt = min_rot(u, [0, 0, 1.0])
                    f = Rt.apply(a0)
                    fh = np.array([f[0], f[1], 0.0])
                    Rz = R.from_rotvec([0, 0, -np.arctan2(fh[1], fh[0])]) if np.linalg.norm(fh) > 0.3 else R.identity()
                    Rdel = Rz * Rt
                self.rot = (Rc0, Rdel * Rc0)
                self.hand_off = Rdel.apply(self.hand_off)
        phase = self.PH[self.ph]
        ee_q = None
        if self.rot is not None:
            u = min(1.0, (self.k + 1) / 10) if phase == "transport" else 1.0
            Rc = Slerp([0, 1], R.concatenate(list(self.rot)))([u])[0]
            ee_q = R2q(Rc * self.off.inv())
        here = hand_center(ctx, arm)
        # 目标是“物体中心应到的位置”，换成手该到的位置
        hand_t = self.target + self.hand_off
        if phase == "transport":
            goal = hand_t + [0, 0, 0.05]        # 只抬 5 cm 越过前沿：货架这层本来就在手臂可达边缘，+10 cm 实测逆解不收敛
        elif phase == "lower":
            goal = hand_t - [0, 0, 0.04]
        elif phase in ("release", "settle"):
            goal = here
        else:
            back = [-0.12, 0, 0.02] if self.rot is not None else [0, 0, 0.12]     # 手指朝前时往后撤
            goal = here + back if self.k == 0 else self.retreat_goal
            self.retreat_goal = goal if self.k == 0 else self.retreat_goal
        if phase == "lower":
            g = here + np.clip(goal - here, -0.01, 0.01)         # 每步最多下 1 cm
            vals, _ = self.move_toward(ctx, arm, g, ee_q)
            err = float(np.linalg.norm(goal - here))            # 到位要按最终目标算（按 g 算恒 < tol，会立刻松手）
        else:
            vals, err = self.move_toward(ctx, arm, goal, ee_q)
        out[f"{arm}_arm"] = vals
        grips[arm] = a.open if phase in ("release", "retreat", "settle") else a.closed
        self.k += 1
        nxt = False
        if phase == "transport":
            nxt = (err < a.tol and (self.rot is None or self.k >= 10)) or self.k >= 40
        elif phase == "lower":
            if held is not None:
                rel = here[2] - held[2]
                self.rel0 = rel if self.rel0 is None else self.rel0
                if self.rel0 - rel > 0.008:                     # 物体相对手被往上顶：已经落在支撑面上
                    self.contact = True
                    nxt = True
            nxt = nxt or err < a.tol or self.k >= 45          # 下 14 cm、每步 ≤1 cm 且有增益和跟踪滞后：20 步不够（实测离目标 13 cm 就松手）
        elif phase == "release":
            if self.k == 1:
                self.p_rel = held.copy() if held is not None else None
            nxt = self.k >= 5
        elif phase == "retreat":
            nxt = err < a.tol or self.k >= 20
        else:
            if held is not None:
                self.track.append(held.copy())
            nxt = self.k >= 8
        if nxt:
            self.ph += 1
            self.k = 0
            if self.ph >= len(self.PH):
                self.done = True
                E["held"][arm] = None
                self.report = f"place（{arm}）结束：目标 {np.round(self.target, 3).tolist()}"
                if held is None:
                    self.report += "，不知道手里拿的是哪个物体，没法核对落点"
                    return
                self.report += "，" + ("放下时感到了支撑面" if getattr(self, "contact", False) else "放到目标下方 4 cm 也没碰到支撑面（可能悬空松手）")
                drop = (self.p_rel[2] - held[2]) if self.p_rel is not None else 0.0
                moving = float(np.linalg.norm(self.track[-1] - self.track[0])) if len(self.track) > 1 else 0.0
                tl = tilt_deg(ctx, oid)
                self.report += (f"；{oid} 现在中心 {np.round(held, 3).tolist()}，离目标 {np.linalg.norm(held - self.target) * 100:.1f} cm，"
                                f"松手后下落 {drop * 100:.1f} cm" + (f"，倾斜 {tl:.0f}°" if tl is not None else "")
                                + (f"，松手后还在动（{moving * 100:.1f} cm）" if moving > 0.01 else "，已静止"))
                if drop > 0.05 or moving > 0.01:
                    self.report += "——可能没放稳 / 掉下去了，用画面确认"
                bad = drop > 0.05 or moving > 0.01
                self.brief = ("place：已松手；" + ("放下时碰到了支撑面" if getattr(self, "contact", False) else "放下时没碰到支撑面（悬空松手）")
                              + ("；物体没放稳（掉落或还在动）" if bad else "；物体已静止") + (f"，倾斜 {tl:.0f}°" if tl is not None and tl > 20 else ""))


class Upright(Skill):
    """把倾倒 / 斜靠的瓶子扶正：手指水平朝前伸到瓶身中部，两指沿“垂直于瓶轴”的方向夹住 → 微抬 → 绕手指方向转腕，
    让瓶轴转到竖直 → 往下放到支撑面 → 松手 → 往后撤。适合瓶轴大致在左右-上下平面内倾斜（朝左或朝右歪）的情况。"""
    PH = ["pre", "approach", "close", "lift", "roll", "lower", "release", "retreat"]
    max_steps = 160

    def __init__(self, args):
        super().__init__(args)
        self.ph, self.k = 0, 0
        self.init = False

    def step(self, ctx, out, grips):
        arm, oid = self.args.get("arm", "right"), self.args.get("object")
        obj = obj_pos(ctx, oid)
        up = up_axis(ctx, oid)
        if obj is None or up is None or "gripper_rot" not in ctx.tg:
            self.done, self.report = True, f"找不到物体 {oid} 的位置或姿态"
            return
        if not self.init:
            self.init = True
            Rc = R.from_matrix(np.array(ctx.tg["gripper_rot"][arm]))
            self.off = q2R(ctx.cur[arm][1]).inv() * Rc
            z = np.array([1.0, 0, 0])                                   # 手指朝前
            u = np.array([0.0, up[1], up[2]])
            u = u / np.linalg.norm(u) if np.linalg.norm(u) > 1e-6 else np.array([0, 0, 1.0])
            x = np.cross(z, u)                                           # 两指合拢方向：垂直于手指方向和瓶轴
            best = None
            for sgn in (1, -1):
                Rg = R.from_matrix(np.column_stack([sgn * x, np.cross(z, sgn * x), z]))
                ang = (Rg * Rc.inv()).magnitude()
                if best is None or ang < best[0]:
                    best = (ang, Rg)
            self.R0, self.Rg = Rc, best[1]
            th = float(np.arctan2(u[1], u[2]))                          # 瓶轴相对竖直的偏角（绕 x）
            self.Rup = R.from_rotvec([th, 0, 0]) * self.Rg               # 绕手指方向转 th，瓶轴回到竖直
            self.tilt0 = tilt_deg(ctx, oid)
            self.c0 = obj.copy()
        phase = self.PH[self.ph]
        here = hand_center(ctx, arm)
        if phase == "pre":
            u_ = min(1.0, (self.k + 1) / 10)
            Rcen = Slerp([0, 1], R.concatenate([self.R0, self.Rg]))([u_])[0]
            goal = self.c0 - [0.12, 0, 0]
        elif phase in ("approach", "close", "lift"):
            Rcen = self.Rg
            goal = {"approach": self.c0, "close": here, "lift": self.c0 + [0, 0, 0.015]}[phase]
        elif phase == "roll":
            u_ = min(1.0, (self.k + 1) / 12)
            Rcen = Slerp([0, 1], R.concatenate([self.Rg, self.Rup]))([u_])[0]
            goal = self.c0 + [0, 0, 0.02]
        else:
            Rcen = self.Rup
            if phase == "lower":
                goal = here + [0, 0, -0.01]
            elif phase == "release":
                goal = here
            else:
                goal = (here + [-0.12, 0, 0.01]) if self.k == 0 else self.back
                self.back = goal
        vals, err = self.move_toward(ctx, arm, goal, R2q(Rcen * self.off.inv()))
        out[f"{arm}_arm"] = vals
        grips[arm] = a.closed if phase in ("close", "lift", "roll", "lower") else a.open
        self.k += 1
        nxt = False
        if phase == "pre":
            nxt = (err < 0.02 and self.k >= 10) or self.k >= 40
        elif phase in ("approach", "lift", "retreat"):
            nxt = err < a.tol or self.k >= 30
        elif phase == "close":
            nxt = self.k >= 6
        elif phase == "roll":
            nxt = self.k >= 14
        elif phase == "lower":
            # 瓶底碰到支撑面后瓶子不再随手下降：物体中心比手高出的量开始增大，或走满 6 cm
            self.rel0 = getattr(self, "rel0", None)
            rel = obj[2] - here[2]
            self.rel0 = rel if self.rel0 is None else self.rel0
            nxt = rel - self.rel0 > 0.006 or self.k >= 8
        elif phase == "release":
            nxt = self.k >= 5
        if nxt:
            self.ph += 1
            self.k = 0
            if self.ph >= len(self.PH):
                tl = tilt_deg(ctx, oid)
                ok = tl is not None and tl < 10
                self.done = True
                self.report = (f"upright {oid}（{arm}）结束：倾斜从 {self.tilt0:.0f}° 变成 {tl:.0f}°，"
                               + ("已经立正" if ok else "还没扶正") + f"；现在中心 {np.round(obj, 3).tolist()}")
                self.brief = f"upright {oid}：" + ("已扶正" if ok else "没扶正")


class MoveEE(Skill):
    def step(self, ctx, out, grips):
        arm = self.args.get("arm", "right")
        if not hasattr(self, "goal"):
            d = np.clip([float(self.args.get(k, 0)) for k in ("dx", "dy", "dz")], -0.3, 0.3)
            self.goal = ctx.cur[arm][0] + d
        vals, err = self.move_toward(ctx, arm, self.goal, center=False)
        out[f"{arm}_arm"] = vals
        self.n += 1
        if err < a.tol or self.n >= 25:
            self.done = True
            self.report = f"move_ee（{arm}）结束：离目标还差 {err * 100:.1f} cm"
            self.brief = f"move_ee（{arm}）：{'到位' if err < 0.02 else '没完全到位'}"


class Gripper(Skill):
    def step(self, ctx, out, grips):
        arm = self.args.get("arm", "right")
        grips[arm] = a.closed if self.args.get("action") == "close" else a.open
        self.n += 1
        if self.n >= 6:
            close = self.args.get("action") == "close"
            # 记下手里拿的是什么（place 要用它核对落点）：合上时按指面接触认，张开就清空
            E["held"][arm] = contact_object(ctx, arm) if close else None
            got = E["held"][arm]
            self.done = True
            self.report = f"{arm} 夹爪已{'合上' if close else '张开'}" + (
                (f"，指面接触着 {got}" if got else "，指面没接触到物体") if close else "")
            self.brief = f"{arm} 夹爪已{'合上' if close else '张开'}" + (("，夹到了东西" if got else "，没夹到东西") if close else "")


class MoveBase(Skill):
    def step(self, ctx, out, grips):
        base = ctx.tg.get("base")
        if not a.base_movable or not ctx.chassis or base is None:
            # 底盘固定的机器人收到 wheels 指令会让 Genie Sim 报错终止回合（2026-11-23 补货任务实测），这里直接拒绝
            self.done, self.report = True, "这台机器人的底盘是固定的，不能移动；只能用手臂、腰部完成"
            return
        pos, rot = np.array(base["pos"]), np.array(base["rot"])
        yaw = float(np.arctan2(rot[1][0], rot[0][0]))
        if not hasattr(self, "goal"):
            d = np.array([float(self.args.get("dx", 0)), float(self.args.get("dy", 0)), 0.0])
            self.goal = (pos + rot @ d, yaw + np.radians(float(self.args.get("dyaw_deg", 0))))
        gp, gy = self.goal
        rem_world = gp - pos
        rem = rot.T @ rem_world
        dyaw = (gy - yaw + np.pi) % (2 * np.pi) - np.pi
        out["wheels"] = [float(rem[0]), float(rem[1]), float(dyaw)]
        self.n += 1
        dist = float(np.hypot(rem[0], rem[1]))
        if (dist < 0.03 and abs(dyaw) < np.radians(3)) or self.n >= a.max_skill_steps:
            self.done = True
            self.report = f"move_base 结束：离目标还差 {dist * 100:.1f} cm、{np.degrees(dyaw):.1f}°"


class Waist(Skill):
    def step(self, ctx, out, grips):
        if not ctx.waist:
            self.done, self.report = True, "这台机器人没有腰部关节状态"
            return
        if not hasattr(self, "goal"):
            self.goal = list(ctx.waist)
            i = int(self.args.get("index", 0))
            if i < len(self.goal):
                self.goal[i] += float(self.args.get("delta_rad", 0))
        out["waist"] = self.goal
        self.n += 1
        err = max(abs(x - y) for x, y in zip(ctx.waist, self.goal))
        if err < 0.02 or self.n >= 30:
            self.done, self.report = True, f"waist 结束：离目标还差 {np.degrees(err):.1f}°"


class Head(Skill):
    """转头（G2 头部 3 个关节，Genie Sim 的 head 动作按关节绝对值下发）。头部相机跟着转：感知类卡里用来看画面外的货架层。"""
    def step(self, ctx, out, grips):
        if not ctx.head:
            self.done, self.report = True, "这台机器人没有头部关节状态"
            return
        if not hasattr(self, "goal"):
            self.goal = list(ctx.head)
            i = int(self.args.get("index", 0))
            if i < len(self.goal):
                self.goal[i] += float(self.args.get("delta_rad", 0))
        out["head"] = self.goal
        self.n += 1
        err = max(abs(x - y) for x, y in zip(ctx.head, self.goal))
        if err < 0.02 or self.n >= 30:
            self.done = True
            self.report = (f"head 结束：离目标还差 {np.degrees(err):.1f}°；现在头部关节 "
                           f"{[round(float(v), 2) for v in ctx.head]} rad")


class Wait(Skill):
    """脚本专用（能力冒烟 BMK 的空策略 / 等待）：两手保持不动 secs 仿真秒（每次请求执行 chunk 个 30 Hz 控制步）。"""
    max_steps = 10 ** 6

    def step(self, ctx, out, grips):
        self.n += 1
        if self.n >= max(1, round(float(self.args.get("secs", 1.0)) * 30.0 / a.chunk)):
            self.done, self.report, self.brief = True, "wait 结束", "wait 结束"


class MoveTo(Skill):
    """脚本专用：夹爪中心走到某物体中心 + offset（base_link 系，米），或绝对点 xyz；姿态不变。推、拨、按这类非抓握动作用。"""
    def step(self, ctx, out, grips):
        arm = self.args.get("arm", "right")
        if not hasattr(self, "goal"):
            if "xyz" in self.args:
                self.goal = np.array(self.args["xyz"], dtype=float)
            else:
                p = obj_pos(ctx, self.args.get("object"))
                if p is None:
                    self.done, self.report = True, f"找不到物体 {self.args.get('object')}"
                    return
                self.goal = p + np.array(self.args.get("offset", [0, 0, 0]), dtype=float)
        rot = None
        if self.args.get("down") and "gripper_rot" in ctx.tg:
            # 手指朝下（同 pick 顶抓的手腕姿态），前 8 步从当前姿态插值过去：推、拨类动作要这个姿态才够得着桌面
            if not hasattr(self, "Rd"):
                Rc = R.from_matrix(np.array(ctx.tg["gripper_rot"][arm]))
                self.off = q2R(ctx.cur[arm][1]).inv() * Rc
                self.R0, self.Rd = Rc, Pick({"grasp": "top"})._orient(ctx, arm, self.goal, [0.05, 0.06, 0.05], Rc)
            u = min(1.0, (self.n + 1) / 8)
            rot = R2q(Slerp([0, 1], R.concatenate([self.R0, self.Rd]))([u])[0] * self.off.inv())
        vals, err = self.move_toward(ctx, arm, self.goal, rot=rot, center=True)
        out[f"{arm}_arm"] = vals
        self.n += 1
        if (err < a.tol and (rot is None or self.n >= 8)) or self.n >= int(self.args.get("max_n", 40)):
            self.done = True
            self.report = self.brief = f"move_to（{arm}）结束：离目标还差 {err * 100:.1f} cm"


class MoveBoth(Skill):
    """脚本专用（双臂协同）：两只手同时做同一个末端相对移动 dx dy dz（单次不超过 0.3 m）。"""
    def step(self, ctx, out, grips):
        if not hasattr(self, "goals"):
            d = np.clip([float(self.args.get(k, 0)) for k in ("dx", "dy", "dz")], -0.3, 0.3)
            self.goals = {s: ctx.cur[s][0] + d for s in ("left", "right")}
        errs = []
        for s, g in self.goals.items():
            vals, err = self.move_toward(ctx, s, g, center=False)
            out[f"{s}_arm"] = vals
            errs.append(err)
        self.n += 1
        if max(errs) < a.tol or self.n >= 30:
            self.done = True
            self.report = self.brief = f"move_both 结束：离目标还差 {max(errs) * 100:.1f} cm"


SKILLS = {"head": Head, "upright": Upright, "pick": Pick, "place": Place, "move_ee": MoveEE, "gripper": Gripper, "move_base": MoveBase, "waist": Waist, "wait": Wait, "move_to": MoveTo, "move_both": MoveBoth}


ARM_SKILLS = {"pick", "place", "upright", "move_ee", "gripper", "move_to"}


def ik_failures(arm=None):
    """事件文件里累计的逆解不收敛次数；给了 arm 只数这只手的（钩子按手记录，见 geniesim_launch.soft_ik_wrapper）。
    只记了“退回哪只手保持”、没有 error 的行不算。"""
    try:
        with open(a.ik_events) as f:
            n = 0
            for line in f:
                try:
                    err = json.loads(line).get("error") or ""
                except json.JSONDecodeError:
                    continue
                if err and (arm is None or f"for {arm}" in err):
                    n += 1
            return n
    except OSError:
        return 0


def skill_arm(sk):
    """技能用的那只手；不用手臂的技能（move_base / waist / head）返回 None：别的手解不出不该中止它。"""
    return sk.args.get("arm", "right") if getattr(sk, "name", "") in ARM_SKILLS else None


# ======================= 回合状态与协议 =======================
def new_episode():
    return {"skill": None, "history": [], "held": {"left": None, "right": None}, "decisions": 0, "done": False, "grips": {"left": a.open, "right": a.open},
            "q_hold": None, "decider": ClaudeDecider() if a.decider == "claude" else ScriptedDecider(), "ep": time.strftime("%H%M%S")}


E = new_episode()


def save_images(p, tag):
    paths = {}
    for cam, img in (p.get("images") or {}).items():
        if isinstance(img, dict) and img.get("encoding") == "JPEG" and cam in ("head", "hand_left", "hand_right"):
            f = WORK / f"{tag}_{cam}.jpg"
            f.write_bytes(img["image_data"])
            paths[cam] = str(f)
    return paths


def scene_text(ctx):
    tg = ctx.tg
    if a.obs == "v1":
        return ("这一档只给相机画面：不给物体列表、编号和坐标，场景里有什么、有几个都要从画面里看"
                + (f"；现在头部关节 {[round(float(v), 2) for v in ctx.head]} rad" if ctx.head else "") + "。")
    if a.obs == "e1":
        ids = list((tg.get("objects") or {}))[:40]
        return "场景里可以操作的物体 id（只是编号，没有位置信息，要靠画面判断是哪个）：\n  " + "、".join(ids)
    objs = []
    for oid, pos in (tg.get("objects") or {}).items():
        size = tg.get("objects_size", {}).get(oid)
        tl = tilt_deg(ctx, oid)
        objs.append(f"  {oid}: 中心 {np.round(pos, 3).tolist()}" + (f"，尺寸 {np.round(size, 3).tolist()}" if size else "")
                    + (f"，倾斜 {tl:.0f}°" if tl is not None else ""))
    hands = {k: np.round(v, 3).tolist() for k, v in (tg.get("gripper_center") or {}).items()}
    gc = tg.get("gripper_contacts")
    return ("场景物体（base_link 系中心坐标 / 包围盒尺寸，米；倾斜 = 物体自身竖轴偏离竖直的角度）：\n" + "\n".join(objs[:40])
            + f"\n夹爪中心：{hands}" + (f"\n夹爪指面接触：{gc}" if gc is not None else ""))


def oracle_text(ctx, first):
    """真值替换写进提示的部分（O1 目标、O4 步骤）。"""
    t = []
    if "O1" in ORACLES:
        objs = ctx.tg.get("objects") or {}
        for k, v in BINDINGS.items():
            if isinstance(v, str) and v in objs:
                t.append(f"  {k}：{v}，中心 {np.round(objs[v], 3).tolist()}（base_link 系）")
    out = ""
    if t:
        out += "【真值目标（诊断用，确定无误）】本任务涉及的物体：\n" + "\n".join(t) + "\n"
    if first and "O4" in ORACLES and REF:
        out += "【参考步骤（诊断用，按这个顺序做）】\n" + "\n".join(f"  {i + 1}. {x}" for i, x in enumerate(REF["steps_zh"])) + "\n"
    return out


def oracle_override(d):
    """O3：把模型选的接触参数（抓法、放置点、手腕）换成参考解里同一步的。按技能名 + 物体对应；place 按第几次 place 对应。"""
    if "O3" not in ORACLES or not REF or not isinstance(d, dict):
        return d
    sk, args = d.get("skill"), dict(d.get("args") or {})
    ref = [x for x in REF["script"] if x["skill"] == sk]
    if sk in ("pick", "upright"):
        m = next((x for x in ref if x["args"].get("object") == args.get("object")), None)
        keep = ("object",)
    elif sk == "place":
        E["n_place"] = E.get("n_place", 0) + 1
        m = ref[E["n_place"] - 1] if E["n_place"] <= len(ref) else None
        keep = ()
    else:
        return d
    if m is None:
        return d
    new = {**{k: v for k, v in args.items() if k in keep}, **{k: v for k, v in m["args"].items() if k not in keep}}
    if sk == "place":
        for k in ("xyz", "on", "near", "side"):          # 放置点整组换掉，不和模型自己写的混在一起
            if k not in m["args"]:
                new.pop(k, None)
    if new != args:
        log(event="oracle_override", oracle="O3", skill=sk, model_args=args, used_args=new)
    return {**d, "args": new}


def decide(p, ctx):
    E["decisions"] += 1
    k = E["decisions"]
    imgs = save_images(p, f"d{k:02d}")
    img_txt = "、".join(f"{cam} {path}" for cam, path in imgs.items())
    hist = "\n".join(f"  {i + 1}. {h}" for i, h in enumerate(E["history"][-8:])) or "  （还没有）"
    grips = {k2: ("合着" if abs(v - a.closed) < abs(v - a.open) else "张开") for k2, v in E["grips"].items()}
    body = (f"第 {k} 次决策（最多 {a.max_decisions} 次）。先用 Read 看相机画面：{img_txt}（按需看腕部相机）。\n"
            f"{scene_text(ctx)}\n{oracle_text(ctx, k == 1)}夹爪状态：{grips}\n已执行的技能和结果：\n{hist}\n"
            f"只回一行 JSON：{{\"skill\":...,\"args\":{{...}},\"why\":\"一句中文理由\"}}")
    if k == 1:
        robot = (f"机器人：{p.get('robot_type')}，末端：{p.get('ee_type')}；"
                 f"底盘{'可以' if a.base_movable and ctx.chassis else '固定、不能'}移动；腰部关节 {len(ctx.waist)} 个。")
        sch = answer_schema()
        ans_doc = ""
        if sch and sch.get("keys"):
            ans_doc = "\n" + ANSWER_DOC + "".join(f"\n    {k}：{json.dumps(v, ensure_ascii=False)}" for k, v in sch["keys"].items())
        body = (f"你在控制一台商超场景里的双臂机器人完成任务。任务指令：「{a.instruction or p.get('prompt')}」\n{robot}\n{SKILLS_DOC}{ans_doc}\n"
                + ("规则：每次只回一个技能；只能根据相机画面判断（这一档不给物体列表）；pick / place / upright 要写物体 id，这一档不能用；"
                   "画面里看不全时用 head 转头、waist 转腰去看；技能执行完会把结果告诉你；做完或确实做不下去时用 done。"
                   if a.obs == "v1" else
                   "规则：每次只回一个技能；看画面和物体列表判断该操作哪个物体（物体 id 只是编号，要靠画面和位置对应）；"
                   "技能执行完会把结果告诉你；做完或确实做不下去时用 done。")
                + ("这一档不给物体坐标：place 用 on 或 near + side 指定位置，不能用 xyz；move_ee 是相对移动，可以用。" if a.obs == "e1" else "")
                + "\n\n" + body)
    t = time.time()
    d, meta = E["decider"].ask(body)
    log(event="decision", k=k, images=imgs, response=d, meta=meta)
    return d


def hold_values(ctx, arm):
    if E["q_hold"] is None:
        E["q_hold"] = {s: ctx.cur[s][1] for s in ctx.cur}
    return list(ctx.cur[arm][0]) + list(E["q_hold"].get(arm, ctx.cur[arm][1]))


def step(req):
    global E
    p = req.get("params", {})
    ctx = Ctx(p, read_targets())
    E["nreq"] = E.get("nreq", 0) + 1
    if E["nreq"] % 10 == 1:     # 记关节角与末端位姿，离线核对正 / 逆运动学（可达范围图）用
        st = p.get("states", {})
        log(event="state", n=E["nreq"], arm=st.get("arm_joint_states"), waist=st.get("waist_joint_states"),
            center_targets=(ctx.tg.get("gripper_center") or {}),
            center_from_ee={k: (v[0] + q2R(v[1]).apply(CENTER_OFF)).tolist() for k, v in ctx.cur.items()},
            end_pose=(st.get("end_pose") or {}).get("base_link"), robot_type=p.get("robot_type"))
    if not ctx.cur:      # 没有末端位姿（FK 不可用）：按当前关节角保持不动
        time.sleep(a.latency)
        arm = list(p.get("states", {}).get("arm_joint_states") or [])
        h = len(arm) // 2
        log(event="no_end_pose")
        return {"left_arm": {"values": [arm[:h]] * a.chunk, "kind": "JOINT_ABS"},
                "right_arm": {"values": [arm[h:]] * a.chunk, "kind": "JOINT_ABS"},
                "left_effector": [[a.open]] * a.chunk, "right_effector": [[a.open]] * a.chunk}
    out, finish = {}, False
    # 目标文件（物体位置）由钩子每 0.25 s 写一次，回合刚开始可能还没有：先保持不动等它，最多等 40 次推理
    if not E["done"] and E["skill"] is None and not (ctx.tg.get("objects")) and E.setdefault("wait", 0) < 40:
        E["wait"] += 1
        time.sleep(a.latency)
        res = {}
        for s in ("left", "right"):
            res[f"{s}_arm"] = {"values": [hold_values(ctx, s)] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
            res[f"{s}_effector"] = [[E["grips"][s]]] * a.chunk
        return res
    # 开局手里就拿着东西（从“拿着商品”的存档恢复，隔离模式从子任务边界开跑）：第一次决策前按指面接触认出来，
    # 同时把夹爪指令设成合着——E["grips"] 初值是张开，不改的话第一步就发张开指令，手里的东西会掉（另一窗口 2026-11-24 提醒）。
    # 在目标文件第一次有 objects 之后、第一次决策之前做（回合刚开始目标文件可能还没写出来）。
    if not E["done"] and E["decisions"] == 0 and not E.get("held_init") and ctx.tg.get("objects") \
            and ctx.tg.get("gripper_contacts") is not None:
        E["held_init"] = True
        init_held = ctx.tg.get("init_held") or {}    # 钩子 BMK_INIT 放进手里的（指面接触可能还没建立）
        for s in ("left", "right"):
            oid = init_held.get(s) or contact_object(ctx, s)
            if oid and E["held"].get(s) is None:
                E["held"][s], E["grips"][s] = oid, a.closed
                log(event="held_at_start", arm=s, obj=oid)
    if not E["done"] and E["skill"] is None:
        if E["decisions"] >= a.max_decisions:
            E["done"] = True
            log(event="budget_exhausted")
        else:
            d = decide(p, ctx)
            if d is None:
                E["history"].append("（上一次回复无法解析，视为什么都没做）")
            elif d.get("skill") == "done":
                E["done"] = True
                log(event="done", args=d.get("args"))
            elif d.get("skill") == "answer":
                ar = d.get("args") or {}
                if "key" in ar and "value" in ar:
                    submit_answer(ar["key"], ar["value"])
                    E["history"].append(f"answer {json.dumps(ar, ensure_ascii=False)} → 已提交")
                    log(event="answer", args=ar, file=str(answer_file()))
                else:
                    E["history"].append("answer 要同时给 key 和 value")
            elif a.obs == "v1" and d.get("skill") in V1_REFUSED and "O1" not in ORACLES:
                E["history"].append(f"{d.get('skill')} 要写物体 id，这一档不给物体列表，不能用")
            elif a.obs == "e1" and "xyz" in (d.get("args") or {}):
                E["history"].append("place 的 xyz 坐标在这一档不可用，请用 on 或 near + side 指定放到哪里")
            elif d.get("skill") in SKILLS:
                d = oracle_override(d)
                E["skill"] = SKILLS[d["skill"]](d.get("args") or {})
                E["skill"].name = d["skill"]
                E["skill"].ik0 = ik_failures(skill_arm(E["skill"])) if a.ik_events else 0
            else:
                E["history"].append(f"不认识的技能 {d.get('skill')}")
    if E["skill"] is not None:
        sk = E["skill"]
        sk.step(ctx, out, E["grips"])
        sk.steps = getattr(sk, "steps", 0) + 1
        if not sk.done and a.ik_events and skill_arm(sk) and ik_failures(skill_arm(sk)) > sk.ik0:
            here = {s: np.round(hand_center(ctx, s), 3).tolist() for s in ("left", "right")}
            sk.done = True
            sk.report = (f"{sk.name} 中止：目标超出手臂可达范围（逆解不收敛），手停在原地。当前夹爪中心 {here}；"
                         "请换一个更近 / 更低的目标，或换一只手、换个做法")
            sk.brief = f"{sk.name} 失败：目标超出手臂可达范围，手停在原地；请换更近的目标、换手或换做法（比如侧抓、转腰）"
            out.clear()
        lim = sk.max_steps or a.max_skill_steps
        if not sk.done and sk.steps >= lim:
            sk.done, sk.report = True, f"{sk.name} 超过 {lim} 步还没完成，已中止"
        if sk.done:
            seen = sk.report if a.obs == "o1" else (getattr(sk, "brief", None) or sk.report)
            E["history"].append(f"{sk.name} {json.dumps(sk.args, ensure_ascii=False)} → {seen}")
            log(event="skill_end", skill=sk.name, args=sk.args, report=sk.report, to_model=seen)
            E["skill"] = None
    time.sleep(a.latency)
    res = {}
    for s in ("left", "right"):
        vals = out.get(f"{s}_arm") or hold_values(ctx, s)
        res[f"{s}_arm"] = {"values": [vals] * a.chunk, "kind": "EEF_ABS", "base_link": "base_link"}
        res[f"{s}_effector"] = [[E["grips"][s]]] * a.chunk
    if "wheels" in out:
        res["wheels"] = {"values": [out["wheels"]] * a.chunk, "kind": "POSE_DELTA"}
    if "waist" in out:
        res["waist"] = {"values": [out["waist"]] * a.chunk, "kind": "JOINT_ABS"}
    if "head" in out:
        res["head"] = {"values": [out["head"]] * a.chunk, "kind": "JOINT_ABS"}
    if E["done"]:
        res["episode_done"] = True
    return res


def handle(ws):
    global E
    E = new_episode()
    log(event="connect")
    log(event="config", privileged=PRIV)
    (WORK / "privileged.json").write_text(json.dumps(PRIV, ensure_ascii=False, indent=1))
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        log(event="connection_closed", error=f"{type(e).__name__}: {e}")


if __name__ == "__main__":     # 导入（离线测试 oracle_override 等）时不起服务：缺省端口 18998 是另一个窗口在用
    with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
        print(f"[agent] listening on {a.port}，决策：{a.decider} {a.model}", flush=True)
        server.serve_forever()
