"""导航技能的 CoRobot 策略服务（genie_sim benchmark 用 --infer-host 连进来）：只开底盘，手臂保持开局关节角、夹爪按参数。

  python3 tools/nav/nav_server.py --port 18997 --map configs/nav/maps/sandbox_store --goal 1.2,-2.5,90 \\
      --targets-file <BMK_TARGET_FILE> [--actors-file <BMK_NAV_ACTORS_STATE>] [--grip right=-0.91] [--log nav_log.jsonl]

每次仿真请求：Navigator.step() → 移动段（wheels POSE_DELTA，段长按速度 / 加速度限幅）/ 等待段（不带 wheels，仿真守住上一个目标）
/ 到达或失败后一直保持。定位用真值（钩子写的 BMK_TARGET_FILE），动态障碍读导航道具状态文件。
结果写 --result（缺省 <log 同目录>/nav_result.json）：状态、原因、段数、等待次数、重规划次数、规划路径长度、最小离障距离……
"""
import argparse
import json
import math
import os
import sys
import time
from pathlib import Path

import msgpack
from websockets.sync.server import serve

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))

from navigation.arm_fk import UrdfFK, find_urdf  # noqa: E402
from navigation.footprint import Footprint  # noqa: E402
from navigation.grid import OccupancyGrid  # noqa: E402
from navigation.navigator import NavParams, Navigator  # noqa: E402
from navigation.sources import TruthLocalizer, TruthObstacles  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--port", type=int, default=18997)
ap.add_argument("--map", required=True, help="栅格前缀（.npz/.json）")
ap.add_argument("--goal", required=True, help="x,y,yaw_deg（yaw 可写 none）")
ap.add_argument("--targets-file", required=True)
ap.add_argument("--actors-file", default="")
ap.add_argument("--obstacle-ids", default="", help="真值文件里当动态障碍的物体 id，逗号分隔")
ap.add_argument("--grip", action="append", default=[], help="side=值，夹爪指令（90d：0 全开，-0.91 全合）")
ap.add_argument("--carry", type=int, default=-1, help="1/0 强制带物 / 空载限速；-1 按夹爪接触自动判断")
ap.add_argument("--params", default="", help="NavParams 覆盖，JSON")
ap.add_argument("--hold-chunk", type=int, default=30)
ap.add_argument("--mode", default="nav", help="nav：导航技能；direct：对照组，照 Agent2Act base_move 的做法朝终点直线走"
                "（每段 ≤ 1.5 m、段长 = 距离/0.5 + 转角/0.8 + 1 s，整段一次下发，不规划、不避障、不拆小段）")
ap.add_argument("--log", default="")
ap.add_argument("--result", default="")
a = ap.parse_args()

LOG = open(a.log, "a") if a.log else None
RESULT = a.result or (str(Path(a.log).with_name("nav_result.json")) if a.log else "")
GRIP = {"left": 0.0, "right": 0.0}
for g in a.grip:
    k, v = g.split("=")
    GRIP[k] = float(v)
gx, gy, gyaw = a.goal.split(",")
GOAL = (float(gx), float(gy), None if gyaw.strip().lower() == "none" else math.radians(float(gyaw)))
PARAMS = NavParams(**json.loads(a.params)) if a.params else NavParams()
GRID = OccupancyGrid.load(a.map)
_U = find_urdf()
FK = UrdfFK(_U) if _U else None


def log(**kw):
    kw.setdefault("wall", round(time.time(), 3))
    line = json.dumps(kw, ensure_ascii=False, default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o))
    if LOG:
        LOG.write(line + "\n")
        LOG.flush()


class Episode:
    def __init__(self):
        self.loc = TruthLocalizer(a.targets_file)
        self.obs = TruthObstacles(self.loc, [x for x in a.obstacle_ids.split(",") if x] or None, a.actors_file or None)
        self.nav = Navigator(GRID, self.loc, self.footprint, self.obs, PARAMS, log=lambda e: log(**e))
        self.started = False
        self.final = None
        self.q0 = None
        self.q_obs = None
        self.body_obs = None
        self.n = 0
        self.t0 = time.time()

    def footprint(self):
        """外形：手臂用正运动学（观测里的关节角，没有 URDF 时退回真值文件的夹爪中心）+ 手里拿着的物体（真值文件的夹爪接触）。"""
        tg = self.loc.last or {}
        held = Footprint.from_targets(tg).held_with_z() if tg else []
        if FK is not None and self.q_obs is not None:
            return Footprint.from_arm(FK, self.q_obs, self.body_obs or [-0.85, 1.7, -0.85, 0.0, 0.0], held)
        return Footprint.from_targets(tg) if tg else Footprint()

    def hold(self, res, n):
        q = self.q0
        res["left_arm"] = {"values": [list(q[:7])] * n, "kind": "JOINT_ABS"}
        res["right_arm"] = {"values": [list(q[7:])] * n, "kind": "JOINT_ABS"}
        res["left_effector"] = [[GRIP["left"]]] * n
        res["right_effector"] = [[GRIP["right"]]] * n
        return res

    def step(self, req):
        self.n += 1
        S = req.get("params", {}).get("states", {})
        if self.q0 is None and S.get("arm_joint_states"):
            self.q0 = [float(v) for v in S["arm_joint_states"]]
        if self.q0 is None:
            self.q0 = [0.0] * 14
        if S.get("arm_joint_states"):
            self.q_obs = [float(v) for v in S["arm_joint_states"]]
        if S.get("waist_joint_states") or S.get("body_joint_states"):
            self.body_obs = [float(v) for v in (S.get("waist_joint_states") or S.get("body_joint_states"))][:5]
        res = {}
        if self.final is not None:
            return self.hold(res, a.hold_chunk)
        if not self.started:
            if self.loc.pose() is None:
                return self.hold(res, a.hold_chunk)
            r = self.nav.start(GOAL, carrying=None if a.carry < 0 else bool(a.carry))
            self.started = True
            log(event="start", goal=GOAL, pose=self.loc.pose(), status=r.status, reason=r.reason, info=r.info,
                footprint=self.footprint().describe())
            if r.status == "failed":
                return self.finish(r, res)
        r = self.direct_step() if a.mode == "direct" else self.nav.step()
        if r.status in ("arrived", "failed"):
            return self.finish(r, res)
        if r.delta is None:
            log(event="wait", reason=r.reason, info=r.info, n=self.n)
            return self.hold(res, max(r.steps, 1))
        self.hold(res, r.steps)
        res["wheels"] = {"values": [list(r.delta)] * r.steps, "kind": "POSE_DELTA"}
        return res

    def direct_step(self):
        """对照组：base_move 式直线走（同 patches/agent2act_base_control.patch 的 BaseMotionExecutor 段长公式）。"""
        from navigation.navigator import NavResult
        from navigation.sources import relative
        p = self.loc.pose()
        self.direct_n = getattr(self, "direct_n", 0) + 1
        gx, gy, gyaw = GOAL
        d = math.hypot(gx - p[0], gy - p[1])
        yerr = 0.0 if gyaw is None else abs(math.atan2(math.sin(gyaw - p[2]), math.cos(gyaw - p[2])))
        if d < 0.05 and yerr < math.radians(3):
            self.nav.stats.update(result="arrived", hops=self.direct_n - 1)
            return NavResult("arrived", info={"pos_m": round(d, 4)})
        if self.direct_n > 40:
            return NavResult("failed", reason="too_many_moves")
        delta = list(relative(p, (gx, gy, gyaw if gyaw is not None else p[2])))
        n = math.hypot(delta[0], delta[1])
        if n > 1.5:
            delta[0] *= 1.5 / n
            delta[1] *= 1.5 / n
        if abs(delta[2]) > math.pi:
            delta[2] = math.copysign(math.pi, delta[2])
        dur = max(1.0, math.hypot(delta[0], delta[1]) / 0.5 + abs(delta[2]) / 0.8 + 1.0)
        log(event="hop", kind="direct", pose=p, delta=delta, steps=int(math.ceil(dur * 30)))
        return NavResult("moving", delta, int(math.ceil(dur * 30)))

    def finish(self, r, res):
        self.final = {"status": r.status, "reason": r.reason, "info": r.info, "stats": self.nav.stats,
                      "requests": self.n, "wall_s": round(time.time() - self.t0, 1), "pose": self.loc.pose()}
        log(event="finish", **self.final)
        if RESULT:
            tmp = RESULT + ".tmp"
            with open(tmp, "w") as f:
                json.dump(self.final, f, ensure_ascii=False, indent=1,
                          default=lambda o: None if isinstance(o, float) and math.isinf(o) else str(o))
            os.replace(tmp, RESULT)
        return self.hold(res, a.hold_chunk)


EP = None


def handle(ws):
    global EP
    if EP is None or EP.final is None and not EP.started:
        EP = Episode()
    log(event="connect", resumed=EP.started)
    try:
        for msg in ws:
            ws.send(msgpack.packb({"result": EP.step(msgpack.unpackb(msg, raw=False))}))
    except Exception as e:
        log(event="closed", error=f"{type(e).__name__}: {e}")


with serve(handle, "0.0.0.0", a.port, max_size=None) as server:
    print(f"[nav] {a.map} goal={GOAL} listening on {a.port}", flush=True)
    server.serve_forever()
