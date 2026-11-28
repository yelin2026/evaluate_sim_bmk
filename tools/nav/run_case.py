"""跑一个超市导航测评用例（geniesim4 容器里）：起导航服务 → genie_sim 回合（判定钩子 + 导航道具）→ 算指标。

  python3 tools/nav/run_case.py <用例 id> --cases configs/nav/store_cases.json --out <输出目录> [--port 18987]
         [--gripper-force 4] [--timeout 1500] [--policy nav|idle]

用例（configs/nav/store_cases.json）：
  {"id", "kind": "p2p"|"aisle"|"avoid"|"carry", "card": "NAV.P2P"|"NAV.AVOID"|"NAV.CARRY",
   "start": [x, y, yaw_deg], "goal": [x, y, yaw_deg], "actors": [...BMK_NAV_ACTORS 的 actors...],
   "carry": {"obj": "doc_juice", "hand": "right"}, "desc": "..."}
判定卡由规格卡原子（specs/atoms/NAV.*.yaml）生成：去掉 robot_pose 初始化（起点由 BMK_ROBOT_START 放），
带物用例保留 holding 初始化（钩子把果汁放进右手并合爪）；t_max 按规格卡的规则用最短路径长度算（L / 0.3 m/s × 2，
避障 / 带物再 × 1.5），不少于 20 s。

输出 <out>/<id>/：hook/（判定钩子）、video/、nav_log.jsonl、nav_result.json、case_result.json（指标）、sim.log、server.log。
指标（case_result.json）：
  success      判定卡判成功（到达 0.15 m / 10° 并静止 1 s，且没有致命违规）
  spl          success × 最短路径长度 / max(最短路径长度, 实际走过的路径长度)
  collisions   机身碰撞次数：collision_scene 事件 + 和道具（纸箱 / 行人）的接触次数
  min_obstacle_m  全程底盘矩形到静态障碍（地图）和临时障碍的最小距离（按钩子录的底盘位姿算）
  min_human_m  到行人的最小距离（钩子 nav_actors）
  fallen       跌倒；time_s 到达用时（仿真秒，判定卡计时）；path_m 实际路径长度
"""
import argparse
import json
import math
import os
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from navigation.footprint import Footprint  # noqa: E402
from navigation.grid import OccupancyGrid  # noqa: E402
from navigation.planner import GlobalPlanner  # noqa: E402

TASK = "g2m_nav_store"      # 缺省场景任务；用例可用 "task" 换（kosmo 对照用例用 kosmo G2m 任务的场景）


def card_for(case, L):
    atom = yaml.safe_load((REPO / "specs/atoms" / f"{case['card']}.yaml").read_text())
    atom = dict(atom)
    atom["id"] = f"{case['card']}." + "".join(ch for ch in case["id"].upper() if ch.isalnum())   # 规格卡 id 只许大写字母数字和点
    init = []
    if case.get("carry"):
        init.append({"holding": {"hand": "$hand", "obj": "$obj"}})
        atom.setdefault("params", {})["hand"] = {"type": "enum", "values": ["left", "right"]}
    atom["init"] = init
    k = 1.5 if case["card"] in ("NAV.AVOID", "NAV.CARRY") else 1.0
    atom["t_max"] = float(max(20, math.ceil(L / 0.3 * 2 * k)))
    atom["notes"] = f"tools/nav/run_case.py 生成：{case.get('desc', '')}；最短路径 {L:.2f} m"
    return atom


def shortest(grid, start, goal):
    fp = Footprint()
    pl = GlobalPlanner(grid)
    for r in (fp.inscribed, fp.radius):
        p = pl.plan(start[:2], goal[:2], r)
        if p is not None:
            return p
    return None


def metrics(W: Path, case, grid, L):
    hooks = sorted((W / "hook").glob("2*"))
    out = {"id": case["id"], "kind": case["kind"], "card": case["card"], "shortest_m": round(L, 3),
           "policy": (json.loads((W / "meta.json").read_text()).get("policy") if (W / "meta.json").exists() else None)}
    if not hooks or not (hooks[-1] / "result.json").exists():
        out.update(status="no_result")
        return out
    H = hooks[-1]
    res = json.loads((H / "result.json").read_text())
    r = res.get("result") or {}
    out["success"] = bool(r.get("success"))
    out["end_reason"] = r.get("end_reason")
    out["violations"] = [v.get("type") for v in (r.get("violations") or [])]
    out["failure_tags"] = r.get("failure_tags")
    out["valid"] = res.get("valid")
    out["hook_errors"] = res.get("errors", [])[:5]
    poses, fallen, imp_frames, t_end, speeds = [], False, 0, 0.0, []
    for ln in open(H / "states.jsonl"):
        s = json.loads(ln)
        b = s["robot"]["base"]
        poses.append((b[0], b[1], math.radians(b[2]), s["t"]))
        fallen |= bool(s.get("robot_fallen"))
        imp_frames += (s.get("robot_scene_impulse") or 0) > 5.0
        speeds.append(s["robot"].get("speed", 0.0))
        t_end = s["t"]
    P = np.array(poses)
    path = float(np.sum(np.hypot(np.diff(P[:, 0]), np.diff(P[:, 1])))) if len(P) > 1 else 0.0
    # 底盘矩形到障碍的最小距离：静态地图 + 临时障碍盒
    acts = [a for a in case.get("actors", []) if a.get("kind") == "box"]
    g = grid.with_obstacles([], [(a["pos"][0], a["pos"][1], a["half"][0], a["half"][1], math.radians(a.get("yaw_deg", 0)))
                                 for a in acts]) if acts else grid
    fp = Footprint(padding=0.0)
    pts = fp.points(0.03)
    dmin = math.inf
    for x, y, yaw, _ in P[:: max(1, len(P) // 400)]:
        c, s_ = math.cos(yaw), math.sin(yaw)
        dmin = min(dmin, float(np.min(g.clearance(x + c * pts[:, 0] - s_ * pts[:, 1], y + s_ * pts[:, 0] + c * pts[:, 1]))))
    na = res.get("nav_actors") or {}
    contacts = sum((na.get("contacts") or {}).values())
    coll_events = sum(1 for v in out["violations"] if v == "collision_scene")
    hum = [v for v in (na.get("min_dist_m") or {}).values() if v is not None]
    t_succ = r.get("first_achieved_t") if out["success"] else None
    out.update(path_m=round(path, 3), collisions=coll_events + contacts, impulse_frames=imp_frames, actor_contacts=contacts,
               min_obstacle_m=round(dmin, 3), min_human_m=round(min(hum), 3) if hum else None, fallen=fallen,
               time_s=round(float(t_succ), 2) if t_succ else round(t_end, 2), max_speed=round(max(speeds or [0]), 3))
    out["spl"] = round(L / max(L, path), 3) if out["success"] else 0.0
    gx, gy, gyaw = case["goal"]
    x, y, yaw, _ = P[-1]
    out["final_pos_err_m"] = round(math.hypot(gx - x, gy - y), 3)
    out["final_yaw_err_deg"] = round(abs((math.degrees(yaw) - gyaw + 180) % 360 - 180), 2)
    nr = W / "nav_result.json"
    if nr.exists():
        n = json.loads(nr.read_text())
        out["nav"] = {"status": n.get("status"), "reason": n.get("reason"),
                      **{k: n.get("stats", {}).get(k) for k in ("hops", "waits", "replans", "stuck_events", "planned_length_m",
                                                                  "issued_s", "min_clearance_m", "min_human_dist_m")}}
    out["judge"] = {k: r.get(k) for k in ("success", "end_reason", "first_achieved_t", "end_t", "steps_used", "t_max_steps",
                                          "hold_s", "transient_success") if k in r}
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("case")
    ap.add_argument("--cases", default=str(REPO / "configs/nav/store_cases.json"))
    ap.add_argument("--out", required=True)
    ap.add_argument("--map", default=str(REPO / "configs/nav/maps/sandbox_store"))
    ap.add_argument("--port", type=int, default=18987)
    ap.add_argument("--gripper-force", type=float, default=15)
    ap.add_argument("--timeout", type=int, default=1800)
    ap.add_argument("--policy", default="nav", help="nav：导航技能；direct：对照组（base_move 式直线走）；idle：不动（判定链路检查）")
    ap.add_argument("--record", default="true")
    ap.add_argument("--metrics-only", action="store_true")
    ap.add_argument("--settle-timeout", default="0", help="BMK_SETTLE_TIMEOUT：观测前等底盘停稳的上限（仿真秒）。导航测评缺省 0："
                    "导航技能自己拆小段控速，不需要每段停稳（default = genie_sim 缺省 2 s）")
    a = ap.parse_args()
    cases_doc = json.load(open(a.cases))
    cases = {c["id"]: c for c in cases_doc["cases"]}
    case = cases[a.case]
    W = Path(a.out) / case["id"]
    W.mkdir(parents=True, exist_ok=True)
    if case.get("map") or cases_doc.get("map"):
        a.map = str(REPO / (case.get("map") or cases_doc["map"]))
    task = case.get("task") or cases_doc.get("task_name") or TASK
    if case.get("gripper_force") is not None:
        a.gripper_force = case["gripper_force"]
    grid = OccupancyGrid.load(a.map)
    # 最短路径（t_max 和 SPL 用）按这个回合的实际环境算：临时障碍（纸箱 / 堆头）也算进去；行人不算
    boxes = [(x["pos"][0], x["pos"][1], x["half"][0], x["half"][1], math.radians(x.get("yaw_deg", 0)))
             for x in case.get("actors", []) if x.get("kind") == "box"]
    sp = shortest(grid.with_obstacles([], boxes) if boxes else grid, case["start"], case["goal"])
    L = sp.length if sp else math.hypot(case["goal"][0] - case["start"][0], case["goal"][1] - case["start"][1])
    if a.metrics_only:
        m = metrics(W, case, grid, L)
        (W / "case_result.json").write_text(json.dumps(m, ensure_ascii=False, indent=1))
        print(json.dumps(m, ensure_ascii=False))
        return
    card = card_for(case, L)
    (W / "card.yaml").write_text(yaml.safe_dump(card, allow_unicode=True, sort_keys=False))
    bind = {"goal": "nav_goal"}
    if case.get("carry"):
        bind.update(obj=case["carry"]["obj"], hand=case["carry"].get("hand", "right"), mode="hand")
    if case["card"] == "NAV.AVOID":
        bind["obstacle_type"] = case.get("obstacle_type", "static")
    actors_state = str(W / "actors.json")
    nav_actors = {"goal": {"pos": case["goal"][:2], "yaw_deg": case["goal"][2]}, "actors": case.get("actors", []),
                  "state_file": actors_state}
    for f in ("targets.json", "actors.json", "nav_log.jsonl", "nav_result.json"):
        (W / f).unlink(missing_ok=True)
    env = dict(os.environ)
    env.update(BMK_OUT=str(W / "hook"), BMK_SPEC=str(W / "card.yaml"), BMK_BINDINGS=json.dumps(bind), BMK_CARD_END="1",
               BMK_TARGET_FILE=str(W / "targets.json"), BMK_ROBOT_START=",".join(str(v) for v in case["start"]),
               BMK_NAV_ACTORS=json.dumps(nav_actors), BMK_SCENE_IMPULSE="1", BMK_SIM_PACED_HZ="30", BMK_CONTROL_HZ="30",
               BMK_REACH="0")
    if a.settle_timeout not in ("", "default"):
        env["BMK_SETTLE_TIMEOUT"] = a.settle_timeout
    if case.get("carry"):
        env["BMK_INIT"] = "1"
    grip = []
    if case.get("carry"):
        grip = ["--grip", f"{case['carry'].get('hand', 'right')}=-0.91"]
    meta = {"case": case, "shortest_m": L, "shortest_path": sp.points.tolist() if sp else None, "card_t_max": card["t_max"],
            "policy": a.policy, "task": task, "map": a.map, "settle_timeout": a.settle_timeout, "start_wall": time.time()}
    (W / "meta.json").write_text(json.dumps(meta, ensure_ascii=False, indent=1))
    srv = None
    if a.policy in ("nav", "direct"):
        cmd = [sys.executable, str(REPO / "tools/nav/nav_server.py"), "--port", str(a.port), "--map", a.map, "--mode", a.policy,
               "--goal=" + ",".join(str(v) for v in case["goal"]), "--targets-file", str(W / "targets.json"),
               "--actors-file", actors_state, "--log", str(W / "nav_log.jsonl"), *grip]
        np_ = {**(cases_doc.get("nav_params") or {}), **(case.get("nav_params") or {})}
        if np_:
            cmd += ["--params", json.dumps(np_)]
    else:
        cmd = [sys.executable, str(REPO / "tools/nav/nav_server.py"), "--port", str(a.port), "--map", a.map,
               "--goal=" + ",".join(str(v) for v in case["start"]), "--targets-file", "/nonexistent", *grip]
    srv = subprocess.Popen(cmd, stdout=open(W / "server.log", "w"), stderr=subprocess.STDOUT)
    time.sleep(3)
    sim = ["timeout", str(a.timeout), str(REPO / "tools/bmk_bench.sh"), task, "--infer-host", f"localhost:{a.port}", "--",
           "--benchmark.instance_ids=0", f"--benchmark.gripper_drive_max_force={a.gripper_force}",
           f"--benchmark.record={a.record}", f"--benchmark.record_video_dir={W / 'video'}",
           f"--benchmark.output_dir={W / 'geniesim'}", "--benchmark.pause_physics_during_inference=true", "--app.headless=true"]
    t0 = time.time()
    rc = subprocess.call(sim, stdout=open(W / "sim.log", "w"), stderr=subprocess.STDOUT, env=env)
    srv.terminate()
    m = metrics(W, case, grid, L)
    m.update(sim_rc=rc, wall_s=round(time.time() - t0, 1))
    (W / "case_result.json").write_text(json.dumps(m, ensure_ascii=False, indent=1))
    print(json.dumps(m, ensure_ascii=False))


if __name__ == "__main__":
    main()
