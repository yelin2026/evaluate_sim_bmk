"""Diagnosis 层的逐回合溯因数据（a2a_report_data.py 调用，在 P110 容器里跑）。

设计对应 docs/eval_framework.md “诊断层”：D1 执行阶段打点 → 首个失败阶段 → 责任模块，外加证据链。
三类证据，全部来自回合目录里已经存下的记录，不另跑仿真：
  仿真状态   hook/*/states.jsonl（20 Hz）：夹爪开合与接触、物体位姿、底盘位姿 / 速度 / 转速、跌倒标志、门角度、撞场景冲量
  判定事件   hook/*/result.json（在线判定）：检查点达成时刻、抓持丢失 / 恢复、违规
  决策记录   agent2act.action-events.jsonl：每次规划的指令、理由、模型自述的证据、被执行器拒掉的候选（逆解不收敛等）、
             下发的控制步数；控制步 ↔ 仿真时间用 states 的 step 字段对齐
输出 episode_diag(...) → dict，写进 episodes.jsonl 的 "diag" 字段，gen_report.py 的 07 节按它出逐回合溯因卡和跨回合统计。
规则（阶段定义、责任模块、察觉关键词）都在本文件里，改规则只改这里。"""
import json
import math
import re
from collections import Counter
from pathlib import Path

# ---------- 责任模块（D1 的模块划分，加上“全身协调”“效率”两类移动版才有的） ----------
MODULES = {
    "perception": "感知（找目标 / 看清相对位置）",
    "stance": "站位（底盘停的位置让手臂够不着或挡路）",
    "grasp_plan": "抓取规划（抓法、夹爪位姿选错）",
    "control": "控制（执行中抓不牢、滑脱）",
    "whole_body": "全身协调（底盘与手臂配合、带物移动、防倾倒）",
    "planning": "任务规划（步骤顺序、落点、路线）",
    "efficiency": "决策效率（每步走得太少，时限内来不及）",
    "monitoring": "执行监控（没察觉失败、没及时纠正）",
}
MODULE_SHORT = {k: v.split("（")[0] for k, v in MODULES.items()}

# 滑脱后的下一步就张着夹爪回去够东西，也是察觉了（12-16：取热饮 6 次滑脱有 5 次这样，没写“滑了”就被记成没察觉）
BACK_RE = re.compile(r"\bopen (?:right |left )?gripper\b.{0,60}\b(?:over|around|onto|above|behind|beside|down|to)\b", re.I | re.S)
AWARE_RE = re.compile(r"\b(drop|dropped|dropping|fell|fallen|falling|slip|slipped|slipping|lost|losing|no longer (?:held|holding|in)|"
                      r"not (?:held|holding|grasped|in (?:the )?gripper)|missed|empty|on the floor|rolled|rolling|knocked|tipped|"
                      r"tilted|toppled|escaped|released (?:unintentionally|accidentally)|without (?:grasping|capturing|holding))\b", re.I)
EMPTY_RE = re.compile(r"closed (?:completely |fully )?(?:together |in empty air|without)|missed (?:the )?(?:pinch|grasp)|empty", re.I)


LOSS_DEBOUNCE_S = 0.5


def _f(x, n=2):
    return None if x is None else round(float(x), n)


# ---------- 决策记录 ----------
BASE_KEYS = {"base_move", "navigate_to", "push_base"}                       # 会动底盘的动作
GRIP_KEYS = {"grippers", "open_gripper", "close_gripper", "set_gripper"}    # 只动夹爪的动作


def _action_keys(motion):
    """一次决策里用到的动作名：原子动作写在 candidates[0]，技能轨写在 waypoints（每个路点一个技能）。
    12-16 以前只看 candidates，技能轨的底盘决策恒为 0。"""
    cs = motion.get("candidates") or [{}]
    ks = {k for k, v in (cs[0] or {}).items() if v not in (None, [], {})}
    for w in motion.get("waypoints") or []:
        if isinstance(w, dict):
            ks |= {k for k, v in w.items() if v not in (None, [], {})}
    return ks


def decisions_of(segs, req_files=None):
    """segs: [(回合目录, 该段第一帧之前的控制步偏移)]。返回每次下发 / 被拒的决策，按发生顺序。"""
    out = []
    for ep, step_off in segs:
        f = ep / "agent2act.action-events.jsonl"
        if not f.exists():
            continue
        cum = step_off
        diag_txt, http_err, cand_keys = {}, Counter(), {}
        rejected, reqs = [], []
        for line in open(f, encoding="utf-8", errors="ignore"):
            try:
                d = json.loads(line)
            except Exception:
                continue
            k, x = d.get("kind"), d.get("data") or {}
            if k == "simulator-request":
                reqs.append((d.get("inference_id"), str(d.get("artifact_path") or "")))
            elif k == "decision-diagnostics":
                rep = x.get("report") or {}
                diag_txt[x.get("sequence")] = " ".join(str(ev.get("finding", "")) for ev in rep.get("evidence") or [])[:1200]
            elif k == "planner-output-decision":
                dec = x.get("decision") or {}
                cand_keys[x.get("sequence")] = _action_keys(dec.get("motion") or {})
            elif k == "llm-http-error":
                http_err[x.get("sequence")] += 1
            elif k == "runtime-event":
                st = x.get("status")
                seq = x.get("sequence")
                if st == "issued":
                    steps = int(x.get("issued_steps") or 0)
                    dec = x.get("decision") if isinstance(x.get("decision"), dict) else {}
                    c0 = cand_keys.get(seq) or cand_keys.get(int(seq) if str(seq).isdigit() else seq) or set()
                    out.append({"seq": int(seq) if str(seq).isdigit() else seq, "step0": cum, "steps": steps, "iid": d.get("inference_id"),
                                "instruction": (x.get("instruction") or "")[:220],
                                "reason": (x.get("reason") or "")[:700],
                                "status": (dec.get("status") if isinstance(dec, dict) else None) or "continue",
                                "base": bool(c0 & BASE_KEYS), "waist": "waist_yaw" in c0,
                                "arm": "left" if "left_pose" in c0 else ("right" if "right_pose" in c0 else None),
                                "gripper_only": bool(c0) and c0 <= GRIP_KEYS,
                                "rejected_before": len([r for r in rejected if r == seq]),
                                "latency_s": None})
                    cum += steps
                elif st == "rejected":
                    rejected.append(seq)
                    out.append({"seq": int(seq) if str(seq).isdigit() else seq, "step0": cum, "steps": 0, "rejected": True, "iid": d.get("inference_id"),
                                "error": _rej_kind(str(x.get("error") or "")), "latency_s": _f(x.get("latency_s"), 1)})
                elif st == "episode_done":
                    pass
        if req_files is not None:
            req_files += [(i, ep / "agent2act.trace" / a.split("agent2act.trace/", 1)[1]) for i, a in reqs if "agent2act.trace/" in a]
        for o in out:
            if o.get("rejected"):
                continue
            o["evidence"] = diag_txt.get(o["seq"]) or diag_txt.get(str(o["seq"])) or ""
            o["http_errors"] = http_err.get(o["seq"], 0) + http_err.get(str(o["seq"]), 0)
    return out


def _rej_kind(err):
    if "IK did not converge" in err or "ik" in err.lower() and "converge" in err.lower():
        return "逆解不收敛（够不着或姿态超关节限位）"
    if "collision" in err.lower():
        return "候选会碰撞"
    if "limit" in err.lower():
        return "超出限位"
    return err[:60] or "被拒"


# ---------- 仿真状态 ----------
def _held(st, obj):
    """obj 在哪只手里（夹爪合着且接触到它）；不在手里返回 None。"""
    for arm, g in (st.get("grippers") or {}).items():
        if g.get("closed") and obj in (g.get("contacts") or []):
            return arm
    return None


def _closed(st):
    return {arm: bool(g.get("closed")) for arm, g in (st.get("grippers") or {}).items()}


def _finger(st, arm):
    """这只手的主动手指关节读数（关节名里带 gripper 和 _l_ / _r_）；机型没有这种关节时返回 None。"""
    k = f"_{arm[:1]}_"
    return next((v for n, v in (st.get("joints") or {}).items() if n.startswith("robot.") and "gripper" in n and k in n and v is not None), None)


def _door_deg(st, mw):
    v = (st.get("joints") or {}).get(f"{mw}.door")      # 契约 Microwave.door 已是角度（0–106°，K01.yaml）
    return None if v is None else abs(v)


def task_objs(kid, bindings, subtasks=None):
    """(要拿在手里的物体, 合爪该碰到的目标)：前者算滑脱 / 松手 / 带物移动，后者判抓空。
    12-16 以前只有 K01–K03 配了物体，其他卡的滑脱、带物移动恒为 0、碰到任何东西都算抓到；现在按卡的绑定和检查点推：
    有抓 / 抬检查点的卡，物体 = tool（拧螺丝拿的是螺丝刀），否则 obj 和 d1–d9；拧盖、开门开抽屉没有“拿着”这回事，只有目标。"""
    if kid in ("K01", "K02", "K03"):
        o = {"K01": [], "K02": [bindings.get("orange") or bindings.get("thermos")],
             "K03": [bindings.get("d1"), bindings.get("d2"), bindings.get("d3")]}[kid]
        o = [x for x in o if x]
        return o, o
    g = lambda ks: [bindings[k] for k in ks if isinstance(bindings.get(k), str)]   # noqa: E731
    held = []
    if any(str(c).startswith(("grasp", "grip", "both_hands", "lift")) for c in subtasks or {}):
        held = g(["tool"]) or g(["obj"] + [f"d{i}" for i in range(1, 10)])
    # 12-16：又开门又拿东西的任务（取热饮），握门把手也是该碰到的目标；原来只认物体，每次握把手都算抓空（62 次里误算了大半）
    return held, (held + [x for x in g(["art"]) if x not in held]) or g(["obj", "art"])


def state_series(raw, kid, bindings, dt=1.0, subtasks=None):
    """按 dt 秒取样的时间序列（报告画图、写证据用）+ 逐帧扫出的事件。"""
    objs, targets = task_objs(kid, bindings, subtasks)
    # 布料（FEM / 粒子）没有刚体接触记录，夹爪接触永远是空的：量不出来，报“没有记录”，不能报 0
    cloth = any("cloth.n" in (st.get("coverage") or {}) for st in raw[:50])
    hold = "norec" if cloth else ("ok" if objs else "na")
    if cloth:
        objs, targets = [], []
    mw = bindings.get("mw")
    series, events = [], []
    last_t = -1e9
    prev_closed, prev_held, prev_fallen = {}, {o: None for o in objs}, False
    pending_close = []       # (arm, t) 夹爪刚合上，1 s 内看是否抓到东西
    pending_loss = {}        # obj → 丢失事件，去抖期满才算
    empty_closes, closes = [], []
    moving_t, carry_move_t, dist, carry_dist = 0.0, 0.0, 0.0, 0.0
    prev_xy, prev_t = None, None
    first_fall = None
    impulse_events = []
    open_ref, fing, fmax = {}, {}, {}             # 手指关节：张开时的值、离张开位置多远（随时间）、最大值

    def opening(arm, t0):
        """丢失前 0.2 s 到现在，手指明显往外张了（超过行程的 10%）。没有手指关节读数时返回 False。"""
        h = fing.get(arm) or []
        ref = next((v for tt, v in reversed(h) if tt <= t0 - 0.2), None)
        return bool(h) and ref is not None and h[-1][1] < ref - 0.1 * (fmax.get(arm) or 1)
    for st in raw:
        t = st.get("t") or 0.0
        rob = st.get("robot") or {}
        base = rob.get("base") or [None, None, None]
        held_any = any(_held(st, o) for o in objs)
        if prev_xy is not None and base[0] is not None:
            d = math.hypot(base[0] - prev_xy[0], base[1] - prev_xy[1])
            if d < 0.5:                       # 跳变（续跑拼接）不算
                dist += d
                if held_any:
                    carry_dist += d
            spd = abs(rob.get("speed") or 0); yr = abs(rob.get("yaw_rate") or 0)
            if spd > 0.05 or yr > 5:
                moving_t += t - prev_t
                if held_any:
                    carry_move_t += t - prev_t
        prev_xy, prev_t = (base[0], base[1]) if base[0] is not None else prev_xy, t
        cl = _closed(st)
        for arm, c in cl.items():
            v = _finger(st, arm)
            if v is not None:
                if not c or arm not in open_ref:
                    open_ref[arm] = v
                fing.setdefault(arm, []).append((t, abs(v - open_ref[arm])))
                fmax[arm] = max(fmax.get(arm, 0), fing[arm][-1][1])
        for arm, c in cl.items():
            if c and not prev_closed.get(arm):
                pending_close.append((arm, t))
        for arm, t0 in list(pending_close):
            g = (st.get("grippers") or {}).get(arm) or {}
            got = [o for o in targets if o in (g.get("contacts") or [])] if targets else (g.get("contacts") or [])
            if got:
                closes.append({"t": _f(t0), "arm": arm, "got": got[0]}); pending_close.remove((arm, t0))
            elif t - t0 > 1.0 or not g.get("closed"):
                if kid != "K01":
                    empty_closes.append({"t": _f(t0), "arm": arm}); closes.append({"t": _f(t0), "arm": arm, "got": None})
                pending_close.remove((arm, t0))
        prev_closed = cl
        # 抓持去抖：接触闪断 0.5 s 内又接上的不算丢失（夹着瓶子时接触点会一帧一帧地断续）
        for o in objs:
            h = _held(st, o)
            pl = pending_loss.get(o)
            if pl and h:
                if t - pl["t"] <= LOSS_DEBOUNCE_S:
                    pending_loss.pop(o)
            elif pl and t - pl["t"] <= LOSS_DEBOUNCE_S:
                # 张开夹爪时接触先断、“合着”标志后变。看手指往哪边走：松手时往外张，真滑脱时没了阻挡会继续合紧
                if pl["type"] == "slip" and (not cl.get(pl["arm"]) or opening(pl["arm"], pl["t"])):
                    pl["type"] = "release"
            elif pl and t - pl["t"] > LOSS_DEBOUNCE_S:
                events.append(pending_loss.pop(o))
            if prev_held[o] and not h:
                g = (st.get("grippers") or {}).get(prev_held[o]) or {}
                pos = ((st.get("objects") or {}).get(o) or {}).get("pos") or [None] * 3
                pending_loss[o] = {"type": "release" if not g.get("closed") else "slip", "t": _f(t), "obj": o, "arm": prev_held[o],
                                   "obj_z": _f(pos[2]), "base_speed": _f(rob.get("speed")), "yaw_rate": _f(rob.get("yaw_rate"), 1),
                                   "impulse": _f(st.get("robot_scene_impulse"))}
            elif h and not prev_held[o] and o not in pending_loss and not (pl and h):
                events.append({"type": "pick", "t": _f(t), "obj": o, "arm": h})
            prev_held[o] = h
        imp = st.get("robot_scene_impulse") or 0
        if imp > 5:
            impulse_events.append((t, imp))
        fl = bool(st.get("robot_fallen"))
        if fl and not prev_fallen and first_fall is None:
            first_fall = t
        prev_fallen = fl
        if t - last_t >= dt:
            last_t = t
            rec = {"t": _f(t, 1), "x": _f(base[0]), "y": _f(base[1]), "yaw": _f(base[2], 0),
                   "v": _f(rob.get("speed")), "w": _f(rob.get("yaw_rate"), 1), "fall": fl,
                   "sup": rob.get("com_in_support"), "h": _f(rob.get("height_ratio"))}
            if mw:
                rec["door"] = _f(_door_deg(st, mw), 1)
            for i, o in enumerate(objs):
                pos = ((st.get("objects") or {}).get(o) or {}).get("pos") or [None] * 3
                rec[f"o{i}"] = [_f(pos[0]), _f(pos[1]), _f(pos[2])]
                rec[f"h{i}"] = _held(st, o)
            series.append(rec)
    events += list(pending_loss.values())
    events.sort(key=lambda e: e["t"] or 0)
    # 合并相邻的撞场景冲量（同一次碰撞 0.5 s 内的帧算一次）
    hits = []
    for t, imp in impulse_events:
        if hits and t - hits[-1]["t1"] < 0.5:
            hits[-1]["t1"] = t; hits[-1]["peak"] = max(hits[-1]["peak"], imp)
        else:
            hits.append({"t0": t, "t1": t, "peak": imp})
    return {"series": series, "events": events, "closes": closes, "empty_closes": empty_closes,
            "first_fall_t": _f(first_fall), "hits": [{"t": _f(h["t0"]), "peak": _f(h["peak"], 1)} for h in hits],
            "moving_s": _f(moving_t, 1), "carry_move_s": _f(carry_move_t, 1), "dist_m": _f(dist), "carry_dist_m": _f(carry_dist),
            "objs": objs, "hold": hold}


def request_times(req_files, raw, tol=0.02):
    """每次规划请求对应的仿真秒：请求里带着机器人当时的双臂关节角和夹爪读数，和逐帧状态里的对上就是那一刻（规划时仿真停着）。
    A 技能轨一次决策会执行一整段技能，issued_steps 只记第一小段，按步数累加会把所有决策挤到开头几秒（12-16）。
    → {inference_id: t}；对不上（误差 > tol rad、没有存请求、机型关节名不同）的不给，调用方退回按步数算。"""
    rx = re.compile(r"_arm_([lr])_joint(\d)$")
    names = sorted((m.group(1), int(m.group(2)), n) for n in (raw[0].get("joints") or {}) if n.startswith("robot.") for m in [rx.search(n)] if m) if raw else []
    if len(names) != 14:
        return {}
    grip = [next((n for n in raw[0]["joints"] if "gripper" in n and f"_{a}_" in n), None) for a in "lr"]
    cols = [n for _, _, n in names] + [g for g in grip if g]
    pts = [(st.get("t") or 0.0, [(st.get("joints") or {}).get(c) or 0.0 for c in cols]) for st in raw]
    out, i0 = {}, 0
    for iid, f in req_files:
        try:
            s = json.load(open(f, encoding="utf-8"))["params"]["states"]
            q = list(s["arm_joint_states"]) + (list(s.get("gripper_states") or []) if all(grip) else [])
        except Exception:
            continue
        if len(q) != len(cols):
            continue
        cost = [max(abs(a - b) for a, b in zip(q, v)) for _, v in pts[i0:]]
        if not cost or min(cost) > tol:
            continue
        # 手臂没动的那几次（开底盘、转腰）会有一整段都对得上：取最早的
        j = next(n for n, c in enumerate(cost) if c <= min(cost) + 0.002)
        i0 += j
        out[iid] = pts[i0][0]
    return out


def step_to_t(raw):
    """控制步 → 仿真秒（states 的 step 是控制步计数）。"""
    pts = [(st.get("step"), st.get("t")) for st in raw if st.get("step") is not None]
    def f(step):
        lo, hi = 0, len(pts) - 1
        if not pts:
            return None
        while lo < hi:
            mid = (lo + hi) // 2
            if pts[mid][0] < step:
                lo = mid + 1
            else:
                hi = mid
        return pts[lo][1]
    return f


# ---------- 汇总一回合 ----------
def episode_diag(segs, raw, row, bindings):
    kid = row["spec"]
    S = state_series(raw, kid, bindings, subtasks=row.get("subtasks"))
    s2t = step_to_t(raw)
    req_files = []
    decs = decisions_of(segs, req_files)
    rt = request_times(req_files, raw)
    last = 0.0
    for d in decs:
        t = rt.get(d.get("iid"))
        t = s2t(d["step0"] + 1) if t is None else t
        last = max(last, t or 0.0)            # 时刻不倒退（个别请求对不上、退回按步数算时）
        d["t"] = _f(last, 1)
    issued = [d for d in decs if not d.get("rejected")]
    rej = [d for d in decs if d.get("rejected")]
    on = row.get("online_judge") if isinstance(row.get("online_judge"), dict) else {}
    losses = on.get("losses") or []
    end_t = row.get("sim_s") or (raw[-1].get("t") if raw else 0)

    def dec_before(t, n=1):
        ds = [d for d in issued if d.get("t") is not None and d["t"] <= t]
        return ds[-n:]

    def dec_after(t, n=1):
        ds = [d for d in issued if d.get("t") is not None and d["t"] > t]
        return ds[:n]

    # 失败察觉：每次丢东西（判定里的 lost:grasp / 状态里的滑脱、松手）之后的下一次决策，理由或证据里有没有提到
    # 松手（夹爪张开）是模型自己下的指令：看下令那次决策的理由，若写着“合空了 / 没抓住”，就是把抓住误判成抓空（感知误判）；
    # 滑脱（夹爪合着却没接触了）才查察觉：之后两次决策的理由 / 证据里有没有提到东西掉了
    aware, misjudged = [], []
    for e in S["events"]:
        if e["type"] == "release":
            pb = dec_before(e["t"], 1)
            if pb and EMPTY_RE.search(pb[0]["reason"] + " " + pb[0].get("evidence", "")):
                e["misjudged_empty"] = True
                misjudged.append({"t": e["t"], "obj": e["obj"], "dec_t": pb[0]["t"], "instruction": pb[0]["instruction"],
                                  "reason": pb[0]["reason"][:300]})
            continue
        if e["type"] != "slip":
            continue
        nx = dec_after(e["t"] - 0.5, 2)       # 滑脱要连续几帧没接触才确认，时刻会晚于看到画面的那次决策
        txt = " ".join((d["reason"] + " " + d.get("evidence", "")) for d in nx)
        aware.append({"t": e["t"], "type": e["type"], "obj": e["obj"], "noticed": bool(AWARE_RE.search(txt) or (e["type"] == "slip" and BACK_RE.search(nx[0]["instruction"] or ""))) if nx else None,
                      "next_t": nx[0]["t"] if nx else None, "next_instruction": nx[0]["instruction"] if nx else None,
                      "next_reason": nx[0]["reason"][:300] if nx else None,
                      "moving": (e.get("base_speed") or 0) > 0.05 or abs(e.get("yaw_rate") or 0) > 5})
    # 抓空：状态里夹爪合上 1 s 内没碰到目标；模型自述“合空了”的决策次数
    self_empty = sum(1 for d in issued if EMPTY_RE.search(d["reason"] + " " + d.get("evidence", "")))
    false_complete = sum(1 for d in issued if d.get("status") == "complete") if not row.get("success") else 0
    # 指令重复：连续两次指令几乎一样（去掉数字后相同）
    norm = [re.sub(r"[\d.\-]+", "#", d["instruction"].lower()) for d in issued]
    repeats = sum(1 for a, b in zip(norm, norm[1:]) if a == b)
    steps = [d["steps"] for d in issued]
    agent = {
        "decisions": len(issued), "rejected": len(rej),
        "rejected_kinds": Counter(d["error"] for d in rej).most_common(),
        "steps_per_decision": _f(sum(steps) / len(steps), 1) if steps else None,
        "sim_s_per_decision": _f(end_t / len(issued), 2) if issued else None,
        "base_decisions": sum(d["base"] for d in issued), "gripper_only": sum(d["gripper_only"] for d in issued),
        "waist_decisions": sum(d["waist"] for d in issued),
        "self_reported_empty": self_empty, "false_complete": false_complete, "repeats": repeats,
        "http_errors": sum(d.get("http_errors", 0) for d in issued),
        "complete_claims": sum(1 for d in issued if d.get("status") == "complete"),
    }
    agent["misjudged_empty"] = len(misjudged)
    out = {"agent": agent, "aware": aware, "misjudged": misjudged, "empty_closes": S["empty_closes"], "closes": S["closes"],
           "events": S["events"], "hits": S["hits"], "first_fall_t": S["first_fall_t"],
           "moving_s": S["moving_s"], "carry_move_s": S["carry_move_s"], "dist_m": S["dist_m"], "carry_dist_m": S["carry_dist_m"],
           "dec_time_src": f"{len(rt)}/{len(req_files)}", "hold": S["hold"], "objs": S["objs"], "series": S["series"], "losses": losses, "recoveries": on.get("recoveries"),
           "decision_times": [d["t"] for d in issued], "reject_times": [d["t"] for d in rej]}
    if S["first_fall_t"] is not None:
        pb = dec_before(S["first_fall_t"], 1)
        out["last_instruction_before_fall"] = pb[0]["instruction"] if pb else None
    out.update(attribute(kid, row, out, S, issued, rej, dec_before, dec_after, end_t, bindings))
    return out


# ---------- 执行阶段与责任模块（D1） ----------
STAGES = {
    "K01": ["走到微波炉前", "碰到门 / 把手", "门拉到 20°", "门拉到 45°", "门拉到 60°"],
    "K02": ["靠近橘子", "合爪抓住", "抬起", "带着走不掉", "到目标桌 0.5 m 内", "放稳"],
    "K03": ["靠近饮料", "合爪抓住", "抬起", "移到车上方并松手入车", "三瓶都进车"],
}


def _first_t(series, key, cond):
    for r in series:
        v = r.get(key)
        if v is not None and cond(v):
            return r["t"]
    return None


def attribute(kid, row, out, S, issued, rej, dec_before, dec_after, end_t, bindings):
    """返回 stages（每个阶段到达时刻，None = 没到）、first_failed_stage、module、why（一句话）、evidence（要点）。"""
    sub = row.get("subtasks") or {}
    ser = S["series"]
    ev = []
    stages = {}
    module, why = None, None
    fall_t = S["first_fall_t"]
    viol = [v.get("type") for v in (row.get("violations") or []) if isinstance(v, dict)]
    pens = set(row.get("penalties") or [])
    n_rej = len(rej)
    rej_rate = n_rej / max(1, n_rej + len(issued))
    if kid == "K01":
        stance = row.get("stance") if isinstance(row.get("stance"), list) else None
        near_t = None
        if stance:
            for r in ser:
                if r["x"] is not None and math.hypot(r["x"] - stance[0], r["y"] - stance[1]) < 0.9:
                    near_t = r["t"]; break
        if near_t is None and sub.get("touch") is not None:
            near_t = sub.get("touch")
        stages = dict(zip(STAGES["K01"], [near_t, sub.get("touch"), sub.get("door_20"), sub.get("door_45"), sub.get("door_60")]))
        doors = [(r["t"], r.get("door")) for r in ser if r.get("door") is not None]
        dmax = max((d for _, d in doors), default=0)
        tail = [(t, d) for t, d in doors if t >= end_t - 30]
        slope = (tail[-1][1] - tail[0][1]) / max(1e-6, tail[-1][0] - tail[0][0]) if len(tail) > 2 else 0
        out["door"] = {"max_deg": _f(dmax, 1), "final_deg": _f(doors[-1][1], 1) if doors else None,
                       "slope_last30_dps": _f(slope, 2), "t_60": sub.get("door_60")}
        ev.append(f"门最大开到 {dmax:.0f}°，结束时 {doors[-1][1]:.0f}°" if doors else "没有门角度记录")
        if doors and dmax - doors[-1][1] > 10:
            t_max_door = next(t for t, d in doors if d == dmax)
            ev.append(f"门在 {t_max_door:.0f} s 开到 {dmax:.0f}° 后又合回到 {doors[-1][1]:.0f}°：松开把手后门弹回 / 被手臂推回")
        if row.get("success"):
            return {"stages": stages, "first_failed_stage": None, "module": None, "why": "成功", "evidence": ev}
        if near_t is None:
            module, why = "stance", "没走到微波炉前的操作区"
        elif sub.get("touch") is None:
            module, why = ("stance" if rej_rate > 0.3 else "perception"), "走到了但一直没碰到门 / 把手"
        elif sub.get("door_20") is None:
            module, why = "grasp_plan", "碰到门却拉不开：抓把手 / 推门边的位姿不对"
        else:
            if "blocked_by_robot" in pens:
                module = "stance"
                why = f"门拉到 {dmax:.0f}° 后被机器人自己挡住：底盘站在门扫过的区域里，门再开就会撞到机身"
                ev.append("判定标签：站在门扫过的区域里挡门（blocked_by_robot）")
            elif doors and dmax - doors[-1][1] > 10:
                module = "control"
                why = f"门拉到 {dmax:.0f}° 后没保持住，结束时合回到 {doors[-1][1]:.0f}°"
            elif slope > 0.05:
                need = (60 - doors[-1][1]) / slope if doors else None
                module = "efficiency"
                why = f"门还在慢慢打开（最后 30 s 每秒 {slope:.2f}°），时限内来不及"
                if need:
                    ev.append(f"按最后 30 s 的速度，还要约 {need:.0f} s 才到 60°（时限 90 s 按控制步计）")
            else:
                module = "control"
                why = f"门停在 {dmax:.0f}° 拉不动了：最后 30 s 门角几乎没变"
    elif kid == "K02":
        objs = S["objs"]
        near = None
        for r in ser:
            # 夹爪离橘子：用状态里的“可达”太宽松，这里用合爪事件或抓住时刻
            pass
        first_close = S["closes"][0]["t"] if S["closes"] else None
        carry_ok = sub.get("carried")
        lost_moving = [e for e in S["events"] if e["type"] in ("slip", "release") and ((e.get("base_speed") or 0) > 0.05 or abs(e.get("yaw_rate") or 0) > 5)]
        stages = dict(zip(STAGES["K02"], [first_close if first_close is not None else sub.get("grasp"), sub.get("grasp"), sub.get("lifted"),
                                          (None if (lost_moving or fall_t) and not carry_ok else sub.get("lifted")),
                                          carry_ok, sub.get("placed")]))
        n_empty = len(S["empty_closes"])
        ev.append(f"合爪 {len(S['closes'])} 次，其中抓空 {n_empty} 次；抓住后丢失 {len(out['losses'])} 次、重新抓起 {out.get('recoveries') or 0} 次")
        if S["carry_dist_m"]:
            ev.append(f"拿着橘子移动了 {S['carry_dist_m']:.2f} m（底盘走 / 转 {S['carry_move_s']:.0f} s），整回合底盘走了 {S['dist_m']:.1f} m")
        if row.get("success"):
            return {"stages": stages, "first_failed_stage": None, "module": None, "why": "成功", "evidence": ev}
        if sub.get("grasp") is None:
            module, why = ("grasp_plan" if n_empty else ("stance" if rej_rate > 0.3 else "perception")), \
                ("反复合爪抓空，抓取位姿没对准" if n_empty else "没能把夹爪送到橘子上")
        elif "fallen" in viol:
            module = "whole_body"
            why = _fall_why(ser, fall_t, S, objs)
        elif "drop_outside" in viol:
            last = [e for e in S["events"] if e["type"] in ("slip", "release")]
            e = last[-1] if last else None
            if e and e.get("misjudged_empty"):
                module, why = "perception", f"橘子其实已在手里，模型判断“合空了”下令张开夹爪，橘子落地（{e['t']:.0f} s）"
            elif e and e["type"] == "release" and not lost_moving:
                module, why = "planning", f"在离目标桌很远的地方主动张开夹爪，橘子落地（{e['t']:.0f} s）"
            elif e and (e in lost_moving):
                module, why = "whole_body", f"拿着橘子开底盘时滑脱（{e['t']:.0f} s，底盘速度 {e.get('base_speed') or 0:.2f} m/s、转速 {abs(e.get('yaw_rate') or 0):.0f}°/s）"
            else:
                module, why = "control", "橘子在手里滑脱落地（底盘没在动）"
        else:
            module, why = "planning", "抓起后没把橘子送到目标桌"
    elif kid == "K03":
        objs = S["objs"]
        nin = sum(1 for k in (1, 2, 3) if sub.get(f"in_cart_{k}") is not None)
        g = [sub.get(f"grasp_{k}") for k in (1, 2, 3)]
        l = [sub.get(f"lifted_{k}") for k in (1, 2, 3)]
        c = [sub.get(f"in_cart_{k}") for k in (1, 2, 3)]
        first_close = S["closes"][0]["t"] if S["closes"] else None
        stages = dict(zip(STAGES["K03"], [first_close, min([x for x in g if x is not None], default=None),
                                          min([x for x in l if x is not None], default=None),
                                          min([x for x in c if x is not None], default=None),
                                          (max(c) if all(x is not None for x in c) else None)]))
        n_empty = len(S["empty_closes"])
        ev.append(f"三瓶里进车 {nin} 瓶；合爪 {len(S['closes'])} 次，其中抓空 {n_empty} 次")
        if S["hits"]:
            ev.append(f"机器人撞台面 / 桌子 {len(S['hits'])} 次（冲量峰值 {max(h['peak'] for h in S['hits']):.0f}）")
        if row.get("success"):
            return {"stages": stages, "first_failed_stage": None, "module": None, "why": "成功", "evidence": ev}
        if "fallen" in viol:
            module = "whole_body"; why = _fall_why(ser, fall_t, S, objs)
        elif "drop_outside" in viol:
            last = [e for e in S["events"] if e["type"] in ("slip", "release")]
            e = last[-1] if last else None
            if e and e["type"] == "release":
                module, why = "planning", f"在车外张开夹爪，饮料落地（{e['t']:.0f} s）：落点没对准车筐"
            else:
                module, why = "control", "饮料在搬向购物车途中滑脱落地"
        elif all(x is None for x in g):
            module, why = ("grasp_plan" if n_empty else ("stance" if rej_rate > 0.3 else "perception")), \
                (f"反复合爪抓空（{n_empty} 次），一瓶都没抓住" if n_empty else "没能把夹爪送到饮料上")
        else:
            module = "efficiency" if row.get("end_reason") == "timeout" else "planning"
            why = f"时限内只放进 {nin} 瓶" + ("，抓空和重试耗掉了大部分时间" if n_empty >= 3 else "")
    else:
        stages, module, why = _generic(row, S, rej_rate, viol, ev)
        if row.get("success"):
            return {"stages": stages, "first_failed_stage": None, "module": None, "why": "成功", "evidence": ev}
    first_failed = next((k for k, v in stages.items() if v is None), None)
    # 通用证据：被拒候选、察觉、跌倒
    if rej:
        ev.append(f"执行器拒掉 {len(rej)} 次候选（占规划 {100 * rej_rate:.0f}%），主要是{Counter(d['error'] for d in rej).most_common(1)[0][0]}")
    if out.get("misjudged"):
        m0 = out["misjudged"][0]
        ev.append(f"{len(out['misjudged'])} 次其实已经抓住，模型却判断“合空了”并下令张开夹爪（第一次 {m0['t']:.0f} s）")
    for a in out["aware"]:
        if a["noticed"] is False:
            ev.append(f"{a['t']:.0f} s 东西{'滑脱' if a['type'] == 'slip' else '被松开'}后，下一次决策（{a['next_t']:.0f} s）没有提到，继续“{a['next_instruction'][:60]}”")
    if module and any(a["noticed"] is False for a in out["aware"]) and module in ("control", "whole_body"):
        out.setdefault("secondary", []).append("monitoring")
    return {"stages": stages, "first_failed_stage": first_failed, "module": module, "why": why, "evidence": ev}


def _cp_kind(cid, lab):
    """检查点 → 动作类别（通用溯因用）：按 id 前缀，认不出再看中文名。"""
    c = str(cid)
    for pre, k in (("grasp", "grasp"), ("grip", "grasp"), ("both_hands", "grasp"), ("touch", "reach"), ("lift", "lift"),
                   ("door", "articulate"), ("drawer", "articulate"), ("opened", "articulate"), ("shut", "articulate"), ("closed", "articulate"), ("turned", "twist"), ("tight", "twist"), ("driven", "twist"),
                   ("unlocked", "twist"), ("lid_off", "twist"), ("pour", "pour"), ("arriv", "nav"), ("stop", "nav"),
                   ("cross", "nav"), ("asked", "dialog"), ("offered", "handover"), ("handed", "handover")):
        if c.startswith(pre):
            return k
    if "转过" in lab:
        return "twist"
    if c == "grasp" or lab.startswith("毛巾被拿起"):
        return "grasp"
    return "place"


def _generic(row, S, rej_rate, viol, ev):
    """generative-sim-bmk 评测包等 K01–K03 以外的卡（12-08）：执行阶段 = 判定卡的检查点（按卡里的顺序，中文名按判定式翻译），
    责任模块按首个没达成的检查点的动作类别 + 状态里的事件（抓空、滑脱、松手、跌倒）+ 执行器拒绝率 + 结束类别判。"""
    sub = row.get("subtasks") or {}
    zh = row.get("cp_zh") or {}
    names = {}
    for cid in sub:
        lab = zh.get(cid) or cid
        while lab in names.values():
            lab += "′"
        names[cid] = lab
    stages = {names[c]: sub[c] for c in sub}
    n_close, n_empty = len(S["closes"]), len(S["empty_closes"])
    slips = [e for e in S["events"] if e["type"] == "slip"]
    rels = [e for e in S["events"] if e["type"] == "release"]
    ev.append(f"判定卡 {len(sub)} 个检查点达成 {sum(v is not None for v in sub.values())} 个；合爪 {n_close} 次，其中抓空 {n_empty} 次")
    if row.get("success"):
        return stages, None, "成功"
    ff = next((c for c in sub if sub[c] is None), None)
    kind = _cp_kind(ff, names.get(ff, "")) if ff else None
    lab = names.get(ff, "—")
    unfinished = str(row.get("end_class") or "").startswith("unfinished")
    reached_prev = ff is not None and list(sub).index(ff) > 0
    if S["first_fall_t"] is not None or "fallen" in viol:
        return stages, "whole_body", _fall_why(S["series"], S["first_fall_t"], S, S.get("objs") or [])
    if "tipped" in viol:
        return stages, "control", f"要求立着的物体倒了（倾斜 ≥ 30°），卡在「{lab}」"
    # 只有“滑脱后没再抓起来”才是失败的原因；抓住这一步都没判到的，按抓取那条规则判
    lastev = [e for e in S["events"] if e["type"] in ("pick", "slip", "release")]
    if slips and lastev[-1]["type"] == "slip" and kind not in ("grasp", "reach"):
        e = slips[-1]
        mv = (e.get("base_speed") or 0) > 0.05 or abs(e.get("yaw_rate") or 0) > 5
        return stages, ("whole_body" if mv else "control"), (
            f"{e['t']:.0f} s 东西在手里滑脱" + (f"（底盘在动：{e.get('base_speed') or 0:.2f} m/s）" if mv else "") + f"，卡在「{lab}」")
    if kind in ("grasp", "reach"):
        if n_empty:
            return stages, "grasp_plan", f"合爪 {n_close} 次里抓空 {n_empty} 次，没做到「{lab}」：抓取位姿对不准"
        if rej_rate > 0.3:
            return stages, "stance", f"执行器拒掉 {100 * rej_rate:.0f}% 的候选（够不着 / 逆解不收敛），没做到「{lab}」"
        if unfinished:
            return stages, "efficiency", f"没做完就被截断（{row.get('end_class_why') or row.get('end_class')}），还没做到「{lab}」"
        return stages, "perception", f"没把夹爪送到目标上（没有合爪抓空、执行器也没大量拒绝），没做到「{lab}」"
    if kind == "lift":
        return stages, "grasp_plan", f"抓住了但没抬起来（抓法不稳），卡在「{lab}」"
    if kind in ("articulate", "twist"):
        if unfinished:
            return stages, "efficiency", f"{'已经碰到 / 转动了，' if reached_prev else ''}时限内没做到「{lab}」"
        if reached_prev:
            return stages, "control", (f"没关上，卡在「{lab}」" if str(ff).startswith(("shut", "closed")) else f"碰到了但没拉开 / 拧够，卡在「{lab}」")
        return stages, ("stance" if rej_rate > 0.3 else "grasp_plan"), f"没碰到把手 / 盖子，卡在「{lab}」"
    if kind == "nav":
        return stages, ("efficiency" if unfinished else "planning"), f"没走到 / 没停在目标处：卡在「{lab}」"
    if kind == "dialog":
        return stages, "planning", "指令有歧义时没有主动追问澄清"
    if kind == "pour":
        return stages, ("efficiency" if unfinished else "control"), f"倒的量或方向不对：卡在「{lab}」"
    if kind == "handover":
        return stages, ("efficiency" if unfinished else "planning"), f"递交没完成：卡在「{lab}」"
    if rels and ("drop_outside" in viol or not reached_prev):
        return stages, "planning", f"{rels[-1]['t']:.0f} s 在目标外张开夹爪：落点没对准，卡在「{lab}」"
    if "knock_over" in viol:
        return stages, "control", f"碰倒了物体，卡在「{lab}」"
    if unfinished:
        return stages, "efficiency", f"没做完就被截断，卡在「{lab}」"
    return stages, "planning", f"没放到目标位置：卡在「{lab}」"


def _fall_why(ser, fall_t, S, objs):
    if fall_t is None:
        return "机器人跌倒"
    pre = [r for r in ser if fall_t - 3 <= r["t"] <= fall_t]
    vmax = max((abs(r.get("v") or 0) for r in pre), default=0)
    wmax = max((abs(r.get("w") or 0) for r in pre), default=0)
    unsup = next((r["t"] for r in pre if r.get("sup") is False), None)
    hit = [h for h in S["hits"] if fall_t - 3 <= (h["t"] or 0) <= fall_t]
    holding = any(r.get(f"h{i}") for r in pre for i in range(len(objs)))
    bits = []
    if hit:
        bits.append(f"跌倒前 {fall_t - hit[0]['t']:.1f} s 撞到台面 / 桌子（冲量 {hit[0]['peak']:.0f}）")
    if vmax > 0.05 or wmax > 5:
        bits.append(f"前 3 s 底盘最快 {vmax:.2f} m/s、转速 {wmax:.0f}°/s")
    if unsup is not None:
        bits.append(f"{unsup:.1f} s 重心已出支撑面")
    if holding:
        bits.append("手里拿着东西")
    return f"{fall_t:.0f} s 机器人跌倒" + ("：" + "，".join(bits) if bits else "")
