"""链式批跑完后的诊断跟进（12-08 起缺省跑）：子任务隔离模式 + 诊断层 D2 真值替换 / D3 难度扫描。

链式（整任务从开局跑到底）只能看到“前一步成功时这一步成功的比例”；用户要求每轮测评默认同时出：
  隔离模式  从链式回合的存档里取每个检查点的起点（前一个检查点达成后的第一份存档），单独开跑、只按这一个检查点判
            → 隔离成功率、误差累积 = 隔离成功率 − 链式条件成功率（bmk/isolation.py 的统计）
  D2        A 轨真值替换（skill_eval/oracle.py，SKILL_GT）：navigate_to.goal 换参考站位（组 O2）、reach 的点和接近方向
            换物体 / 放置点真值（组 O3）；看换了以后成功率涨多少
  D3        开局位姿在参考站位和原始开局之间插值（SWEEP_START_ALPHA），看成功率随开局距离怎么掉
被测方、A2A 配置、轨道和链式完全相同；每组回合数缺省很小（每任务 2 个布局 × 1 回合），控制成本。

  python3.12 diag_followup.py plan <链式 run 输出目录> --code <代码根> --manifest <清单,…> --out <跟进目录> [选项]
      → <跟进目录>/plan.json、add/（拷进各跟进批次代码快照：configs/followup/manifest.json 跟进清单（带站位）、
        configs/followup/iso_cards/*.yaml 隔离用的单检查点判定卡）、iso/episodes.txt + 每回合的绑定 / 指令文件
  python3.12 diag_followup.py isolation <报告数据目录> --plan <plan.json> <隔离批次输出目录>...
      → <报告数据目录>/isolation.json（五层报告 Subtask 页读）

站位来源（D2 的 O2、D3 都要）：清单 bindings.geo.goal_stance（导航任务）> 链式回合里第一个检查点达成那一刻的底盘位姿
（同一布局、先挑成功回合）> 没有（这个任务不跑 O2 / D3，plan.json 里写原因）。
限制：存档只有刚体、关节、底盘和手里的东西，液体粒子、布料网格不在里面 —— 用到液体 / 布料判定的任务不跑隔离。
由 tools/kosmo/diag_followup.sh 调（p110_a2a_batch.sh 链式跑完自动起，DIAG_FOLLOWUP=0 关）。"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
from collections import defaultdict
from pathlib import Path

CODE = Path(__file__).resolve().parents[2]

UNRESTORABLE = {"fluid_ge", "fluid_le", "coverage_le", "coverage_ge"}
PICK_KEYS = ("obj", "d1", "tool")
WRAP = {"all", "any", "not"}
DEFAULT_GROUPS = "gt_nav gt_reach sweep:0 sweep:0.5"
GROUP_ENV = {"gt_nav": {"SKILL_GT": "navigate_to.goal"}, "gt_reach": {"SKILL_GT": "reach.point,reach.approach"}}


# ---------------------------------------------------------------- 判定式
def preds(expr) -> set:
    out = set()
    if isinstance(expr, dict):
        for k, v in expr.items():
            if k in WRAP:
                out |= preds(v)
            elif k == "ever_for":
                out.add(k)
                out |= preds((v or {}).get("expr"))
            else:
                out.add(k)
    elif isinstance(expr, list):
        for v in expr:
            out |= preds(v)
    return out


def name_en(v, b) -> str:
    """$obj / $art.door → 绑定的实例名，驼峰拆成小写词（WaterGlass → water glass）。"""
    if isinstance(v, str) and v.startswith("$"):
        v = b.get(v[1:].split(".")[0], v[1:])
    if not isinstance(v, str):
        return "target"
    return re.sub(r"(?<=[a-z])(?=[A-Z])", " ", re.sub(r"[_\d]+", " ", v)).strip().lower() or "target"


def subgoal_en(expr, b, neg=False) -> list:
    """检查点判定式 → 英文子目标短语（给被测模型的指令；只说要做到什么，不给真值）。"""
    out = []
    if isinstance(expr, list):
        for x in expr:
            out += subgoal_en(x, b, neg)
        return out
    if not isinstance(expr, dict):
        return out
    for k, v in expr.items():
        if k in ("all", "any"):
            out += subgoal_en(v, b, neg)
            continue
        if k == "not":
            if isinstance(v, dict) and "released" in v:
                out.append(f"get hold of the {name_en(v['released'].get('obj'), b)}")
            continue          # 其余否定式是约束（别碰倒、别推动），不写进指令
        if k == "ever_for":
            out += subgoal_en((v or {}).get("expr"), b, neg)
            continue
        v = v if isinstance(v, dict) else {}
        o = name_en(v.get("obj") or v.get("joint") or v.get("target"), b)
        if k == "holding":
            out.append(f"grasp the {o}")
        elif k == "lifted":
            out.append(f"lift the {o} at least {v.get('min_cm', 3):g} cm")
        elif k == "displaced":
            out.append(f"carry the {o} at least {v.get('min_cm', 10):g} cm")
        elif k == "in_local_box":
            out.append(f"put the {o} into the {name_en(v.get('frame'), b)}")
        elif k == "released":
            out.append(f"let go of the {o}")
        elif k in ("joint_ge", "joint_le"):
            d = float(v.get("deg", 0))
            j = str(v.get("joint") or "")
            if j.endswith(".j1"):
                out.append(f"lift the lid off the {o}")
            elif abs(d) < 1:
                out.append(f"pull the {o} open at least {abs(d) * 100:.0f} cm")
            elif k == "joint_ge":
                out.append(f"open the {o} to at least {d:.0f} degrees")
            else:
                out.append(f"turn the {o} {abs(d):.0f} degrees")
        elif k == "on_polygon":
            out.append(f"place the {o} on the target surface")
        elif k == "near_polygon":
            out.append(f"bring the {o} to the target surface")
        elif k == "near_point":
            out.append(f"put the {o} at the target spot")
        elif k == "robot_near":
            out.append(f"go to the {o}")
        elif k == "facing":
            out.append(f"face the {o}")
        elif k == "robot_in_polygons":
            out.append("go to the target area")
        elif k == "robot_still":
            out.append("stop there")
        elif k == "human_holding":
            out.append(f"hand the {o} to the person")
        elif k == "answered":
            out.append("ask a clarifying question")
    return out


def instruction_for(step: dict, b: dict, full: str) -> str:
    parts = []
    for x in subgoal_en(step.get("expr"), b):
        if x not in parts:
            parts.append(x)
    goal = (", then ".join(parts) or f"complete step '{step['id']}'")
    return (f"{goal[0].upper()}{goal[1:]}. The task is already partly done; continue from the current state. "
            f"(Overall task: {full})")


# ---------------------------------------------------------------- 链式回合
def load_manifest(code: Path, manifest: str) -> list:
    out = []
    for f in filter(None, manifest.split(",")):
        p = Path(f) if Path(f).is_absolute() else code / f
        out += json.load(open(p, encoding="utf-8"))
    return out


def hook_dir(ep: Path):
    hs = sorted(ep.glob("hook/*/result.json"))
    return hs[-1].parent if hs else None


def episode_info(ep: Path):
    """链式回合：检查点达成时刻（钩子时钟）、成功、存档文件、存档时刻。分段续跑过的回合（restore_from）不用。"""
    hd = hook_dir(ep)
    if hd is None or (ep / "restore_from").exists():
        return None
    try:
        r = json.load(open(hd / "result.json"))
    except Exception:
        return None
    res = r.get("result") if isinstance(r.get("result"), dict) else {}
    cps = {c["id"]: c.get("achieved_t") for c in res.get("checkpoints") or []}
    snap = hd / "snapshots.jsonl"
    ts = []
    if snap.exists():
        for line in open(snap, encoding="utf-8"):
            m = re.search(r'"t":\s*([\d.eE+-]+)', line[-200:]) or re.search(r'"t":\s*([\d.eE+-]+)', line)
            if m:
                ts.append(float(m.group(1)))
    return {"dir": ep, "hook": hd, "success": bool(res.get("success")), "cps": cps, "snap": snap if ts else None,
            "snap_t": sorted(ts), "valid": r.get("valid", True) is not False}


def base_pose_at(hd: Path, t: float):
    """states.jsonl 里时刻 ≥ t 的第一帧底盘位姿 [x, y, yaw_deg]。"""
    p = hd / "states.jsonl"
    if not p.exists():
        return None
    for line in open(p, encoding="utf-8"):
        m = re.match(r'\{"t":\s*([\d.eE+-]+)', line)
        if not m or float(m.group(1)) < t - 1e-6:
            continue
        try:
            b = (json.loads(line).get("robot") or {}).get("base")
        except Exception:
            return None
        return [round(float(b[0]), 4), round(float(b[1]), 4), round(float(b[2]), 2)] if b and len(b) >= 3 else None
    return None


def load_card(code: Path, spec: str) -> dict:
    import yaml
    return yaml.safe_load(open(code / spec if not Path(spec).is_absolute() else spec, encoding="utf-8"))


# ---------------------------------------------------------------- plan
def snapshot_at(snap: Path, t: float):
    """snapshots.jsonl 里 t ≤ 秒的最后一份（同 geniesim_snapshot.load_snapshot，不依赖仿真环境）。"""
    best = None
    for line in open(snap, encoding="utf-8"):
        if not line.strip():
            continue
        s = json.loads(line)
        if s["t"] <= t + 1e-9:
            best = s
        else:
            break
    return best


def plan(chain: Path, code: Path, manifest: str, out: Path, groups: str = DEFAULT_GROUPS, layouts: int = 2,
         iso_reps: int = 2, isolation: bool = True, diag: bool = True, sim_out: str = "", runner: str = "host",
         iso_perturb: int = 1, robot: str = "", track: str = "") -> dict:
    man = load_manifest(code, manifest)
    by_task = {m["task"]: m for m in man}
    # 本体（12-09 G1 并进统一流程）：G1 回合没有存档（tools/g1/run_episode.py 的 BMK_SNAPSHOT=0，存档 / 恢复走 Genie Sim 的
    # 机器人接口），隔离做不了；D2 的 O2 / O3 是 A 轨技能参数的真值替换（SKILL_GT）：G1 跑 A 轨（12-09 起 g2_agent 的技能经
    # tools/g1/a2a/g1_skill_serve.py 接到 G1）时照做，G1 跑 motion 模式（TRACK 不是 A）时没有可替换的技能参数
    robot = robot or ("g1" if man and all(str(m.get("platform") or "").startswith("g1") or m["task"].startswith("g1a2a_") for m in man) else "g2")
    eps = defaultdict(list)                                  # task → [info]
    for ep in sorted(chain.iterdir()):
        if ep.is_dir() and ep.name in by_task:
            info = episode_info(ep)
            if info and info["valid"]:
                eps[ep.name].append(info)
    specs = defaultdict(list)                               # 判定卡名 → 这批链式跑过的任务（布局）
    for t in by_task:
        if eps.get(t):
            specs[Path(by_task[t]["spec"]).stem].append(t)
    cards = {}
    for sp, ts in specs.items():
        try:
            cards[sp] = load_card(code, by_task[ts[0]]["spec"])
        except Exception as ex:
            cards[sp] = {"_error": repr(ex)}

    # 站位
    stances = {}
    for sp, ts in specs.items():
        steps = (cards[sp] or {}).get("steps") or []
        first = steps[0]["id"] if steps else None
        for t in ts:
            m = by_task[t]
            gs = ((m.get("bindings") or {}).get("geo") or {}).get("goal_stance")
            if gs and len(gs) >= 3:
                stances[t] = {"stance": [float(x) for x in gs[:3]], "source": "goal_stance"}
                continue
            sts = m.get("stances") if isinstance(m.get("stances"), dict) else {}     # G1 清单：stances {goal / pick / place …}
            if sts:
                k0, v0 = next(iter(sts.items()))
                if isinstance(v0, list) and len(v0) >= 3:
                    stances[t] = {"stance": [float(x) for x in v0[:3]], "source": "goal_stance" if k0 == "goal" else f"stances.{k0}"}
                    continue
            if not first:
                continue
            cand = sorted((i for i in eps[t] if i["cps"].get(first) is not None), key=lambda i: not i["success"])
            for i in cand:
                st = base_pose_at(i["hook"], i["cps"][first])
                if st:
                    stances[t] = {"stance": st, "source": f"chain:{i['dir'].name}@{i['cps'][first]:.1f}s"}
                    break
    fman = []
    for m in man:
        m2 = dict(m)
        if m["task"] in stances and not m.get("kosmo_task"):
            m2["stance"] = stances[m["task"]]["stance"]
            m2["stance_source"] = stances[m["task"]]["source"]
        fman.append(m2)
    add = out / "add" / "configs" / "followup"
    (add / "iso_cards").mkdir(parents=True, exist_ok=True)
    (add / "manifest.json").write_text(json.dumps(fman, ensure_ascii=False, indent=1), encoding="utf-8")

    # 隔离
    iso = {"episodes": 0, "map": {}, "skipped": {}, "skipped_steps": defaultdict(dict), "planned": defaultdict(dict)}
    lines = []
    isod = out / "iso"
    isod.mkdir(parents=True, exist_ok=True)
    if robot == "g1" and isolation:
        for sp in specs:
            iso["skipped"][sp] = "G1 回合不存档：tools/g1/run_episode.py 不做存档 / 恢复（那套走 Genie Sim 的机器人接口），子任务隔离做不了"
    for sp, ts in sorted(specs.items()) if isolation and robot != "g1" else []:
        card = cards[sp]
        if card.get("_error"):
            iso["skipped"][sp] = f"判定卡读不出来：{card['_error'][:120]}"
            continue
        steps = card.get("steps") or []
        allp = preds([s.get("expr") for s in steps] + [card.get("goal")])
        if allp & UNRESTORABLE:
            iso["skipped"][sp] = "判定用到液体 / 布料状态，存档里没有（存档只存刚体、关节、底盘和手里的东西），不能从中途恢复"
            continue
        if len(steps) < 2:
            iso["skipped"][sp] = "只有一个检查点：起点就是任务开局，隔离和链式相同"
            continue
        for i in range(1, len(steps)):
            prev, cur = steps[i - 1]["id"], steps[i]["id"]
            cand = []
            for t in ts:
                for info in eps[t]:
                    ta = info["cps"].get(prev)
                    if ta is None or not info["snap"]:
                        continue
                    tc = info["cps"].get(cur)
                    st = next((x for x in info["snap_t"] if x >= ta - 1e-6), None)
                    if st is None or (tc is not None and st >= tc):
                        continue
                    cand.append((not info["success"], t, info, st))
            if not cand:
                iso["skipped_steps"][sp][cur] = f"链式回合里没有可用的起点（没有回合达成过「{prev}」，或达成后来不及存档就做完了这一步）"
                continue
            cand.sort(key=lambda c: (c[0], c[1]))
            seen, pick = set(), []
            for c in cand:                                     # 先挑不同布局
                if c[1] not in seen:
                    pick.append(c)
                    seen.add(c[1])
            pick = pick[:iso_reps]
            while len(pick) < iso_reps:
                pick.append(pick[len(pick) % max(1, len(pick))])
            # 引用别的检查点的段（failure_tags 里的 step_done / step_lost 等）在单检查点卡里会指向不存在的步骤，
            # 判定钩子直接报错停回合（12-08 验证批次）：去掉
            sub = {k: v for k, v in card.items() if k not in ("steps", "goal", "init")
                   and not re.search(r"\b(step_ok|step_done|step_lost|group_ok|group_done)\b", json.dumps(v, ensure_ascii=False))}
            st0 = {k: v for k, v in steps[i].items() if k not in ("keep", "keep_until")}
            sub.update({"name_zh": f"{card.get('name_zh', sp)}（隔离：{cur}）", "init": [], "steps": [st0],
                        "goal": steps[i]["expr"]})
            if steps[i].get("hold_s") is not None:
                sub["t_hold"] = steps[i]["hold_s"]
            import yaml
            cpath = add / "iso_cards" / f"{sp}__{cur}.yaml"
            cpath.write_text(yaml.safe_dump(sub, allow_unicode=True, sort_keys=False), encoding="utf-8")
            for k, (_, t, info, st) in enumerate(pick):
                m = by_task[t]
                tag = f"{t}__ISO_{cur}_r{k}"
                gf = m.get("gripper_force") or 4
                sc = m.get("stepout_scale") or 2
                snap = str(info["snap"].resolve())
                if runner == "ctr" and sim_out and snap.startswith(sim_out.rstrip("/") + "/"):
                    snap = "/runs/" + snap[len(sim_out.rstrip("/")) + 1:]       # 容器里 $SIM/out 挂在 /runs
                lines.append(f"{tag} configs/followup/iso_cards/{cpath.name} {gf} {sc} {snap}@{st:.3f}")
                (isod / f"{tag}.bind.json").write_text(json.dumps(m["bindings"], ensure_ascii=False), encoding="utf-8")
                if m.get("hook_env"):
                    (isod / f"{tag}.env.json").write_text(json.dumps(m["hook_env"], ensure_ascii=False), encoding="utf-8")
                (isod / f"{tag}.instr.txt").write_text(instruction_for(steps[i], m.get("bindings") or {},
                                                                       m.get("instruction") or ""), encoding="utf-8")
                iso["map"][tag] = {"spec": sp, "step": cur, "task": t, "source": info["dir"].name, "t": round(st, 3),
                                   "source_success": info["success"], "variant": 0}
            # 隔离起点扰动（12-08 用户：隔离起点也加扰动）：同一个起点派生扰动版本（bmk/isolation.py perturb_snapshot：
            # 本步物体水平移 1–2 cm、转 ±5°，手空时底座移 ±2 cm / ±3°），写成单份存档文件，从它恢复
            nper = 0
            for k in range(iso_perturb):
                _, t, info, st = pick[k % len(pick)]
                try:
                    sys.path.insert(0, str(CODE))
                    import random
                    from bmk.isolation import perturb_snapshot
                    s0 = snapshot_at(info["snap"], st)
                    m = by_task[t]
                    targets = [v for v in (m.get("bindings") or {}).values() if isinstance(v, str) and v in (s0 or {}).get("objects", {})]
                    s1, rec = perturb_snapshot(s0, targets, random.Random(hash((sp, cur, k)) & 0xffffffff), move_base=True)
                except Exception as ex:
                    iso["skipped_steps"][sp][cur + "|扰动"] = f"派生扰动存档失败：{ex!r}"[:160]
                    break
                if not rec["objects"] and not rec["base"]:
                    iso["skipped_steps"][sp][cur + "|扰动"] = "没有可扰动的：本步物体在手里或是固定件，手里有东西时底座也不能动"
                    break
                tag = f"{t}__ISO_{cur}_p{k}"
                sf = isod / f"{tag}.snap.jsonl"
                sf.write_text(json.dumps(s1, ensure_ascii=False) + "\n", encoding="utf-8")
                snap = str(sf.resolve())
                if runner == "ctr" and sim_out and snap.startswith(sim_out.rstrip("/") + "/"):
                    snap = "/runs/" + snap[len(sim_out.rstrip("/")) + 1:]
                gf, sc = m.get("gripper_force") or 4, m.get("stepout_scale") or 2
                lines.append(f"{tag} configs/followup/iso_cards/{cpath.name} {gf} {sc} {snap}@{st:.3f}")
                (isod / f"{tag}.bind.json").write_text(json.dumps(m["bindings"], ensure_ascii=False), encoding="utf-8")
                if m.get("hook_env"):
                    (isod / f"{tag}.env.json").write_text(json.dumps(m["hook_env"], ensure_ascii=False), encoding="utf-8")
                (isod / f"{tag}.instr.txt").write_text(instruction_for(steps[i], m.get("bindings") or {},
                                                                       m.get("instruction") or ""), encoding="utf-8")
                iso["map"][tag] = {"spec": sp, "step": cur, "task": t, "source": info["dir"].name, "t": round(st, 3),
                                   "source_success": info["success"], "variant": 1, "perturb": rec}
                nper += 1
            iso["planned"][sp][cur] = len(pick) + nper
        if sp not in iso["skipped"] and not iso["planned"].get(sp):
            iso["skipped"][sp] = "链式回合里没有任何回合达成过第一个检查点，没有可用的起始存档"
    (isod / "episodes.txt").write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    iso["episodes"] = len(lines)

    # D2 / D3
    G = {}
    for g in (groups.split() if diag else []):
        tasks, skipped = [], {}
        for sp, ts in sorted(specs.items()):
            card = cards[sp] or {}
            chosen = sorted(ts)[:layouts]
            why = None
            if robot == "g1" and g in GROUP_ENV and track != "A":
                why = "A 轨技能参数的真值替换（SKILL_GT）；这批 G1 跑的是 motion 模式（不是 A 轨技能），没有 navigate_to / reach 这类技能参数可替换"
            elif g == "gt_reach":
                b = (by_task[chosen[0]].get("bindings") or {})
                if not any(isinstance(b.get(k), str) for k in PICK_KEYS) or "holding" not in preds([x.get("expr") for x in card.get("steps") or []]):
                    why = "没有要抓取搬运的物体（铰接 / 导航 / 问答类），reach 没有通用真值"
            elif g == "gt_nav" or g.startswith("sweep:"):
                ok = [t for t in chosen if t in stances]
                if not ok:
                    why = "没有参考站位：清单没给 goal_stance，链式回合也没有达成第一个检查点（拿不到实测站位）"
                else:
                    far = [t for t in ok if math.hypot(by_task[t]["robot"][0] - stances[t]["stance"][0],
                                                       by_task[t]["robot"][1] - stances[t]["stance"][1]) > 0.3]
                    if not far:
                        why = "开局离参考站位不到 0.3 m：站位不是变量"
                    elif g.startswith("sweep:") and float(g.split(":")[1]) == 0 and \
                            all(stances[t]["source"] == "goal_stance" for t in far):
                        why = "导航任务：开局放到目标点等于直接完成，这一档不跑"
                    chosen = far
            if why:
                skipped[sp] = why
            else:
                tasks += chosen
        env = dict(GROUP_ENV.get(g, {}))
        if g.startswith("sweep:"):
            env["SWEEP_START_ALPHA"] = g.split(":", 1)[1]
        G[g] = {"env": env, "tasks": tasks, "skipped": skipped,
                "filter": "^(" + "|".join(re.escape(t) for t in tasks) + ")$" if tasks else None}
    res = {"chain": str(chain), "manifest": "configs/followup/manifest.json", "stances": stances,
           "isolation": {k: (dict(v) if isinstance(v, defaultdict) else v) for k, v in iso.items()}, "groups": G}
    (out / "plan.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


# ---------------------------------------------------------------- 隔离结果
def chain_records(episodes_jsonl: Path, spec: str) -> list:
    """报告数据目录 episodes.jsonl → bmk.isolation.chain_conditional 要的判定记录（检查点按判定卡顺序）。"""
    out = []
    if not episodes_jsonl.exists():
        return out
    for line in open(episodes_jsonl, encoding="utf-8"):
        if not line.strip():
            continue
        e = json.loads(line)
        if e.get("valid") and e.get("spec") == spec:
            out.append({"checkpoints": [{"id": k, "required": True, "achieved_t": t} for k, t in (e.get("subtasks") or {}).items()]})
    return out


def isolation(data: Path, plan_f: Path, iso_runs: list) -> dict:
    sys.path.insert(0, str(CODE))
    from bmk.isolation import isolation_report
    P = json.load(open(plan_f, encoding="utf-8"))
    I = P.get("isolation") or {}
    rows = defaultdict(list)
    for run in iso_runs:
        for ep in sorted(Path(run).iterdir()):
            meta = (I.get("map") or {}).get(ep.name)
            if not meta or not ep.is_dir():
                continue
            hd = hook_dir(ep)
            row = {"step": meta["step"], "variant": meta.get("variant", 0), "decider": meta.get("decider", "model"),
                   "episode": ep.name, "source": meta["source"]}
            if hd is None:
                rows[meta["spec"]].append({**row, "valid": False, "success": None, "why": "没有判定结果"})
                continue
            d = json.load(open(hd / "result.json"))
            r = d.get("result") if isinstance(d.get("result"), dict) else {}
            rst = d.get("restore") or {}
            rel = rst.get("at_release") or {}
            err = rel.get("obj_max_err_m")
            ok_restore = bool(rst) and not any("restore" in str(x) for x in d.get("errors") or [])
            rows[meta["spec"]].append({**row, "valid": d.get("valid", True) is not False and ok_restore,
                                       "success": bool(r.get("success")), "end_reason": r.get("end_reason"),
                                       "restore_err_mm": err * 1000 if err is not None else None,
                                       "why": None if ok_restore else "存档恢复失败"})
    tasks = {}
    for sp, rs in rows.items():
        rep = isolation_report(rs, chain_records(data / "episodes.jsonl", sp))
        rep["episodes"] = [{k: r.get(k) for k in ("episode", "step", "variant", "success", "valid", "end_reason", "restore_err_mm", "source", "why")}
                           for r in rs]
        tasks[sp] = rep
    skipped = dict(I.get("skipped") or {})
    for sp, st in (I.get("planned") or {}).items():
        if sp not in tasks and sp not in skipped:
            skipped[sp] = "隔离回合都没跑出结果（看隔离批次的 batch.log）"
    out = {"tasks": tasks, "skipped": skipped, "skipped_steps": I.get("skipped_steps") or {},
           "runs": [Path(r).name for r in iso_runs], "n_episodes": sum(len(v) for v in rows.values()),
           "decider": I.get("decider") or "被测模型（与链式同一 A2A 配置）",
           "note": (I.get("start") or "每个检查点从链式回合的存档起跑") +
                   "，只按这一个检查点判；“扰动”组的起点把本步物体移 1–2 cm、转 ±5°（手空时底座也移）"}
    (data / "isolation.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("chain")
    p.add_argument("--code", default=str(CODE))
    p.add_argument("--manifest", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--groups", default=DEFAULT_GROUPS)
    p.add_argument("--layouts", type=int, default=2)
    p.add_argument("--iso-reps", type=int, default=2)
    p.add_argument("--no-isolation", action="store_true")
    p.add_argument("--no-diag", action="store_true")
    p.add_argument("--sim-out", default="")
    p.add_argument("--runner", default="host")
    p.add_argument("--iso-perturb", type=int, default=1, help="每个检查点再跑几个扰动起点（0 = 不跑）")
    p.add_argument("--robot", default="", help="g1 / g2；不给按清单 platform 认")
    p.add_argument("--track", default="", help="链式批次的轨道（A = 技能轨）")
    q = sub.add_parser("isolation")
    q.add_argument("data")
    q.add_argument("runs", nargs="*")
    q.add_argument("--plan", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        r = plan(Path(a.chain), Path(a.code), a.manifest, Path(a.out), a.groups, a.layouts, a.iso_reps,
                 not a.no_isolation, not a.no_diag, a.sim_out, a.runner, a.iso_perturb, a.robot, a.track)
        print(json.dumps({"isolation_episodes": r["isolation"]["episodes"], "isolation_skipped": len(r["isolation"]["skipped"]),
                          "groups": {g: len(v["tasks"]) for g, v in r["groups"].items()},
                          "stances": len(r["stances"])}, ensure_ascii=False))
    else:
        r = isolation(Path(a.data), Path(a.plan), a.runs)
        print(json.dumps({"tasks": {k: len(v["episodes"]) for k, v in r["tasks"].items()}, "skipped": len(r["skipped"])},
                         ensure_ascii=False))


if __name__ == "__main__":
    main()
