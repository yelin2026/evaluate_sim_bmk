"""Opus 5.5 + Agent2Act × kosmo G2 15 回合（或 G1：回合目录 g1a2a_<任务>_<l>_r<k>，tools/g1/a2a/） → 五层报告的数据（在 P110 上跑，容器里的 python3.12）。

每个回合按 K01–K03 卡离线重判（bmk.kosmo_metrics.score_episode，用 states.jsonl；到截止时间被 timeout 截断的回合
没有 result.json，也照样判），再摘 Agent2Act / 本机桥 / genie_sim 自带检查的记录，汇总成：
  episodes.jsonl   每回合一行（字段对齐 docs/kosmo_tasks/eval_report_template.md §2）；end_class = 结束类别（见 end_class()）
  summary.json     Task 层（scoring.task_report）、Subtask 层（检查点达成率、链式条件成功率）、Capability 层
                   （capability.capability_report）、Diagnosis 层（首个失败检查点、失败标签、Agent2Act 行为统计）、时间消耗
  python3 a2a_report_data.py <输出目录> <run 输出目录>...
"""
import json
import re
import sys
from collections import Counter, defaultdict
from pathlib import Path

CODE = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(CODE))
from bmk.kosmo_metrics import score_episode   # noqa: E402
from bmk.contract import AssetContract        # noqa: E402
from bmk.state import state_from_dict         # noqa: E402
from bmk import scoring, capability           # noqa: E402
sys.path.insert(0, str(Path(__file__).resolve().parent / "a2a_report"))
from diag_data import episode_diag            # noqa: E402  Diagnosis 层逐回合溯因（阶段、责任模块、证据）
import cp_names                                # noqa: E402  检查点中文名（按判定卡的判定式翻译）

OUT = Path(sys.argv[1]); OUT.mkdir(parents=True, exist_ok=True)
RUNS = [Path(p) for p in sys.argv[2:]]
# 人写的检查点短名（判定式自动翻译太长时用）：<数据目录>/notes.json 的 "_cp" = {任务: {检查点 id: 名字}}
try:
    CP_OVERRIDE = json.load(open(OUT / "notes.json", encoding="utf-8")).get("_cp") or {}
except (OSError, ValueError):
    CP_OVERRIDE = {}
CONTRACT = AssetContract.load(CODE / "contracts/placeholder_geniesim.yaml") if hasattr(AssetContract, "load") \
    else AssetContract(CODE / "contracts/placeholder_geniesim.yaml")
import os  # noqa: E402


def _manifests():
    """MANIFEST 给了用它；没给就用各批次 run_config.json 记的那份（bmk.sh run 写进去的），都没有才退回 kosmo 默认。
    12-14：不给 MANIFEST 出评测包批次的报告，回合全对不上默认清单、被整批丢掉，报告写 0 个回合还退出码 0"""
    if os.environ.get("MANIFEST"):
        return os.environ["MANIFEST"].split(",")
    got = []
    for run in RUNS:
        rc = run / "run_config.json"
        if rc.exists():
            for f in (json.load(open(rc)).get("manifest") or "").split(","):
                if f and f not in got:
                    got.append(f)
    return got or ["configs/kosmo_g2/manifest.json"]


MAN = {m["task"]: m for f in _manifests() for m in json.load(open(CODE / f))}
KIND = {"K01": "basic", "K02": "basic", "K03": "long_horizon"}
from bmk.composite import load_any_spec       # noqa: E402
from bmk.adapters.bmkgen_cloth import fill_missing_states   # noqa: E402
_CONTRACTS = {}
EXTRA_TC = {}        # 清单自带判定卡（generative-sim-bmk）的能力，Capability 层用（specs/tasks 里没有这些卡）


def scene_bg(m):
    """清单里场景 USD 引用的背景（generative-sim-bmk 的 scene_usd 相对资产根目录）。"""
    su = m.get("scene_usd")
    if not su:
        return None
    mm = re.match(r"(background/.+)/[^/]+\.usda?$", su)   # 清单直接引用背景（如 background/kosmo_appliances/genie_g2/background.usda）
    if mm:
        return mm.group(1)
    for root in (os.environ.get("ASSETS_DIR"), "/geniesim_assets", str(CODE.parent / "genie_sim_assets")):
        p = Path(root or "") / su
        if root and p.is_file():
            mm = re.search(r"(background/[^@\"]+?)/[^/@\"]+\.usda?", p.read_text(errors="ignore"))
            return mm.group(1) if mm else None
    return None


def _contract(path):
    if path not in _CONTRACTS:
        _CONTRACTS[path] = AssetContract.load(CODE / path)
    return _CONTRACTS[path]


def states_of(path):
    out = []
    for line in open(path, encoding="utf-8"):
        try:
            out.append(state_from_dict(json.loads(line)))
        except Exception:          # 截止时被杀，最后一行可能写了一半
            break
    return out


def run_instruction(ep: Path) -> str | None:
    """这个回合实际发给模型的任务指令（agent2act.jsonl 的 episode[2]）；评测包之后改过指令时，以当时的为准。"""
    f = ep / "agent2act.jsonl"
    if not f.exists():
        return None
    with open(f, errors="ignore") as fh:
        for _, line in zip(range(400), fh):
            try:
                e = json.loads(line).get("episode")
            except (ValueError, AttributeError):
                continue
            if isinstance(e, list) and len(e) > 2 and isinstance(e[2], str) and e[2].strip():
                return e[2].strip()
    return None


def a2a_stats(ep):
    """Agent2Act server.log：规划请求次数 / 用时、下发的动作段数、模型宣布完成、规划耗尽、IK 问题。"""
    s = {"inference_ok": 0, "inference_s": 0.0, "inference_err": 0, "issued": 0, "issued_steps": 0,
         "complete_claims": 0, "replans": 0, "planning_exhausted": 0, "last_instruction": None}
    log = ep / "server.log"
    if not log.exists():
        return s
    for line in open(log, encoding="utf-8", errors="ignore"):
        m = re.search(r"phase_finished phase=inference_request outcome=(\w+) duration_s=([\d.]+)", line)
        if m:
            if m.group(1) == "ok":
                s["inference_ok"] += 1; s["inference_s"] += float(m.group(2))
            else:
                s["inference_err"] += 1
        m = re.search(r" issued sequence=\d+ .*?issued_steps=(\d+).*?instruction=(.*?) reason=", line)
        if m:
            s["issued"] += 1; s["issued_steps"] += int(m.group(1)); s["last_instruction"] = m.group(2)[:200]
        if re.search(r"complete|task_done|declare[sd]? (the )?task", line, re.I) and "issued" not in line:
            s["complete_claims"] += 1
        if "replan" in line.lower():
            s["replans"] += 1
        if "exhaust" in line.lower():
            s["planning_exhausted"] += 1
    s["inference_s"] = round(s["inference_s"], 1)
    return s


END_CLASSES = ("success", "failed", "unfinished_wall", "unfinished_quota", "unfinished_planner",
               "unfinished_segment", "unfinished_other", "invalid")


def spec_t_max(spec_path):
    m = re.search(r"^t_max:\s*([\d.]+)", (CODE / spec_path).read_text(encoding="utf-8"), re.M) if (CODE / spec_path).exists() else None
    return float(m.group(1)) if m else None


def end_class(ep, run, task, rep, online, sim_s, t_max_s, wd_events):
    """回合的结束类别（只看最后一段，前面的段被续跑接上了）：
    success            判定卡判成功
    failed             做错结束：致命违规（violation:* / fail:*），或到了判定卡时限 t_max 还没完成
                       （在线判定 end_reason=timeout / 控制步 ≥ t_max_steps；没有在线判定时用仿真秒 ≥ t_max）
    unfinished_quota   额度暂停时被看门狗强行停掉：最后一段没有 end_epoch，或看门狗事件里记了杀掉这一段的容器
    unfinished_planner Agent2Act 规划耗尽，自己结束回合（最后一段 server.log 里有 planning_exhausted）
    unfinished_wall    到墙钟预算被停（sim.log 里有 “[bmk] 墙钟到 BMK_WALL_DEADLINE”）
    unfinished_segment Genie Sim 自带的分段步数上限（StepOut）到期截断：没开 BMK_CARD_END（sim.log 里没有
                       “回合长度交给判定卡”），判定卡没判完、也不是上面几种
    unfinished_other   其余没判完就结束的
    返回 (类别, 依据)。"""
    er = rep.get("end_reason") or ""
    on = online if isinstance(online, dict) else {}
    if rep.get("success"):
        return "success", f"判定 {er}"
    for r in (er, on.get("end_reason") or ""):
        if r.startswith(("violation:", "fail:")):
            return "failed", f"致命违规 {r}"
    su, tm = on.get("steps_used"), on.get("t_max_steps")
    if on.get("end_reason") == "timeout" or er == "timeout" or (su and tm and su >= tm - 2):   # 状态 20 Hz 采样：运行器自己在 t_max 停时最后一条差 1–2 步
        return "failed", (f"到判定卡时限（控制步 {su}/{tm}）" if su and tm else "到判定卡时限")
    if not on and t_max_s and sim_s >= t_max_s:
        return "failed", f"到判定卡时限（仿真 {sim_s:.1f}/{t_max_s:.0f} s）"
    # 被测方自己结束回合（POLICY_DONE：宣布完成 / 放弃），判定卡在宽限期后判完了：算做错，不是被截断（12-04）
    for r in (er, on.get("end_reason") or ""):
        if r == "false_claim":
            return "failed", "被测方宣布完成，判定没达成（false_claim）"
        if r == "policy_abandon":
            return "failed", "被测方放弃（policy_abandon）"
    killed = any(f"杀掉还在跑的 a2a_{run}_{task}" in ev for ev in wd_events)
    if killed or not (ep / "end_epoch").exists():
        return "unfinished_quota", "额度暂停时被看门狗强行停掉" + ("" if killed else "（最后一段没有 end_epoch）")
    sl = (ep / "sim.log").read_text(encoding="utf-8", errors="ignore") if (ep / "sim.log").exists() else ""
    if (ep / "episode.json").exists():     # G1 运行器（tools/g1/a2a/episode.sh）：没有 Genie Sim 分段，回合由判定卡 / --max-s 结束
        if (ep / "STOPPED_QUOTA_PAUSE.txt").exists():
            return "unfinished_quota", "额度不足，按用户要求暂停时停掉"
        brl = [json.loads(x) for x in (ep / "bridge.jsonl").read_text(encoding="utf-8", errors="ignore").splitlines()
               if x.strip()] if (ep / "bridge.jsonl").exists() else []
        if (ep / "sim_rc").exists() and (ep / "sim_rc").read_text().strip() == "124":
            return "unfinished_wall", "到回合墙钟上限（episode.sh timeout）"
        if any(r.get("end") == "too_many_errors" for r in brl):
            last = []      # the run of consecutive errors that ended the episode
            for r in brl:
                if "decision" in r and "end" not in r:
                    last = last + [r] if r.get("error") else []
            codes = Counter(r.get("error_code") or "?" for r in last)
            backend = [r for r in last if r.get("error_code") == "transient_backend_exhausted"
                       or re.search(r"HTTP status (429|5\d\d)|limit|quota|额度", str(r.get("error")), re.I)]
            if last and len(backend) * 2 >= len(last):
                return "unfinished_quota", f"桥连续收到模型后端错误后结束（{dict(codes)}，额度用完时 HTTP 502）"
            msg = str(last[-1].get("error", ""))[:120] if last else ""
            return "unfinished_planner", f"桥连续收到 Agent2Act 错误后结束（{dict(codes)}；最后一次：{msg}）"
        m_end = re.search(r"\[g1\] done: ([^,]+)", sl)
        if m_end and m_end.group(1).strip() == "wall_deadline":
            return "unfinished_wall", "到回合墙钟上限（BMK_WALL_DEADLINE，运行器正常收尾）"
        return "unfinished_other", f"运行器结束：{m_end.group(1) if m_end else '—'}，判定 {er or '—'}"
    srv = (ep / "server.log").read_text(encoding="utf-8", errors="ignore") if (ep / "server.log").exists() else ""
    if re.search(r"\bplanning_exhausted\b", srv):
        return "unfinished_planner", "Agent2Act planning_exhausted"
    if "[bmk] 墙钟到 BMK_WALL_DEADLINE" in sl:
        return "unfinished_wall", "墙钟到 BMK_WALL_DEADLINE"
    if "回合长度交给判定卡" not in sl:
        return "unfinished_segment", "Genie Sim 分段 StepOut 到期（没开 BMK_CARD_END）" + (f"，控制步 {su}/{tm}" if su and tm else "")
    return "unfinished_other", f"判定 {er or '—'}，没找到截断原因"


def geniesim_checks(ep):
    out = []
    for f in sorted((ep / "geniesim").rglob("evaluate_ret*.json")):
        try:
            d = json.load(open(f))
        except Exception:
            continue
        out.append(d)
    return out[-1] if out else None


def states_raw(path):
    out = []
    for line in open(path, encoding="utf-8"):
        try:
            out.append(json.loads(line))
        except Exception:
            break
    return out


# 同一个任务可能分在几个 run 里：额度用完被打断后，看门狗从存档续跑（第二段目录里有 restore_from）。
# 按开始时间排好，后一段从 restore_from 的秒数接上：前一段只取到该秒，后一段的 t / step 加上偏移
wd = RUNS[0].parent / f"watchdog_{RUNS[0].name}.json" if RUNS else None
WD_EVENTS = (json.load(open(wd)).get("events") or []) if wd and wd.exists() else []
parts = defaultdict(list)
for run in RUNS:
    # 回合目录：老批次按前缀认，带 episode.json 的一律认（评测包自带运行器的任务名不一定有这些前缀，12-13）
    for ep in sorted(p for p in run.iterdir() if p.is_dir() and (
            p.name.startswith(("g2op_manip_kosmo_", "g2m_manip_kosmo_", "g1a2a_", "bmkgen_")) or (p / "episode.json").exists())):
        st0 = int((ep / "start_epoch").read_text()) if (ep / "start_epoch").exists() else 0
        parts[ep.name].append((st0, run, ep))
_unmatched = sorted(t for t in parts if (MAN.get(t) or MAN.get(re.sub(r"_r\d+$", "", t))) is None
                    and not any((e / "episode.json").exists() for _s, _r, e in parts[t]))
if parts and len(_unmatched) == len(parts):
    sys.exit(f"{len(parts)} 个回合目录一个都对不上清单（{', '.join(_manifests())}），例如 {_unmatched[0]}。"
             "出评测包批次的报告请给对 MANIFEST，或确认批次目录里的 run_config.json 记了 manifest。")


def _end_epoch(ep):
    """回合目录最后写入的时间（result.json，没有就看 states.jsonl）；都没有返回 None。"""
    for f in [ep / "result.json", *sorted((ep / "hook").glob("*/states.jsonl"))]:
        if f.exists():
            return int(f.stat().st_mtime)
    return None


# 同名回合目录在时间上重叠、后一段又不是续跑（没有 restore_from）= 两个批次并行跑了同一份清单（12-14 four1 / four2）。
# 下面按任务名合并只会留一段，40 个独立回合会被拼成 20 条，第 7 层溯因和视频对齐全错；报告栈各模块都以 task 为回合键，
# 这里先拦住，按批次分别出报告
_overlap = []
for _name, _pl in parts.items():
    _pl = sorted(_pl, key=lambda x: x[0])
    for (_s0, _r0, _e0), (_s1, _r1, _e1) in zip(_pl, _pl[1:]):
        _end0 = _end_epoch(_e0)
        if _r0 != _r1 and not (_e1 / "restore_from").exists() and _s1 and _end0 and _s1 < _end0:
            _overlap.append((_name, _r0.name, _r1.name))
if _overlap:
    _runs = sorted({r for _, a, b in _overlap for r in (a, b)})
    sys.exit(f"这些批次并行跑了同一批任务（{len(_overlap)} 个回合目录同名且时间重叠，不是续跑），合在一份报告里会互相覆盖："
             f"{', '.join(_runs)}。请每个批次单独出报告。例：{_overlap[0][0]}")

records, rows = [], []
_PLANNER = {}


def planner_actual(ep, fallback):
    """回合实际发出的规划请求里的模型和推理强度（agent2act.trace 里第一份 *-llm-request.json）；
    配置文件事后会改（11-26 opus55 high → medium），以请求为准，读不到再用配置。"""
    info = dict(fallback)
    reqs = sorted(ep.glob("agent2act.trace/*/*/*-llm-request.json"))
    if reqs:
        try:
            b = json.load(open(reqs[0]))
            if "contents" in b:                       # Gemini generateContent
                lvl = ((b.get("generationConfig") or {}).get("thinkingConfig") or {}).get("thinkingLevel")
                info.update(effort=(lvl or "").lower() or info.get("effort"), type="gemini")
            else:                                     # Anthropic Messages
                info.update(model=b.get("model") or info.get("model"),
                            effort=(b.get("output_config") or {}).get("effort") or info.get("effort"), type="anthropic")
        except Exception:
            pass
    if not info.get("model") and (ep / "episode.json").exists():
        # Gemini 请求里没有模型名（在网址里），R1 Pro 的配置模板也不在 configs/agent2act：回合自己的 episode.json 记了。
        # 12-16 前这里是 None，标题退回静态默认值，Gemini 的批次被写成 Opus 5.5
        try:
            pl = json.loads((ep / "episode.json").read_text(encoding="utf-8")).get("planner") or {}
            info.update(model=pl.get("model"), effort=info.get("effort") or pl.get("reasoning_effort"), type=info.get("type") or pl.get("type"))
        except ValueError:
            pass
    return info


def planner_of(run):
    """回合用的规划器：run_config.json 的 a2a_config → configs/agent2act/<配置>.planner（模型、推理强度）。"""
    if run.name not in _PLANNER:
        info = {"model": None, "effort": None, "a2a_config": None}
        rc = run / "run_config.json"
        if rc.exists():
            cfg = json.load(open(rc)).get("a2a_config")
            info["a2a_config"] = cfg
            f = CODE / "configs" / "agent2act" / (cfg or "")
            if cfg and f.exists():
                pl = json.load(open(f)).get("planner") or {}
                info.update(model=pl.get("model"), effort=pl.get("reasoning_effort"), type=pl.get("type"))
        _PLANNER[run.name] = info
    return _PLANNER[run.name]


for task, plist in sorted(parts.items()):
    plist.sort(key=lambda x: x[0])
    m = MAN.get(task) or MAN.get(re.sub(r"_r\d+$", "", task))   # G1 回合目录带重复序号 _r<k>
    if m is None:
        # 目录名未必是清单里的任务名（评测包的回合按布局 / 策略命名）：认 episode.json 记的那个，
        # 12-14 之前这种回合在这里被整批丢掉，报告写“0 个回合”，看不出是名字对不上
        for _s, _r, _ep in plist:
            _f = _ep / "episode.json"
            if _f.exists():
                try:
                    m = MAN.get(json.loads(_f.read_text(encoding="utf-8")).get("task") or "")
                except ValueError:
                    m = None
                if m:
                    break
    if m is None:
        continue
    merged, segs, seg_dirs, used = [], [], [], []
    for st0, run, ep in plist:
        hooks = sorted((ep / "hook").glob("*/states.jsonl"))
        if not hooks:
            continue
        raw = states_raw(hooks[-1])
        rf = ep / "restore_from"
        if merged and rf.exists():
            t_r = float(rf.read_text().strip().rsplit("@", 1)[1])
            merged = [d for d in merged if d.get("t", 0) <= t_r]
            step_off = merged[-1].get("step", 0) if merged else 0
            for d in raw:
                d["t"] = d.get("t", 0) + t_r
                if "step" in d and d["step"] is not None:
                    d["step"] = d["step"] + step_off
            segs.append({"run": run.name, "restore_at_s": t_r})
            seg_dirs.append((ep, step_off))
            used.append((st0, run, ep))
        else:
            # 不是续跑（同一任务在后一轮重跑，如补跑批）：只算最后这次，墙钟 / 模型调用也不和前一次相加
            merged = []
            segs = [{"run": run.name, "restore_at_s": None}]
            seg_dirs = [(ep, 0)]
            used = [(st0, run, ep)]
        merged += raw
    if merged:
        plist = used
    run, ep = plist[-1][1], plist[-1][2]
    if True:
        hooks = sorted((ep / "hook").glob("*/states.jsonl"))
        if not merged or not hooks:
            rows.append({"task": task, "run": run.name, "valid": False, "invalid_reason": "没有 states.jsonl（仿真没起来）",
                         "end_class": "invalid", "end_class_why": "没有 states.jsonl"})
            continue
        hd = hooks[-1].parent
        states = []
        for d in merged:
            try:
                states.append(state_from_dict(d))
            except Exception:
                break
        if len(states) < 20:
            rows.append({"task": task, "run": run.name, "valid": False, "invalid_reason": f"只有 {len(states)} 帧",
                         "end_class": "invalid", "end_class_why": f"只有 {len(states)} 帧"})
            continue
        kid = Path(m["spec"]).stem
        meta = json.load(open(hd / "meta.json")) if (hd / "meta.json").exists() else {}
        epj = json.load(open(ep / "episode.json")) if (ep / "episode.json").exists() else {}
        # 钩子写 meta.json，评测包自带的运行器不写：退回回合自己的 episode.json，再退回清单里这个任务的
        # control_hz。都没有时 gen_report 会按 30 Hz 折算用时，240 Hz 的包会差 8 倍（12-14）
        if not meta.get("control_hz"):
            meta = {**meta, "control_hz": epj.get("control_hz") or m.get("control_hz")}
        # 时限按控制步计（meta.json 的 control_hz），与在线钩子、bmk.kosmo_metrics 命令行同一口径；
        # 不给时按仿真秒，开微波炉 L0/L3 会出现在线判 timeout、离线却判 episode_ended 的不一致
        spec_d, contract = None, CONTRACT
        if m.get("contract"):
            # generative-sim-bmk 评测包（12-04）：用清单里这个任务自己的判定卡和契约重判（原来只认 K01–K03 的卡和
            # 茶水间契约，bmk.sh report 对这类包只出成功率汇总、没有五层报告）；时限倍数按这个回合在线判定时用的
            # （p110_a2a_episode.sh 写在 nav_scene 里，A 轨缺省 ×3，见 bmk/tmax.py）
            spec_d = load_any_spec(CODE / m["spec"])
            contract = _contract(m["contract"])
            sc = re.search(r"tmax_scale=([\d.]+)", (ep / "nav_scene").read_text()) if (ep / "nav_scene").exists() else None
            os.environ["BMK_T_MAX_SCALE"] = sc.group(1) if sc else "1"
        # 布料回合开头 5–7 帧（形变视图还没建好）没有布料读数，判分把缺的区域按 1.0 算，取反写的“抓取 / 抬起”就白给了；
        # 12-14 之前录的回合都有这个缺口，重判前按在线同一规则补上（bmkgen_cloth.fill_missing_states）
        n_fill = fill_missing_states(states)
        rep = score_episode(kid, m["bindings"], states, contract, spec=spec_d, control_hz=meta.get("control_hz"))
        if spec_d is not None:
            KIND.setdefault(kid, spec_d.get("kind") or "basic")
            EXTRA_TC[kid] = [c for c in (spec_d.get("capabilities") or []) if c in capability.CODES]
        judge = rep.get("judge") or {}
        online = None
        if (hd / "result.json").exists():
            try:
                online = json.load(open(hd / "result.json")).get("result")
            except Exception:
                online = None
        wall, windows, hard_stops = 0, [], 0
        for _, _, e2 in plist:
            a0 = int((e2 / "start_epoch").read_text()) if (e2 / "start_epoch").exists() else None
            a1 = int((e2 / "end_epoch").read_text()) if (e2 / "end_epoch").exists() else None
            if a1 is None and a0:          # 被看门狗硬停的段没有 end_epoch：用目录里最后写入的时间
                a1 = int(max((f.stat().st_mtime for f in e2.rglob("*") if f.is_file()), default=a0))
                hard_stops += 1
            if a0 and a1:
                wall += a1 - a0; windows.append([a0, a1])
        rc = (ep / "sim_rc").read_text().strip() if (ep / "sim_rc").exists() else None
        ik = sum(1 for _ in open(ep / "ik_events.jsonl")) if (ep / "ik_events.jsonl").exists() else 0
        a2a = a2a_stats(ep)
        for _, _, e2 in plist[:-1]:
            b2 = a2a_stats(e2)
            for kk in ("inference_ok", "inference_s", "inference_err", "issued", "issued_steps", "complete_claims", "replans", "planning_exhausted"):
                a2a[kk] = round(a2a[kk] + b2[kk], 1)
        tmx = spec_t_max(m["spec"])
        ecls, ewhy = end_class(ep, run.name, task, rep, online, states[-1].t, tmx, WD_EVENTS)
        row = {
            "task": task, "kosmo_task": m.get("kosmo_task") or m.get("task_id"), "layout": m["layout"], "spec": kid, "run": run.name,
            "instruction": run_instruction(ep) or m.get("instruction") or ("Open the microwave door fully." if kid == "K01" else None),
            "task_name_zh": (spec_d or {}).get("name_zh"), "task_kind": (spec_d or {}).get("kind") or KIND.get(kid),
            "track": (ep / "track").read_text().strip() if (ep / "track").exists() else None,
            "platform": m.get("platform"), "project": m.get("project"), "scene_bg": scene_bg(m),
            "valid": True, "success": bool(rep.get("success")), "end_reason": rep.get("end_reason"),
            "end_class": ecls, "end_class_why": ewhy, "t_max_s": tmx,
            "progress": rep.get("progress"), "subtasks": rep.get("subtasks"), "subtasks_end": rep.get("subtasks_end"),
            "partial": rep.get("partial"),
            "penalties": rep.get("penalties"), "metrics": rep.get("metrics"), "push_events": rep.get("push_events"),
            "first_failed_step": judge.get("first_failed_step"), "failure_tags": judge.get("failure_tags"),
            "violations": judge.get("violations"), "safety_event": judge.get("safety_event"),
            "steps_used": judge.get("steps_used"), "t_max_steps": judge.get("t_max_steps"),
            "sim_s": round(states[-1].t, 2), "frames": len(states), "control_hz": meta.get("control_hz"),
            "physics_hz": epj.get("physics_hz") or m.get("physics_hz"), "policy": epj.get("policy"),
            "planner_stack": epj.get("planner_stack"), "start_perturb": epj.get("start_perturb"),
            "runner": epj.get("runner"),
            "wall_s": wall or None, "windows": windows, "hard_stops": hard_stops, "sim_rc": rc,
            "truncated_by_deadline": rc == "124", "ik_events": ik, "agent2act": a2a,
            "online_judge": online, "geniesim": geniesim_checks(ep), "hook_dir": str(hd),
            "robot": m["robot"], "note": m.get("note"), "segments": segs,
            "has_video": (bool(list(ep.glob("video/*/head.webm"))) and (hd / "frames.json").exists())
                         or (ep / "video" / "third.mp4").exists(),
            "stance": m.get("stance"), "robot_layout": m.get("robot_layout"),
            "planner": planner_actual(ep, planner_of(run)),
        }
        # 检查点中文名（12-08：generative-sim-bmk 的卡只有英文 id，报告里 done / in_1 / turned 看不懂）
        if spec_d is not None:
            try:
                row["cp_zh"] = cp_names.labels(spec_d, m["bindings"], contract)
            except Exception:
                row["cp_zh"] = {}
            row["cp_zh"].update({c: z for c, z in (CP_OVERRIDE.get(m.get("task_id") or row.get("spec")) or {}).items() if c in row["cp_zh"]})
        # 本回合自己的规划调用（各段回合目录的 llm_usage.jsonl）：按推理强度计数。机器共用的 bridge_calls.jsonl 按时间窗取，
        # 同时跑的几批（如 high / low 两档并行）会混在一起，推理强度以这里为准（12-07）
        _eff = Counter()
        for _d, _ in seg_dirs:
            _u = _d / "llm_usage.jsonl"
            if _u.exists():
                for _l in open(_u):
                    try:
                        _eff[json.loads(_l).get("effort") or "—"] += 1
                    except Exception:
                        pass
        row["llm_efforts"] = dict(_eff)
        try:     # 溯因要用整段原始状态（物体位姿、夹爪接触、底盘速度、门角度）和决策记录
            row["diag"] = episode_diag(seg_dirs, merged, row, m["bindings"])
        except Exception as ex:
            row["diag"] = {"error": repr(ex)}
        rows.append(row)
        if judge:
            records.append({**judge, "id": kid, "level": "task"})

with open(OUT / "episodes.jsonl", "w", encoding="utf-8") as f:
    for r in rows:
        f.write(json.dumps(r, ensure_ascii=False, default=str) + "\n")

valid = [r for r in rows if r.get("valid")]
summary = {"n_episodes": len(rows), "n_valid": len(valid),
           "invalid": [{k: r.get(k) for k in ("task", "invalid_reason")} for r in rows if not r.get("valid")]}
# 结束类别：做完（success）/ 失败（failed）/ 未完成（unfinished_*，被时间、额度、规划器或平台截断）/ 无效
_ec = Counter(r["end_class"] for r in rows)
summary["end_class"] = {
    "counts": {c: _ec.get(c, 0) for c in END_CLASSES},
    "unfinished": sum(v for c, v in _ec.items() if c.startswith("unfinished")),
    "by_spec": {k: dict(Counter(r["end_class"] for r in valid if r["spec"] == k)) for k in sorted({r["spec"] for r in valid})},
    "episodes": {r["task"]: r["end_class"] for r in rows},
}
# Task 层
try:
    summary["task_layer"] = scoring.task_report(records, KIND)
except Exception as e:
    summary["task_layer_error"] = repr(e)
by_task = defaultdict(list)
for r in valid:
    by_task[r["spec"]].append(r)
summary["by_layout"] = {k: {r["layout"]: {"success": r["success"], "progress": r["progress"], "end_reason": r["end_reason"],
                                          "end_class": r["end_class"],
                                          "sim_s": r["sim_s"], "first_failed_step": r["first_failed_step"]}
                            for r in rs} for k, rs in by_task.items()}
# Subtask 层：检查点达成率；链式条件成功率 = 达成该检查点 / 达成前一个检查点
sub = {}
for k, rs in by_task.items():
    keys = list((rs[0].get("subtasks") or {}).keys())
    # 条件成功率 = 前一个检查点和这个都达成的回合 ÷ 前一个达成的回合（K03 三瓶不限顺序，只按个数比会超过 100%）
    rates, prev = [], None
    for key in keys:
        got = {i for i, r in enumerate(rs) if (r.get("subtasks") or {}).get(key) is not None}
        base = set(range(len(rs))) if prev is None else prev
        rates.append({"checkpoint": key, "achieved": len(got), "n": len(rs), "rate": len(got) / len(rs),
                      "chain_cond": (len(got & base) / len(base)) if base else None, "chain_base": len(base)})
        prev = got
    sub[k] = rates
summary["subtask_layer"] = sub
# Capability 层
try:
    cap = capability.capability_report(records, tc={**capability.task_caps(), **EXTRA_TC})
    summary["capability_layer"] = cap
    _robot = "R1 Pro" if any(str(r.get("platform") or "").startswith("r1pro") for r in valid) else os.environ.get("A2A_ROBOT", "G2").upper()
    (OUT / "capability.svg").write_text(capability.radar_svg(cap, title=f"{'BMK' if EXTRA_TC else 'kosmo'} {_robot} 能力雷达"))
except Exception as e:
    summary["capability_layer_error"] = repr(e)
# Diagnosis 层
diag = {}
for k, rs in by_task.items():
    fails = [r for r in rs if not r["success"]]
    diag[k] = {
        "first_failed_step": Counter(r["first_failed_step"] for r in fails if r["first_failed_step"]).most_common(),
        "end_reason": Counter(r["end_reason"] for r in rs).most_common(),
        "failure_tags": Counter(t for r in fails for t in (r.get("failure_tags") or [])).most_common(),
        "penalties": Counter(t for r in rs for t in (r.get("penalties") or [])).most_common(),
        "truncated_by_deadline": sum(r["truncated_by_deadline"] for r in rs),
        "ik_events": sum(r["ik_events"] for r in rs),
    }
summary["diagnosis_layer"] = diag
# 时间消耗
summary["time"] = {
    "sim_s_total": round(sum(r["sim_s"] for r in valid), 1),
    "wall_s_total": sum(r["wall_s"] or 0 for r in valid),
    "inference_calls": sum(r["agent2act"]["inference_ok"] for r in valid),
    "inference_s_total": round(sum(r["agent2act"]["inference_s"] for r in valid), 1),
    "per_episode": {r["task"]: {"sim_s": r["sim_s"], "wall_s": r["wall_s"], "decisions": r["agent2act"]["inference_ok"],
                                "inference_s": r["agent2act"]["inference_s"]} for r in valid},
}
# 本机桥是整台机器共用的，日志在先起桥的那个 run 目录里：扫同级所有 bridge_calls.jsonl，只取本轮回合时间窗内的调用
WIN = [w for r in valid for w in r.get("windows") or []]
T_START = min((w[0] for w in WIN), default=None); T_END = max((w[1] for w in WIN), default=None)
bridge = []
for f in sorted({p for run in RUNS for p in run.parent.glob("*/bridge_calls.jsonl")}):
    for l in open(f):
        try:
            b = json.loads(l)
        except Exception:
            continue
        if any(w0 - 60 <= (b.get("wall") or 0) <= w1 + 60 for w0, w1 in WIN):
            bridge.append(b)
gem = []   # Vertex Gemini 代理（tools/gemini_vertex_proxy.py）：每个用 Gemini 的 run 目录里有 gemini_calls.jsonl
for f in sorted({p for run in RUNS for p in run.parent.glob("*/gemini_calls.jsonl")}):
    for l in open(f):
        try:
            b = json.loads(l)
        except Exception:
            continue
        if "status" in b and any(w0 - 60 <= (b.get("wall") or 0) <= w1 + 60 for w0, w1 in WIN):
            gem.append(b)
if gem:   # G1 Gemini runs: only this run's own proxy log (machine-wide bridge_calls.jsonl may hold other batches' calls)
    summary["bridge"] = {"backend": "vertex", "calls": len(gem), "errors": sum(1 for b in gem if b.get("status") != 200),
                         "errors_by_status": dict(Counter(b.get("status") for b in gem if b.get("status") != 200)),
                         "secs_total": round(sum(b.get("secs") or 0 for b in gem), 1), "cost_usd_total": None,
                         "in_tokens_total": sum(b.get("in_tokens") or 0 for b in gem),
                         "out_tokens_total": sum(b.get("out_tokens") or 0 for b in gem),
                         "thought_tokens_total": sum(b.get("thought_tokens") or 0 for b in gem),
                         "out_tokens_avg": round(sum((b.get("out_tokens") or 0) + (b.get("thought_tokens") or 0) for b in gem
                                                     if b.get("status") == 200) / max(1, sum(b.get("status") == 200 for b in gem))),
                         "models": sorted({b.get("model_version") or b.get("model") for b in gem if b.get("model")}),
                         "efforts": {}}
else:
  # 机器级代理日志（vertex_gemini_proxy.py 的 bridge_calls*.jsonl）按时间窗取，同时段并行的其他批次也会混进来：
  # 本批回合只用一种推理强度时，只留这种强度的调用（12-08：n27 high 混进了并行 low 批次的调用）
  _effs = {(r.get("planner") or {}).get("effort") for r in valid if (r.get("planner") or {}).get("effort")}
  if len(_effs) == 1:
      _e1 = next(iter(_effs))
      bridge = [b for b in bridge if not b.get("effort") or b.get("effort") == _e1]
  summary["bridge"] = {"calls": len(bridge), "errors": sum(1 for b in bridge if b.get("error") or b.get("is_error")),
                       "secs_total": round(sum(b.get("secs") or 0 for b in bridge), 1),
                       "cost_usd_total": round(sum(b.get("cost_usd") or 0 for b in bridge), 2),
                       "out_tokens_avg": round(sum(b.get("out_tokens") or 0 for b in bridge) / len(bridge)) if bridge else 0,
                       "models": sorted({b.get("model") for b in bridge if b.get("model")}),
                     "calls_by_model": dict(Counter(b.get("model") for b in bridge if b.get("model")).most_common()),
                       "efforts": dict(Counter(b.get("effort") for b in bridge if b.get("effort")).most_common())}
  if bridge and all(b.get("provider") == "vertex" for b in bridge):   # Gemini 经本机 Vertex 代理，不是 claude -p
      summary["bridge"].update(backend="vertex", cost_usd_total=None, machine_log=True,
                               in_tokens_total=sum(b.get("in_tokens") or 0 for b in bridge),
                               out_tokens_total=sum(b.get("out_tokens") or 0 for b in bridge),
                               thought_tokens_total=sum(b.get("thought_tokens") or 0 for b in bridge))
# 推理强度以各回合自己的为准（桥日志按时间窗取，会混进同时跑的其他批次，12-07 high / low 并行时两边混成各一半）：
# 回合实际请求里的推理强度 × 回合的规划次数；llm_usage.jsonl 只记了一部分调用（n27 high 3,847 次决策只记了 885 条），只作次选
_own = Counter()
for r in valid:
    _ef = (r.get("planner") or {}).get("effort")
    if _ef:
        _own[_ef] += (r.get("agent2act") or {}).get("inference_ok") or 0
    else:
        _own.update(r.get("llm_efforts") or {})
if _own:
    summary["bridge"]["efforts"] = dict(_own.most_common())
    summary["bridge"]["efforts_source"] = "per-episode planner effort × decisions"
# 运行信息（报告封面、链路报告用）：时间范围、各批次、批跑配置、代码版本、看门狗事件
cfgs = {}
for run in RUNS:
    f = run / "run_config.json"
    if f.exists():
        cfgs[run.name] = json.load(open(f))
cv = CODE / "CODE_VERSION"


def code_version():
    """评测代码版本：报告代码目录里有 CODE_VERSION（在批次快照里跑）就用它；否则读各批次快照
    $SIM_ROOT/runs/<批次>/code/CODE_VERSION（tools/bmk.sh run 写的），几个批次版本不同时并列。"""
    if cv.exists():
        return cv.read_text().strip()
    vs = []
    # 合并后的数据目录（如 n27_final_*：各回合是指向原批次回合目录的链接）没有自己的快照：按回合链接找回原批次
    srcs = []
    for run in RUNS:
        srcs.append(run)
        for ep in run.iterdir() if run.is_dir() else []:
            if ep.is_symlink():
                r = ep.resolve().parent
                if r not in srcs:
                    srcs.append(r)
    for run in srcs:
        f = run.parent.parent / "runs" / run.name / "code" / "CODE_VERSION"
        if f.exists() and f.read_text().strip() not in vs:
            vs.append(f.read_text().strip())
    return "、".join(vs) or None
summary["run"] = {
    "start_epoch": T_START, "end_epoch": T_END, "runs": [r.name for r in RUNS], "configs": cfgs,
    "code_version": code_version(),
    "watchdog_events": WD_EVENTS,
}
json.dump(summary["run"], open(OUT / "run_meta.json", "w"), ensure_ascii=False, indent=1)
json.dump(summary, open(OUT / "summary.json", "w"), ensure_ascii=False, indent=1, default=str)
print(json.dumps({"episodes": len(rows), "valid": len(valid), "end_class": summary["end_class"]["counts"],
                  "tasks": {k: [(r["layout"], r["end_class"], r["progress"], r["end_reason"], r["sim_s"]) for r in rs] for k, rs in by_task.items()}},
                 ensure_ascii=False, default=str))
