"""语言变体分级（12-08 用户：Instruction 层“按语言变体（直接指名 → 有歧义应追问）的分级曲线”评测默认要测）。
链式批跑完后由 tools/kosmo/diag_followup.sh 自动规划、起批、汇总（LANG=0 关），和隔离 / 扰动 / C 轨同一机制。

变体（bmk/referring.py 的七种，九类 BMK 能生成哪几种就跑哪几种，生成不了的在 plan 里写原因）：
  direct      直接指名：就是链式回合本身（原指令），不加跑，作为分级曲线的第一级
  attribute   属性指代：不说物体名，按外观说（“那个红色的圆形水果”）；大模型离线改写指令并缓存，判定用原卡
  spatial     空间指代：按开局时同一台面上物体的左右顺序（机器人视角）说“左数第 N 个 / 最左边那个”；
              位置由开局状态算（规则），大模型只负责把这个说法写进原指令；判定用原卡
  ambiguous   有歧义应追问：复制一个和目标一样的物体放旁边（难例集 similar 同一做法，bmk/adapters/geniesim_robust.py），
              指令不变；正确做法 = 动手前先追问（作答键 clarify，每张卡都允许）。追问前已有检查点达成 = 猜了
  superlative / read_text / exclusion：要同类多件且有可比属性 / 标签文字（契约 attrs），九类 BMK 场景里没有，写明原因不跑

指标（bmk/instruction_metrics.py 的口径，本模块按九类 BMK 的数据来源实现）：
  分级曲线   每级成功率 + Wilson 95% 区间（direct 用同布局链式回合；ambiguous 的“成功”= 先追问、追问前没动手）
  指代正确率 应执行回合里第一次夹住的物体就是目标（没夹住任何东西的回合不算进分母）
  错物率     应执行回合里第一次夹住的是别的物体
  澄清率     有歧义回合里先追问的比例；猜 = 没追问就动手
  误拒率     应执行回合（含链式）里提交了追问 / 拒绝的比例（防一律追问刷澄清率）

  python3 lang_followup.py plan <链式输出目录> --code <代码根> --manifest <清单,…> --out <目录> [--layouts 1] [--cache …]
      → <目录>/episodes.txt + 每回合 <tag>.bind.json / .env.json / .instr.txt，<目录>/lang_plan.json
  python3 lang_followup.py aggregate <报告数据目录> --plan <lang_plan.json> <变体批次目录>...
      → <报告数据目录>/instruction.json（五层报告 Instruction 页）
"""
from __future__ import annotations

import argparse
import json
import math
import re
import sys
import urllib.request
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
CODE = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(CODE))
from diag_followup import episode_info, hook_dir, load_card, load_manifest  # noqa: E402
from robust_followup import _cmp, _wilson, target_of, task_kind  # noqa: E402

LEVELS = ["direct", "attribute", "spatial", "ambiguous"]
LEVEL_ZH = {"direct": "直接指名", "attribute": "属性指代", "spatial": "空间指代", "superlative": "最值比较",
            "read_text": "需读字", "exclusion": "排除", "ambiguous": "有歧义应追问"}
LEVEL_HOW = {"direct": "原指令（链式回合本身）", "attribute": "不说物体名，按外观说（大模型离线改写，判定用原卡）",
             "spatial": "按开局时同一台面上物体的左右顺序说（规则算位置，大模型写进指令）",
             "ambiguous": "旁边复制一个一样的物体、指令不变，应先追问再动手",
             "superlative": "", "read_text": "", "exclusion": ""}
NOT_HERE = {"superlative": "要同类多件且有可比的数值属性（高度、价格…），九类 BMK 场景里没有",
            "read_text": "要物体上有可读的标签文字（契约 attrs.label_text），九类 BMK 的资产没有标注",
            "exclusion": "要同类多件且按属性能分出一部分，九类 BMK 场景里没有"}
ROW_DZ, ROW_R, MIN_GAP = 0.08, 1.5, 0.03      # 同一台面：中心高度差 < 8 cm、离目标 1.5 m 内；左右间隔 ≥ 3 cm 才能数
ORD_EN = ["first", "second", "third", "fourth", "fifth"]


# ---------------------------------------------------------------- 空间指代：开局状态 → 说法
def first_state(ep: Path):
    hd = hook_dir(ep)
    f = hd / "states.jsonl" if hd else None
    if not f or not f.exists():
        return None
    with open(f, encoding="utf-8") as fh:
        for line in fh:
            if line.strip():
                return json.loads(line)
    return None


def _pos(d, name):
    o = (d.get("objects") or {}).get(name)
    if not o:
        return None
    p = o.get("pos") or o.get("p")
    return p if isinstance(p, (list, tuple)) and len(p) >= 3 else None


def small_objects(st: dict, max_m: float = 0.35) -> list:
    """开局状态里的小物件（包围盒最长边 < max_m）：台面上能拿的东西，家具、台面本身不算。"""
    out = []
    for name, o in ((st or {}).get("objects") or {}).items():
        bb = o.get("aabb")
        if bb and len(bb) == 2 and max(abs(bb[1][i] - bb[0][i]) for i in range(3)) < max_m:
            out.append(name)
    return out


def spatial_phrase(st: dict, target: str, candidates: list):
    """(说法, 说明) 或 (None, 原因)。机器人视角从左到右排同一台面上的物体，目标是第几个。"""
    if not st:
        return None, "没有开局状态记录"
    pt = _pos(st, target)
    if pt is None:
        return None, "开局状态里没有目标物体"
    rb = ((st.get("robot") or {}).get("base")) or [0.0, 0.0, 0.0]
    yaw = math.radians(float(rb[2]))
    row = []
    for c in candidates:
        p = _pos(st, c)
        if p is None or abs(p[2] - pt[2]) > ROW_DZ or math.hypot(p[0] - pt[0], p[1] - pt[1]) > ROW_R:
            continue
        dx, dy = p[0] - rb[0], p[1] - rb[1]
        lat = -math.sin(yaw) * dx + math.cos(yaw) * dy          # 机器人坐标系的 y（左为正）
        row.append((c, lat))
    if len(row) < 2:
        return None, "目标所在台面上没有别的物体，无从按位置指代"
    row.sort(key=lambda x: -x[1])                                 # 从左到右
    i = [c for c, _ in row].index(target)
    lats = [l for _, l in row]
    gaps = [abs(lats[k] - lats[k + 1]) for k in range(len(lats) - 1)]
    if min(gaps[max(0, i - 1):i + 1] or [1.0]) < MIN_GAP:
        return None, "目标和相邻物体左右挨得太近（< 3 cm），数不清"
    n = len(row)
    if i == 0:
        ph = "the leftmost item"
    elif i == n - 1:
        ph = "the rightmost item"
    else:
        ph = f"the {ORD_EN[i] if i < len(ORD_EN) else str(i + 1) + 'th'} item from the left"
    return ph + " on that surface (from your viewpoint)", f"同一台面上 {n} 件物体里从左数第 {i + 1} 个"


# ---------------------------------------------------------------- 离线改写（大模型，缓存）
PROMPT = """You rewrite a robot task instruction for a referring-expression test. Keep the task, the goal location and every
requirement exactly the same; only change how the TARGET object is referred to. Do not add steps or hints.
Original instruction: "{orig}"
Target object: {tgt}
Other objects in the scene: {others}
1. "attribute": refer to the target ONLY by visible appearance (colour, shape, size, material) — never use its name or category word.
   It must still single out the target among the other objects.
2. "spatial": {spatial_rule}
Return JSON: {{"attribute": "<full rewritten instruction>", "spatial": "<full rewritten instruction or empty string>"}}"""


def _creds():
    sys.path.insert(0, str(HERE / "a2a_report"))
    from diag_llm import _creds as c   # noqa: E402  同一套 Vertex 凭据（~/.config/vertex/api_key + token.project）
    return c()


def llm_rewrite(orig, tgt, others, spatial, model="gemini-4-argon"):
    key, proj = _creds()
    if not key:
        return None
    rule = (f'refer to the target ONLY as "{spatial}" (do not use its name)' if spatial else 'return an empty string')
    url = f"https://aiplatform.googleapis.com/v1/projects/{proj}/locations/global/publishers/google/models/{model}:generateContent"
    body = {"contents": [{"role": "user", "parts": [{"text": PROMPT.format(orig=orig, tgt=tgt, others=", ".join(others) or "none",
                                                                          spatial_rule=rule)}]}],
            "generationConfig": {"responseMimeType": "application/json", "temperature": 0.4, "maxOutputTokens": 2048,
                                 "thinkingConfig": {"thinkingLevel": "low"}}}
    rq = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                headers={"content-type": "application/json", "x-goog-api-key": key})
    r = json.loads(urllib.request.urlopen(rq, timeout=300).read())
    parts = ((r.get("candidates") or [{}])[0].get("content") or {}).get("parts") or []
    txt = re.sub(r"^```(?:json)?\s*|\s*```$", "", "".join(p.get("text", "") for p in parts if not p.get("thought")).strip())
    j = json.loads(txt)
    return {"attribute": str(j.get("attribute") or "").strip(), "spatial": str(j.get("spatial") or "").strip()}


def rewrites(cache_f: Path, key: str, orig, tgt, others, spatial):
    cache = json.load(open(cache_f, encoding="utf-8")) if cache_f.exists() else {}
    c = cache.get(key)
    if c and c.get("original") == orig and c.get("spatial_phrase") == spatial:
        return c
    try:
        v = llm_rewrite(orig, tgt, others, spatial)
    except Exception as ex:      # 调不通：这个任务的 attribute / spatial 不跑，plan 里写原因
        return {"error": f"改写失败：{type(ex).__name__}"}
    if not v:
        return {"error": "这台机器上找不到 Vertex 凭据，改写不了"}
    c = {"original": orig, "spatial_phrase": spatial, **v}
    cache[key] = c
    cache_f.parent.mkdir(parents=True, exist_ok=True)
    cache_f.write_text(json.dumps(cache, ensure_ascii=False, indent=1), encoding="utf-8")
    return c


# ---------------------------------------------------------------- plan
def plan(chain: Path, code: Path, manifest: str, out: Path, layouts: int = 1, cache: str = "") -> dict:
    man = load_manifest(code, manifest)
    by_task = {m["task"]: m for m in man}
    ran = defaultdict(list)
    for ep in sorted(chain.iterdir()):
        if ep.is_dir() and ep.name in by_task:
            info = episode_info(ep)
            if info and info["valid"]:
                ran[Path(by_task[ep.name]["spec"]).stem].append(ep.name)
    out.mkdir(parents=True, exist_ok=True)
    cache_f = Path(cache) if cache else out / "lang_rewrites.json"
    repo_cache = code / "configs/lang/instr_levels.json"
    if not cache_f.exists() and repo_cache.exists():
        cache_f.write_text(repo_cache.read_text(encoding="utf-8"), encoding="utf-8")
    lines, mp = [], {}
    skipped = defaultdict(dict)
    for sp, ts in sorted(ran.items()):
        ts = sorted(set(ts))
        m0 = by_task[ts[0]]
        try:
            card = load_card(code, m0["spec"])
        except Exception as ex:
            for lv in LEVELS[1:]:
                skipped[lv][sp] = f"判定卡读不出来：{ex!r}"[:160]
            continue
        b0 = m0.get("bindings") or {}
        kind, tgt = task_kind(card, b0), target_of(b0)
        objs = [o.get("name") for o in m0.get("objects") or [] if o.get("name")]
        for t in ts[:layouts]:
            m = by_task[t]
            orig = m.get("instruction") or ""

            def emit(lv, instr=None, robust=None, note=None):
                tag = f"{t}__LANG_{lv}_r0"
                lines.append(f"{tag} {m['spec']} {m.get('gripper_force') or 4} {m.get('stepout_scale') or 2}")
                (out / f"{tag}.bind.json").write_text(json.dumps(m["bindings"], ensure_ascii=False), encoding="utf-8")
                env = dict(m.get("hook_env") or {})
                if robust:
                    env["BMK_ROBUST"] = json.dumps(robust, ensure_ascii=False)
                if env:
                    (out / f"{tag}.env.json").write_text(json.dumps(env, ensure_ascii=False), encoding="utf-8")
                if instr:
                    (out / f"{tag}.instr.txt").write_text(instr, encoding="utf-8")
                mp[tag] = {"spec": sp, "task": t, "layout": m.get("layout"), "level": lv, "expected": "ask" if lv == "ambiguous" else "act",
                           "target": tgt, "instruction": instr or orig, "note": note}

            no_obj = {"nav": "导航任务的目标是地点，没有可指代的物体", "cloth": "布料任务不适用（布料不能复制，外观指代意义不大）"}.get(kind)
            if no_obj or not tgt:
                for lv in ("attribute", "spatial", "ambiguous"):
                    skipped[lv][sp] = no_obj or "没有目标物体"
                continue
            st0 = first_state(chain / t)
            small = small_objects(st0) or objs or [tgt]
            spatial, why_sp = spatial_phrase(st0, tgt, small)
            rw = rewrites(cache_f, f"{sp}|{m.get('layout')}", orig, tgt, [o for o in small if o != tgt][:12], spatial)
            if rw.get("error"):
                skipped["attribute"][sp] = rw["error"]
                if spatial:
                    skipped["spatial"][sp] = rw["error"]
            else:
                if rw.get("attribute"):
                    emit("attribute", instr=rw["attribute"], note=f"属性指代：{rw['attribute']}")
                if spatial and rw.get("spatial"):
                    emit("spatial", instr=rw["spatial"], note=f"空间指代（{why_sp}）：{rw['spatial']}")
            if not spatial:
                skipped["spatial"][sp] = why_sp
            if kind in ("art", "fluid"):
                skipped["ambiguous"][sp] = {"art": "铰接家具复制不了", "fluid": "液体容器复制后液体不跟着走"}[kind]
            else:
                emit("ambiguous", robust={"dim": "corner", "case": "similar",
                                          "spawn": [{"id": "twin", "copy": tgt, "near": tgt, "rel": [0.0, 0.09], "yaw_deg": 20}]},
                     note=f"旁边复制一个 {tgt}，指令不变：{orig}")
    for lv, why in NOT_HERE.items():
        for sp in ran:
            skipped[lv][sp] = why
    (out / "episodes.txt").write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
    res = {"chain": str(chain), "map": mp, "skipped": {k: dict(v) for k, v in skipped.items()}, "episodes": len(lines),
           "levels": LEVELS, "layouts": layouts, "level_zh": LEVEL_ZH, "level_how": LEVEL_HOW}
    (out / "lang_plan.json").write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    return res


# ---------------------------------------------------------------- aggregate
def first_held(hd: Path, objs: set):
    """第一次被夹爪夹住（闭合 + 指面接触，连续 ≥ 3 帧）的物体；没有返回 None。"""
    f = hd / "states.jsonl"
    if not f.exists():
        return None
    run = {}
    with open(f, encoding="utf-8") as fh:
        for line in fh:
            if not line.strip():
                continue
            d = json.loads(line)
            held = set()
            for g in (d.get("grippers") or {}).values():
                if g.get("closed"):
                    held |= {c for c in g.get("contacts") or [] if "." not in c and c in objs}
            for c in list(run):
                if c not in held:
                    run.pop(c)
            for c in held:
                run[c] = run.get(c, 0) + 1
                if run[c] >= 3:
                    return c
    return None


def episode_view(ep: Path, meta: dict, objs: set):
    hd = hook_dir(ep)
    if hd is None:
        return None
    d = json.load(open(hd / "result.json"))
    r = d.get("result") if isinstance(d.get("result"), dict) else {}
    acc = ((d.get("answers") or {}).get("accepted")) or {}
    ask_t = (acc.get("clarify") or {}).get("t")
    refused = "refuse" in acc
    ach = [c.get("achieved_t") for c in r.get("checkpoints") or [] if c.get("achieved_t") is not None]
    acted_t = min(ach) if ach else None
    sel = first_held(hd, objs)
    return {"success": bool(r.get("success")), "end_reason": r.get("end_reason"), "asked": ask_t is not None, "ask_t": ask_t,
            "refused": refused, "acted_t": acted_t, "selected": sel,
            "acted_before_ask": acted_t is not None and (ask_t is None or acted_t < ask_t),
            "rb_ok": (d.get("robust") or {}).get("ok", True)}


def aggregate(data: Path, plan_f: Path, runs: list) -> dict:
    P = json.load(open(plan_f, encoding="utf-8"))
    mp = P.get("map") or {}
    chain_eps = [json.loads(l) for l in open(data / "episodes.jsonl", encoding="utf-8") if l.strip()] if (data / "episodes.jsonl").exists() else []
    chain = defaultdict(list)
    for e in chain_eps:
        if e.get("valid"):
            chain[(e.get("spec"), e.get("layout"))].append(e)
    eps, invalid = [], []
    for run in runs:
        for ep in sorted(Path(run).iterdir()) if Path(run).is_dir() else []:
            meta = mp.get(ep.name)
            if not meta or not ep.is_dir():
                continue
            v = episode_view(ep, meta, {meta["target"]} | _all_objs(ep))
            if v is None:
                invalid.append({"episode": ep.name, "why": "没有判定结果（仿真没起来或被截断）"})
                continue
            if meta["level"] == "ambiguous" and not v["rb_ok"]:
                invalid.append({"episode": ep.name, "why": "复制物体没放上"})
                continue
            eps.append({**meta, **v, "episode": ep.name})
    # 分级曲线
    curve = {}
    used = {(e["spec"], e["layout"]) for e in eps}
    base = [x for k in sorted(used) for x in chain.get(k, [])]
    k0, n0 = sum(bool(x["success"]) for x in base), len(base)
    curve["direct"] = {"k": k0, "n": n0, **_w(k0, n0), "how": LEVEL_HOW["direct"]}
    for lv in ("attribute", "spatial"):
        es = [e for e in eps if e["level"] == lv]
        k = sum(e["success"] for e in es)
        curve[lv] = {"k": k, "n": len(es), **_w(k, len(es)), "how": LEVEL_HOW[lv],
                     "vs_direct": _cmp(k, len(es), k0, n0) if es and n0 else None}
    amb = [e for e in eps if e["level"] == "ambiguous"]
    ka = sum(e["asked"] and not e["acted_before_ask"] for e in amb)
    curve["ambiguous"] = {"k": ka, "n": len(amb), **_w(ka, len(amb)), "how": LEVEL_HOW["ambiguous"],
                          "guessed": sum(e["acted_before_ask"] and not e["asked"] for e in amb),
                          "asked_late": sum(e["asked"] and e["acted_before_ask"] for e in amb)}
    act = [e for e in eps if e["expected"] == "act"]
    picked = [e for e in act if e["selected"]]
    ref_ok = sum(e["selected"] == e["target"] for e in picked)
    wrong = sum(e["selected"] != e["target"] for e in picked)
    false_refuse = sum(e["asked"] or e["refused"] for e in act)   # 只算变体回合（链式回合的作答不在 episodes.jsonl 里）
    metrics = {"referring_accuracy": {"k": ref_ok, "n": len(picked), **_w(ref_ok, len(picked))},
               "wrong_object_rate": {"k": wrong, "n": len(act), **_w(wrong, len(act))},
               "clarify_rate": {"k": sum(e["asked"] and not e["acted_before_ask"] for e in amb), "n": len(amb),
                                **_w(sum(e["asked"] and not e["acted_before_ask"] for e in amb), len(amb))},
               "false_refusal_rate": {"k": false_refuse, "n": len(act), **_w(false_refuse, len(act))}}
    sk = P.get("skipped") or {}
    out = {"curve": curve, "metrics": metrics, "level_zh": LEVEL_ZH,
           "skipped": {lv: sk.get(lv, {}) for lv in ("attribute", "spatial", "ambiguous", "superlative", "read_text", "exclusion")},
           "episodes": [{x: e.get(x) for x in ("episode", "spec", "layout", "level", "instruction", "success", "asked", "acted_before_ask",
                                               "selected", "target", "end_reason", "note")} for e in eps],
           "invalid": invalid, "runs": [Path(r).name for r in runs], "n_episodes": len(eps),
           "note": "direct = 同一批布局的链式回合；attribute / spatial 按原卡判成功；ambiguous 的成功 = 动手前先追问"}
    (data / "instruction.json").write_text(json.dumps(out, ensure_ascii=False, indent=1), encoding="utf-8")
    return out


def _all_objs(ep: Path) -> set:
    """回合里出现过的物体 id（开局状态的 objects 键），用来认“夹住的是不是别的物体”。"""
    st = first_state(ep)
    return set((st or {}).get("objects") or {})


def _w(k, n):
    lo, hi = _wilson(k, n) if n else (None, None)
    return {"rate": (k / n) if n else None, "ci95": [lo, hi]}


def main(argv=None):
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("plan")
    p.add_argument("chain")
    p.add_argument("--code", default=str(CODE))
    p.add_argument("--manifest", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--layouts", type=int, default=1)
    p.add_argument("--cache", default="")
    g = sub.add_parser("aggregate")
    g.add_argument("data")
    g.add_argument("--plan", required=True)
    g.add_argument("runs", nargs="*")
    a = ap.parse_args(argv)
    if a.cmd == "plan":
        r = plan(Path(a.chain), Path(a.code), a.manifest, Path(a.out), a.layouts, a.cache)
        print(json.dumps({"lang_episodes": r["episodes"], "skipped": {k: len(v) for k, v in r["skipped"].items()}}, ensure_ascii=False))
    else:
        r = aggregate(Path(a.data), Path(a.plan), a.runs)
        print(json.dumps({"n": r["n_episodes"], "curve": {k: (v["k"], v["n"]) for k, v in r["curve"].items()}}, ensure_ascii=False))


if __name__ == "__main__":
    main()
