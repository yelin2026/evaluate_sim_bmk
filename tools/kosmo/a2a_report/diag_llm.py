"""Diagnosis 7.9 诊断结论：把本页的溯因数据整理成一份事实摘要，交给大模型写“犀利、能指导下一次迭代”的结论（12-08 用户要求）。

  python3 diag_llm.py <数据目录>        → <数据目录>/diag_conclusion.json（diag_report.py 7.8 读它）

- 事实只取本轮数据（episodes.jsonl 每回合的 diag、判定结果，有 isolation.json / diag_d2d3.json / 同组 headline.json 时一并给）。
- 模型输出 JSON；文字里出现的每个数字都必须在事实摘要里出现过，不符合就把问题告诉模型重写（最多 3 次），仍不行就不出 7.8 的大模型结论，
  页面写明原因。数据没变（事实摘要的哈希相同）就直接用上次的结果，不重复调用。
- 调用：Vertex AI generateContent，模型缺省 gemini-4-argon（DIAG_LLM_MODEL 改）。凭据按顺序找：DIAG_LLM_KEY_FILE；
  ~/.config/vertex/api_key（项目在同目录 token.project）；~/.config/gemini/api_key（项目在同目录 project 或 gcloud ADC 的 quota_project_id）。
  密钥只放在请求头里，不打印、不写进任何文件。DIAG_LLM=0 关掉。
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import sys
import time
import urllib.error
import urllib.request
from collections import Counter, defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

PROMPT_VER = "diag-v1"
MODEL = os.environ.get("DIAG_LLM_MODEL", "gemini-4-argon")
MODEL_ZH = {"gemini-4-argon": "Gemini 4 Argon", "gemini-4-hydrogen": "Gemini 4 Hydrogen"}


def _pct(a, b):
    return f"{100 * a / b:.0f}%" if b else "—"


def build_facts(D: Path) -> dict:
    import report_auto as RA
    from diag_data import MODULE_SHORT
    EP = [json.loads(l) for l in open(D / "episodes.jsonl", encoding="utf-8") if l.strip()]
    RA.use_episodes(EP)
    V = [e for e in EP if e.get("valid")]
    fails = [e for e in V if not e["success"]]
    dg = {e["task"]: e.get("diag") or {} for e in V}
    name = lambda k: RA.TASK_ZH.get(k, k)   # noqa: E731
    models = Counter((e.get("planner") or {}).get("model") for e in V)
    efforts = Counter((e.get("planner") or {}).get("effort") for e in V)
    f = {"被测方": {"规划模型": [MODEL_ZH.get(m, m) for m in models if m], "推理强度": [x for x in efforts if x],
                  "执行": ("Agent2Act（genie_sim 自带），A 技能轨：模型只能调用原子技能（导航、接近、抓、移手等），执行器不读真值"
                         if any(str(e.get("track") or "").startswith("A") for e in V) else      # 12-16：原来一律写成 A 轨
                         "Agent2Act，动作轨（motion）：模型自己给手的目标位姿、底盘和腰的移动量、夹爪开合，没有抓取 / 导航这类技能可调；执行器只做逆解和限位检查，不读真值")},
         "总体": {"有效回合": len(V), "成功": sum(e["success"] for e in V), "成功率": _pct(sum(e["success"] for e in V), len(V)),
                "没成功": len(fails), "其中做错结束": sum(1 for e in fails if not RA.is_unfinished(e)),
                "其中没做完被截断": sum(1 for e in fails if RA.is_unfinished(e)), "被截断原因": RA.unfinished_txt(fails) or "无"}}
    # 责任模块
    mods = Counter(dg[e["task"]].get("module") for e in fails if dg[e["task"]].get("module"))
    f["责任模块（没成功回合数）"] = {MODULE_SHORT.get(m, m): {"回合": n, "占没成功": _pct(n, len(fails)),
                                     "主要任务": [f"{name(k)} {c} 个" for k, c in Counter(e["spec"] for e in fails if dg[e["task"]].get("module") == m).most_common(4)]}
                              for m, n in mods.most_common()}
    # 卡点（动作类别）与逐任务
    f["首个没达成的步骤（按动作类别）"] = {k: v for k, v in Counter(RA.fail_label(e) for e in fails).most_common()}
    by = defaultdict(list)
    for e in V:
        by[e["spec"]].append(e)
    tasks = []
    for k, es in sorted(by.items(), key=lambda kv: (sum(x["success"] for x in kv[1]) / len(kv[1]), kv[0])):
        fk = [e for e in es if not e["success"]]
        tasks.append({"任务": name(k), "成功/回合": f"{sum(x['success'] for x in es)}/{len(es)}",
                      "平均进度": f"{100 * sum(RA.progress(x) for x in es) / len(es):.0f}%",
                      "卡在": [f"{c} {n} 个" for c, n in Counter(RA.cp_name(e, RA.first_failed(e)) for e in fk).most_common(2)],
                      "判给": [f"{MODULE_SHORT.get(m, m)} {n} 个" for m, n in Counter(dg[e["task"]].get("module") for e in fk if dg[e["task"]].get("module")).most_common(2)]})
    f["逐任务"] = tasks
    # 跨回合行为
    T = Counter()
    rej_kinds = Counter()
    spd = []
    for e in V:
        d = dg[e["task"]]
        a = d.get("agent") or {}
        slips = [x for x in d.get("aware") or [] if x.get("noticed") is not None]
        T.update({"决策": a.get("decisions", 0), "执行器拒绝": a.get("rejected", 0), "合爪": len(d.get("closes") or []),
                  "抓空": len(d.get("empty_closes") or []), "误判抓空松手": a.get("misjudged_empty", 0), "滑脱": len(slips),
                  "滑脱后察觉": sum(1 for x in slips if x["noticed"]), "底盘决策": a.get("base_decisions", 0),
                  "谎报完成": a.get("false_complete", 0), "重复同一指令": a.get("repeats", 0),
                  "跌倒回合": 1 if d.get("first_fall_t") is not None else 0})
        for kind, n in a.get("rejected_kinds") or []:
            rej_kinds[str(kind)[:90]] += n
        if a.get("steps_per_decision"):
            spd.append(a["steps_per_decision"])
    beh = dict(T)
    beh["抓空率"] = _pct(T["抓空"], T["合爪"])
    beh["滑脱后察觉率"] = _pct(T["滑脱后察觉"], T["滑脱"])
    beh["执行器拒绝占规划"] = _pct(T["执行器拒绝"], T["执行器拒绝"] + T["决策"])
    if spd:
        beh["每次决策平均推进控制步"] = f"{sum(spd) / len(spd):.1f}"
    beh["执行器拒绝的主要原因（原文前 90 字）"] = [f"{k}（{n} 次）" for k, n in rej_kinds.most_common(4)]
    # 评测包自带运行器跑的批次不经 Agent2Act，这些计数本来就该是 0：不说清楚的话，
    # 模型会把“全 0”写成埋点坏了，当成下一次迭代的首要事项（12-14）
    _pkg = [e for e in V if RA.is_package_runner(e)]
    stacks = sorted({e.get("planner_stack") for e in _pkg if e.get("planner_stack")})
    if V and len(_pkg) == len(V):
        f["被测方"] = "、".join(stacks) + "（不经 Agent2Act、没有大模型规划）"
        beh = {"说明": "这批不经 Agent2Act，没有规划请求和技能调用，下面这些计数本来就是 0，不是埋点坏了", **beh}
    f["跨回合行为（全部回合）"] = beh
    # 违规
    viol = Counter((v.get("type") if isinstance(v, dict) else str(v)) for e in V for v in e.get("violations") or [])
    if viol:
        f["违规事件"] = {RA.VIOL_ZH.get(k, k): n for k, n in viol.most_common()}
    # 隔离 / D2 / D3
    iso = D / "isolation.json"
    if iso.exists():
        ij = json.load(open(iso, encoding="utf-8"))
        rows = []
        for k, rep in (ij.get("tasks") or {}).items():
            for key, v in (rep.get("steps") or {}).items():
                # 带上这一组是谁跑的：同一步可能有被测方、参考解（专家验收）、空动作对照三组，
                # 只给步名的话模型会把对照组的 0/3 当成“隔离初始化异常”（12-14）
                cid, dec = (key.split("|") + ["?"])[:2]
                lab = {"reference": "参考解（包自带）", "hold": "空动作对照组", "scripted": "脚本", "model": "被测方", "?": "被测方"}.get(dec, dec)
                # 原样起点和扰动起点要分开给：只给合计的话，“原样 1/1、扰动 0/2”会被读成整步都不稳（12-14）
                bv = "；".join(f"{kk} {sum(map(bool, vv))}/{len(vv)}" for kk, vv in (v.get("by_variant") or {}).items() if vv)
                rows.append(f"{name(k)} 第“{cid}”步（{lab}）：隔离 {v['success']}/{v['n']}"
                            + (f"（按起点分：{bv}）" if bv else "")
                            + (f"，误差累积 {100 * v['error_accumulation']:+.0f} 点" if v.get("error_accumulation") is not None else ""))
        f["子任务隔离"] = rows[:30]
    else:
        f["子任务隔离"] = "本轮没跑"
    dd = D / "diag_d2d3.json"
    if dd.exists():
        r = json.load(open(dd, encoding="utf-8"))
        al = (r.get("d2") or {}).get("ALL") or {}
        f["D2 真值替换（合计）"] = {g: f"{v['k']}/{v['n']}" + (f"，比对照 {100 * v['uplift']:+.0f} 点" if v.get("uplift") is not None else "")
                               + ("，判为瓶颈" if v.get("bottleneck") else "") for g, v in al.items()}
        sw = (r.get("d3") or {}).get("sweep") or {}
        f["D3 难度扫描"] = {name(k): {"各档": [f"{lv['value']} m：{lv['success']}/{lv['n']}" for lv in v.get("levels") or []],
                                  "边界": v.get("boundary"), "状态": v.get("boundary_status")} for k, v in sw.items() if k != "ALL"}
    else:
        f["D2/D3"] = "本轮没跑"
    # 扰动集 / 难例集（robustness.json）
    rb = D / "robustness.json"
    if rb.exists():
        R = json.load(open(rb, encoding="utf-8"))
        def _p(v):
            p = v.get("pooled") or {}
            return (f"{p.get('k')}/{p.get('n')}，原始同布局 {p.get('base_k')}/{p.get('base_n')}，"
                    + (f"差 {100 * p['diff']:+.0f} 点，" if p.get("diff") is not None else "") + f"{p.get('verdict', '')}")
        f["扰动集"] = {v.get("zh", k): _p(v) for k, v in (R.get("dims") or {}).items() if (v.get("pooled") or {}).get("n")}
        f["难例集"] = {v.get("zh", k): _p(v) for k, v in (R.get("corner") or {}).items() if (v.get("pooled") or {}).get("n")}
    else:
        f["扰动集 / 难例集"] = "本轮没跑"
    # C 轨（只看图答题）：报告里暂不放（report_spec.SHOW_CTRACK），诊断结论也不拿它当素材
    from report_spec import SHOW_CTRACK
    try:
        if not SHOW_CTRACK:
            raise LookupError
        import ctrack_report as _CR
        cs = _CR.summary(_CR.load(D))
        if cs:
            f["C 轨（只看图答题，不动手）"] = {"答对": f"{cs['correct']}/{cs['n']}", "按题型": cs["by_type"]}
            if cs.get("point_out_of_image"):
                f["C 轨（只看图答题，不动手）"]["指点题落在图外"] = f"{cs['point_out_of_image']}/{cs['point_n']}（按 0–1000 换算后答对 {cs['point_rescaled']}）"
    except Exception:
        pass
    # 同组对比
    pj = D / "peers.json"
    if pj.exists():
        try:
            peers = json.load(open(pj, encoding="utf-8"))
            cmp_ = []
            for m in peers.get("members") or []:
                h = Path(m["dir"]) / "headline.json"
                if h.exists():
                    hj = json.load(open(h, encoding="utf-8"))
                    cmp_.append(f"{m['label']}：成功 {hj.get('n_success')}/{hj.get('n_valid')}，平均进度 {100 * (hj.get('progress') or 0):.0f}%")
            if cmp_:
                f["同组对比"] = cmp_
        except Exception:
            pass
    return f


def _creds():
    home = Path.home()
    # 镜像环境（site_py）会把 HOME 换掉：再按账户信息找真实家目录（12-08：语言变体的指令改写在镜像环境里找不到凭据）
    homes = [home]
    try:
        import pwd
        real = Path(pwd.getpwuid(os.getuid()).pw_dir)
        if real != home:
            homes.append(real)
    except Exception:
        pass
    cands = []
    if os.environ.get("DIAG_LLM_KEY_FILE"):
        cands.append(Path(os.environ["DIAG_LLM_KEY_FILE"]))
    for h in homes:
        cands += [h / ".config/vertex/api_key", h / ".config/gemini/api_key"]
    for k in cands:
        if k.is_file() and k.read_text().strip():
            proj = os.environ.get("DIAG_LLM_PROJECT")
            for pf in (k.parent / "token.project", k.parent / "project"):
                if not proj and pf.is_file():
                    proj = pf.read_text().strip()
            if not proj:
                adc = k.parent.parent / "gcloud/application_default_credentials.json"
                if adc.is_file():
                    proj = json.loads(adc.read_text()).get("quota_project_id")
            if proj:
                return k.read_text().strip(), proj
    return None, None


SYSTEM = """你是资深的具身智能评测专家，正在给一份仿真测评报告写“诊断结论”。读者是被测模型 / Agent 的研发团队，他们要据此决定下一次迭代先改什么。

要求：
1. 犀利、直接：点名最致命的问题，不说空话套话，不罗列所有数字，不写“有待提升”“需要进一步优化”这类话。
2. 每条发现都要有因果：现象（引用数据）→ 判断根因在哪个模块 → 下一次迭代具体改什么（提示词 / 技能调用方式 / 输出格式 / 训练数据 / 推理强度 / 执行器接口等，写到能直接动手的程度）。
3. 只能用下面“事实”里出现过的数字，不许计算新的数字、不许估算、不许编造；不确定的就不写数字。
4. 按影响排序：先写决定成败最多的问题。区分“模型能力问题”和“评测 / 执行器本身的问题”（如果数据显示是后者，要直说）。
5. 中文，短句。

只输出 JSON，格式：
{"headline": "一句话总判断，≤45 字",
 "findings": [{"title": "≤22 字", "evidence": "现象和数据，≤90 字", "cause": "根因判断，≤50 字", "next": "下次迭代具体怎么改，≤80 字"}],
 "priorities": ["下次迭代按顺序做的事，每条 ≤40 字"]}
findings 3–5 条，priorities 2–4 条。"""


def _nums(s):
    return set(re.findall(r"\d+(?:\.\d+)?", s))


def check(out, facts_txt):
    errs = []
    if not isinstance(out, dict) or not out.get("headline") or not isinstance(out.get("findings"), list):
        return ["输出不是要求的 JSON 结构"]
    if not (3 <= len(out["findings"]) <= 5):
        errs.append(f"findings 要 3–5 条，现在 {len(out['findings'])} 条")
    lim = {"title": 26, "evidence": 110, "cause": 60, "next": 95}
    allowed = _nums(facts_txt)
    texts = [out["headline"]] + list(out.get("priorities") or [])
    for i, x in enumerate(out["findings"], 1):
        for k, n in lim.items():
            v = str(x.get(k) or "")
            if not v:
                errs.append(f"第 {i} 条缺 {k}")
            elif len(v) > n:
                errs.append(f"第 {i} 条 {k} {len(v)} 字，超过 {n} 字")
            texts.append(v)
    if len(out["headline"]) > 55:
        errs.append(f"headline {len(out['headline'])} 字，超过 45 字")
    bad = sorted({n for t in texts for n in _nums(t)} - allowed, key=lambda s: (len(s), s))
    if bad:
        errs.append("这些数字在事实里没有，删掉或换成事实里的数字：" + "、".join(bad[:12]))
    return errs


def call(prompt, key, proj, timeout=420):
    url = f"https://aiplatform.googleapis.com/v1/projects/{proj}/locations/global/publishers/google/models/{MODEL}:generateContent"
    body = {"contents": [{"role": "user", "parts": [{"text": prompt}]}],
            "systemInstruction": {"parts": [{"text": SYSTEM}]},
            "generationConfig": {"responseMimeType": "application/json", "temperature": 0.4, "maxOutputTokens": 16384,
                                 "thinkingConfig": {"thinkingLevel": "high"}}}
    rq = urllib.request.Request(url, data=json.dumps(body).encode(), method="POST",
                                headers={"content-type": "application/json", "x-goog-api-key": key})
    r = json.loads(urllib.request.urlopen(rq, timeout=timeout).read())
    parts = ((r.get("candidates") or [{}])[0].get("content") or {}).get("parts") or []
    txt = "".join(p.get("text", "") for p in parts if not p.get("thought"))
    txt = re.sub(r"^```(?:json)?\s*|\s*```$", "", txt.strip())
    return json.loads(txt)


def main():
    D = Path(sys.argv[1])
    out_f = D / "diag_conclusion.json"
    if os.environ.get("DIAG_LLM", "1") == "0":
        print("[diag_llm] DIAG_LLM=0，跳过"); return
    facts = build_facts(D)
    facts_txt = json.dumps(facts, ensure_ascii=False, indent=1)
    h = hashlib.sha256((PROMPT_VER + MODEL + facts_txt).encode()).hexdigest()[:16]
    if out_f.exists():
        try:
            old = json.load(open(out_f, encoding="utf-8"))
            if old.get("facts_sha") == h and old.get("ok"):
                print(f"[diag_llm] 数据没变，沿用 {out_f.name}"); return
        except Exception:
            pass
    key, proj = _creds()
    res = {"facts_sha": h, "model": MODEL_ZH.get(MODEL, MODEL), "ok": False, "written_at": time.strftime("%Y-%m-%d %H:%M")}
    if not key:
        res["why"] = "这台机器上找不到 Vertex 凭据"
    else:
        prompt = "事实（本轮诊断数据，只能用这里的数字）：\n" + facts_txt
        msgs = prompt
        for attempt in range(3):
            try:
                out = call(msgs, key, proj)
            except urllib.error.HTTPError as e:
                res["why"] = f"调用失败 HTTP {e.code}"; break
            except Exception as e:
                res["why"] = f"调用失败：{type(e).__name__}"; continue
            errs = check(out, facts_txt)
            if not errs:
                res.update(ok=True, result=out, attempts=attempt + 1); res.pop("why", None); break
            res["why"] = "；".join(errs)[:300]
            msgs = prompt + "\n\n你上一版的问题（改掉再输出完整 JSON）：\n- " + "\n- ".join(errs) + "\n\n上一版：\n" + json.dumps(out, ensure_ascii=False)
    out_f.write_text(json.dumps(res, ensure_ascii=False, indent=1), encoding="utf-8")
    print(f"[diag_llm] {'写好' if res['ok'] else '没写成：' + res.get('why', '')} → {out_f}")


if __name__ == "__main__":
    main()
