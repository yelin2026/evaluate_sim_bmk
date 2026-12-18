"""逐个 Task 的卡片页（12-15，老板反馈：五层报告看不出每个 Task 要做什么、成功的录像怎么成功的、录像后面要跟指标）。

每个 Task 一张卡：
  1. 任务定义：编号、名称、给模型的原话指令、怎样算成功（判定卡检查点按顺序）、常见失败判定、违规项、时限
  2. 示范：创建 Task 时验收用的参考解录像（bmk_report.json 的 layouts[].src），没有就说明
  3. 本次被测方：一个成功回合 + 一个没成功的回合的全长录像；录像下面是时间轴（检查点达成时刻 + 模型每次下发的指令，
     点一下跳到那一刻）和指标表（结果、用时 / 时限 / 参考解用时、进度、各检查点时刻、违规、规划次数、推理耗时）
  4. 这个 Task 本轮的汇总：成功 k/n（按布局）、平均进度、各检查点达成率

两步：
  python3 bmk_cards.py <数据目录> [--ffmpeg "<命令>"] [--width 0（原画，默认）] [--crf 28]
      挑代表回合、转码录像到 clips/card_*.mp4 和 clips/ref_*.mp4、写 clips/cards.json（要能读到回合目录和 Task 创建报告）
  gen_report.py 调 render(...) 出 bmks.html（只读 cards.json + episodes.jsonl，不碰视频）
"""
from __future__ import annotations

import argparse
import html
import json
import re
import shlex
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from report_auto import (VIOL_ZH, END_ZH, end_class, fail_label, progress, first_failed, cp_name)  # noqa: E402

E = html.escape


# ---------------------------------------------------------------- 数据准备
def _bmk_index(meta):
    """genie_task（= 回合的 task）→ (Task 条目, 布局条目, 创建报告目录)。"""
    rd = meta.get("bmk_create_report_dir")
    if not rd or not (Path(rd) / "bmk_report.json").exists():
        return {}, None
    rd = Path(rd)
    idx = {}
    for b in json.load(open(rd / "bmk_report.json")):
        for lay in b.get("layouts") or []:
            if lay.get("genie_task"):
                idx[lay["genie_task"]] = (b, lay)
    return idx, rd


def _video_map(clips, e):
    """仿真时间 → 全长录像里的秒数。录像只录了最后一段（额度续跑）时，前一段的时刻映射不到，返回 None。"""
    js = clips / f"{e['task']}_full.json"
    if not js.exists():
        return None, None
    d = json.load(open(js))
    fps = d.get("fps", 30)
    segs = e.get("segments") or []
    off = (segs[-1].get("restore_at_s") if segs else None) or 0.0
    fr = [(r["t"], r["i"]) for r in d.get("frames") or [] if r.get("t") is not None]
    if not fr:
        return None, None

    def f(t_sim):
        if t_sim is None or t_sim < off:
            return None
        th = t_sim - off
        for t, i in fr:
            if t >= th - 1e-6:
                return round(i / fps, 2)
        return round(fr[-1][1] / fps, 2)
    dur = (d.get("n_frames", fr[-1][1] + 1) + d.get("hold_frames", 0)) / fps
    return f, round(dur, 2)


def _decisions(e):
    """模型每次下发的指令（agent2act.action-events.jsonl 的 runtime-event issued），时刻按控制步换算。"""
    hd = e.get("hook_dir")
    if not hd:
        return []
    ep = Path(hd).parents[1]
    f = ep / "agent2act.action-events.jsonl"
    if not f.exists():
        return []
    hz = e.get("control_hz") or 30.0
    out, cum = [], 0
    for line in open(f, encoding="utf-8", errors="ignore"):
        try:
            d = json.loads(line)
        except Exception:
            continue
        x = d.get("data") or {}
        if d.get("kind") == "runtime-event" and x.get("status") == "issued":
            steps = int(x.get("issued_steps") or 0)
            out.append({"t": round((cum + 1) / hz, 1), "instruction": (x.get("instruction") or "").strip()[:240],
                        "reason": (x.get("reason") or "").strip()[:500]})
            cum += steps
    return out


def _transcode(ffmpeg, src, dst, width, crf):
    """width <= 0（默认，12-15 用户：展示录像一律原画、不压缩）：原文件硬链过去（不同盘就拷），不重新编码。"""
    if width <= 0:
        import os
        import shutil
        if dst.exists() and dst.stat().st_size == src.stat().st_size:
            return None
        dst.unlink(missing_ok=True)
        try:
            os.link(Path(src).resolve(), dst)
        except OSError:
            shutil.copyfile(src, dst)
        return None
    if dst.exists() and dst.stat().st_mtime >= src.stat().st_mtime:
        return None
    cmd = shlex.split(ffmpeg) + ["-loglevel", "error", "-y", "-i", str(src), "-an", "-vf", f"scale={width}:-2",
                                 "-c:v", "libx264", "-preset", "veryfast", "-crf", str(crf), "-pix_fmt", "yuv420p",
                                 "-movflags", "+faststart", str(dst)]
    try:
        r = subprocess.run(cmd, capture_output=True, text=True)
    except FileNotFoundError:          # 这台机器没有 ffmpeg：原样拷过去（全长录像 1920 宽，大一些，但能放）
        import shutil
        shutil.copyfile(src, dst)
        return None
    return None if r.returncode == 0 else (r.stderr.strip()[-300:] or f"ffmpeg 退出码 {r.returncode}")


def _pick(es, clips):
    """代表回合：成功里用时最短的；没成功的里进度最远的（同进度先挑“失败”，再挑“未完成”）。只挑有全长录像的。"""
    has = [e for e in es if (clips / f"{e['task']}_full.mp4").exists()]
    succ = sorted([e for e in has if e.get("success")], key=lambda e: (e.get("sim_s") or 1e9, e["layout"]))
    bad = sorted([e for e in has if not e.get("success")],
                 key=lambda e: (-progress(e), end_class(e) != "failed", e.get("sim_s") or 0, e["layout"]))
    return (succ[0] if succ else None), (bad[0] if bad else None), len(has)


def prepare(D, ffmpeg="ffmpeg", width=0, crf=28):
    D = Path(D)
    clips = D / "clips"
    clips.mkdir(exist_ok=True)
    meta = json.load(open(D / "meta.json")) if (D / "meta.json").exists() else {}
    EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
    valid = [e for e in EP if e.get("valid", True)]
    bidx, rd = _bmk_index(meta)
    by = defaultdict(list)
    for e in valid:
        by[e["spec"]].append(e)
    out = {"width": width, "crf": crf, "bmk_report_dir": str(rd) if rd else None, "specs": {}}
    # 每个有全长录像的回合放一份到卡片用的文件名（默认原画硬链，不压缩；页面里点播放才加载）
    from concurrent.futures import ThreadPoolExecutor
    todo = [e for e in valid if (clips / f"{e['task']}_full.mp4").exists()]
    with ThreadPoolExecutor(max(1, min(8, len(todo)))) as pool:
        errs = dict(zip([e["task"] for e in todo], pool.map(
            lambda e: _transcode(ffmpeg, clips / f"{e['task']}_full.mp4", clips / f"card_{e['task']}.mp4", width, crf), todo)))
    print(f"[bmk_cards] 转码 {len(todo)} 个回合录像，失败 {sum(1 for v in errs.values() if v)} 个", flush=True)
    for spec, es in sorted(by.items()):
        es.sort(key=lambda e: e["layout"])
        s, f, n_vid = _pick(es, clips)
        b = next((bidx[e["task"]][0] for e in es if e["task"] in bidx), None)
        rec = {"n_video": n_vid, "eps": [], "ref": None, "ref_note": None,
               "all": {e["task"]: (f"card_{e['task']}.mp4" if e["task"] in errs and not errs[e["task"]] else None) for e in es},
               "bmk": ({k: b.get(k) for k in ("code", "cat", "name", "task_id", "project", "instr_zh", "instr_en", "caps",
                                             "t_max", "t_hold", "fails", "violations", "ref", "ref_all")} if b else None)}
        # 示范：每个有参考解录像的布局都放（12-17 用户：参考解、被测模型都要有录像），代表回合的布局排前面
        if b:
            lays = {l["layout"]: l for l in b.get("layouts") or []}
            rec["ref_s"] = {L: l.get("ref_s") for L, l in lays.items() if l.get("ref_ok") and l.get("ref_s")}
            want = [x["layout"] for x in (s, f) if x] + sorted(lays)
            rec["refs"], missing = [], []
            for L in dict.fromkeys(want):
                lay = lays.get(L)
                if not (lay and lay.get("ref_ok") and lay.get("src")):
                    continue
                src = rd / lay["src"]
                dst = clips / f"ref_{b.get('project', spec)}__{b.get('task_id', spec)}_{L}.mp4"
                err = _transcode(ffmpeg, src, dst, width, crf) if src.exists() else f"文件不在：{src}"
                if err:
                    missing.append(f"{L}：{err}")
                else:
                    rec["refs"].append({"file": dst.name, "layout": L, "ref_s": lay.get("ref_s"), "note": lay.get("ref_note")})
            rec["ref"] = rec["refs"][0] if rec["refs"] else None
            if missing:
                rec["ref_note"] = "创建报告里登记了参考解录像，但没放进来（" + "；".join(missing) + "）"
            elif not rec["refs"]:
                rec["ref_note"] = b.get("ref_note") or "创建报告里这个 Task 没有验收通过的参考解录像"
            elif b.get("ref_note"):
                rec["ref_note"] = b["ref_note"]
        else:
            rec["ref_note"] = "本报告没有放参考解录像"
        for role, e in (("success", s), ("fail", f)):
            if not e:
                continue
            vm, dur = _video_map(clips, e)
            dst = clips / f"card_{e['task']}.mp4"
            err = errs.get(e["task"])
            marks = []
            for cid, t in (e.get("subtasks") or {}).items():
                if t is not None:
                    marks.append({"kind": "cp", "t_sim": t, "t_video": vm(t) if vm else None, "label": cp_name(e, cid)})
            for d in _decisions(e):
                marks.append({"kind": "dec", "t_sim": d["t"], "t_video": vm(d["t"]) if vm else None,
                              "label": d["instruction"], "reason": d["reason"]})
            marks.sort(key=lambda m: (m["t_sim"], m["kind"] != "dec"))
            rec["eps"].append({"role": role, "task": e["task"], "layout": e["layout"], "file": None if err else dst.name,
                               "video_note": err and f"录像转码失败：{err}", "duration": dur, "marks": marks})
        out["specs"][spec] = rec
        print(f"[bmk_cards] {spec}: 成功 {'有' if s else '无'} · 没成功 {'有' if f else '无'} · 示范 {'有' if rec['ref'] else '无'}", flush=True)
    # 逐回合的“经过”（人看过录像和记录后写的一句话）：数据目录里放 notes.json {回合目录名: 文字}，显示在录像下面
    if (D / "notes.json").exists():
        notes = json.load(open(D / "notes.json", encoding="utf-8"))
        for spec, es in by.items():
            out["specs"][spec]["notes"] = {e["task"]: notes[e["task"]] for e in es if notes.get(e["task"])}
    json.dump(out, open(clips / "cards.json", "w"), ensure_ascii=False, indent=1)
    return out


# ---------------------------------------------------------------- 页面
CSS = """
.bk{border:1px solid var(--line);border-radius:10px;padding:14px 16px;margin:18px 0;background:var(--surface)}
.bk h3{margin:0 0 6px;font-size:19px;display:flex;align-items:baseline;gap:8px;flex-wrap:wrap}.bk .code{font-family:var(--f-mono,monospace);color:var(--muted);font-size:13px}
.bk .score{font-size:13.5px;font-weight:500;padding:1px 9px;border-radius:999px;border:1px solid}.bk .score.ok{color:var(--ok)}.bk .score.no{color:var(--bad)}
.bk .def{display:grid;grid-template-columns:7.5em 1fr;gap:4px 12px;font-size:14px;margin:6px 0 12px}.bk .def dt{color:var(--muted)}.bk .def dd{margin:0}
.bk .def ol{margin:0;padding-left:1.3em}.bk .def .en{color:var(--muted);font-size:13px}.bk .def small{color:var(--muted);margin-left:6px}
.bk h4.sec{margin:16px 0 8px;font-size:15.5px;padding-left:8px;border-left:4px solid var(--muted)}.bk h4.sec.ref{border-left-color:var(--accent)}.bk h4.sec small{font-weight:400;color:var(--muted);font-size:13px;margin-left:8px}.bk .refbox{max-width:480px}
.bk .clips{display:grid;gap:12px;grid-template-columns:repeat(auto-fill,minmax(440px,1fr))}
.bk figure{margin:0;border:1px solid var(--line);border-radius:8px;padding:8px;background:var(--bg)}.bk figure.ref{border-color:var(--accent)}
.bk video{width:100%;border-radius:6px;background:#000;display:block;aspect-ratio:auto 8/3}
.bk figcaption{font-size:13px;margin-top:6px;display:grid;gap:3px}.bk figcaption .pg{color:var(--muted);margin-left:4px}
.bk figcaption .r2{line-height:1.6}.bk figcaption .y{color:var(--ok)}.bk figcaption .n{color:var(--bad);font-weight:600}.bk figcaption .g{color:var(--muted)}
.bk figcaption .r3{color:var(--bad)}.bk figcaption .r3 .why{color:var(--accent);font-weight:600;white-space:nowrap;margin-left:10px;text-underline-offset:3px}.bk figcaption .r4{color:var(--muted)}
.bk .none{color:var(--muted);font-size:13.5px;padding:24px 8px;text-align:center}
.bg-h{margin:28px 0 0;font-size:21px;border-bottom:2px solid var(--line);padding-bottom:4px}.bg-h span{font-size:14px;color:var(--muted);font-weight:500;margin-left:8px}
.bk,.bgrp,.bk figure{scroll-margin-top:76px}.bk figure.hit{outline:3px solid var(--accent);outline-offset:1px}
.bk-groups{display:grid;gap:12px;grid-template-columns:repeat(auto-fill,minmax(260px,1fr));margin-top:8px}
.bk-groups .bg{display:block;border:1px solid var(--line);border-radius:10px;padding:12px 14px;text-decoration:none;color:var(--fg);background:var(--surface)}
.bk-groups .bg:hover{border-color:var(--accent)}.bk-groups .bg.on{border:2px solid var(--accent);background:color-mix(in srgb,var(--accent) 8%,var(--surface))}.bg-tip{color:var(--muted);font-size:14px;margin:14px 0}.bk-groups b{font-size:17px}.bk-groups .sc{float:right;color:var(--muted);font-size:13.5px}
.bk-groups ul{margin:8px 0 0;padding:0;list-style:none;font-size:13.5px;display:grid;gap:3px}.bk-groups i{font-style:normal;color:var(--muted);float:right}
"""

def group_nav(prefix, items):
    """折叠组上方的目录 + 全部展开：items = [(组名, 小字)]，对应的组是 <details class='dgrp' id='{prefix}-i'>。"""
    return ("<div class='gjump'>" + "".join(f"<a href='#{prefix}-{i}'>{E(a)} <small>{E(b)}</small></a>" for i, (a, b) in enumerate(items, 1))
            + "<button type='button' class='gall'>全部展开</button></div>")


# 目录 / 带锚点的地址：先展开那一组再滚过去；再点一次目录也有效
FOLD_JS = """<script>(()=>{const ds=[...document.querySelectorAll('details.dgrp[id^="@-"]')],nav=document.querySelector('.gjump a[href^="#@-"]').parentNode,b=nav.querySelector('.gall');
const go=h=>{const d=h.startsWith('#@-')&&document.getElementById(h.slice(1));if(d){d.open=true;d.scrollIntoView();}};
nav.querySelectorAll('a').forEach(a=>a.addEventListener('click',e=>{e.preventDefault();go(a.getAttribute('href'));}));
const lab=()=>{b.textContent=ds.every(d=>d.open)?'全部收起':'全部展开';};ds.forEach(d=>d.addEventListener('toggle',lab));
b.addEventListener('click',()=>{const o=!ds.every(d=>d.open);ds.forEach(d=>d.open=o);});go(location.hash);})();</script>"""


def fold_js(prefix):
    return FOLD_JS.replace("@", prefix)


# 不分组时：地址里带 #ep-… 的那段录像标出来
HIT_JS = """<script>(()=>{const show=()=>{const h=location.hash.slice(1),el=h&&document.getElementById(h);
document.querySelectorAll('.bk .hit').forEach(x=>x.classList.remove('hit'));if(el&&el.tagName==='FIGURE')el.classList.add('hit');};
addEventListener('hashchange',show);show();})();</script>"""


GROUP_JS = """<script>(()=>{const gs=[...document.querySelectorAll('.bgrp')],cards=[...document.querySelectorAll('.bk-groups .bg')];
const tip=document.querySelector('.bg-tip');
function show(){let h=location.hash.slice(1),g=null;
const el=h&&document.getElementById(h);g=el&&el.closest('.bgrp')?el.closest('.bgrp').dataset.g:null;
document.querySelectorAll('.bk .hit').forEach(x=>x.classList.remove('hit'));if(el&&el.tagName==='FIGURE')el.classList.add('hit');
gs.forEach(x=>{x.hidden=x.dataset.g!==g;if(x.hidden)x.querySelectorAll('video').forEach(v=>v.pause());});
cards.forEach(c=>c.classList.toggle('on',c.dataset.g===g));if(tip)tip.hidden=!!g;
if(g)el.scrollIntoView();}
addEventListener('hashchange',show);show();})();</script>"""


def _pct(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def _s(x):
    return "—" if x is None else f"{x:.1f} s"


# 任务组 → 子页面文件名（排行榜的链接也用这里）
CAT_FILE = {"铰链 / 按键": "art", "人机交互": "hri", "力控 / 旋拧": "frc", "导航": "nav", "抓取": "grs", "放置": "plc",
            "柔性物体": "dfm", "液体": "liq", "精细操作": "fine"}


def cat_file(cat):
    """任务组所在页面。12-15 用户：先不拆子页面，全部在 bmks.html（拆分时改回 bmks-<组>.html）。"""
    return "bmks.html"


def spec_href(spec, cat=None):
    """某个 Task 的录像卡片地址。各页里出现 Task 名字都链到这里（12-16 用户）。"""
    return f"{cat_file(cat)}#bk-{spec}"


def ep_href(e, cat=None):
    """某个回合的录像地址（卡片里这个布局的那一段）。"""
    return f"{cat_file(cat)}#ep-{e['task']}"


def autolink(html, eps, task_zh, code=None):
    """页面里凡是出现 Task 名（后面跟布局号的也算）都链到录像页（12-16 用户：各页的 Task 名都要能点）。已经在链接 / 图 / 脚本里的不动。"""
    code = code or {}
    names, ep_of = {}, {}
    for e in eps:
        k = e["spec"]
        ep_of.setdefault((k, e["layout"]), e)
        zh = task_zh.get(k) or ""
        if len(zh) >= 4 and zh != k:
            names[E(zh)] = k
        if code.get(k):
            names.setdefault(E(code[k]), k)
    if not names:
        return html
    # 编号后面再跟数字的不算（ART-1 不该认进 ART-12）
    pat = re.compile("(" + "|".join(re.escape(n) + (r"(?!\d)" if n[-1].isdigit() else "") for n in sorted(names, key=len, reverse=True)) + r")( L\d+\b)?")

    def one(m):
        k, lay = names[m.group(1)], (m.group(2) or "").strip()
        o = f"<a class='bl' href='{E(spec_href(k))}' title='看这个 Task 的任务说明和录像'>{m.group(1)}</a>"
        if lay:
            e = ep_of.get((k, lay))
            o += " " + (f"<a class='bl' href='{E(ep_href(e))}' title='看这个回合的录像'>{lay}</a>" if e else lay)
        return o
    skip, out = 0, []
    for tok in re.split(r"(<[^>]*>)", html):
        if tok.startswith("<"):
            t = re.match(r"</?([a-zA-Z0-9]+)", tok)
            if t and t.group(1).lower() in ("a", "svg", "style", "script", "title", "h1", "code") and not tok.endswith("/>"):
                skip += -1 if tok.startswith("</") else 1
            out.append(tok)
        else:
            out.append(tok if skip else pat.sub(one, tok))
    return "".join(out)


def ordered_groups(specs, task_cat, code=None, split=True):
    """[(任务组, [spec…])]：录像页、逐回合溯因、判定记录用同一个顺序（按 Task 编号）。split=False（任务少，不分类）→ 一组，组名空。"""
    code = code or {}
    if not split:
        return [("", sorted(specs, key=lambda k: (code.get(k) or k, k)))] if specs else []
    g = defaultdict(list)
    for k in specs:
        g[task_cat.get(k, "其他")].append(k)
    key = lambda k: (code.get(k) or k, k)   # noqa: E731
    return [(c, sorted(g[c], key=key)) for c in sorted(g, key=lambda c: min(key(k) for k in g[c]))]


# 没成功的回合：“卡在”后面链到诊断页 7.4 这个回合的溯因卡（12-18 用户）。7.4 在哪一页、有没有这张卡要等诊断页排好才知道，
# 先写占位 @DIAG@，gen_report.resolve_why 换成真实页面；没有卡的回合整个链接去掉
def why_link(x):
    return f"<a class='why' href='@DIAG@#dg-{E(x['task'])}'>为什么没做成 →</a>"


def _caption(x, ok_pill, ref_s, nth=None, note=None):
    """回合录像下面的文字：结果、进度（每个检查点达成时刻）、卡在哪、用时（12-15：沿用原“出错视频”页的视频 + 文字格式）。"""
    sub = x.get("subtasks") or {}
    g = sum(v is not None for v in sub.values())
    steps, miss = [], False
    for c, t in sub.items():
        if t is not None:
            steps.append(f"<span class='y'>✓ {E(cp_name(x, c))} {t:.1f} s</span>")
        elif not miss:
            steps.append(f"<span class='n'>✗ {E(cp_name(x, c))}</span>"); miss = True
        else:
            steps.append(f"<span class='g'>{E(cp_name(x, c))}</span>")
    o = [f"<div class='r1'><b>布局 {E(x['layout'])}{f' · 第 {nth} 回合' if nth else ''}</b> {ok_pill(x)} <span class='pg'>进度 {g}/{len(sub)}</span></div>",
         "<div class='r2'>" + " → ".join(steps) + "</div>"]
    if not x["success"]:
        ff = first_failed(x)
        o.append(f"<div class='r3'>卡在：{E(cp_name(x, ff) if ff else '—')}（{E(fail_label(x))}）{why_link(x)}</div>")
    if note:
        o.append(f"<div class='r5'>经过：{E(note)}</div>")
    viol = [VIOL_ZH.get(v.get("type") if isinstance(v, dict) else str(v), str(v)) for v in x.get("violations") or []]
    o.append(f"<div class='r4'>仿真用时 {_s(x.get('sim_s'))}（时限 {_s(x.get('t_max_s'))}"
             + (f"，同布局参考解 {_s(ref_s)}" if ref_s else "") + "）" + (f" · 违规：{E('、'.join(viol))}" if viol else "") + "</div>")
    return "".join(o)


def _card(k, es, rec, task_zh, ok_pill):
    from leaderboard import strip_code
    b = rec.get("bmk") or {}
    e0 = es[0]
    ok = sum(x["success"] for x in es)
    cps = list((e0.get("subtasks") or {}).keys())
    o = [f"<section class='bk' id='bk-{E(k)}'><h3><span class='code'>{E(b.get('code') or '')}</span>{E(strip_code(task_zh.get(k, k), b.get('code')))}"
         f"<span class='score {'ok' if ok else 'no'}'>成功 {ok}/{len(es)}</span></h3>"]
    instr = e0.get("instruction") or b.get("instr_en") or ""
    zh = b.get("instr_zh")
    zh = zh[0] if isinstance(zh, list) and zh else (zh or "")
    tmax = e0.get("t_max_s") or b.get("t_max")
    hold = b.get("t_hold")
    o.append("<dl class='def'>")
    o.append(f"<dt>给模型的指令</dt><dd>“{E(instr)}”" + (f"<div class='en'>中文：{E(zh)}</div>" if zh else "") + "</dd>")
    o.append("<dt>怎样算成功</dt><dd>按顺序做到下面每一步（最后一步达成" + (f"并保持 {hold:g} s" if hold else "")
             + "即成功" + (f"；仿真时限 {tmax:g} s" if tmax else "") + "）：<ol>"
             + "".join(f"<li>{E(cp_name(e0, c))} <small>{sum(1 for x in es if (x.get('subtasks') or {}).get(c) is not None)}/{len(es)} 个回合做到</small></li>" for c in cps)
             + "</ol></dd></dl>")
    refs = rec.get("ref_s") or {}
    allv = rec.get("all") or {}
    # 参考解示范单独一块，和被测模型的回合录像分开（12-15 用户：放一行里容易混）
    refv = sorted(rec.get("refs") or ([rec["ref"]] if rec.get("ref") else []), key=lambda r: r["layout"])
    o.append("<h4 class='sec ref'>参考解示范 <small>创建 Task 时验收用的参考动作，证明任务做得成；不是被测模型</small></h4>")
    if refv:
        o.append("<div class='clips'>" + "".join(
            f"<figure class='ref'><video src='clips/{E(r['file'])}' controls muted playsinline preload='metadata'></video>"
            f"<figcaption><div class='r1'><b>布局 {E(r['layout'])}</b></div><div class='r4'>用时 {_s(r.get('ref_s'))}</div></figcaption></figure>" for r in refv) + "</div>")
    if not refv or rec.get("ref_note"):
        o.append(f"<div class='none'>{E(rec.get('ref_note') or '没有参考解录像')}</div>")
    o.append(f"<h4 class='sec'>被测模型的回合录像 <small>{len(es)} 个回合，成功 {ok} 个</small></h4><div class='clips'>")
    lays = defaultdict(list)            # 同一布局跑了几个回合：标第几回合（按回合目录名的顺序）
    for x in sorted(es, key=lambda x: x["task"]):
        lays[x["layout"]].append(x["task"])
    notes = rec.get("notes") or {}
    for x in sorted(es, key=lambda x: (not x["success"], -progress(x), x["layout"], x["task"])):
        same = lays[x["layout"]]
        fv = allv.get(x["task"])
        vid = (f"<video src='clips/{E(fv)}' controls muted playsinline preload='metadata'></video>" if fv
               else "<div class='none'>这个回合没有录像</div>")
        o.append(f"<figure id='ep-{E(x['task'])}'>{vid}<figcaption>{_caption(x, ok_pill, refs.get(x['layout']), same.index(x['task']) + 1 if len(same) > 1 else None, notes.get(x['task']))}</figcaption></figure>")
    o.append("</div></section>")
    return "".join(o)


def render(D, valid, task_zh, task_cat, ok_pill, split=True):
    """任务与录像（12-15 按任务组拆子页面，一页太长加载不动）。
    返回 (bmks.html 正文 = 任务组目录, [(文件, 任务组, 正文)])。ok_pill(e) → 结束类别标签 HTML（gen_report.pill）。"""
    from leaderboard import strip_code
    D = Path(D)
    f = D / "clips" / "cards.json"
    C = json.load(open(f)) if f.exists() else {"specs": {}}
    by = defaultdict(list)
    for e in valid:
        by[e["spec"]].append(e)
    code = lambda k: ((C["specs"].get(k) or {}).get("bmk") or {}).get("code") or ""   # noqa: E731
    groups = defaultdict(list)
    for k in by:
        groups[task_cat.get(k, "其他")].append(k)
    order = sorted(groups, key=lambda c: min(code(k) or k for k in groups[c]))
    idx = [f"<style>{CSS}</style>"]
    if not C["specs"]:
        idx.append("<div class='na-box'>这批还没生成卡片素材（clips/cards.json）：出报告时先跑 bmk_cards.py（make_reports.sh 会跑）。</div>")
    if not split:       # 任务少：不分组、不用点开，所有 BMK 直接排下来
        return ("".join(idx) + "".join(_card(k, by[k], C["specs"].get(k) or {}, task_zh, ok_pill) for k in sorted(by, key=lambda k: (code(k), k)))
                + HIT_JS), []
    idx.append("<div class='bk-groups'>")
    pages = []
    for gi, c in enumerate(order):
        gid = f"g{gi + 1}"
        ks = sorted(groups[c], key=lambda k: (code(k), k))
        n = sum(len(by[k]) for k in ks); okn = sum(x["success"] for k in ks for x in by[k])
        fn = cat_file(c)
        idx.append(f"<a class='bg' data-g='{gid}' href='#{gid}'><b>{E(c)}</b><span class='sc'>成功 {okn}/{n}</span><ul>"
                   + "".join(f"<li>{E(code(k))} {E(strip_code(task_zh.get(k, k), code(k)))} <i>{sum(x['success'] for x in by[k])}/{len(by[k])}</i></li>" for k in ks)
                   + "</ul></a>")
        body = [f"<div class='bgrp' id='{gid}' data-g='{gid}' hidden><h3 class='bg-h'>{E(c)} <span>成功 {okn}/{n}</span></h3>"]
        for k in ks:
            body.append(_card(k, by[k], C["specs"].get(k) or {}, task_zh, ok_pill))
        pages.append((fn, c, "".join(body)))
    idx.append("</div>")
    if all(fn == "bmks.html" for fn, _, _ in pages):      # 不拆子页面：目录 + 各组卡片都在本页
        # 一整页，但只显示选中的一组（12-15 用户：点“铰链 / 按键”下面应只有这组）；地址 #g1 / #bk-<BMK> 决定显示哪组
        return ("".join(idx) + "<p class='bg-tip'>点上面一组，下面只显示这一组的 Task 和录像。</p>"
                + "".join(b + "</div>" for _, _, b in pages) + GROUP_JS), []
    return "".join(idx), pages


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("data")
    ap.add_argument("--ffmpeg", default="ffmpeg", help="ffmpeg 命令（可带包装，如 'geniesim-host-env.sh ffmpeg'）")
    ap.add_argument("--width", type=int, default=0, help="0 = 原画（默认，不转码）；>0 = 缩到这个宽度重新编码（只在要小文件时用）")
    ap.add_argument("--crf", type=int, default=28)
    a = ap.parse_args()
    prepare(a.data, a.ffmpeg, a.width, a.crf)


if __name__ == "__main__":
    main()
