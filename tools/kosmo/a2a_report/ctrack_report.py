"""五层报告的 C 轨子页面（数据：<数据目录>/ctrack.json，tools/kosmo/ctrack_summary.py 写）。

C 轨 = 只看一张头部相机图回答一个问题（不动手）。题目从本批 A 轨回合的录像里同一时刻出，标准答案取同一时刻的仿真状态。
用途：把 A 轨的失败分成“看不懂”（C 轨也答错）和“看懂了但做不成”（C 轨答对、A 轨失败），见评测体系“三轨怎么填进五层”。
"""
from __future__ import annotations

import html
import json
from collections import defaultdict
from pathlib import Path

E = html.escape
# 题型：中文名、考什么、对应 A 轨哪类问题
TYPE_ZH = {
    "point_object": ("指出物体位置", "在图上点出目标物体", "找目标、看清位置（感知 / 抓取位姿）"),
    "holding_object": ("手里拿着没有", "判断夹爪里有没有这个物体", "察觉抓空、滑脱（执行监控）"),
    "object_lifted": ("物体抬起来了吗", "判断物体是否离开支撑面", "判断抓取是否成功"),
    "object_upright": ("物体立着吗", "判断物体是否倒了", "放置后是否碰倒"),
    "checkpoint_state": ("这一步做到了吗", "按判定卡的检查点，判断此刻是否已达成", "判断任务进度（谎报完成）"),
    "joint_bin": ("门 / 抽屉开了多少", "关节角度分档", "开门、拉抽屉开够没有"),
    "nav_distance_bin": ("离目标多远", "机器人到目标的距离分档", "导航停在哪"),
    "point_handle": ("指出把手", "在图上点出把手", "开门找把手"),
    "point_grasp": ("指出抓取点", "在图上点出抓取位置", "抓取位姿"),
    "open_direction": ("门往哪边开", "判断开门方向", "开门方向"),
    "door_angle_bin": ("门开了多少", "门角分档", "开门开够没有"),
    "door_open_60": ("门开到 60° 了吗", "判断门角是否达标", "开门开够没有"),
    "object_on_target": ("物体放到目标上了吗", "判断放置是否到位", "放置"),
}


def _pct(x):
    return "—" if x is None else f"{100 * x:.0f}%"


def _bar(v, lo=None, hi=None, color="var(--l-cap)"):
    v = v or 0
    ci = "" if lo is None else f'<span class="ci" style="left:{100 * lo:.1f}%;width:{100 * (hi - lo):.1f}%"></span>'
    return f'<span class="tr"><span class="fl" style="width:{100 * v:.1f}%;--c:{color}"></span>{ci}</span>'


def load(D):
    f = Path(D) / "ctrack.json"
    return json.loads(f.read_text(encoding="utf-8")) if f.exists() else None


def summary(C):
    """给其他页面（一屏摘要、诊断结论的事实）用的几个数。"""
    if not C or not (C.get("all") or {}).get("n"):
        return None
    a = C["all"]
    bt = C.get("by_type") or {}
    po = bt.get("point_object") or {}
    return {"n": a["n"], "correct": a["correct"], "accuracy": a["accuracy"],
            "by_type": {TYPE_ZH.get(t, (t,))[0]: f"{v['correct']}/{v['n']}（{_pct(v['accuracy'])}）" for t, v in bt.items()},
            "point_out_of_image": po.get("pixel_out_of_image"), "point_n": po.get("n"), "point_rescaled": po.get("correct_rescaled")}


def render(D, task_zh, task_cat, valid, split=True):
    C = load(D)
    o = ["<p>C 轨 = <b>只看图答题、不动手</b>：每题一张头部相机图（取自本批 A 轨回合的录像），问一个问题，标准答案取同一时刻的仿真状态。"
         "它把 A 轨的失败分成两类：C 轨也答错 = <b>看都看不懂</b>（感知是瓶颈）；C 轨答对、A 轨还是失败 = <b>看懂了但做不成</b>（问题在规划、执行或控制）。</p>"]
    if not C:
        from followup_status import why_missing
        # 先看这批有没有头部录像：C 轨的题是从录像帧上出的，一帧都没有时根本出不了题，
        # 再去猜“跟进有没有起”就是误导（12-14：评测包自带运行器不渲染画面，报告却写“可用 diag_followup.sh 补跑”）
        n_vid = sum(1 for e in valid if e.get("has_video"))
        if valid and not n_vid:
            o.append("<div class='na-box'>本轮没有 C 轨结果：<b>这批 %d 个回合一个都没有头部录像</b>"
                     "（回合目录里没有 video/*/head.webm + hook/*/frames.json）。C 轨的每道题都是录像里的一帧图，"
                     "没有画面就出不了题。运行器没开录像（或根本不渲染画面）时，先让回合录下头部相机，再重跑 C 轨。</div>"
                     % len(valid))
            return "".join(o)
        o.append(f"<div class='na-box'>本轮没有 C 轨结果。{why_missing(D, 'CTRACK')}。</div>")
        return "".join(o)
    a = C["all"]
    if not a.get("n"):
        o.append(f"<div class='na-box'>本轮 C 轨没有题：{E(C.get('why') or '出题器没出成题')}。</div>")
        return "".join(o)
    lo, hi = a["wilson95"]
    who = " · ".join(x for x in (C.get("model"), C.get("effort")) if x)
    o.append("<div class='kpis'>"
             f"<div><b>{a['correct']}/{a['n']}</b><span>答对（{_pct(a['accuracy'])}，95% 区间 {_pct(lo)}–{_pct(hi)}）</span><small>{E(who)}</small></div>"
             f"<div><b>{len(C.get('by_type') or {})}</b><span>种题型</span><small>题库 {E(str(C.get('bank_version') or ''))}，{E(str(C.get('split') or ''))} 集</small></div>"
             + (f"<div><b>{a.get('latency_s_mean')} s</b><span>每题平均耗时</span><small>一张图一个问题</small></div>" if a.get("latency_s_mean") else "")
             + "</div>")
    # 按题型
    o.append("<h3>按题型</h3><div class='tbl'><table><thead><tr><th>题型</th><th>考什么</th><th>对应 A 轨的问题</th><th>题数</th><th>准确率（95% 区间）</th></tr></thead><tbody>")
    for t, v in sorted((C.get("by_type") or {}).items(), key=lambda kv: -(kv[1]["accuracy"] or 0)):
        zh, what, a_link = TYPE_ZH.get(t, (t, "", ""))
        lo_, hi_ = v["wilson95"]
        extra = ""
        if v.get("pixel_out_of_image"):
            extra = (f"<br><span class='note'>{v['pixel_out_of_image']}/{v['n']} 个点落在图外（像是按 0–1000 归一化坐标答的，不是像素）；"
                     f"按 0–1000 换算成像素后答对 {v.get('correct_rescaled')}/{v['n']}</span>")
        elif v.get("px_err_mean") is not None:
            extra = f"<br><span class='note'>平均偏离目标中心 {v['px_err_mean']} 像素</span>"
        o.append(f"<tr><td><b>{E(zh)}</b></td><td class='note'>{E(what)}</td><td class='note'>{E(a_link)}</td><td class='num'>{v['n']}</td>"
                 f"<td>{_bar(v['accuracy'], lo_, hi_)}<span class='note'>{v['correct']}/{v['n']} = {_pct(v['accuracy'])}（{_pct(lo_)}–{_pct(hi_)}）</span>{extra}</td></tr>")
    o.append("</tbody></table></div>")
    # 和 A 轨对照：按任务类别
    a_by = defaultdict(list)
    for e in valid:
        a_by[e["spec"]].append(e)
    c_by = C.get("by_task") or {}
    cats = defaultdict(lambda: {"ak": 0, "an": 0, "ck": 0, "cn": 0})
    for t in set(a_by) | set(c_by):
        g = cats[task_cat.get(t, "其他") if split else task_zh.get(t, t)]      # 任务少：不分类，逐任务对照
        es = a_by.get(t) or []
        g["ak"] += sum(e["success"] for e in es); g["an"] += len(es)
        c = c_by.get(t) or {}
        g["ck"] += c.get("correct", 0); g["cn"] += c.get("n", 0)

    def read(ar, cr):
        if ar is None or cr is None:
            return "—"
        if cr >= 0.7 and ar < 0.3:
            return "看懂了但做不成：问题在规划 / 执行 / 控制"
        if cr < 0.6:
            return "看都看不准：感知是瓶颈"
        if ar >= 0.5:
            return "看得懂、也做得成"
        return "看懂大半，做成的少"
    o.append(f"<h3>和 A 轨对照（{'按任务类别' if split else '逐任务'}）</h3><p class='note'>A 轨 = 实际动手的严格成功率；C 轨 = 同类任务录像出的题的准确率。"
             "C 轨高、A 轨低，说明模型看懂了场景，失败出在动手环节；两个都低，先补感知。</p>"
             "<div class='tbl'><table><thead><tr><th>" + ("类别" if split else "任务") + "</th><th>A 轨成功</th><th>C 轨答对</th><th>读法</th></tr></thead><tbody>")
    for c, g in sorted(cats.items(), key=lambda kv: (-(kv[1]["ck"] / kv[1]["cn"] if kv[1]["cn"] else 0), kv[0])):
        ar = g["ak"] / g["an"] if g["an"] else None
        cr = g["ck"] / g["cn"] if g["cn"] else None
        o.append(f"<tr><td><b>{E(c)}</b></td><td>{_bar(ar, color='var(--l-task)')}<span class='note'>{g['ak']}/{g['an']} = {_pct(ar)}</span></td>"
                 f"<td>{_bar(cr)}<span class='note'>{g['ck']}/{g['cn']} = {_pct(cr)}</span></td><td>{E(read(ar, cr))}</td></tr>")
    o.append("</tbody></table></div>")
    # 逐任务
    o.append(f"<details{'' if split else ' open'}><summary class='note' style='cursor:pointer'>逐任务明细（每个任务的 A 轨成功和各题型答对）</summary><div class='tbl'><table><thead><tr>"
             "<th>任务</th><th>A 轨成功</th><th>C 轨答对</th><th>各题型</th></tr></thead><tbody>")
    for t in sorted(set(a_by) | set(c_by), key=lambda t: (task_cat.get(t, "其他"), task_zh.get(t, t))):
        es = a_by.get(t) or []
        c = c_by.get(t) or {}
        types = "；".join(f"{TYPE_ZH.get(tt, (tt,))[0]} {v['correct']}/{v['n']}" for tt, v in (c.get("by_type") or {}).items())
        o.append(f"<tr><td>{E(task_zh.get(t, t))}</td><td class='num'>{sum(e['success'] for e in es)}/{len(es)}</td>"
                 f"<td class='num'>{c.get('correct', 0)}/{c.get('n', 0)}</td><td class='note'>{E(types) or '—'}</td></tr>")
    o.append("</tbody></table></div></details>")
    o.append(f"<p class='note'>数据：题库 {E(str(C.get('bank')))}，作答 {E(str(C.get('run_dir')))}（判分规则见 bmk/offline_qa/score.py）。</p>")
    return "".join(o)
