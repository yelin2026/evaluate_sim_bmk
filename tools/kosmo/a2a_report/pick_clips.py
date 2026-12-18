"""按失败模式挑代表回合、剪评测视频片段（诊断用；12-15 起报告不再有“出错视频”页，录像看逐个 Task 页 bmk_cards.py）。

  python3 pick_clips.py <数据目录> [--plan-only] [--per-mode 2] [--pre 8] [--post 3]

数据目录里要有 episodes.jsonl（a2a_report_data.py 生成）和 clips/<task>_full.mp4 + <task>_full.json（tools/eval_video.py 生成的
全长评测视频和逐帧记录）。输出：
  clips/clips_plan.json   选了哪些回合、各自的失败模式、剪辑区间（仿真秒和视频秒）、选它的理由、没剪成的原因
  clips/<task>_fail.mp4   失败回合的片段；成功回合是 <task>_success.mp4（编码参数和原来的 _last11s 一样：原分辨率 1280 宽，crf 20）

选片规则（模版：每种主要失败模式挑 2 个代表回合，剪“首个失败检查点前 8 s 到判失败后 3 s”）：
  1. 失败模式 = report_auto.STAGE 对首个失败检查点的归因 + 致命违规类型（如“没放稳 / 放错 + drop_outside”）；
     episodes.jsonl 有 end_class 字段（success / failed / unfinished_*）时，unfinished_* 的回合不进失败组，按截断原因
     单独成组（如“未完成：额度用完被停”，组名取 report_auto.END_ZH；没做完被截断，不代表做错），理由里写 end_class_why。
  2. 每组挑 --per-mode 个：先挑能剪出片段的（有全长视频、区间在视频那一段里），再按进度从高到低（做得越多画面里信息越多）、
     有致命违规的优先；有成功回合再挑 1 个。
  3. 区间（仿真秒）：判失败时刻 T = 首个致命违规的 t；没有致命违规取首个失败检查点前一个检查点的达成时刻；再不行取回合末。
     区间 = [T − 8, T + 3]，截在 [0, sim_s] 内。成功回合 T = 最后一个检查点的达成时刻。
仿真秒 → 视频秒：<task>_full.json 的 frames[i].t 是视频第 i 帧（30 fps）对应的钩子仿真时间（钩子启动前的帧 t 为空），
被存档续跑拼起来的回合，全长视频只录了最后一段，钩子时间从 0 起：数据里的时间 = 钩子时间 + 最后一段的 restore_at_s。
区间完全在最后一段之前的不剪；跨过续跑点的只剪续跑点之后那部分，在理由里写明。区间截到回合末时，带上视频结尾 2 s 的定格结果画面。
只用标准库 + ffmpeg（P110 上在 geniesim4 rootfs 容器里跑，见 p110_a2a_watchdog.py 的 finalize()）。
"""
import argparse
import json
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from report_auto import STAGE, VIOL_ZH, CP_ZH, TASK_ZH, SKIP_CP, first_failed, progress   # noqa: E402
try:                                   # end_class（结束类别）是后加的；老版本 report_auto 没有时退回只按成败分
    from report_auto import END_ZH, is_unfinished   # noqa: E402
except ImportError:
    END_ZH = {}

    def is_unfinished(e):
        return str(e.get("end_class") or "").startswith("unfinished")


FFMPEG_ENC = ["-c:v", "libx264", "-crf", "20", "-preset", "slow", "-pix_fmt", "yuv420p", "-movflags", "+faststart", "-an"]


def short(e):
    return f"{TASK_ZH.get(e['spec'], e['spec'])} {e['layout']}"


def fatal_viol(e):
    vs = [v for v in e.get("violations") or [] if isinstance(v, dict) and v.get("fatal") and v.get("t") is not None]
    return min(vs, key=lambda v: v["t"]) if vs else None


def mode_of(e):
    """(组名, 说明)。"""
    if e.get("success"):
        return "成功", "成功回合"
    ff = first_failed(e)
    stage = STAGE.get(ff, ff or "未知")
    vtypes = sorted({v.get("type") for v in e.get("violations") or [] if isinstance(v, dict) and v.get("fatal")})
    name = stage + "".join(f" + {VIOL_ZH.get(t, t)}" for t in vtypes)
    if e.get("end_class") and is_unfinished(e):
        ec = e["end_class"]
        why = f"（{e['end_class_why']}）" if e.get("end_class_why") else ""
        return (END_ZH.get(ec) or f"未完成（{ec}）",
                f"结束类别 {ec}{why}：没做完就被截断，不代表做错，和失败回合分开成组；截断前卡在「{name}」")
    return name, None


def judge_time(e):
    """(判失败时刻, 依据)。"""
    st = e.get("subtasks") or {}
    sim = e.get("sim_s") or 0.0
    if e.get("success"):
        ts = [t for k, t in st.items() if t is not None and not (e["spec"] == "K03" and k in SKIP_CP)]
        return (max(ts), "最后一个检查点达成") if ts else (sim, "回合末")
    v = fatal_viol(e)
    if v:
        return v["t"], f"致命违规 {v['type']}（{VIOL_ZH.get(v['type'], v['type'])}）@ {v['t']:.2f} s"
    ff = first_failed(e)
    keys = [k for k in st if not (e["spec"] == "K03" and k in SKIP_CP)]
    if ff in keys:
        i = keys.index(ff)
        if i > 0 and st.get(keys[i - 1]) is not None:
            p = keys[i - 1]
            return st[p], f"首个失败检查点 {ff}（{CP_ZH.get(ff, ff)}）的前一个检查点 {p} 达成 @ {st[p]:.2f} s"
    return sim, f"首个失败检查点 {ff or '—'} 之前没有已达成的检查点，取回合末 {sim:.2f} s"


def video_info(clips, e):
    """全长视频能不能用：返回 (frames 记录 | None, 偏移, 原因)。"""
    task = e["task"]
    mp4, js = clips / f"{task}_full.mp4", clips / f"{task}_full.json"
    if not mp4.exists():
        return None, 0.0, f"没有全长评测视频 clips/{mp4.name}"
    if not js.exists():
        return None, 0.0, f"有 {mp4.name} 但没有逐帧记录 {js.name}，换算不了仿真时间"
    d = json.load(open(js))
    segs = e.get("segments") or []
    off = (segs[-1].get("restore_at_s") if segs else None) or 0.0
    ts = [r["t"] for r in d["frames"] if r.get("t") is not None]
    if not ts:
        return None, off, f"{js.name} 里没有钩子时间"
    if abs(ts[-1] + off - (e.get("sim_s") or 0)) > 1.0:
        return None, off, (f"全长视频和数据对不上（视频末 {ts[-1]:.2f} s + 续跑偏移 {off:.1f} s ≠ 回合 {e.get('sim_s')} s），"
                           "可能是别的批次的录像")
    return d, off, None


def plan_one(e, clips, pre, post):
    T, why_t = judge_time(e)
    sim = e.get("sim_s") or 0.0
    a, b = max(0.0, T - pre), min(sim, T + post)
    item = {"task": e["task"], "spec": e["spec"], "layout": e["layout"], "name": short(e),
            "success": bool(e.get("success")), "end_reason": e.get("end_reason"), "end_class": e.get("end_class"),
            "first_failed_step": first_failed(e), "progress": round(progress(e), 3),
            "judge_t": round(T, 2), "judge_basis": why_t, "sim_s": sim,
            "interval_sim": [round(a, 2), round(b, 2)], "file": None, "skip_reason": None, "notes": []}
    d, off, why = video_info(clips, e)
    if d is None:
        item["skip_reason"] = why
        return item
    segs = e.get("segments") or []
    if off and b <= off:
        item["skip_reason"] = (f"回合被额度暂停打断后从存档续跑（{len(segs)} 段，续跑点 {off:.1f} s），全长视频只录了最后一段；"
                               f"区间 {a:.1f}–{b:.1f} s 全在前一段里，没有录像")
        return item
    if off and a < off:
        item["notes"].append(f"区间前 {off - a:.1f} s 在被打断的前一段里（续跑点 {off:.1f} s），没有录像，片段从续跑点开始")
        a = off
    if off:
        item["notes"].append(f"画面左下的 t 是续跑段的钩子时间，加 {off:.1f} s 才是回合时间")
    ra, rb = a - off, b - off
    fr = d["frames"]
    idx = [r["i"] for r in fr if r.get("t") is not None and ra - 1e-6 <= r["t"] <= rb + 1e-6]
    if not idx:
        item["skip_reason"] = f"视频里找不到 {a:.1f}–{b:.1f} s 的帧"
        return item
    i0, i1 = idx[0], idx[-1]
    fps = d.get("fps", 30)
    if b >= sim - 1e-6:          # 截到回合末：带上结尾定格的最终结果
        i1 = d.get("n_frames", i1 + 1) + d.get("hold_frames", 0) - 1
        item["notes"].append("区间截到回合末，片段带视频结尾 2 s 定格的最终判定")
    item["interval_video"] = [round(i0 / fps, 3), round((i1 + 1) / fps, 3)]
    item["interval_sim"] = [round(a, 2), round(b, 2)]
    item["file"] = f"{e['task']}_{'success' if e.get('success') else 'fail'}.mp4"
    return item


def rank_key(e, it):
    return (it["file"] is None, -progress(e), fatal_viol(e) is None, e["spec"], e["layout"])


def make_plan(D, per_mode=2, pre=8.0, post=3.0):
    clips = D / "clips"
    eps = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
    __import__("report_auto").use_episodes(eps)   # K02 名字跟着数据里的任务走
    valid = [e for e in eps if e.get("valid")]
    groups = defaultdict(list)
    note = {}
    for e in valid:
        g, n = mode_of(e)
        groups[g].append(e)
        if n:
            note[g] = n
    order = sorted(groups, key=lambda g: (g == "成功", g.startswith("未完成"), -len(groups[g]), g))
    has_end_class = any("end_class" in e for e in valid)
    plan = {"rule": f"每种失败模式挑 {per_mode} 个代表回合（有成功回合再挑 1 个）；区间 = 判失败时刻 −{pre:g} s 到 +{post:g} s，"
                    "截在 [0, 回合时长] 内。判失败时刻：致命违规时刻 > 首个失败检查点前一个检查点的达成时刻 > 回合末。",
            "end_class_used": has_end_class, "groups": [], "clips": []}
    for g in order:
        es = groups[g]
        cands = sorted(((e, plan_one(e, clips, pre, post)) for e in es), key=lambda x: rank_key(*x))
        k = 1 if g == "成功" else per_mode
        chosen = cands[:k]
        members = "、".join(short(e) for e in sorted(es, key=lambda e: (e["spec"], e["layout"])))
        plan["groups"].append({"mode": g, "n": len(es), "episodes": [e["task"] for e in es], "note": note.get(g),
                               "chosen": [it["task"] for _, it in chosen]})
        for rank, (e, it) in enumerate(chosen):
            why = [f"「{g}」组共 {len(es)} 个回合（{members}）" + ("，全部入选" if len(es) <= k else f"，选 {k} 个")]
            if note.get(g):
                why.append(note[g])
            if len(es) > k:
                nov = [o for _, o in cands[k:] if o["file"] is None]
                if it["file"] and nov:
                    why.append("有可用录像（没选的 " + "、".join(f"{o['name']}：{o['skip_reason']}" for o in nov) + "）")
                why.append(f"组内进度第 {rank + 1} 高（{100 * progress(e):.0f}%）" if len({progress(x) for x in es}) > 1
                           else f"组内进度相同（{100 * progress(e):.0f}%），按任务、布局顺序取")
            why.append(f"判失败时刻：{it['judge_basis']}" if not it["success"] else f"剪辑中心：{it['judge_basis']}")
            it["mode"] = g
            it["reason"] = "；".join(why + it["notes"])
            plan["clips"].append(it)
    return plan


def cut(D, plan, ffmpeg="ffmpeg"):
    clips = D / "clips"
    for it in plan["clips"]:
        if not it.get("file"):
            continue
        a, b = it["interval_video"]
        out = clips / it["file"]
        r = subprocess.run([ffmpeg, "-loglevel", "error", "-y", "-ss", f"{a:.3f}", "-i", str(clips / f"{it['task']}_full.mp4"),
                            "-t", f"{b - a:.3f}", *FFMPEG_ENC, str(out)], capture_output=True, text=True)
        if r.returncode or not out.exists():
            it["skip_reason"] = f"ffmpeg 剪片失败：{r.stderr.strip()[-200:]}"
            it["file"] = None
        else:
            it["clip_s"] = round(b - a, 2)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data_dir")
    ap.add_argument("--plan-only", action="store_true", help="只出 clips_plan.json，不剪")
    ap.add_argument("--per-mode", type=int, default=2)
    ap.add_argument("--pre", type=float, default=8.0)
    ap.add_argument("--post", type=float, default=3.0)
    ap.add_argument("--ffmpeg", default="ffmpeg")
    a = ap.parse_args()
    D = Path(a.data_dir)
    (D / "clips").mkdir(parents=True, exist_ok=True)
    plan = make_plan(D, a.per_mode, a.pre, a.post)
    if not a.plan_only:
        cut(D, plan, a.ffmpeg)
    json.dump(plan, open(D / "clips" / "clips_plan.json", "w"), ensure_ascii=False, indent=1)
    for it in plan["clips"]:
        s = (f"{it['file']}  {it['interval_sim'][0]:.1f}–{it['interval_sim'][1]:.1f} s" if it["file"]
             else f"跳过：{it['skip_reason']}")
        print(f"[{it['mode']}] {it['name']}：{s}")


if __name__ == "__main__":
    main()
