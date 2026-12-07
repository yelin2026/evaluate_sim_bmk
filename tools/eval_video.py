"""把仿真录像和评测过程合成一个视频：上面是相机画面，下面逐帧显示每张规格卡的判定状态。

  python3 tools/eval_video.py <run 目录> <录像目录> out.mp4 \
      --spec GRASP.OPEN '{"obj":"genie_beverage_bottle_008","hand":"right"}' \
      --spec PLACE.ON '{"obj":"...","surface":"..."}' [--font 字体.ttc] [--title 任务指令]

<run 目录> 是评测钩子的输出（states.jsonl、frames.json），<录像目录> 是 Genie Sim --benchmark.record_video_dir 下
该任务的子目录（head.webm、hand_right.webm …）。frames.json 记录了每个录像帧的仿真时间（钩子给录像器打的时间戳）；
钩子启动前录的几帧排在最前面，显示为“钩子未启动”。

面板每栏一张规格卡：
  - 状态：场景落稳中 / 判定中 / 保持中 x.x/2.0 s / 成功 / 失败（原因）
  - 成功判据逐条 √ / ×（any 分支只显示和参数对应的那一支）
  - 违规事件（类型、对象、时刻）
  - 回合结束后：失败标签、指标
判定和 tools/replay.py 用同一个 AtomJudge，按录制的状态逐帧重放，所以视频里看到的就是离线判定的过程。
计时（--timing，bmk/gated.py）：默认 chain，按 CALVIN / Genie Sim ADER 的做法——多张原子卡按 --spec 的顺序串成一条链，
第 1 张从回合开始（场景落稳）计时，之后每张从上一张判成功的时刻开始；某张失败，后面的记“未开始（上一步没完成）”。
episode：每张都从回合开始（单张卡 = 一个回合时即业界做法）；precondition：从各自前置条件满足时开始。子任务 / 任务卡不受影响。
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bmk.composite import CompositeJudge, is_composite, load_any_spec  # noqa: E402
from bmk.contract import AssetContract  # noqa: E402
from bmk.gated import GatedAtomJudge  # noqa: E402
from bmk.predicates import eval_expr  # noqa: E402
from bmk.spec import load_spec  # noqa: E402
from bmk.state import angle_deg, quat_rotate, state_from_dict  # noqa: E402

PRED_ZH = {
    "holding": "抓着", "not_holding": "已松手", "lifted": "抬起", "on": "放在…上", "stable": "放稳",
    "tilted": "倾斜", "inside": "在…里", "at_pose": "到达位姿", "face_toward": "朝向", "joint_near": "关节到位",
    "door_open": "门打开", "robot_dist_in": "站位距离", "facing": "朝向目标", "center_in": "中心在区域内",
}
END_ZH = {"success": "成功", "success_platform_end": "成功（平台判完成、当场结束）", "timeout": "超时", "episode_ended": "回合提前结束（仿真步数上限）",
          "not_started": "未开始", "false_claim": "宣布完成但没做到"}
GREEN, RED, YELLOW, GRAY, WHITE = (90, 220, 120), (240, 90, 90), (240, 200, 80), (150, 150, 150), (235, 235, 235)


# ---------------- 解码 / 编码 ----------------
def probe(path):
    out = subprocess.run(["ffprobe", "-v", "error", "-select_streams", "v:0", "-show_entries",
                          "stream=width,height", "-of", "csv=p=0", str(path)], capture_output=True, text=True).stdout
    w, h = out.strip().split(",")[:2]
    return int(w), int(h)


def frames(path):
    w, h = probe(path)
    p = subprocess.Popen(["ffmpeg", "-v", "error", "-i", str(path), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
                         stdout=subprocess.PIPE)
    n = w * h * 3
    while True:
        buf = p.stdout.read(n)
        if len(buf) < n:
            break
        yield np.frombuffer(buf, np.uint8).reshape(h, w, 3)
    p.wait()


# ---------------- 判定过程 ----------------
def _short(contract, v):
    if isinstance(v, str):
        oid, _, part = v.partition(".")
        inst = contract.instances.get(oid)
        if inst:
            return inst.name_zh + ("." + part if part else "")
        return v if len(v) <= 18 else "…" + v[-14:]
    return v


def label(expr, ctx, contract):
    (k, a), = expr.items()
    if k == "not":
        return "不" + label(a, ctx, contract)
    if k in ("all", "any"):
        return f"{k}({len(a)} 条)"
    args = a if isinstance(a, dict) else {}
    parts = []
    for ak, av in args.items():
        try:
            av = ctx.resolve(av)
        except Exception:
            pass
        parts.append(f"{ak}={_short(contract, av)}")
    return f"{PRED_ZH.get(k, k)} {k}(" + ", ".join(parts) + ")"


def clauses(expr, ctx):
    """把成功判据拆成逐条显示的子句；any 的各支里，含 param_is 且不成立的支去掉。"""
    (k, a), = expr.items()
    if k == "all":
        return [c for c in a if next(iter(c)) != "param_is"]
    if k == "any":
        keep = []
        for br in a:
            subs = br.get("all", [br])
            if all(eval_expr(c, ctx) for c in subs if next(iter(c)) == "param_is"):
                keep.append(br)
        if len(keep) == 1:
            return clauses(keep[0], ctx) if next(iter(keep[0])) in ("all", "any") else keep
        return keep
    return [expr]


def replay(spec_path, bind, contract, states, gated=True, timing=None, start_at=None):
    """逐帧重放判定，返回每帧的面板快照 [(t, snap)] 和最终结果。

    原子卡的计时起点（bmk.gated.GatedAtomJudge）：
      timing="episode"：从场景落稳（回合开始）算；
      timing="chain"：从 start_at 算（上一张卡判成功的时刻；None = 上一步没完成，这张卡不开始）；
      timing="precondition"：从前置条件满足算。
    timing=None 时沿用旧参数：gated=True → precondition，False → episode。子任务 / 任务卡不受影响。"""
    spec = load_any_spec(spec_path)
    diff = {k: v[0] for k, v in (spec.get("difficulty") or {}).items()}
    full = {**bind, "difficulty": {**diff, **bind.get("difficulty", {})}}
    if is_composite(spec):
        return replay_composite(spec, bind, full, contract, states)
    timing = timing or ("precondition" if gated else "episode")
    mode = {"episode": "settle", "chain": "at", "precondition": "precondition"}[timing]
    j = GatedAtomJudge(spec, full, contract, start=mode, start_at=start_at)
    snaps, done_t = [], None
    for s in states:
        if not j.done:
            j.step(s)
            if j.done and done_t is None:
                done_t = s.t
        else:
            j.observe(s)
        ctx = j.ctx
        rows = []
        if j.started and ctx.settled:
            try:
                for c in clauses(spec["success"], ctx):
                    try:
                        rows.append((label(c, ctx, contract), bool(eval_expr(c, ctx))))
                    except Exception as e:
                        rows.append((label(c, ctx, contract), f"出错：{e}"[:40]))
            except Exception as e:
                rows.append((f"判据出错：{e}"[:60], None))
        elif not j.started:
            for g, ok in j.gate_status():
                rows.append(("前置：" + label(g, j.pre, contract), ok))
        if not j.started and not j.pre.settled:
            status, color = "场景落稳中（物理稳定后才开始判）", GRAY
        elif not j.started:
            status = {"previous": "等待上一步完成（完成后才开始计时）",
                      "previous_failed": "未开始：上一步没完成",
                      "precondition": "等待前置条件满足（满足后才开始计时）"}.get(j.waiting_for, "等待开始")
            color = GRAY
        elif not ctx.settled:
            status, color = "场景落稳中（物理稳定后才开始判）", GRAY
        elif j.done:
            ok = j.success
            r = j.end_reason or ""
            status = ("成功" if ok else "失败：" + END_ZH.get(r, r)) + f"  @ {done_t:.2f} s"
            color = GREEN if ok else RED
        elif j.seg_start is not None:
            status, color = f"判据已满足，保持中 {s.t - j.seg_start:.1f} / {j.t_hold:.1f} s", YELLOW
        else:
            hz = getattr(contract, "control_hz", None)
            if hz and s.step is not None:
                used = s.step - (j.started_step or 0)
                status = f"判定中，已用 {used} / {round(j.t_max * hz)} 控制步" + (f"（{j.started_t:.2f} s 起算）" if j.started_t else "")
            else:
                used = s.t - (j.started_t or 0.0)
                status = (f"判定中，已用 {used:.1f} / {j.t_max:.0f} s（{j.started_t:.2f} s 起算）" if j.started_t
                          else f"判定中（时限 {j.t_max:.0f} s）")
            color = WHITE
        ev = [f"{e['type']} {_short(contract, e.get('target') or e.get('obj') or '')} @{e['t']:.2f}s"
              for e in j.events][-3:]
        objs = {}
        for key in {ctx.obj(v) for k, v in bind.items() if isinstance(v, str) and k != "hand"
                    and ctx.obj(v) in s.objects}:
            o = s.objects[key]
            up = tuple(contract.part_attr(key, "up", "normal") or (0.0, 0.0, 1.0))
            objs[_short(contract, key)] = {"pos": [round(v, 3) for v in o.pos],
                                           "up_tilt_deg": round(angle_deg(quat_rotate(o.quat, up), (0, 0, 1)), 1)}
        grip = {h: {"closed": g.closed, "contacts": sorted(_short(contract, c) for c in g.contacts)}
                for h, g in s.grippers.items()}
        snaps.append((s.t, {"status": status, "color": color, "rows": rows, "events": ev,
                            "objects": objs, "grippers": grip, "settled": j.started and ctx.settled,
                            "started_t": j.started_t}))
    res = j.result()
    return spec, snaps, res


def _cp_row(j, idx, st, t):
    """子任务 / 任务卡的一个检查点 → 面板一行：(文字, True 已达成 / False 丢失 / None 未开始或进行中)。"""
    tr = j.trackers[st["id"]]
    what = "/".join(st["atoms"]) if st["atoms"] else ("子任务目标" if st.get("sub") else "表达式")
    tag = "" if st["required"] else ("（可选）" if st["scored"] else "（只记录）")
    head = f"{st['id']}  {what}{tag}："
    if tr.first_t is not None:
        if tr.lost_open:
            return head + f"{tr.first_t:.2f} s 达成，之后丢失（{tr.lost} 次）", False
        extra = f"，丢失 {tr.lost} 次已恢复" if tr.recovered else ""
        return head + f"{tr.first_t:.2f} s 达成{extra}", True
    if not j._gate_open(idx):
        return head + "未开始（等前一步）", None
    if tr.seg_start is not None:
        return head + f"成立，保持中 {t - tr.seg_start:.1f} / {st['hold_s']:.1f} s", None
    return head + ("没有作答" if not st["scored"] and st["atoms"] and st["atoms"][0].startswith(("PER.", "HRI.")) else "进行中"), None


def replay_composite(spec, bind, full, contract, states):
    """子任务 / 任务卡（CompositeJudge）：每个检查点一行，状态行写子目标和进度分。快照字段与原子卡相同，
    多一个 rows_title（面板上方的小标题）。"""
    j = CompositeJudge(spec, full, contract)
    snaps, done_t = [], None
    required = [st for st in j.steps if st["required"]]
    for s in states:
        if not j.done:
            j.step(s)
            if j.done and done_t is None:
                done_t = s.t
        else:
            j.ctx.push(s)          # 判完以后画面里的物体、夹爪照常更新，检查点停在结束时的状态
        ctx = j.ctx
        got = sum(1 for st in required if j.trackers[st["id"]].first_t is not None)
        prog = f"进度 {got}/{len(required)}"
        rows = []
        if ctx.settled:
            rows = [_cp_row(j, k, st, s.t) for k, st in enumerate(j.steps)]
            if j.goal_seg is not None and not j.done:
                rows.append((f"子目标：成立，保持中 {s.t - j.goal_seg:.1f} / {j.t_hold:.1f} s", None))
            else:
                ok = j.success if j.done else False
                rows.append(("子目标：" + ("达成" if ok else "未达成"), True if ok else None))
        if not ctx.settled:
            status, color = "场景落稳中（物理稳定后才开始判）", GRAY
        elif j.done:
            r = j.end_reason or ""
            status = ("成功" if j.success else "失败：" + END_ZH.get(r, r)) + f"  @ {done_t:.2f} s    {prog}"
            color = GREEN if j.success else RED
        elif j.goal_seg is not None:
            status, color = f"子目标已满足，保持中 {s.t - j.goal_seg:.1f} / {j.t_hold:.1f} s    {prog}", YELLOW
        else:
            status, color = f"判定中，已用 {s.t:.1f} / {j.t_max:.0f} s    {prog}", WHITE
        ev = [f"{e['type']} {_short(contract, e.get('target') or e.get('obj') or '')} @{e['t']:.2f}s" for e in j.events]
        ev += [f"丢失 {l['step']} @{l['t']:.2f}s" for l in j.losses]
        objs = {}
        for key in {ctx.obj(v) for k, v in bind.items() if isinstance(v, str) and ctx.obj(v) in s.objects}:
            o = s.objects[key]
            up = tuple(contract.part_attr(key, "up", "normal") or (0.0, 0.0, 1.0))
            objs[_short(contract, key)] = {"pos": [round(v, 3) for v in o.pos],
                                           "up_tilt_deg": round(angle_deg(quat_rotate(o.quat, up), (0, 0, 1)), 1)}
        grip = {h: {"closed": g.closed, "contacts": sorted(_short(contract, c) for c in g.contacts)}
                for h, g in s.grippers.items()}
        snaps.append((s.t, {"status": status, "color": color, "rows": rows, "events": ev[-3:],
                            "objects": objs, "grippers": grip, "settled": ctx.settled, "started_t": None,
                            "rows_title": "检查点（按顺序）：" if j.order == "sequential" else "检查点（不限顺序）："}))
    if PLATFORM_END and not j.done:
        j.platform_finished()          # 平台判完成、当场结束回合：此刻成立的算达成（保持时间截断）
        if j.done and snaps:
            t_end, last = snaps[-1]
            got = sum(1 for st in required if j.trackers[st["id"]].first_t is not None)
            last = dict(last, status=f"成功（平台判完成、当场结束，保持时间截断）  @ {t_end:.2f} s    进度 {got}/{len(required)}",
                        color=GREEN, rows=[_cp_row(j, k, st, t_end) for k, st in enumerate(j.steps)] + [("子目标：达成", True)])
            snaps[-1] = (t_end, last)
    return spec, snaps, j.result()


PLATFORM_END = False     # main 里按 --platform-finished 或 result.json 的 platform.finished 设置


# ---------------- 画面板 ----------------
S = 1.0      # 画面宽 / 1280：面板的位置、行距按它放大（main 里按 --width 设置）


def u(v):
    return int(round(v * S))


def draw_panel(img, x0, y0, w, h, spec, bind_txt, snap, final, font, font_b, font_s):
    d = ImageDraw.Draw(img)
    d.rectangle([x0, y0, x0 + w - 1, y0 + h - 1], fill=(28, 28, 32), outline=(70, 70, 80))
    y = y0 + u(8)
    d.text((x0 + u(10), y), f"{spec['id']}  {spec.get('name_zh', '')}", font=font_b, fill=WHITE)
    y += u(28)
    d.text((x0 + u(10), y), bind_txt, font=font_s, fill=GRAY)
    y += u(22)
    if snap is None:
        d.text((x0 + u(10), y), "钩子未启动", font=font, fill=GRAY)
        return
    d.text((x0 + u(10), y), snap["status"], font=font_b, fill=snap["color"])
    y += u(30)
    d.text((x0 + u(10), y), snap.get("rows_title", "成功判据："), font=font_s, fill=GRAY)
    y += u(20)
    for lab, v in snap["rows"]:
        mark, c = ("√", GREEN) if v is True else (("×", RED) if v is False else ("?", YELLOW))
        d.text((x0 + u(14), y), mark, font=font, fill=c)
        d.text((x0 + u(36), y + u(2)), lab if len(lab) < 60 else lab[:58] + "…", font=font_s, fill=WHITE)
        y += u(22)
        if isinstance(v, str):
            d.text((x0 + u(36), y), v, font=font_s, fill=YELLOW)
            y += u(20)
    y += u(4)
    d.text((x0 + u(10), y), "违规事件：" + ("无" if not snap["events"] else ""), font=font_s, fill=GRAY)
    y += u(20)
    for e in snap["events"]:
        if e.startswith("loose_disturbed"):      # 散放区（购物车、篮子）里的商品被挤歪：只计数，不算违规，灰色显示
            d.text((x0 + u(14), y), "扰动（不计违规）" + e[len("loose_disturbed"):], font=font_s, fill=GRAY)
        else:
            d.text((x0 + u(14), y), e, font=font_s, fill=RED)
        y += u(20)
    if final:
        y = max(y + u(4), y0 + h - u(70))
        tags = [t for t in final["failure_tags"] if t]
        d.text((x0 + u(10), y), "最终：" + ("成功" if final["success"] else "失败"), font=font_b,
               fill=GREEN if final["success"] else RED)
        if tags:
            d.text((x0 + u(10), y + u(28)), "标签：" + ", ".join(tags), font=font_s, fill=YELLOW)
        if final.get("metrics"):
            m = ", ".join(f"{k}={v}" for k, v in final["metrics"].items())
            d.text((x0 + u(10), y + u(48)), "指标：" + m[:70], font=font_s, fill=GRAY)
        elif "progress" in final:      # 子任务 / 任务卡
            m = f"进度分 {final['progress']}，首个失败步骤 {final['first_failed_step'] or '无'}，恢复 {final['recoveries']} 次"
            d.text((x0 + u(10), y + u(48)), m[:70], font=font_s, fill=GRAY)


def main():
    global PLATFORM_END, S
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("video_dir")
    ap.add_argument("out")
    ap.add_argument("--spec", nargs=2, action="append", metavar=("SPEC", "BINDINGS"), required=True)
    ap.add_argument("--contract", default=str(ROOT / "contracts/placeholder_geniesim.yaml"))
    ap.add_argument("--font", default=str(ROOT / "out/fonts/NotoSansCJK-Regular.ttc"))
    ap.add_argument("--title", default="")
    ap.add_argument("--cams", default="head,hand_right")
    ap.add_argument("--width", type=int, default=1920,
                    help="画面宽度。相机画面按同一高度并排铺满这个宽度（腕部相机原生 1280x1056，头部 640x400），"
                         "面板和字号按 宽/1280 放大。原来是 1280 宽、相机高 400，腕部相机只剩 485x400")
    ap.add_argument("--timing", choices=["chain", "episode", "precondition"], default="chain",
                    help="原子卡的计时起点。chain（默认，同 CALVIN / Genie Sim）：第 1 张从回合开始，之后每张从上一张判成功时开始，"
                         "上一张失败则后面的不开始；episode：每张都从回合开始；precondition：从各自前置条件满足时开始")
    ap.add_argument("--no-gate", action="store_true", help="同 --timing episode（旧参数）")
    ap.add_argument("--platform-finished", action="store_true",
                    help="平台（Genie Sim 检查树）判任务完成、当场结束了回合；新录的回合从 result.json 的 platform.finished 自动读")
    a = ap.parse_args()

    run, vdir = Path(a.run_dir), Path(a.video_dir)
    contract = AssetContract.load(a.contract)
    meta = json.loads((run / "meta.json").read_text()) if (run / "meta.json").exists() else {}
    rj = json.loads((run / "result.json").read_text()) if (run / "result.json").exists() else {}
    PLATFORM_END = bool(a.platform_finished or (rj.get("platform") or {}).get("finished"))
    if meta.get("control_hz"):
        contract.control_hz = float(meta["control_hz"])    # 时限按控制步数换算（钩子按 physics_dt 推出）
    states = [state_from_dict(json.loads(l)) for l in open(run / "states.jsonl", encoding="utf-8") if l.strip()]
    flog = json.loads((run / "frames.json").read_text()) if (run / "frames.json").exists() else {}

    timing = "episode" if a.no_gate else a.timing
    judged = []
    prev_ok_t, chain_pos = None, 0     # chain：上一张原子卡判成功的时刻
    for sid, b in a.spec:
        if sid.endswith(".yaml"):
            path = sid
        elif sid.startswith("ST"):
            path = str(ROOT / "specs/subtasks" / f"{sid}.yaml")
        elif sid.startswith("T") and sid[1:].isdigit():
            path = str(ROOT / "specs/tasks" / f"{sid}.yaml")
        else:
            path = str(ROOT / "specs/atoms" / f"{sid}.yaml")
        bind = json.loads(b)
        if timing == "chain":
            t_mode, t_at = ("episode", None) if chain_pos == 0 else ("chain", prev_ok_t)
        else:
            t_mode, t_at = timing, None
        spec, snaps, res = replay(path, bind, contract, states, timing=t_mode, start_at=t_at)
        if timing == "chain" and not is_composite(spec):
            chain_pos += 1
            prev_ok_t = (res.get("end_t") if res["success"] else None)
        bt = ", ".join(f"{k}={_short(contract, v)}" for k, v in bind.items())
        judged.append((spec, bt, snaps, res))
        print(f"{spec['id']}: success={res['success']} end={res['end_reason']} started_t={res.get('started_t')} "
              f"tags={res['failure_tags']}")
    if not states:     # 钩子目录在但没记下状态（回合刚开就被停 / 重启留下的空钩子）：没东西可剪
        sys.exit(f"{run}/states.jsonl 是空的，不剪")
    end_t = states[-1].t

    cams = [c for c in a.cams.split(",") if (vdir / f"{c}.webm").exists()]
    gens = [frames(vdir / f"{c}.webm") for c in cams]
    times = flog.get(cams[0], [])
    n_video = int(subprocess.run(["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0", "-show_entries",
                                  "stream=nb_read_frames", "-of", "csv=p=0", str(vdir / f"{cams[0]}.webm")],
                                 capture_output=True, text=True).stdout.strip() or 0)
    lead = max(0, n_video - len(times))   # 钩子启动前录的帧
    ev2 = lambda v: int(v) // 2 * 2          # yuv420p 要求宽高是偶数
    W = ev2(a.width)
    S = W / 1280
    GAP = u(4)
    sizes = [probe(vdir / f"{c}.webm") for c in cams]
    # 各路相机同一高度、并排铺满整个宽度；不超过最高那路的原生高度（不无谓放大）
    TOP_H = ev2(min(max(h for _, h in sizes), (W - GAP * (len(cams) - 1)) / sum(w / h for w, h in sizes)))
    tiles = [(ev2(w * TOP_H / h), TOP_H) for w, h in sizes]
    x_start = max(0, (W - sum(t[0] for t in tiles) - GAP * (len(cams) - 1)) // 2)
    STRIP_H, PANEL_H = ev2(40 * S), ev2(330 * S)
    H = TOP_H + STRIP_H + PANEL_H
    font = ImageFont.truetype(a.font, u(18))
    font_b = ImageFont.truetype(a.font, u(20))
    font_s = ImageFont.truetype(a.font, u(15))
    font_t = ImageFont.truetype(a.font, u(17))
    enc = subprocess.Popen(["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                            "-r", "30", "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                            "-preset", "veryfast", "-g", "30", a.out], stdin=subprocess.PIPE)
    si = [0] * len(judged)
    i = 0
    recs = []
    for imgs in zip(*gens):
        canvas = Image.new("RGB", (W, H), (15, 15, 18))
        x = x_start
        for k, im in enumerate(imgs):
            pil = Image.fromarray(im)
            if pil.size != tiles[k]:
                pil = pil.resize(tiles[k], Image.LANCZOS)
            canvas.paste(pil, (x, 0))
            x += pil.width + GAP
        t = None if i < lead else times[i - lead]
        d = ImageDraw.Draw(canvas)
        tt = "钩子未启动" if t is None else f"t = {t:6.2f} s"
        d.text((u(10), TOP_H + u(8)), f"{tt}    帧 {i}    {a.title}"[:120], font=font_t, fill=WHITE)
        pw = W // len(judged)
        rec = {"i": i, "t": t, "specs": []}
        for k, (spec, bt, snaps, res) in enumerate(judged):
            snap = None
            if t is not None:
                while si[k] + 1 < len(snaps) and snaps[si[k] + 1][0] <= t + 1e-6:
                    si[k] += 1
                snap = snaps[si[k]][1] if snaps and snaps[si[k]][0] <= t + 1e-6 else None
            final = res if (t is not None and (t >= end_t - 1e-6 or i >= n_video - 1)) else None
            draw_panel(canvas, k * pw, TOP_H + STRIP_H, pw, PANEL_H, spec, bt, snap, final, font, font_b, font_s)
            rec["specs"].append(None if snap is None else {k2: v for k2, v in snap.items() if k2 != "color"})
        recs.append(rec)
        enc.stdin.write(np.asarray(canvas).tobytes())
        i += 1
    if i == 0:       # 录像解不出帧（webm 空 / 截断：回合被停时没封好）：不出片
        enc.stdin.close(); enc.wait()
        Path(a.out).unlink(missing_ok=True)
        sys.exit(f"{vdir}/{cams[0]}.webm 解不出帧，不剪")
    # 结尾定格 2 s，显示最终结果
    for _ in range(60):
        enc.stdin.write(np.asarray(canvas).tobytes())
    enc.stdin.close()
    enc.wait()
    data = {"fps": 30, "width": W, "height": H, "n_frames": i, "hold_frames": 60, "lead": lead, "title": a.title,
            "specs": [{"id": sp["id"], "name_zh": sp.get("name_zh", ""), "bindings": bt, "t_max": sp["t_max"],
                       "t_hold": sp["t_hold"], "result": res} for sp, bt, _, res in judged],
            "frames": recs}
    Path(a.out).with_suffix(".json").write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")
    print(f"写入 {a.out} 和 {Path(a.out).with_suffix('.json').name}（{i} 帧，钩子前 {lead} 帧）")


if __name__ == "__main__":
    main()
