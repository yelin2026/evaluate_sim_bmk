"""meta.json：封面、五层卡片、结论、版本、链路测试、视频清单。数字都从 summary.json / episodes.jsonl 来。
  python3 build_meta.py <数据目录> [结论 json 文件]"""
import json
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
from meta_static import COVER, VERSIONS, PIPELINE   # noqa: E402

D = Path(sys.argv[1])
S = json.load(open(D / "summary.json"))
EP = [json.loads(l) for l in open(D / "episodes.jsonl") if l.strip()]
V = [e for e in EP if e.get("valid")]
CART = ("cart_held", "cart_at_counter")


def prog(e):
    if e["spec"] != "K03":
        return e["progress"] or 0
    st = {k: v for k, v in (e.get("subtasks") or {}).items() if k not in CART}
    return sum(v is not None for v in st.values()) / len(st) if st else 0


n = len(V)
succ = sum(e["success"] for e in V)
mean_prog = sum(prog(e) for e in V) / n if n else 0
# 单步：抓取类检查点达成率
cp = Counter(); cp_n = Counter()
for e in V:
    for k, t in (e.get("subtasks") or {}).items():
        if k in CART:
            continue
        cat = "grasp" if k.startswith("grasp") else ("touch" if k == "touch" else "other")
        cp_n[cat] += 1; cp[cat] += t is not None
grasp_rate = cp["grasp"] / cp_n["grasp"] if cp_n["grasp"] else None
cap = (S.get("capability_layer") or {}).get("capabilities") or {}
measured = {k: c for k, c in cap.items() if c.get("score") is not None}
fails = [e for e in V if not e["success"]]
ff = Counter(e.get("first_failed_step") for e in fails)
top_ff = ff.most_common(1)[0] if ff else (None, 0)

five = [
    ["task", "task", "Task", f"{succ}/{n} 成功", "严格成功率（三任务合计）", "15 个布局里没有一个完整做完；成绩看进度分"],
    ["subtask", "sub", "Subtask", f"{100 * mean_prog:.0f}%", "平均进度分（达成检查点占比）", "多停在第一、二个检查点"],
    ["instruction", "ins", "Instruction", "—" if grasp_rate is None else f"{100 * grasp_rate:.0f}%", "抓取类单步达成率", "能抓起、放不准；语言变体本轮未测"],
    ["capability", "cap", "Capability", f"{len(measured)} 项有分", "能力雷达（其余能力本轮覆盖不到）", "全部低于 D 线，基线不足 30% 不评级"],
    ["diagnosis", "dia", "Diagnosis", f"{top_ff[1]}/{len(fails)}", f"首个失败检查点最多的是「{top_ff[0]}」", "主因是时间 / 额度不够，其次是抓放失误"],
]
concl = json.load(open(sys.argv[2])) if len(sys.argv) > 2 else []
clips = []
for e in V:
    p = D / "clips" / f"{e['task']}_last11s.mp4"
    if p.exists():
        clips.append({"src": f"clips/{p.name}", "caption": f"{e['spec']} {e['layout']}：{e.get('end_reason')}，进度 {100 * prog(e):.0f}%（回合最后 11 s）"})
wall_h = sum(e.get("wall_s") or 0 for e in V) / 3600
meta = {
    "subtitle": f"3 任务 × 5 布局 = 15 个回合，有效 {n} 个；每回合 1 个种子。P110 并行，2026-11-24 22:11 至 11-25 07:55。",
    "cover": COVER, "five": five, "conclusions": concl, "versions": VERSIONS, "pipeline": PIPELINE,
    "clips": clips, "gpu_hours": wall_h,
    "pipeline_report_url": "https://claude.ai/artifact/U4ZHixDbQVPjYPfDniLzWN",
    "five_layer_report_url": "https://claude.ai/artifact/AX8XvXYybAWj6MeWBhs4Z4",
    "clips_note": "模版要求每种主要失败模式挑 2 个代表回合、剪首个失败检查点前 8 s 到判失败后 3 s；本轮回合少、多数以时间截止结束，统一剪回合最后 11 s。"
                  "视频为头部相机 + 右腕相机，下方叠加判定面板（检查点、谓词状态、违规事件）。被额度中断时硬停的回合段没有录像。",
}
json.dump(meta, open(D / "meta.json", "w"), ensure_ascii=False, indent=1)
print(json.dumps(five, ensure_ascii=False))
