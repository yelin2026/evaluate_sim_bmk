"""汇总一个 P110 run 里 K03 移动版回合的判定结果（只用标准库，P110 宿主机直接跑）：
  python3 summarize.py /mnt/data/yelin/sim/out/<run_id> [任务名正则]
每个回合：成功与否、11 个检查点的达成时间（仿真秒）、回合末仍成立与否、失败标签、致命违规，
以及参考解日志里各阶段的完成时间（推车、每瓶入筐、回开局姿态的关节误差）。"""
import glob
import json
import os
import re
import sys

run = sys.argv[1]
flt = re.compile(sys.argv[2] if len(sys.argv) > 2 else "g2m_manip_kosmo_cart_drinks")
rows = []
for d in sorted(glob.glob(os.path.join(run, "*/"))):
    task = os.path.basename(d.rstrip("/"))
    if not flt.search(task):
        continue
    res = sorted(glob.glob(os.path.join(d, "hook/*/result.json")))
    print(f"== {task}  {os.path.relpath(res[-1], run) if res else '（还没有 result.json）'}")
    if res:
        r = json.load(open(res[-1]))
        R = r.get("result") or {}
        cps = R.get("checkpoints") or []
        ok = [c for c in cps if c.get("achieved_t") is not None]
        print(f"  成功 {R.get('success')}  进度 {R.get('progress')}  结束 {R.get('end_reason')} t={R.get('end_t')}  "
              f"检查点 {len(ok)}/{len(cps)}  安全事件 {R.get('safety_event')}")
        print("  " + "  ".join(f"{c['id']}@{c['achieved_t']}{'' if c.get('ok_at_end') else '(末尾不成立)'}" if c.get("achieved_t") is not None
                               else f"{c['id']}✗" for c in cps))
        print(f"  失败标签 {R.get('failure_tags')}  钩子错误 {(r.get('errors') or [])[:2]}")
        rows.append((task, R.get("success"), len(ok), len(cps)))
    lg = os.path.join(d, "ref_log.jsonl")
    if os.path.exists(lg):
        keep = []
        for line in open(lg):
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e.get("event") == "waypoint_done" and (e.get("name") in ("push", "stance") or e.get("kind") == "home"
                                                     or str(e.get("name", "")).startswith(("over_cart", "jcarry", "lift_"))):
                extra = f" 关节误差 {e.get('joint_err_rad'):.3f}" if e.get("kind") == "home" else (f" 车 {e.get('cart')}" if e.get("cart") else "")
                keep.append(f"{e.get('name') or e.get('kind')}@{round(e.get('t') or 0, 1)}{extra}")
            elif e.get("event") in ("ik_fail", "closed", "plan_done"):
                keep.append(f"{e['event']}@{round(e.get('t') or 0, 1) if e.get('t') else ''} {e.get('name', '')}{e.get('error', '')[:80]}")
        print("  参考解：" + " | ".join(keep))
print("\n汇总：" + "，".join(f"{t.rsplit('_', 1)[-1]} {'成功' if s else '失败'} {n}/{m}" for t, s, n, m in rows))
