"""清单里一个 bmkgen 任务的导航相关信息（p110_a2a_episode.sh 用）：
  python3 tools/kosmo/bmkgen_task_info.py <清单,逗号分隔（相对代码根）> <任务名> <代码根>
输出一行：<scene_usd> <goal_point|->。goal_point = bindings.geo.goal_stance（x,y,yaw_deg），只在指令提到 “goal point” 时给。"""
import json
import os
import sys

mfs, task, code = sys.argv[1], sys.argv[2], sys.argv[3]
for f in filter(None, mfs.split(",")):
    p = f if os.path.isabs(f) else os.path.join(code, f)
    if not os.path.isfile(p):
        continue
    for m in json.load(open(p)):
        if m.get("task") != task:
            continue
        g = ((m.get("bindings") or {}).get("geo") or {}).get("goal_stance")
        gp = ",".join(str(v) for v in g) if g and "goal point" in (m.get("instruction") or "").lower() else "-"
        print(m.get("scene_usd") or "-", gp)
        sys.exit(0)
print("- -")
