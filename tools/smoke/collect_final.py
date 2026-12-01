"""把 check.py --json 选中的最终回合（每个 BMK × case 一个）的 result.json 拷到 out/smoke_final_eps/，给 bmk.capability 用。"""
import json, os, shutil, sys
R = json.load(open("out/smoke_final.json"))
os.makedirs("out/smoke_final_eps", exist_ok=True)
n = 0
for x in R:
    run, ep = x["dir"].rstrip("/").split("/")[-2:]
    src = f"out/smoke_results/{run}/{ep}"
    if os.path.isdir(src):
        shutil.copytree(src, f"out/smoke_final_eps/{x['case']}_{run}_{ep}", dirs_exist_ok=True)
        n += 1
print(n, "episodes")
