"""能力冒烟 BMK 的脚本推理服务（批跑 POLICY=ref 时的 REF_SERVER）。

p110_a2a_episode.sh 按 REF_SERVER 的约定调用：
    python3 tools/smoke/smoke_server.py --manifest-task <任务> --manifest <清单> --port <端口> --targets-file <W>/targets.json --log <W>/ref_log.jsonl
从清单条目取 script（技能列表：参考解 / 空策略 / 故意做错，见 tools/smoke/defs.py）和 instruction，
转给 tools/agent_server.py --decider scripted 执行。作答（answer 技能）写到 targets.json 同目录的 answers.jsonl，与钩子缺省一致。
"""
import argparse
import json
import os
import sys
from pathlib import Path

ap = argparse.ArgumentParser()
ap.add_argument("--manifest-task", required=True)
ap.add_argument("--manifest", required=True)
ap.add_argument("--port", required=True)
ap.add_argument("--targets-file", required=True)
ap.add_argument("--log", default="")
a, rest = ap.parse_known_args()

m = next(x for x in json.load(open(a.manifest)) if x["task"] == a.manifest_task)
code = Path(__file__).resolve().parents[2]
work = Path(a.targets_file).parent / "agent_work"
work.mkdir(parents=True, exist_ok=True)
cmd = [sys.executable, str(code / "tools/agent_server.py"), "--port", str(a.port), "--targets-file", a.targets_file,
       "--work", str(work), "--decider", "scripted", "--script", json.dumps(m["script"], ensure_ascii=False),
       "--max-decisions", "200", "--max-skill-steps", str(m.get("max_skill_steps", 120))]
if m.get("instruction"):
    cmd += ["--instruction", m["instruction"]]
cmd += m.get("server_args", []) + rest
print("[smoke]", " ".join(cmd[:12]), "...", flush=True)
os.execv(sys.executable, cmd)
