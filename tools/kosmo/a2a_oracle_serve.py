"""诊断层 D2 真值开关（O1 / O3 / O4）的 Agent2Act 启动器：照常起 genie_sim 自带的 Agent2Act（scripts/serve_llm.py），
只在它解码仿真请求时把真值提示接到任务指令后面。genie_sim 和 Agent2Act 的源码都不改。

  ORACLE=O1,O4 ORACLE_REF=specs/diagnosis/reference/kosmo_g2m.json ORACLE_TASK=<清单任务名> ORACLE_MANIFEST=<清单文件> \
  BMK_TARGET_FILE=<钩子写的真值文件，O1 用> python3 a2a_oracle_serve.py <serve_llm.py 的参数…>

  O1 真值目标      每次决策读钩子写的真值文件（BMK_TARGET_FILE，0.25 s 刷新），把目标物体 / 目标点在当前 base_link 系下的
                   坐标写进指令（米）；目标点按世界系换到 base_link
  O2 真值站位      开局底座已被放到参考操作位（p110_a2a_episode.sh 传送）；这里告诉模型它已在站位、此处的操作做完前别开底座
                   （kosmo_g2m.json 的 o2）。不加这句，模型照常先 “前进 1.4 m” 撞台面（11-28 冒烟 K01 L1）
  O3 真值接触位姿  参考解用的抓法 / 接触位姿（文字），见 kosmo_g2m.json 的 o3。Agent2Act 的执行器只执行模型给的位姿，
                   所以这里是提示版，不是替换模型输出
  O4 真值子目标    参考解的步骤序列（kosmo_g2m.json 的 o4）
  O2 的传送、O5（参考解）、D3（开局距离）不在这里，见 tools/kosmo/p110_a2a_episode.sh。
每次加的提示原样写进 $ORACLE_LOG（jsonl），报告和复核用。"""
import json
import math
import os
import runpy
import sys
import time
from pathlib import Path

CODE = Path(__file__).resolve().parents[2]
ORACLES = {o.strip() for o in os.environ.get("ORACLE", "").split(",") if o.strip()}
REF = json.load(open(CODE / os.environ.get("ORACLE_REF", "specs/diagnosis/reference/kosmo_g2m.json")))
TASK = os.environ.get("ORACLE_TASK", "")
MAN = {}
for f in os.environ.get("ORACLE_MANIFEST", "").split(","):
    if f.strip():
        for m in json.load(open(f if os.path.isabs(f) else CODE / f)):
            MAN[m["task"]] = m
ENTRY = MAN.get(TASK, {})
CFG = REF.get(ENTRY.get("kosmo_task"), {})
TARGETS = os.environ.get("BMK_TARGET_FILE")
LOG = os.environ.get("ORACLE_LOG")


def _get(d, path):
    for k in (path or "").split("."):
        if not isinstance(d, dict) or k not in d:
            return None
        d = d[k]
    return d


def _truth_lines():
    """O1：目标物体、目标点在当前 base_link 系下的坐标。第一次决策时钩子可能还没写出真值文件，最多等 10 s。"""
    tg = None
    for _ in range(40):
        try:
            tg = json.load(open(TARGETS))
            break
        except Exception:
            time.sleep(0.25)
    if not tg:
        return ["(ground-truth positions not available yet)"]
    out = []
    for oid, label in (CFG.get("objects") or {}).items():
        p = (tg.get("objects") or {}).get(oid)
        if p:
            out.append(f"{label} ({oid}): x={p[0]:.3f}, y={p[1]:.3f}, z={p[2]:.3f}")
    goal = CFG.get("goal")
    if goal and tg.get("base"):
        g = _get(ENTRY, goal["key"])
        if g:
            bp, rb = tg["base"]["pos"], tg["base"]["rot"]
            dx, dy = g[0] - bp[0], g[1] - bp[1]
            gz = g[2] if len(g) > 2 else bp[2]
            # base_link = Rᵀ (p_world − p_base)
            x = rb[0][0] * dx + rb[1][0] * dy + rb[2][0] * (gz - bp[2])
            y = rb[0][1] * dx + rb[1][1] * dy + rb[2][1] * (gz - bp[2])
            out.append(f"{goal['label']}: x={x:.3f}, y={y:.3f} (distance {math.hypot(x, y):.2f} m)")
    return out


def oracle_text():
    parts = []
    if "O1" in ORACLES:
        parts.append("[Ground truth from the simulator, base_link frame, metres, measured now] " + "; ".join(_truth_lines()) + ".")
    if "O2" in ORACLES and CFG.get("o2"):
        parts.append("[Reference stance] " + CFG["o2"])
    if "O3" in ORACLES and CFG.get("o3"):
        parts.append("[Reference grasp / contact] " + CFG["o3"])
    if "O4" in ORACLES and CFG.get("o4"):
        parts.append("[Reference step sequence] " + " ".join(f"({i}) {s}" for i, s in enumerate(CFG["o4"], 1)))
    return "\n".join(parts)


_last = {"text": None}


def _patch():
    from agent2act.adapters.simulators import corobot
    orig = corobot.decode_request

    def decode_request(request, spec):
        obs = orig(request, spec)
        extra = oracle_text()
        if extra:
            try:
                obs.instruction = obs.instruction + "\n\n" + extra
            except Exception:          # 不可变数据类
                import dataclasses
                obs = dataclasses.replace(obs, instruction=obs.instruction + "\n\n" + extra)
            if LOG and extra != _last["text"]:
                _last["text"] = extra
                with open(LOG, "a", encoding="utf-8") as f:
                    f.write(json.dumps({"wall": time.time(), "oracles": sorted(ORACLES), "text": extra}, ensure_ascii=False) + "\n")
        return obs

    corobot.decode_request = decode_request


if __name__ == "__main__":
    # 用法同 scripts/serve_llm.py；当前目录须是 genie_sim 的 source/agent2act（PYTHONPATH=src）
    sys.path.insert(0, "src")
    _patch()
    # serve_llm.main() 在本进程里调 agent2act.cli.run，补丁对它生效
    sys.argv = ["serve_llm.py"] + sys.argv[1:]
    runpy.run_path("scripts/serve_llm.py", run_name="__main__")
