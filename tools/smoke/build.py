"""能力冒烟 BMK（CS 系列）生成器：从 tools/smoke/defs.py 的定义写出
  specs/smoke/CS-*.yaml                         判定卡
  contracts/smoke_g2op.yaml                     资产契约（类别、部位、区域）
  configs/smoke/manifest_<case>.json            批跑清单（case = ref / idle / wrong），每条带 script / env / bindings
  out/smoke_genie/                              要装进 genie_sim 的文件（config/*.yaml、llm_task/cs_*/0/*、robot_init_states 片段）
装到 genie_sim：python3 tools/smoke/build.py --install <genie_sim 根目录>

  python3 tools/smoke/build.py [--only CS-PER-1,...] [--install DIR]
设计见 docs/capability_smoke_bmk.md。
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
import re
import shutil
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import defs  # noqa: E402

GENIE_PKG = "source/geniesim_benchmark/src/geniesim_benchmark"
BLOCK_BEGIN, BLOCK_END = "# >>> capability_smoke", "# <<< capability_smoke"


def quat_z(yaw_deg):
    h = math.radians(yaw_deg) / 2
    return (round(math.cos(h), 6), 0.0, 0.0, round(math.sin(h), 6))   # w x y z


def scene_usda(objs):
    out = ['#usda 1.0', '(', '    defaultPrim = "World"', '    metersPerUnit = 1', '    upAxis = "Z"', ')', '',
           'def "World"', '{', '    def "Objects"', '    {']
    for o in objs:
        w, x, y, z = o.get("quat") or quat_z(o.get("yaw", 0.0))
        px, py, pz = o["pos"]
        out += [f'        def Xform "{o["id"]}" (',
                f'            prepend payload = @/geniesim_assets/objects/{o["asset"]}/Aligned.usda@',
                '        )', '        {']
        if o.get("kinematic"):
            out += ['            over "entity"', '            {', '                bool physics:kinematicEnabled = 1', '            }']
        out += [f'            quatf xformOp:orient = ({w}, {x}, {y}, {z})',
                f'            float3 xformOp:scale = ({o.get("scale", 1)}, {o.get("scale", 1)}, {o.get("scale", 1)})',
                f'            double3 xformOp:translate = ({px}, {py}, {pz})',
                '            uniform token[] xformOpOrder = ["xformOp:translate", "xformOp:orient", "xformOp:scale"]',
                '        }', '']
    out += ['    }', '}', '']
    return "\n".join(out)


def scene_info(objs):
    lay = {}
    for o in objs:
        w, x, y, z = o.get("quat") or quat_z(o.get("yaw", 0.0))
        lay[o["id"]] = {"usd": o["asset"].rsplit("/", 1)[-1], "xyz": list(o["pos"]), "xyzw": [x, y, z, w],
                        "description": {"semantic_name": [o.get("category", o["asset"].split("/")[-2])],
                                        "color": o.get("color"), "full_description": [o.get("desc", "")]},
                        "tags": [], "keywords": []}
    return {"layout": lay}


def problems(sub):
    # 回合由判定卡结束（BMK_CARD_END=1）；genie_sim 自带检查只留一段很长的 StepOut，不提前截断
    return {"problem1": {"Acts": [{"ActionList": [{"ActionSetWaitAny": [{"StepOut": 99999}]}]}],
                         "Init": [], "Objects": [], "Problem": sub}}


def instructions(sub, text):
    return {"instruction_category": sub, "instructions": [
        {"gripper": {"1": {"handover": False, "side": "right"}}, "id": 1, "instruction": text,
         "target": {}, "template_key": sub}]}


def genie_cfg(task_name, sub, platform="g2_op"):
    return {"app": {"enable_rate_limit": True, "enable_ros": False},
            "benchmark": {"task_name": task_name, "platform": platform, "sub_task_name": sub, "seed": 1,
                          "model_arc": "corobot", "num_episode": 1, "record": False}}


def card_yaml(card):
    return "# 能力冒烟 BMK（tools/smoke/build.py 生成，改 tools/smoke/defs.py，不要手改）\n" + \
        yaml.safe_dump(card, allow_unicode=True, sort_keys=False, width=140)


def _add_cases(mans, b, task):
    """清单：每种 case 一份。"""
    for case in defs.CASES:
        c = b["cases"].get(case)
        if c is None:
            continue
        mans[case].append({
            "task": task, "task_id": b["id"], "layout": "L0", "capability": b["cap"],
            "spec": f"specs/smoke/{b['id']}.yaml", "contract": "contracts/smoke_g2op.yaml",
            "platform": b.get("platform", "g2_op"), "bindings": b["bindings"], "instruction": b["card"]["instructions"][0],
            "gripper_force": b.get("gripper_force", 4), "stepout_scale": 1,
            "script": c["script"] + [{"skill": "wait", "args": {"secs": 9999}}],   # 脚本做完就原地等到判定卡结束（不发 done 提前收场）
            "env": c.get("env", {}), "expect": c["expect"],
            "source": "capability-smoke"})


def build(only=None):
    out_g = ROOT / "out/smoke_genie"
    if out_g.exists():
        shutil.rmtree(out_g)
    (ROOT / "specs/smoke").mkdir(parents=True, exist_ok=True)
    (ROOT / "configs/smoke").mkdir(parents=True, exist_ok=True)
    mans = {c: [] for c in defs.CASES}
    init_lines = []
    n = 0
    for b in defs.all_bmks():
        if only and b["id"] not in only:
            continue
        n += 1
        sub = b["id"].lower().replace("-", "_")
        task = b.get("genie_task") or defs.GENIE_PREFIX + sub
        # 判定卡
        (ROOT / f"specs/smoke/{b['id']}.yaml").write_text(card_yaml(b["card"]), encoding="utf-8")
        if b.get("genie_task"):      # 直接用 genie_sim 自带任务（DFM 的 libuipc 布料任务），不生成场景
            _add_cases(mans, b, task)
            continue
        # genie_sim 文件
        lt = out_g / GENIE_PKG / "benchmark/config/llm_task" / sub / "0"
        lt.mkdir(parents=True)
        (lt / "scene.usda").write_text(scene_usda(b["objects"]))
        (lt / "scene_info.json").write_text(json.dumps(scene_info(b["objects"]), ensure_ascii=False, indent=1))
        (lt / "problems.json").write_text(json.dumps(problems(sub), indent=1))
        (lt / "instructions.json").write_text(json.dumps(instructions(sub, b["card"]["instructions"][0]), ensure_ascii=False, indent=1))
        cfgd = out_g / GENIE_PKG / "config"
        cfgd.mkdir(parents=True, exist_ok=True)
        (cfgd / f"{task}.yaml").write_text(yaml.safe_dump(genie_cfg(b["background"], sub, b.get("platform", "g2_op")), sort_keys=False))
        init_lines.append(f'    "{sub}": {{"G2_omnipicker": {b.get("init_states", "G2_DEFAULT_STATES")}}},')
        _add_cases(mans, b, task)
    (out_g / "robot_init_states.block.py").write_text(
        BLOCK_BEGIN + "\nTASK_INFO_DICT.update({\n" + "\n".join(init_lines) + "\n})\n" + BLOCK_END + "\n")
    for case, rows in mans.items():
        (ROOT / f"configs/smoke/manifest_{case}.json").write_text(json.dumps(rows, ensure_ascii=False, indent=1))
    (ROOT / "contracts/smoke_g2op.yaml").write_text(defs.contract_yaml(), encoding="utf-8")
    print(f"[smoke] {n} 个 BMK → specs/smoke/、configs/smoke/manifest_*.json、out/smoke_genie/")


def install(genie_root):
    src = ROOT / "out/smoke_genie" / GENIE_PKG
    dst = Path(genie_root) / GENIE_PKG
    for f in src.rglob("*"):
        if f.is_file():
            t = dst / f.relative_to(src)
            t.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(f, t)
    ris = dst / "benchmark/config/robot_init_states.py"
    s = ris.read_text()
    s = re.sub(re.escape(BLOCK_BEGIN) + r".*?" + re.escape(BLOCK_END) + r"\n?", "", s, flags=re.S)
    s = s.rstrip("\n") + "\n" + (ROOT / "out/smoke_genie/robot_init_states.block.py").read_text()
    ris.write_text(s)
    print(f"[smoke] 已装到 {dst}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--only", default="")
    ap.add_argument("--install", default="")
    a = ap.parse_args()
    build(set(a.only.split(",")) if a.only else None)
    if a.install:
        install(a.install)
