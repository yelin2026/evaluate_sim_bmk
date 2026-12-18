"""同组自动对比（12-18 用户：同一批 Task 测了几个模型，要自动放在一起排名，不要每个模型一份孤零零的报告）。

一个批次出完报告后（bmk.sh report 收尾调用）：
  1. 在报告根目录（$SIM_ROOT/report/*/）里找“同组”的批次：测的 Task 集合完全相同、同一机器人、同一测评轨、同一 policy，
     仿真（genie_sim）和技能（g2_agent）代码版本也相同——评测条件一样，成绩才能比（评测公平性：冻结版本、同版本重跑）。
  2. 每个被测方（模型名 + 推理档）只取最新跑完的一批；组里至少 2 个被测方才算一组。
  3. 给组里每个批次写 peers.json（auto: true），内容变了的批次重出报告（make_reports.sh），排名两边都更新。
不进组：数据目录里有 NO_PEERS 文件的（调试批次），或环境变量 EVAL_DEBUG=1 跑的（run_config 的 debug）。
人手写的 peers.json（没有 auto: true）不覆盖，那个批次照旧用人定的分组。

  python3 auto_peers.py <本批次数据目录> [--root <报告根目录>] [--refresh] [--dry-run]
"""
from __future__ import annotations

import argparse
import fcntl
import json
import os
import re
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
KEY_FIELDS = ("robot", "track", "policy", "genie_sim_commit", "g2_agent_commit")


def _load(p):
    try:
        return json.load(open(p, encoding="utf-8"))
    except (OSError, ValueError):
        return None


def info(d: Path):
    """批次的分组键、被测方名、跑完时间；缺数据（还没出过报告）或标了调试的返回 None。"""
    h, rm = _load(d / "headline.json"), _load(d / "run_meta.json")
    if not h or not rm or (d / "NO_PEERS").exists():
        return None
    cfgs = list((rm.get("configs") or {}).values()) or [{}]
    if any(str(c.get("debug") or "") in ("1", "true", "True") for c in cfgs):
        return None
    key = {f: sorted({str(c.get(f) or "") for c in cfgs}) for f in KEY_FIELDS}
    key["tasks"] = sorted((h.get("tasks") or {}).keys())
    if not key["tasks"]:
        return None
    model = re.sub(r"\s*\+\s*Agent2\w*", "", str(h.get("dut") or "")).strip() or d.name
    eff = ((h.get("layers") or {}).get("time") or {}).get("efforts")
    # 推理档按调用次数最多的那档标（同一批里偶尔有几次别的档，不算另一个被测方）
    eff = max(eff, key=lambda k: eff[k] or 0) if isinstance(eff, dict) and eff else (eff[0] if isinstance(eff, list) and len(eff) == 1 else "")
    label = model + (f" {eff}" if eff else "")
    return {"dir": str(d.resolve()), "key": json.dumps(key, sort_keys=True), "label": label,
            "end": rm.get("end_epoch") or (d / "headline.json").stat().st_mtime, "tasks": len(key["tasks"]),
            "robot": (key["robot"] or [""])[0], "track": (key["track"] or [""])[0]}


def group_of(d: Path, root: Path):
    """d 所在的组：[(成员信息), ...]，按跑完时间先后；组里不足 2 个被测方返回 []。"""
    me = info(d)
    if not me:
        return []
    latest = {}
    for c in sorted(root.glob("*/headline.json")):
        x = info(c.parent)
        if x and x["key"] == me["key"]:
            if x["label"] not in latest or x["end"] > latest[x["label"]]["end"]:
                latest[x["label"]] = x
    latest[me["label"]] = me if me["end"] >= latest.get(me["label"], me)["end"] else latest[me["label"]]
    if me["dir"] not in {x["dir"] for x in latest.values()}:     # 本批次已经不是这个被测方最新的一批：不动别人
        return []
    g = sorted(latest.values(), key=lambda x: x["end"])
    return g if len(g) >= 2 else []


def write_peers(group):
    """给组里每个批次写 peers.json；返回内容变了的批次目录。人手写的不覆盖。"""
    if not group:
        return []
    g0 = group[0]
    name = f"同一批 {g0['tasks']} 个 Task" + (f" · {g0['robot']}" if g0["robot"] else "") + (f" · {g0['track']} 轨" if g0["track"] else "")
    members = [{"label": x["label"], "dir": x["dir"]} for x in group]
    changed = []
    for x in group:
        p = Path(x["dir"]) / "peers.json"
        old = _load(p)
        if old and not old.get("auto"):
            continue
        new = {"group": name, "self": x["label"], "members": members, "auto": True}
        if old != new:
            p.write_text(json.dumps(new, ensure_ascii=False, indent=1), encoding="utf-8")
            changed.append(x["dir"])
    return changed


def refresh(d):
    """重出一个批次的报告（各节、排名、对比页），用那个批次自己的清单。"""
    rm = _load(Path(d) / "run_meta.json") or {}
    man = ",".join(dict.fromkeys(m for c in (rm.get("configs") or {}).values() for m in str(c.get("manifest") or "").split(",") if m))
    env = dict(os.environ, PY=sys.executable, BMK_REPORT_DATA=d, **({"MANIFEST": man} if man else {}))
    r = subprocess.run(["bash", str(HERE / "make_reports.sh"), d, f"{d}/report"], env=env, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    return r.returncode, (r.stderr or "")[-400:]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("data_dir")
    ap.add_argument("--root", help="报告根目录（缺省 = 本批次数据目录的上一级）")
    ap.add_argument("--refresh", action="store_true", help="peers.json 变了的批次重出报告")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args()
    d = Path(a.data_dir).resolve()
    root = Path(a.root).resolve() if a.root else d.parent
    with open(root / ".auto_peers.lock", "w") as lk:      # 两个批次同时收尾：一个一个来
        fcntl.flock(lk, fcntl.LOCK_EX)
        g = group_of(d, root)
        if not g:
            print(f"[auto_peers] {d.name}：没有同组的其他被测方（同一批 Task、同机器人、同测评轨、同仿真和技能版本），报告不排名")
            return 0
        print(f"[auto_peers] {d.name} 同组 {len(g)} 个被测方：" + "、".join(f"{x['label']}（{Path(x['dir']).name}）" for x in g))
        if a.dry_run:
            return 0
        bad = 0
        for c in write_peers(g):
            if not a.refresh:
                print(f"[auto_peers] 已写 {c}/peers.json"); continue
            rc, err = refresh(c)
            print(f"[auto_peers] 重出 {Path(c).name}：" + ("好了" if rc == 0 else f"失败（{rc}）{err}"))
            bad += rc != 0
        return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
