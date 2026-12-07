#!/usr/bin/env python3
"""generative-sim-bmk 评测包（format bmkgen-eval/1）：装到这台机器，跑完后汇总成功率。只用标准库。

generative-sim-bmk（https://github.com/yelin2026/generative-sim-bmk）的 `python -m bmkgen.cli export <项目>` 产出一个评测包：
  BMK_PACKAGE.json   包说明：项目、任务和 layout 数、参考解成功率、机器人、本机必须已有的基础资产（requires）
  SHA256SUMS         包内每个文件的 sha256
  repo/configs/bmkgen/<项目>/manifest.json、cards/*.yaml、contract.yaml   → 装进本仓库（路径相对仓库根目录）
  genie_sim/...                       genie_sim 任务文件（bmkgen_<项目>_*）  → 装进站点的 GENIE_SIM_DIR
  genie_sim_assets/bmkgen_out/<项目>/  任务场景 USD、物体的物理覆盖层        → 装进站点的 ASSETS_DIR（容器里 /geniesim_assets）
  genie_sim_registry/robot_init_states.block.py   genie_sim 任务登记表里这个项目的一段（每个任务的机器人初始状态）
                                      → 拼进 GENIE_SIM_DIR 的 robot_init_states.py（同名的旧段先删，其他行不动）

  python3 tools/bmk_package.py install <包.tar.gz 或解开的目录> --repo <本仓库> --genie-sim <GENIE_SIM_DIR> --assets <ASSETS_DIR>
  python3 tools/bmk_package.py summary <run 输出目录>... --manifest <manifest.json> [--code <本仓库>] [--out <目录>]
  python3 tools/bmk_package.py is-generated <manifest[,manifest...]> [--code <本仓库>]    退出码 0 = 全是生成的任务

平时用 tools/bmk.sh：install-bmk <包> 装；MANIFEST=configs/bmkgen/<项目>/manifest.json bash tools/bmk.sh run … 跑；
同样的 MANIFEST 下 bash tools/bmk.sh report <名字> <run_id>… 出 summary.md / summary.json。
"""
import argparse
import glob
import hashlib
import json
import os
import re
import shutil
import sys
import tarfile
import tempfile
import time
from collections import Counter, defaultdict

FORMAT = "bmkgen-eval/1"
PARTS = (("repo", "repo"), ("genie_sim", "genie_sim"), ("genie_sim_assets", "assets"))   # 包里的目录 -> 装到哪


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    return h.hexdigest()


def _extract(tgz: str, dst: str) -> str:
    with tarfile.open(tgz) as t:
        for m in t.getmembers():                 # 不许跳出目标目录、不许链接
            p = os.path.normpath(m.name)
            if p.startswith("..") or os.path.isabs(p) or m.issym() or m.islnk() or not (m.isfile() or m.isdir()):
                raise SystemExit(f"评测包里有不安全的条目：{m.name}")
        t.extractall(dst)
    tops = [d for d in os.listdir(dst) if os.path.isdir(os.path.join(dst, d))]
    if os.path.isfile(os.path.join(dst, "BMK_PACKAGE.json")):
        return dst
    if len(tops) == 1 and os.path.isfile(os.path.join(dst, tops[0], "BMK_PACKAGE.json")):
        return os.path.join(dst, tops[0])
    raise SystemExit("评测包里没有 BMK_PACKAGE.json")


def verify(root: str) -> list:
    """SHA256SUMS 对不上的文件（缺的也算）"""
    bad = []
    for line in open(os.path.join(root, "SHA256SUMS"), encoding="utf-8"):
        if not line.strip():
            continue
        h, rel = line.rstrip("\n").split("  ", 1)
        p = os.path.join(root, rel)
        if not os.path.isfile(p) or sha256(p) != h:
            bad.append(rel)
    return bad


def install(a) -> int:
    tmp = None
    if os.path.isdir(a.package):
        root = a.package
    else:
        tmp = tempfile.mkdtemp(prefix="bmkpkg_")
        root = _extract(a.package, tmp)
    try:
        info = json.load(open(os.path.join(root, "BMK_PACKAGE.json"), encoding="utf-8"))
        if info.get("format") != FORMAT:
            print(f"不认识的评测包格式 {info.get('format')}（这里认 {FORMAT}）", file=sys.stderr)
            return 2
        bad = verify(root)
        if bad:
            print(f"评测包校验没过（{len(bad)} 个文件 sha256 不对或缺失）：{bad[:5]}", file=sys.stderr)
            return 2
        regs = info.get("genie_registry") or []
        for r in regs:                       # 先查，免得装了一半
            if not (re.fullmatch(r"# >>> bmkgen [\w.-]+", r.get("begin", "")) and re.fullmatch(r"# <<< bmkgen [\w.-]+", r.get("end", ""))):
                print(f"评测包的 genie_registry 标记不对：{r}", file=sys.stderr)
                return 2
            if not os.path.isfile(os.path.join(a.genie_sim, r["file"])):
                print(f"{os.path.join(a.genie_sim, r['file'])} 不存在：GENIE_SIM_DIR 不是 genie_sim 目录？", file=sys.stderr)
                return 2
        dest = {"repo": a.repo, "genie_sim": a.genie_sim, "assets": a.assets}
        done = []
        for part, key in PARTS:
            src = os.path.join(root, part)
            if not os.path.isdir(src):
                continue
            n = sum(len(fs) for _, _, fs in os.walk(src))
            shutil.copytree(src, dest[key], dirs_exist_ok=True)
            print(f"  {part}/ → {dest[key]}（{n} 个文件）")
            for d in sorted(os.listdir(src)):        # 记下装进去的顶层目录（bmk.sh 改属主用）
                done.append(os.path.join(dest[key], d))
        for r in regs:                       # 和 generative-sim-bmk 的 s6 一样：删掉同名旧段，追加到文件末尾
            p = os.path.join(a.genie_sim, r["file"])
            s = open(p, encoding="utf-8").read()
            s = re.sub(r"\n?^" + re.escape(r["begin"]) + r"(?=[ \t]|$).*?^" + re.escape(r["end"]) + r"$\n?", "\n", s, flags=re.S | re.M).rstrip() + "\n"
            block = open(os.path.join(root, r["block"]), encoding="utf-8").read().strip("\n")
            open(p, "w", encoding="utf-8").write(s + "\n" + block + "\n")
            print(f"  {r['block']} → {p}（{r['begin']}）")
        if a.record:
            os.makedirs(os.path.dirname(os.path.abspath(a.record)), exist_ok=True)
            open(a.record, "w").write("\n".join(done) + "\n")
        miss = [r for r in info.get("requires", []) if not os.path.exists(r if os.path.isabs(r) else os.path.join(a.assets, r))]
        man = info["manifest"]
        print(f"装好了：{info['project']}，{info['tasks']} 个任务 / {info['layouts']} 个 layout，参考解 {info.get('ref_success', '?')}，"
              f"机器人 {info.get('platform')}；manifest {man}")
        if miss:
            print(f"缺 {len(miss)} 个基础资产（任务场景引用、不在包里，应在 {a.assets} 下）：", file=sys.stderr)
            for r in miss[:20]:
                print(f"    {r}", file=sys.stderr)
            return 3
        print(f"跑：MANIFEST={man} bash tools/bmk.sh run \"<截止时间>\" [任务过滤正则]")
        print(f"汇总：MANIFEST={man} bash tools/bmk.sh report <名字> <run_id>")
        return 0
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)


def load_manifest(spec: str, code: str) -> list:
    return [m for f in spec.split(",") if f for m in json.load(open(os.path.join(code, f), encoding="utf-8"))]


def is_generated(a) -> int:
    try:
        man = load_manifest(a.manifest, a.code)
    except (OSError, ValueError):
        return 1
    return 0 if man and all(m.get("source") == "generative-sim-bmk" for m in man) else 1


def episode(task_dir: str) -> dict:
    """一个回合的在线判定（hook/<目录>/result.json，取最后一个）"""
    rs = sorted(glob.glob(os.path.join(task_dir, "hook", "*", "result.json")), key=os.path.getmtime)
    if not rs:
        why = "no_result"
        for f in ("preflight_failed",):
            if os.path.exists(os.path.join(task_dir, f)):
                why = open(os.path.join(task_dir, f), encoding="utf-8").read().strip().splitlines()[0][:200]
        return {"valid": False, "error": why}
    try:
        R = json.load(open(rs[-1], encoding="utf-8"))
    except ValueError as e:
        return {"valid": False, "error": f"result.json: {e}"}
    x = R.get("result") or {}
    if (R.get("diag") or {}).get("ticks") == 0 and not R.get("frames"):
        # 仿真一步没走就异常终止（如相机第一帧为空，OpenCV cvtColor 断言）：判定卡照样给出 episode_ended，
        # 但这不是模型失败，是没跑起来 —— 记无效，不计入成功率（12-07 n27 有 10 个这样的回合）
        err = "; ".join(map(str, (R.get("errors") or [])[:1]))[:160]
        return {"valid": False, "error": "启动即异常终止（0 帧）：" + err, "result_json": rs[-1]}
    if not x:
        return {"valid": False, "error": "judge gave no result: " + "; ".join(map(str, (R.get("errors") or [])[:2])),
                "result_json": rs[-1]}
    return {"valid": bool(R.get("valid", True)), "success": bool(x.get("success")), "end_reason": x.get("end_reason"),
            "progress": x.get("progress"), "failure_tags": x.get("failure_tags") or [], "steps_used": x.get("steps_used"),
            "result_json": rs[-1]}


def summary(a) -> int:
    man = {m["task"]: m for m in load_manifest(a.manifest, a.code)}
    rows = []
    for run in a.runs:
        cfg = os.path.join(run, "run_config.json")
        pol = json.load(open(cfg)).get("policy") if os.path.exists(cfg) else None
        for td in sorted(glob.glob(os.path.join(run, "*", ""))):
            task = os.path.basename(os.path.dirname(td))
            m = man.get(task)
            if not m:
                continue
            rows.append({"run": os.path.basename(os.path.normpath(run)), "policy": pol, "task": task,
                         "task_id": m.get("task_id", task), "layout": m.get("layout"), "card_id": m.get("card_id"),
                         "instruction": m.get("instruction"), "ref_ok": (m.get("ref") or {}).get("ok"), **episode(td)})
    by = defaultdict(list)
    for r in rows:
        by[r["task_id"]].append(r)
    V = [r for r in rows if r["valid"]]
    tot = {"episodes": len(rows), "valid": len(V), "success": sum(r["success"] for r in V),
           "rate": round(sum(r["success"] for r in V) / len(V), 3) if V else None,
           "ref_ok_layouts": sum(1 for m in man.values() if (m.get("ref") or {}).get("ok")), "layouts_in_manifest": len(man)}
    tasks = {}
    for tid, rs in sorted(by.items()):
        v = [r for r in rs if r["valid"]]
        tasks[tid] = {"episodes": len(rs), "valid": len(v), "success": sum(r["success"] for r in v),
                      "ref_ok": sum(1 for r in rs if r["ref_ok"]),
                      "end_reasons": dict(Counter(str(r.get("end_reason")) for r in v))}
    out = {"created": time.strftime("%Y-%m-%d %H:%M:%S"), "manifest": a.manifest, "runs": a.runs, "total": tot,
           "tasks": tasks, "episodes": rows}
    lines = [f"# 成功率汇总（{tot['success']}/{tot['valid']} 有效回合成功，共 {tot['episodes']} 个回合）", "",
             f"manifest `{a.manifest}`，run {', '.join(os.path.basename(os.path.normpath(r)) for r in a.runs)}；"
             f"参考解（generative-sim-bmk s8）在 manifest 的 {tot['layouts_in_manifest']} 个 layout 里成功 {tot['ref_ok_layouts']} 个。", "",
             "| 任务 | 有效 / 回合 | 成功 | 参考解成功的 layout | 结束原因 |", "|---|---|---|---|---|"]
    for tid, t in tasks.items():
        lines.append(f"| {tid} | {t['valid']} / {t['episodes']} | {t['success']} | {t['ref_ok']} | "
                     + ", ".join(f"{k} {n}" for k, n in t["end_reasons"].items()) + " |")
    bad = [r for r in rows if not r["valid"]]
    if bad:
        lines += ["", "无效回合（不计入成功率）：", ""] + [f"- {r['task']}：{r.get('error')}" for r in bad]
    md = "\n".join(lines) + "\n"
    print(md)
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        json.dump(out, open(os.path.join(a.out, "summary.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        open(os.path.join(a.out, "summary.md"), "w", encoding="utf-8").write(md)
        print(f"→ {os.path.join(a.out, 'summary.md')}、summary.json")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(prog="bmk_package")
    sub = ap.add_subparsers(dest="cmd", required=True)
    i = sub.add_parser("install")
    i.add_argument("package")
    i.add_argument("--repo", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    i.add_argument("--genie-sim", required=True)
    i.add_argument("--assets", required=True)
    i.add_argument("--record", help="把装进去的顶层目录写进这个文件（每行一个）")
    s = sub.add_parser("summary")
    s.add_argument("runs", nargs="+")
    s.add_argument("--manifest", required=True)
    s.add_argument("--code", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    s.add_argument("--out")
    g = sub.add_parser("is-generated")
    g.add_argument("manifest")
    g.add_argument("--code", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    a = ap.parse_args(argv)
    return {"install": install, "summary": summary, "is-generated": is_generated}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
