#!/usr/bin/env python3
"""generative-sim-bmk 评测包：装到这台机器、检查能不能加载、跑完后汇总成功率。只用标准库（check 的 USD 依赖检查用 pxr，有就用）。

四种格式（BMK_PACKAGE.json format）——四种机器人 × 夹爪 / 灵巧手：
  bmkgen-eval/1        智元 G2（genie_sim 跑）：90d 夹爪（默认），或灵巧手 Sharpa / Wuji（genie 机器人配置
                       G2_crsB_90d_sharpa_wbc.json / G2_crsB_90d_wuji_wbc.json，在 genie_sim_maxinsights 里；机器人 USD 由
                       bmk-robot-agibot-g2 的脚本生成到 ASSETS_DIR/robot/G2_crsB_sharpa、G2_crsB_wuji_pinch）
  bmkgen-eval-g1/1     宇树 G1 + Dex1 夹爪（tools/g1/run_episode.py，纯 Isaac Sim + unitree_g1_loco）
  bmkgen-eval-r1pro/1  星海图 R1 Pro：自带夹爪（默认，configs/r1pro_gripper.json，robot/galaxea_r1pro/r1pro_gripper.usda）
                       或 Wuji 灵巧手（configs/r1pro_hand.json，r1pro_wuji.usda）；tools/r1pro/run_episode.py --hand-cfg +
                       bmk/adapters/isaac_r1pro.py；机器人 USD 由 bmk-robot-galaxea-r1pro tools/build_r1pro_wuji.py [--ee gripper] 生成
  bmkgen-eval-panda/1  Franka Panda + Franka Hand：桌面安装 / 落地立柱（configs/panda.json，robot/franka_panda/panda.usda）
                       或 PandaOmron 移动底盘（configs/panda_omron.json，panda_omron.usda）；tools/panda/run_episode.py
                       --robot-cfg + bmk/adapters/isaac_panda.py；机器人 USD 由 bmk-robot-franka-panda
                       tools/build_panda_urdf.py + tools/build_panda_usd.py 生成


generative-sim-bmk（https://github.com/yelin2026/generative-sim-bmk）的 `python -m bmkgen.cli export <项目>` 产出一个评测包：
  BMK_PACKAGE.json   包说明：项目、任务和 layout 数、参考解成功率、机器人、本机必须已有的基础资产（requires）
  SHA256SUMS         包内每个文件的 sha256
  repo/configs/bmkgen/<项目>/manifest.json、cards/*.yaml、contract.yaml   → 装进本仓库（路径相对仓库根目录）
  genie_sim/...                       genie_sim 任务文件（bmkgen_<项目>_*）  → 装进站点的 GENIE_SIM_DIR
  genie_sim_assets/bmkgen_out/<项目>/  任务场景 USD、物体的物理覆盖层        → 装进站点的 ASSETS_DIR（容器里 /geniesim_assets）
  genie_sim_registry/robot_init_states.block.py   genie_sim 任务登记表里这个项目的一段（每个任务的机器人初始状态）
                                      → 拼进 GENIE_SIM_DIR 的 robot_init_states.py（同名的旧段先删，其他行不动）

  python3 tools/bmk_package.py install <包.tar.gz 或解开的目录> --repo <本仓库> --genie-sim <GENIE_SIM_DIR> --assets <ASSETS_DIR>
  python3 tools/bmk_package.py check <包.tar.gz 或解开的目录> [--repo ..] [--genie-sim ..] [--assets ..] [--validate] [--json f]
      不装、只检查这个包在这台机器上能不能加载：校验和、格式、manifest / 判定卡 / 资产契约、场景 USD 和它引用的文件
      （装进去之后的位置）、机器人（genie 机器人配置 + 机器人 USD，或 G1 / R1 Pro 的 runner）、--validate 再用
      bmk.cli validate 编译每张判定卡。退出码 0 = 全部通过
  G1 / R1 Pro 包：repo/ 下的 configs/ 装进本仓库，repo/ 里附带的 runner 副本只在本仓库没有该文件时才装（不覆盖更新的
  runner）；ref/（参考解计划）装到 configs/bmkgen/<项目>/ref/；genie_sim_assets/ 装进 ASSETS_DIR。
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
FORMATS = {"bmkgen-eval/1": "genie", "bmkgen-eval-g1/1": "g1", "bmkgen-eval-r1pro/1": "r1pro",
           "bmkgen-eval-panda/1": "panda"}   # 格式 -> 怎么跑
PARTS = (("repo", "repo"), ("genie_sim", "genie_sim"), ("genie_sim_assets", "assets"))   # 包里的目录 -> 装到哪
# 本仓库里要有的 runner 文件（G1 / R1 Pro 的回合不走 genie_sim）
RUNNER_FILES = {"g1": ["tools/g1/run_episode.py", "bmk/adapters/isaac_g1.py"],
                "r1pro": ["tools/r1pro/run_episode.py", "bmk/adapters/isaac_r1pro.py"],
                "panda": ["tools/panda/run_episode.py", "bmk/adapters/isaac_panda.py"]}   # + the manifest's hand_cfg
ROBOT_CFG_REL = "source/geniesim_benchmark/src/geniesim_benchmark/app/robot_cfg"   # genie 机器人配置（GENIE_SIM_DIR 下）
RUN_HINT = {
    "genie": "MANIFEST={man} bash tools/bmk.sh run \"<截止时间>\" [任务过滤正则]",
    "g1": "MANIFEST={man} bash tools/g1/a2a/devbox_batch.sh …；单个 layout：BMK_SPEC=<spec> BMK_CONTRACT=<contract> "
          "BMK_BINDINGS='<bindings json>' python3 tools/g1/run_episode.py --task <task> --scene /geniesim_assets/<scene_usd> "
          "--base floating --policy <host:port>（字段见 manifest）",
    "r1pro": "每个 layout：BMK_SPEC=<spec> BMK_CONTRACT=<contract> BMK_BINDINGS='<bindings json>' python3 tools/r1pro/run_episode.py "
             "--task <task> --scene /geniesim_assets/<scene_usd> --hand-cfg <hand_cfg> --policy <host:port> --max-s <t_max_steps / control_hz>"
             "（字段见 manifest {man}；参考解：bmk-robot-galaxea-r1pro tools/r1pro_episode.sh）",
    "panda": "每个 layout：BMK_SPEC=<spec> BMK_CONTRACT=<contract> BMK_BINDINGS='<bindings json>' python3 tools/panda/run_episode.py "
             "--task <task> --scene /geniesim_assets/<scene_usd> --robot-cfg <hand_cfg> --policy <host:port> --max-s <t_max_steps / control_hz>"
             "（字段见 manifest {man}；参考解：bmk-robot-franka-panda tools/panda_episode.sh）",
}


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
        kind = FORMATS.get(info.get("format"))
        if kind is None:
            print(f"不认识的评测包格式 {info.get('format')}（这里认 {', '.join(FORMATS)}）", file=sys.stderr)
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
            if kind != "genie" and part == "repo":
                n = _install_repo_part(src, dest[key])
            else:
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
        if kind != "genie" and os.path.isdir(os.path.join(root, "ref")):     # 参考解计划，manifest 的 plan 相对它
            rd = os.path.join(a.repo, os.path.dirname(info["manifest"]), "ref")
            shutil.copytree(os.path.join(root, "ref"), rd, dirs_exist_ok=True)
            print(f"  ref/ → {rd}")
        if a.record:
            os.makedirs(os.path.dirname(os.path.abspath(a.record)), exist_ok=True)
            open(a.record, "w").write("\n".join(done) + "\n")
        miss = [r for r in info.get("requires", []) if not os.path.exists(r if os.path.isabs(r) else os.path.join(a.assets, r))]
        man = info["manifest"]
        nl = info.get("layouts", "?")
        nl = len(nl) if isinstance(nl, list) else nl
        print(f"装好了：{info['project']}，{info.get('tasks') or info.get('task_id') or '?'} 个任务 / {nl} 个 layout，参考解 {info.get('ref_success', '?')}，"
              f"机器人 {info.get('platform') or info.get('robot')}；manifest {man}")
        if miss:
            print(f"缺 {len(miss)} 个基础资产（任务场景引用、不在包里，应在 {a.assets} 下）：", file=sys.stderr)
            for r in miss[:20]:
                print(f"    {r}", file=sys.stderr)
            return 3
        print("跑：" + RUN_HINT[kind].format(man=man))
        if kind == "genie":
            print(f"汇总：MANIFEST={man} bash tools/bmk.sh report <名字> <run_id>")
        return 0
    finally:
        if tmp:
            shutil.rmtree(tmp, ignore_errors=True)


def _install_repo_part(src: str, repo: str) -> int:
    """G1 / R1 Pro 包的 repo/：configs/bmkgen/ 照装（覆盖同名）；附带的 runner / adapter / 手部配置副本只在本仓库没有时装
    （本仓库的更新，不拿导出时的旧副本覆盖）。返回装进去的文件数"""
    n = 0
    for d, _, fs in os.walk(src):
        for f in fs:
            s = os.path.join(d, f)
            rel = os.path.relpath(s, src)
            t = os.path.join(repo, rel)
            if not rel.startswith(os.path.join("configs", "bmkgen") + os.sep) and os.path.exists(t):
                continue
            os.makedirs(os.path.dirname(t), exist_ok=True)
            shutil.copy2(s, t)
            n += 1
    return n


CTR_ASSETS = "/geniesim_assets"     # 场景 USD 里的绝对路径是容器里的资产根


def _usd_deps(path: str, roots, limit: int = 4000):
    """(ok, 说明)：用 pxr 逐层打开 USD 的组合依赖（sublayer / reference / payload），/geniesim_assets/... 依次映射到
    roots（包里的 genie_sim_assets、ASSETS_DIR），相对路径相对所在层；列出打不开的。没有 pxr 时 (None, ...)"""
    try:
        from pxr import Sdf
    except Exception:  # noqa: BLE001 - 标准库环境：跳过
        return None, "没有 pxr，跳过 USD 依赖检查"

    def resolve(dep, base):
        if dep.startswith(CTR_ASSETS + "/"):
            rel = dep[len(CTR_ASSETS) + 1:]
            for r in roots:
                q = os.path.join(r, rel)
                if os.path.exists(q):
                    return q
            return None
        q = dep if os.path.isabs(dep) else os.path.normpath(os.path.join(os.path.dirname(base), dep))
        if os.path.exists(q):
            return q
        if not os.path.isabs(dep):      # 包里的层：相对引用按装进 ASSETS_DIR 后的位置再找一次
            for r0 in roots:
                if base.startswith(r0.rstrip("/") + "/"):
                    for r in roots:
                        q = os.path.normpath(os.path.join(os.path.dirname(os.path.join(r, os.path.relpath(base, r0))), dep))
                        if os.path.exists(q):
                            return q
        return None
    seen, todo, bad = set(), [path], []
    while todo and len(seen) < limit:
        f = todo.pop()
        if f in seen:
            continue
        seen.add(f)
        try:
            layer = Sdf.Layer.FindOrOpen(f)
        except Exception as e:  # noqa: BLE001
            bad.append(f"{f}: {type(e).__name__}")
            continue
        if layer is None:
            bad.append(f)
            continue
        for dep in layer.GetCompositionAssetDependencies():
            if not dep or dep.endswith(".mdl"):            # MDL 由 Isaac 的搜索路径解析
                continue
            q = resolve(dep, f)
            if q is None:
                bad.append(dep)
            elif q.endswith((".usd", ".usda", ".usdc", ".usdz")):
                todo.append(q)
    return (not bad), (f"{len(seen)} 个 USD 文件" + (f"，打不开 {len(bad)} 个：{sorted(set(bad))[:3]}" if bad else ""))


def check(a) -> int:
    """不安装，检查一个评测包在这台机器上能否加载（见文件头）"""
    tmp = None
    if os.path.isdir(a.package):
        root = a.package
    else:
        tmp = tempfile.mkdtemp(prefix="bmkpkg_")
        root = _extract(a.package, tmp)
    rows = []

    def row(name, ok, detail=""):
        rows.append({"check": name, "ok": ok, "detail": detail})
        print(f"  [{'OK ' if ok else ('-- ' if ok is None else 'BAD')}] {name}{'：' + detail if detail else ''}")
    try:
        info = json.load(open(os.path.join(root, "BMK_PACKAGE.json"), encoding="utf-8"))
        kind = FORMATS.get(info.get("format"))
        print(f"{info.get('project')}（{info.get('format')}，机器人 {info.get('platform') or info.get('robot')}）")
        row("格式", kind is not None, info.get("format", ""))
        if kind is None:
            return 2
        bad = verify(root)
        row("SHA256SUMS", not bad, f"{len(bad)} 个不对：{bad[:3]}" if bad else "")
        man_rel = info["manifest"]
        mp = os.path.join(root, "repo", man_rel)
        man = json.load(open(mp, encoding="utf-8")) if os.path.isfile(mp) else []
        row("manifest", bool(man), f"{man_rel}，{len(man)} 个 layout")

        def in_pkg_or(rel_repo):        # 包里 repo/<rel>，否则本仓库
            p = os.path.join(root, "repo", rel_repo)
            return p if os.path.exists(p) else os.path.join(a.repo, rel_repo)

        def asset(rel):                 # 场景 / 资产：包里 genie_sim_assets/<rel>，否则 ASSETS_DIR
            rel = rel.replace("/geniesim_assets/", "", 1) if rel.startswith("/geniesim_assets/") else rel
            p = os.path.join(root, "genie_sim_assets", rel)
            return p if os.path.exists(p) else os.path.join(a.assets, rel)
        cards = sorted({m.get("spec") for m in man if m.get("spec")})
        miss = [c for c in cards if not os.path.isfile(in_pkg_or(c))]
        row("判定卡", not miss, f"{len(cards)} 张" + (f"，缺 {miss[:3]}" if miss else ""))
        cons = sorted({m.get("contract") for m in man if m.get("contract")})
        miss = [c for c in cons if not os.path.isfile(in_pkg_or(c))]
        row("资产契约", not miss, f"{len(cons)} 个" + (f"，缺 {miss[:3]}" if miss else ""))
        if a.validate and cards:
            import subprocess
            fails = []
            for c in cards:
                r = subprocess.run([a.validate_python or sys.executable, "-m", "bmk.cli", "validate", in_pkg_or(c)], cwd=a.repo,
                                   capture_output=True, text=True)
                if r.returncode != 0:
                    fails.append(f"{os.path.basename(c)}: {(r.stderr or r.stdout).strip().splitlines()[-1:]}")
            row("判定卡 validate（bmk.cli）", not fails, "; ".join(fails)[:300])
        req = info.get("requires") or []
        miss = [r for r in req if not os.path.exists(r if os.path.isabs(r) else os.path.join(a.assets, r))]
        row("基础资产 requires", not miss, f"{len(req)} 个" + (f"，ASSETS_DIR 下缺 {miss[:3]}" if miss else ""))
        if kind == "genie":
            tdir = os.path.join(root, "genie_sim", "source/geniesim_benchmark/src/geniesim_benchmark/benchmark/config/eval_tasks")
            tasks = sorted(glob.glob(os.path.join(tdir, "*.json")))
            row("genie 任务文件", bool(tasks), f"{len(tasks)} 个")
            cfgs = sorted({(json.load(open(t, encoding="utf-8")).get("robot") or {}).get("robot_cfg") for t in tasks} - {None})
            for c in cfgs:
                cp = os.path.join(a.genie_sim, ROBOT_CFG_REL, c)
                ok = os.path.isfile(cp)
                row(f"genie 机器人配置 {c}", ok, "" if ok else f"{cp} 不存在（genie_sim_maxinsights 要 >= ae3bd24）")
                if ok:
                    usd = (json.load(open(cp, encoding="utf-8")).get("robot") or {}).get("robot_usd")
                    if usd:
                        up = os.path.join(a.assets, usd)
                        row(f"机器人 USD {usd}", os.path.isfile(up), "" if os.path.isfile(up) else
                            f"ASSETS_DIR 下没有（灵巧手：bmk-robot-agibot-g2 tools/build_g2_*.py 生成）")
            scenes = sorted({json.load(open(t, encoding="utf-8")).get("scene", {}).get("scene_usd", "") for t in tasks} - {""})
        else:
            need = RUNNER_FILES[kind] + sorted({m["hand_cfg"] for m in man if m.get("hand_cfg")} or
                                               ({"configs/r1pro_hand.json"} if kind == "r1pro" else
                                                {"configs/panda.json"} if kind == "panda" else set()))
            miss = [f for f in need if not os.path.isfile(in_pkg_or(f))]
            row(f"{kind} runner", not miss, ", ".join(need) + (f"；缺 {miss}" if miss else ""))
            scenes = sorted({m.get("scene_usd", "") for m in man} - {""})
            plans = [m.get("plan") for m in man if m.get("plan")]
            miss = [p for p in plans if not os.path.isfile(os.path.join(root, p))]
            row("参考解计划 ref/", not miss, f"{len(plans)} 个" + (f"，缺 {miss[:3]}" if miss else ""))
        miss = [s for s in scenes if not os.path.isfile(asset(s))]
        row("场景 USD", bool(scenes) and not miss, f"{len(scenes)} 个" + (f"，缺 {miss[:3]}" if miss else ""))
        if scenes and not miss and not a.no_usd:
            ok, why = _usd_deps(asset(scenes[0]), [os.path.join(root, "genie_sim_assets"), a.assets])
            row(f"USD 依赖（{os.path.basename(scenes[0])}）", ok, why)
        bad_rows = [r for r in rows if r["ok"] is False]
        print(f"→ {'能加载' if not bad_rows else f'{len(bad_rows)} 项没过'}；跑法：" + RUN_HINT[kind].format(man=man_rel))
        if a.json:
            json.dump({"project": info.get("project"), "format": info.get("format"), "ok": not bad_rows, "checks": rows},
                      open(a.json, "w", encoding="utf-8"), ensure_ascii=False, indent=1)
        return 0 if not bad_rows else 1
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
    c = sub.add_parser("check")
    c.add_argument("package")
    c.add_argument("--repo", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    c.add_argument("--genie-sim", default=os.environ.get("GENIE_SIM_DIR") or os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "genie_sim_maxinsights"))
    c.add_argument("--assets", default=os.environ.get("ASSETS_DIR", "/geniesim_assets"))
    c.add_argument("--validate", action="store_true", help="bmk.cli validate 每张判定卡")
    c.add_argument("--validate-python", help="跑 bmk.cli validate 的 python（要有 jsonschema、yaml；缺省同本 python）")
    c.add_argument("--no-usd", action="store_true", help="不做 pxr 的 USD 依赖检查")
    c.add_argument("--json")
    s = sub.add_parser("summary")
    s.add_argument("runs", nargs="+")
    s.add_argument("--manifest", required=True)
    s.add_argument("--code", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    s.add_argument("--out")
    g = sub.add_parser("is-generated")
    g.add_argument("manifest")
    g.add_argument("--code", default=os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    a = ap.parse_args(argv)
    return {"install": install, "check": check, "summary": summary, "is-generated": is_generated}[a.cmd](a)


if __name__ == "__main__":
    sys.exit(main())
