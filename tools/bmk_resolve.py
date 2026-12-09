"""BMK=<项目名|latest|评测包路径>：找到 generative-sim-bmk 的评测包，判断要不要装，给出 MANIFEST（tools/bmk.sh 调用）。

默认目录（BMK_PACKAGES，默认 <资产根目录>/bmk_packages）：generative-sim-bmk 的 `bmkgen.cli export`（验收结束时自动做）
把评测包放到 <默认目录>/<项目名>/eval_package/（解开的目录）和 <项目名>/eval_package_<项目名>.tar.gz。

    python3 tools/bmk_resolve.py resolve <BMK> --packages DIR --state DIR   # 打印一行：<包路径> <MANIFEST> <1=要装|0>
    python3 tools/bmk_resolve.py mark <包路径> --state DIR                   # 装好后记下（同一个包不再重装）
    python3 tools/bmk_resolve.py list --packages DIR                         # 默认目录里有哪些 BMK
"""
import argparse
import hashlib
import json
import sys
import tarfile
from pathlib import Path


def _info(pkg: Path) -> dict:
    """BMK_PACKAGE.json of a package dir or .tar.gz"""
    if pkg.is_dir():
        return json.loads((pkg / "BMK_PACKAGE.json").read_text())
    with tarfile.open(pkg) as t:
        m = next(m for m in t.getmembers() if m.name.rstrip("/").endswith("BMK_PACKAGE.json"))
        return json.loads(t.extractfile(m).read())


def _sha(pkg: Path) -> str:
    h = hashlib.sha256()
    if pkg.is_dir():
        for n in ("BMK_PACKAGE.json", "SHA256SUMS"):
            f = pkg / n
            h.update(f.read_bytes() if f.exists() else b"")
    else:
        h.update(pkg.read_bytes())
    return h.hexdigest()[:16]


def find(bmk: str, packages: Path) -> Path:
    p = Path(bmk).expanduser()
    if p.exists():                                     # 用户直接给的评测包（目录或 .tar.gz）
        if p.is_dir() and not (p / "BMK_PACKAGE.json").exists() and (p / "eval_package").is_dir():
            p = p / "eval_package"                     # 给的是 <默认目录>/<项目> 或 generative-sim-bmk 的输出目录
        return p.resolve()
    if bmk == "latest":
        c = sorted(packages.glob("*/eval_package/BMK_PACKAGE.json"), key=lambda f: f.stat().st_mtime)
        if not c:
            raise FileNotFoundError(f"默认目录 {packages} 里没有评测包")
        return c[-1].parent
    d = packages / bmk / "eval_package"
    if not (d / "BMK_PACKAGE.json").exists():
        have = sorted(x.parent.parent.name for x in packages.glob("*/eval_package/BMK_PACKAGE.json"))
        raise FileNotFoundError(f"默认目录 {packages} 里没有 {bmk}（有：{', '.join(have) or '无'}）")
    return d


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("resolve")
    r.add_argument("bmk")
    r.add_argument("--packages", required=True)
    r.add_argument("--state", required=True)
    m = sub.add_parser("mark")
    m.add_argument("pkg")
    m.add_argument("--state", required=True)
    ls = sub.add_parser("list")
    ls.add_argument("--packages", required=True)
    a = ap.parse_args(argv)
    if a.cmd == "list":
        rows = sorted(Path(a.packages).glob("*/eval_package/BMK_PACKAGE.json"), key=lambda f: f.stat().st_mtime)
        if not rows:
            print(f"默认目录 {a.packages} 里没有评测包")
        for f in rows:
            i = json.loads(f.read_text())
            print(f"{f.parent.parent.name:40s} {i.get('created', '?'):20s} 任务 {i.get('tasks', '?')}  layout {i.get('layouts', '?')}  "
                  f"参考解 {i.get('ref_success', '?')}  {f.parent}")
        return 0
    try:
        pkg = find(a.bmk, Path(a.packages)) if a.cmd == "resolve" else Path(a.pkg).resolve()
        info = _info(pkg)
    except (FileNotFoundError, StopIteration, OSError, ValueError, tarfile.TarError) as e:
        print(f"bmk_resolve: {e}", file=sys.stderr)
        return 1
    state = Path(a.state)
    mark = state / f"{info.get('project', pkg.name)}.sha"
    if a.cmd == "mark":
        state.mkdir(parents=True, exist_ok=True)
        mark.write_text(_sha(pkg) + "\n")
        return 0
    need = not (mark.exists() and mark.read_text().strip() == _sha(pkg))
    print(f"{pkg} {info['manifest']} {int(need)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
