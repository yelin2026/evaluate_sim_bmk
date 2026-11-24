"""Asset / version freezing for kosmo BMK episodes (BMK 6).

A manifest pins every file the task USDs depend on (scene, objects, robot, task USDs and their
sidecar plan json) by sha256, plus the simulator version and the code commit, so an eval can
refuse to run (or flag its results) when anything drifted.

    # generate (dependency discovery needs pxr -> run with Isaac's python in the container)
    /isaac-sim/python.sh -m bmk.manifest generate --assets-root /geniesim_assets \
        --tasks 'background/kosmo_appliances/tasks/*/L*.usda' --out configs/bmk_manifest.json

    # verify (plain python, works on the host or in the container; exit 0 = match)
    python3 -m bmk.manifest verify configs/bmk_manifest.json --assets-root /home/yelin/codes/genie_sim_assets

    # from code, at eval start
    from bmk.manifest import verify
    ok, report = verify("configs/bmk_manifest.json", assets_root=...)

Files are stored relative to --assets-root, so the same manifest checks the host path
(/home/yelin/codes/genie_sim_assets) and the container mount (/geniesim_assets).
Verification is cached by (path, size, mtime_ns) in ~/.cache/bmk_manifest_hashes.json, so the
second check of an unchanged tree takes ~1 s instead of re-hashing ~0.7 GB.
"""
from __future__ import annotations

import argparse
import datetime as _dt
import glob
import hashlib
import json
import os
import subprocess
import sys

SCHEMA = 1
CACHE = os.path.expanduser("~/.cache/bmk_manifest_hashes.json")
ISAAC_VERSION_FILES = ["/isaac-sim/VERSION"]


# ------------------------------------------------------------------ hashing
def _load_cache() -> dict:
    try:
        return json.load(open(CACHE))
    except Exception:
        return {}


def _save_cache(c: dict) -> None:
    try:
        os.makedirs(os.path.dirname(CACHE), exist_ok=True)
        tmp = CACHE + f".{os.getpid()}"
        json.dump(c, open(tmp, "w"))
        os.replace(tmp, CACHE)
    except Exception:
        pass


def sha256_file(path: str, cache: dict | None = None) -> str:
    st = os.stat(path)
    key = f"{os.path.realpath(path)}|{st.st_size}|{st.st_mtime_ns}"
    if cache is not None and key in cache:
        return cache[key]
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for b in iter(lambda: f.read(1 << 20), b""):
            h.update(b)
    d = h.hexdigest()
    if cache is not None:
        cache[key] = d
    return d


# ------------------------------------------------------------------ dependency discovery
def usd_dependencies(usd_path: str) -> set[str]:
    """All files a USD needs: sublayers, references, payloads, textures/asset attributes (recursive)."""
    from pxr import UsdUtils
    layers, assets, unresolved = UsdUtils.ComputeAllDependencies(usd_path)
    out = {os.path.realpath(lyr.realPath) for lyr in layers if lyr.realPath}
    out |= {os.path.realpath(a) for a in assets if a}
    # files inside a .usdz resolve as "pkg.usdz[inner]" -> keep the package itself
    out = {p.split("[", 1)[0] for p in out}
    if unresolved:
        print(f"[manifest] WARNING {usd_path}: {len(unresolved)} unresolved asset paths, e.g. {list(unresolved)[:3]}",
              file=sys.stderr)
    return {p for p in out if os.path.isfile(p)}


def sidecars(usd_path: str) -> set[str]:
    """Non-USD files the task scripts read next to a task USD (e.g. L0_plan.json)."""
    stem = os.path.splitext(usd_path)[0]
    return {p for p in glob.glob(stem + "_*.json") if os.path.isfile(p)}


# ------------------------------------------------------------------ environment
def _git(repo: str, *a: str) -> str:
    try:
        return subprocess.check_output(["git", "-C", repo, *a], stderr=subprocess.DEVNULL, text=True).strip()
    except Exception:
        return ""


def machine() -> dict:
    """Host facts that may matter for cross-machine reproducibility (see docs/bmk6_reproducibility.md)."""
    import platform
    m = {"hostname": os.environ.get("BMK_HOSTNAME") or platform.node(), "arch": platform.machine()}
    try:
        for line in open("/proc/cpuinfo"):
            if line.startswith("model name"):
                m["cpu"] = line.split(":", 1)[1].strip()
                break
    except OSError:
        pass
    try:
        out = subprocess.check_output(["nvidia-smi", "--query-gpu=name,driver_version", "--format=csv,noheader"],
                                      stderr=subprocess.DEVNULL, text=True, timeout=10)
        m["gpus"] = sorted({ln.strip() for ln in out.splitlines() if ln.strip()})
    except Exception:
        pass
    return m


def environment(repo: str | None = None) -> dict:
    env = {}
    for f in ISAAC_VERSION_FILES:
        if os.path.isfile(f):
            env["isaac_sim_version"] = open(f).read().strip()
    if os.environ.get("BMK_ISAAC_VERSION"):  # host-side verify: the wrapper reads it from the container
        env["isaac_sim_version"] = os.environ["BMK_ISAAC_VERSION"].strip()
    image = os.environ.get("BMK_CONTAINER_IMAGE")  # set by the host wrapper (docker inspect)
    if image:
        env["container_image"] = image
    commit = os.environ.get("BMK_CODE_COMMIT") or (_git(repo, "rev-parse", "HEAD") if repo else "")
    if commit:  # the container copy has no .git, so the host wrapper passes the commit in
        env["code_commit"] = commit
    return env


# ------------------------------------------------------------------ generate / verify
def generate(assets_root: str, tasks: list[str], repo: str | None = None, extra: list[str] | None = None) -> dict:
    root = os.path.realpath(assets_root)
    task_files = sorted({os.path.realpath(p) for pat in tasks for p in glob.glob(os.path.join(root, pat))})
    if not task_files:
        raise SystemExit(f"no task USDs matched {tasks} under {root}")
    deps: dict[str, set[str]] = {}
    for t in task_files:
        deps[t] = usd_dependencies(t) | sidecars(t) | {t}
    for pat in extra or []:
        for p in glob.glob(os.path.join(root, pat), recursive=True):
            if os.path.isfile(p):
                deps.setdefault("extra", set()).add(os.path.realpath(p))
    allf = sorted(set().union(*deps.values()))
    outside = [p for p in allf if not p.startswith(root + os.sep)]
    if outside:
        raise SystemExit(f"dependencies outside assets root {root}: {outside[:5]}")
    cache = _load_cache()
    files = {}
    for p in allf:
        files[os.path.relpath(p, root)] = {"sha256": sha256_file(p, cache), "size": os.path.getsize(p)}
    _save_cache(cache)
    rel = lambda p: os.path.relpath(p, root)  # noqa: E731
    return {
        "schema": SCHEMA,
        "created": _dt.datetime.now(_dt.timezone.utc).isoformat(timespec="seconds"),
        "assets_root_at_creation": root,
        "environment": environment(repo),
        "machine": machine(),
        "tasks": {rel(t): sorted(rel(p) for p in deps[t]) for t in task_files},
        "files": files,
        "total_bytes": sum(f["size"] for f in files.values()),
    }


def verify(manifest, assets_root: str, check_env: bool = True, repo: str | None = None,
           tasks: list[str] | None = None, strict_machine: bool = False) -> tuple[bool, dict]:
    """Return (ok, report). `tasks` limits the check to the files those task USDs need."""
    m = json.load(open(manifest)) if isinstance(manifest, str) else manifest
    root = os.path.realpath(assets_root)
    names = set(m["files"])
    if tasks:
        names = set()
        for t in tasks:
            if t not in m["tasks"]:
                return False, {"error": f"task {t} not in manifest"}
            names |= set(m["tasks"][t])
    cache = _load_cache()
    rep = {"missing": [], "changed": [], "checked": 0, "env": {}}
    for n in sorted(names):
        p = os.path.join(root, n)
        if not os.path.isfile(p):
            rep["missing"].append(n)
            continue
        want = m["files"][n]
        if os.path.getsize(p) != want["size"] or sha256_file(p, cache) != want["sha256"]:
            rep["changed"].append(n)
        rep["checked"] += 1
    _save_cache(cache)
    if check_env:
        now = environment(repo)
        for k, v in m.get("environment", {}).items():
            if k == "code_commit":
                continue  # code drift is reported, not fatal: the commit is recorded with every result
            if k in now and now[k] != v:
                rep["env"][k] = {"manifest": v, "now": now[k]}
        if repo and m.get("environment", {}).get("code_commit"):
            rep["code_commit"] = {"manifest": m["environment"]["code_commit"], "now": now.get("code_commit")}
    if check_env and m.get("machine"):
        now_m = machine()
        diff = {k: {"manifest": v, "now": now_m.get(k)} for k, v in m["machine"].items()
                if k not in ("hostname",) and now_m.get(k) is not None and now_m.get(k) != v}
        if diff:
            rep["machine"] = diff     # reported, not fatal (strict_machine=True makes it fatal)
    ok = not rep["missing"] and not rep["changed"] and not rep["env"]
    if strict_machine and rep.get("machine"):
        ok = False
    return ok, rep


def main(argv=None):
    ap = argparse.ArgumentParser(prog="bmk.manifest")
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("generate")
    g.add_argument("--assets-root", required=True)
    g.add_argument("--tasks", nargs="+", required=True, help="globs relative to assets root")
    g.add_argument("--extra", nargs="*", default=[], help="extra globs to pin (relative to assets root)")
    g.add_argument("--repo", default=None, help="code repo to record HEAD of")
    g.add_argument("--out", required=True)
    v = sub.add_parser("verify")
    v.add_argument("manifest")
    v.add_argument("--assets-root", required=True)
    v.add_argument("--task", action="append", help="only check files of this task USD (rel. path); repeatable")
    v.add_argument("--no-env", action="store_true")
    v.add_argument("--repo", default=None)
    v.add_argument("--strict-machine", action="store_true", help="fail when CPU/GPU model differs from the manifest")
    a = ap.parse_args(argv)
    if a.cmd == "generate":
        m = generate(a.assets_root, a.tasks, repo=a.repo, extra=a.extra)
        os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
        json.dump(m, open(a.out, "w"), indent=1, sort_keys=True)
        print(f"[manifest] {len(m['tasks'])} tasks, {len(m['files'])} files, {m['total_bytes'] / 1e6:.1f} MB -> {a.out}")
        print(f"[manifest] environment {m['environment']}")
        return 0
    ok, rep = verify(a.manifest, a.assets_root, check_env=not a.no_env, repo=a.repo, tasks=a.task,
                     strict_machine=a.strict_machine)
    print(json.dumps(rep, indent=1, ensure_ascii=False))
    print("[manifest] OK" if ok else "[manifest] MISMATCH")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
