"""判断一个回合是否有效：无效回合（仿真崩溃、推理服务断连 / 出错、初始化没摆好）不计入成绩，应当重跑。

被测模型自己的失败（够不着、抓错、超时被 StepOut 判负、回复解析不了……）都算有效回合，照常计分，不重跑。

  python3 -m bmk.validity <钩子输出目录> <推理服务工作目录>      # 打印结论并写 <工作目录>/validity.json；有效退出 0，无效退出 2

判据（任一条成立即无效，原因都记下来，重复的合并计数）：
- 开跑前探测：被测模型服务连不上（tools/agent_bench.sh 写 preflight_failed，仿真不启动）。
- 仿真：钩子没写出 result.json（进程崩溃 / 被杀）；仿真命令超时（退出码 124）；回合因异常终止且不是逆解不收敛
  （逆解不收敛是被测模型给了够不着的位姿，算它自己的失败）。
- 推理服务：回合结束前服务进程已经退出；服务日志里有未捕获的 Traceback；转接层记了 service_error / wam_error /
  bad_state；Agent 调模型时 claude 进程非零退出（API 故障、额度、网络）。
- 初始化：钩子按规格卡摆的前置状态核对不过（result.json 的 valid = false）。
"""
import json
import sys
from pathlib import Path
from typing import Optional

SERVICE_EVENTS = {"service_error", "wam_error", "bad_state"}
LOGS = ("agent_log.jsonl", "pi05_log.jsonl", "wam_log.jsonl")
IK_MARKERS = ("IKConvergenceError", "did not converge")


def _read_int(p: Path) -> Optional[int]:
    try:
        return int(p.read_text().strip())
    except (OSError, ValueError):
        return None


def find_result(hook_dir: Path) -> Optional[Path]:
    """钩子把 result.json 写在 <钩子输出目录>/<Genie Sim 回合目录>/ 下（也兼容直接写在钩子输出目录）。"""
    if (hook_dir / "result.json").exists():
        return hook_dir / "result.json"
    found = sorted(hook_dir.glob("*/result.json"))
    return found[-1] if found else None


def _jsonl(p: Path):
    try:
        with open(p, encoding="utf-8") as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        yield json.loads(line)
                    except json.JSONDecodeError:
                        continue
    except OSError:
        return


def classify(hook_dir, work_dir) -> dict:
    hook_dir, work_dir = Path(hook_dir), Path(work_dir)
    reasons = []

    def bad(kind, msg):
        reasons.append({"kind": kind, "reason": msg})

    # ---- 开跑前探测：被测模型服务连不上，仿真根本没启动 ----
    pre = work_dir / "preflight_failed"
    if pre.exists():
        bad("service", "开跑前探测：" + pre.read_text(encoding="utf-8", errors="replace").strip()[:200])
        return _summary(reasons, None, None)

    # ---- 仿真 ----
    rc = _read_int(work_dir / "sim_rc")
    if rc == 124:
        bad("sim", "仿真命令超时（SIM_TIMEOUT）被杀")
    res_path = find_result(hook_dir)
    res = None
    if res_path is None:
        bad("sim", f"钩子没写出 result.json（仿真崩溃或被杀{'，退出码 %s' % rc if rc not in (None, 0) else ''}）")
    else:
        try:
            res = json.loads(res_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError) as e:
            bad("sim", f"result.json 读不了：{type(e).__name__}")
    if res is not None:
        for err in res.get("errors") or []:
            if str(err).startswith("回合异常终止") and not any(m in str(err) for m in IK_MARKERS):
                bad("sim", str(err)[:300])
        if res.get("valid") is False:
            bad("init", "前置状态核对没通过（规格卡 init）")
        plat = res.get("platform") or {}
        if "error" in plat:
            bad("sim", f"读 Genie Sim 检查树出错：{plat['error']}")

    # ---- 推理服务 ----
    if _read_int(work_dir / "server_alive") == 0:
        bad("service", "回合结束前推理服务进程已经退出")
    try:
        log = (work_dir / "server.log").read_text(encoding="utf-8", errors="replace")
    except OSError:
        log = ""
    if "Traceback (most recent call last)" in log:
        tail = log[log.rfind("Traceback"):].strip().splitlines()
        bad("service", "推理服务抛了未捕获的异常：" + (tail[-1][:200] if tail else ""))
    for name in LOGS:
        for ev in _jsonl(work_dir / name):
            e = ev.get("event")
            if e in SERVICE_EVENTS:
                ev = {k: v for k, v in ev.items() if k not in ("wall", "n")}     # 去掉时间 / 序号，相同的错误才能合并
                bad("service", f"{name}: {json.dumps(ev, ensure_ascii=False)[:200]}")
            elif e == "decision":
                err = str((ev.get("meta") or {}).get("error") or "")
                if err.startswith("claude 输出不是 JSON") and "退出码 0" not in err:
                    bad("service", f"调模型失败：{err[:200]}")

    return _summary(reasons, res_path, rc)


def _summary(reasons, res_path, rc) -> dict:
    """同一条原因出现多次（Genie Sim 连不上服务会反复重连）合并成一条，记次数。"""
    merged = {}
    for r in reasons:
        key = (r["kind"], r["reason"])
        if key in merged:
            merged[key]["count"] += 1
        else:
            merged[key] = {**r, "count": 1}
    reasons = list(merged.values())
    kinds = sorted({r["kind"] for r in reasons})
    return {"valid": not reasons, "kinds": kinds, "reasons": reasons,
            "result": str(res_path) if res_path else None, "sim_rc": rc}


def main(argv):
    if len(argv) != 3:
        print(__doc__)
        return 1
    v = classify(argv[1], argv[2])
    Path(argv[2], "validity.json").write_text(json.dumps(v, ensure_ascii=False, indent=2), encoding="utf-8")
    if v["valid"]:
        print("回合有效")
    else:
        print("回合无效（" + "、".join(v["kinds"]) + "）：")
        for r in v["reasons"]:
            print(f"  - [{r['kind']}] {r['reason']}" + (f"（{r['count']} 次）" if r.get("count", 1) > 1 else ""))
    return 0 if v["valid"] else 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
