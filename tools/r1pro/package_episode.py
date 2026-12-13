"""链式回合（整段任务）：跑 bmkgen-eval-r1pro 评测包的一个 layout，并按评测仓库的格式留下记录。

和包自带的运行器跑法完全一致（tools/r1pro/package_sim.py 的骨架），只是多写两样五层报告要的东西：
  <out>/hook/<时间>_<任务>/states.jsonl   每帧世界状态（默认降到 20 Hz），离线重判和评测视频用
  <out>/hook/<时间>_<任务>/result.json    在线判定结果（schema 和包的 result.json 一致）
  <out>/episode.json                      回合元信息（被测方、机器人、布局）

  python3 tools/r1pro/package_episode.py --manifest <manifest.json> --assets <资产根> --layout L0 \
      --policy reference|hold|<策略.py> --out <回合目录>
"""
import argparse
import json
import sys
import time
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from package_sim import PackageEpisode, load_policy, perturb_start  # noqa: E402


def run(args, app):
    from bmk.state import state_to_dict

    ep = PackageEpisode(args.manifest, args.assets, args.layout).setup(app)
    targets = ep.load_reference() if args.policy == "reference" else None
    policy = load_policy(args.policy) if args.policy not in ("reference", "hold") else None
    task = args.task_name or ep.entry.get("task") or f"{ep.cfg.name}_{args.layout}"
    applied = perturb_start(ep, args.perturb) if args.perturb else {}
    hd = args.out / "hook" / f"{time.strftime('%Y%m%d-%H%M%S')}_{task}"
    hd.mkdir(parents=True, exist_ok=True)
    every = max(1, round(ep.hz / args.record_hz))
    fh = open(hd / "states.jsonl", "w", encoding="utf-8")
    t_max = ep.entry["t_max_steps"]
    count = min(len(targets), t_max + 1) if targets is not None else t_max + 1
    first_decision = None
    state = None
    for tick in range(count):
        if targets is not None:
            q = targets[tick, ep.indices]
        elif policy is None:
            q = ep.q0
        else:
            q = np.asarray(policy(ep.policy_observation(tick)), dtype=float)
        if q.shape != ep.q0.shape or not np.isfinite(q).all():
            raise ValueError("policy must return one finite position target per joint")
        state, poses = ep.step(q)
        if tick % every == 0 or tick == count - 1:
            fh.write(json.dumps(state_to_dict(state), ensure_ascii=False) + "\n")
        if tick % (10 * ep.hz) == 0:
            print(f"Step {tick + 1}, desk placements {list(ep.metrics.milestones)}, "
                  f"position errors (mm) {ep.metrics.details['positions_mm']}", flush=True)
        if ep.judge.step(state):
            if first_decision is None:
                first_decision = tick + 1
            if args.policy != "reference" or not ep.judge.success or ep.metrics.fatal:
                break
    fh.close()
    result = ep.judge.result()
    success = result["success"]
    if args.policy == "reference":    # 包里对完整参考解的更严一档的终局复核
        success = success and all(state.probes[k] for k in ("placements", "supported", "released", "at_rest", "safe")) \
            and tick + 1 == len(targets)
    scored = dict(result)
    if result["success"] and not success:
        scored.update(success=False, end_reason="terminal_state_failed", failure_tags=["terminal_state_failed"])
    import importlib.metadata as metadata
    out = dict(success=bool(success), layout=args.layout, policy=args.policy, physics_hz=ep.hz, physics_device="cpu",
               isaacsim=metadata.version("isaacsim"), steps=tick + 1, execution_s=(tick + 1) / ep.hz,
               first_decision_step=first_decision, result=scored, valid=True, diag={"ticks": tick + 1},
               final=ep.metrics.details, final_poses=dict(zip(ep.roots, poses.tolist())),
               start_perturb={"variant": args.perturb, "objects": applied})
    (hd / "result.json").write_text(json.dumps(out, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    (args.out / "result.json").write_text(json.dumps(out, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    (args.out / "episode.json").write_text(json.dumps(
        {"task": task, "robot": "r1pro_wuji_dual", "policy": args.policy, "layout": args.layout,
         "planner_stack": f"评测包自带运行器（--policy {args.policy}）", "project": ep.cfg.name,
         "control_hz": ep.hz, "physics_hz": ep.hz, "t_max_steps": t_max, "spec": ep.entry["spec"],
         "start_perturb": args.perturb,
         "instruction": ep.entry.get("instruction", ""), "scene": ep.entry["scene_usd"]},
        ensure_ascii=False, indent=1), encoding="utf-8")
    ep.close()
    return out


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--assets", type=Path, required=True)
    ap.add_argument("--layout", default="L0")
    ap.add_argument("--policy", default="reference")
    ap.add_argument("--record-hz", type=float, default=20.0)
    ap.add_argument("--perturb", type=int, default=0,
                    help="0 = 原始布局；>0 = 第几个扰动起点（三个物体各平移 1–2 cm、绕竖直轴 ±5°），用来看被测方对起点的敏感度")
    ap.add_argument("--task-name", default="", help="回合目录记的任务名（默认取清单的 task）")
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    from isaacsim import SimulationApp
    app = SimulationApp({"headless": True})
    status = 2
    try:
        r = run(a, app)
        print(f"BMK result: success={r['success']}, steps={r['steps']}, dir={a.out}", flush=True)
        status = 0 if r["success"] else 1
    except Exception:
        traceback.print_exc()
    finally:
        sys.stdout.flush()
        app.close(exit_code=status)
    sys.exit(status)
