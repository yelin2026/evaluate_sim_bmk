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
import re
import sys
import time
import traceback
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from package_sim import PackageEpisode, load_policy, perturb_start  # noqa: E402

# 手指连杆的碰撞路径：/World/Robot/<left|right>_hand/<l|r>_<手指>_<节段>/...（Wuji 手；12-14 从场景 USD 列出来的）
FINGER_RE = re.compile(r"/World/Robot/(left|right)_hand/[lr]_(thumb|index_finger|middle_finger|ring_finger|pinky)_")
LIFT_M = 0.03       # 和 C 轨 object_lifted 的「抬起来了」同一阈值（bmk/offline_qa/generic.py LIFT_YES_M）


def held_objects(touched, lifted):
    """每只手真拿着哪些物体：{"left": {...}, "right": {...}}。

    touched：{物体: 这一步和它接触的碰撞体路径集合}；lifted(物体) -> 物体底面比开局高出 LIFT_M 以上。
    算「拿着」的两种情况：
      - 同一只手拇指 + 至少一根别的手指都碰到它（对握）；
      - 两只手的手指都碰到它，并且它已经离开台面（双手端）。
    只算手指：手臂、手腕、手掌外壳蹭到不算；单手推、双手在台面上推也不算。
    12-14 复查：原来按路径里有没有 left / right 分手，手臂连杆 left_arm_link7 也会被算成左手拿着，
    推托盘的那段 C 轨「手里拿着吗」都标成了 yes。
    """
    per = {}
    for name, paths in touched.items():
        for p in paths:
            m = FINGER_RE.match(p)
            if m:
                per.setdefault(name, {}).setdefault(m.group(1), set()).add(m.group(2))
    held = {"left": set(), "right": set()}
    for name, sides in per.items():
        for side, fingers in sides.items():
            if "thumb" in fingers and len(fingers) >= 2:
                held[side].add(name)
        if len(sides) == 2 and lifted(name):
            for side in sides:
                held[side].add(name)
    return held


def ffmpeg_cmd():
    import os
    import shlex
    if os.environ.get("FFMPEG"):
        return shlex.split(os.environ["FFMPEG"])
    sim = os.environ.get("SIM_HOST_ENV", "/mnt/training/robot_learning/users/yelin/sim/bin/geniesim-host-env.sh")
    return [sim, "ffmpeg"] if Path(sim).exists() else ["ffmpeg"]


def encode(png_dir: Path, out: Path, fps: float):
    """PNG 序列 → webm（VP9 无损）。出题器按帧号抽帧，所以必须一张图一帧、不丢帧。"""
    import os
    import subprocess
    out.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ)
    extra = os.environ.get("BMK_LD_EXTRA") or ":".join(
        f"/mnt/training/robot_learning/users/yelin/sim/rootfs/usr/lib/x86_64-linux-gnu/{d}"
        for d in ("pulseaudio", "blas", "lapack"))
    env["LD_LIBRARY_PATH"] = env.get("LD_LIBRARY_PATH", "") + ":" + extra
    subprocess.run(ffmpeg_cmd() + ["-v", "error", "-y", "-framerate", f"{fps:g}", "-i", str(png_dir / "f_%05d.png"),
                   "-c:v", "libvpx-vp9", "-lossless", "1", "-pix_fmt", "yuv420p", str(out)], check=True, env=env)
    for f in sorted(png_dir.glob("f_*.png")):
        f.unlink()
    png_dir.rmdir()


def run(args, app):
    from bmk.state import GripperState, state_to_dict

    ep = PackageEpisode(args.manifest, args.assets, args.layout).setup(app)
    targets = ep.load_reference() if args.policy == "reference" else None
    policy = load_policy(args.policy) if args.policy not in ("reference", "hold") else None
    task = args.task_name or ep.entry.get("task") or f"{ep.cfg.name}_{args.layout}"
    applied = perturb_start(ep, args.perturb) if args.perturb else {}
    hd = args.out / "hook" / f"{time.strftime('%Y%m%d-%H%M%S')}_{task}"
    hd.mkdir(parents=True, exist_ok=True)
    every = max(1, round(ep.hz / args.record_hz))
    fh = open(hd / "states.jsonl", "w", encoding="utf-8")
    cam_K, frames, roll_max, z0 = None, [], 0.0, {}
    png_dir = args.out / "video" / "head" / "png"
    if args.video:
        cam_K = ep.enable_camera(args.video_width, args.video_height)
        png_dir.mkdir(parents=True, exist_ok=True)
        # 录像时刻必须也是留痕时刻，否则出题取不到那一帧对应的状态
        every_v = every * max(1, round(ep.hz / args.video_hz / every))
        args.video_hz = ep.hz / every_v

    def record(state):
        """每条留痕的状态补上头部相机位姿（C 轨出题要按它投影）和夹爪接触（判“手里拿着吗”）。"""
        nonlocal roll_max
        if args.video:
            pos, fwd, right, roll = ep.head_pose()
            state.robot.head_cam, state.robot.head_dir = tuple(pos), tuple(fwd)
            # 相机带横滚（R1 Pro 的 ZED 在躯干上，随躯干转）：出题投影要按真实右轴，不能假设无横滚
            state.robot.head_right = tuple(right)
            roll_max = max(roll_max, abs(roll))
        for name, o in state.objects.items():           # 开局底面高度：判「双手端起来了」用
            z0.setdefault(name, float(o.aabb.lo[2]))
        held = held_objects(ep.touched,
                            lambda n: n in state.objects and float(state.objects[n].aabb.lo[2]) - z0[n] >= LIFT_M)
        # contacts 也只放真拿着的：C 轨出题把 contacts 或 held 里有它都当「拿着」
        state.grippers = {k: GripperState(closed=bool(v), contacts=set(v), held=set(v)) for k, v in held.items()}
        fh.write(json.dumps(state_to_dict(state), ensure_ascii=False) + "\n")
    t_max = ep.entry["t_max_steps"]
    count = min(len(targets), t_max + 1) if targets is not None else t_max + 1
    if args.max_steps:                 # 冒烟用：只跑前几百步，验录像 / 留痕通不通
        count = min(count, args.max_steps)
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
        if args.video and tick % every_v == 0:
            img = ep.grab()
            if img is not None:
                from PIL import Image
                Image.fromarray(img).save(png_dir / f"f_{len(frames) + 1:05d}.png")
                frames.append(round(state.t, 4))
        if tick % every == 0 or tick == count - 1:
            record(state)
        if tick % (10 * ep.hz) == 0:
            print(f"Step {tick + 1}, desk placements {list(ep.metrics.milestones)}, "
                  f"position errors (mm) {ep.metrics.details['positions_mm']}", flush=True)
        if ep.judge.step(state):
            if first_decision is None:
                first_decision = tick + 1
            if args.policy != "reference" or not ep.judge.success or ep.metrics.fatal:
                break
    fh.close()
    if args.video and frames:
        (hd / "frames.json").write_text(json.dumps({"head": frames}), encoding="utf-8")
        encode(png_dir, args.out / "video" / "head" / "head.webm", args.video_hz)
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
        {"task": task, "robot": "r1pro_wuji_dual", "policy": args.policy, "layout": args.layout, "runner": "package",
         "planner_stack": f"评测包自带运行器（--policy {args.policy}）", "project": ep.cfg.name,
         "control_hz": ep.hz, "physics_hz": ep.hz, "t_max_steps": t_max, "spec": ep.entry["spec"],
         "start_perturb": args.perturb,
         # C 轨出题按这份内参投影（相机自己的，不是 G2 标定）；录的是相机原始画面，没有指令字幕条
         # video_synced：每帧都是把物理停住、连渲几次抓的，和同一 tick 的留痕状态严格同帧
         "head_intrinsics": cam_K, "video_overlay": False, "video_synced": bool(args.video), "video_hz": args.video_hz if args.video else None,
         "head_roll_deg_max": round(roll_max, 2) if args.video else None,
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
    ap.add_argument("--max-steps", type=int, default=0, help="只跑前 N 步（冒烟）")
    ap.add_argument("--video", action="store_true", help="录头部相机（video/head/head.webm + hook/*/frames.json）：视频页和 C 轨要")
    ap.add_argument("--video-hz", type=float, default=2.0)
    ap.add_argument("--video-width", type=int, default=1280)
    ap.add_argument("--video-height", type=int, default=800)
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
