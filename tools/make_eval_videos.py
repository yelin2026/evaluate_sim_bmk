"""给补充信号验证（tools/signals_check.sh）和子任务实测（tools/subtask_check.sh）的回合合成评测视频。

  python3 tools/make_eval_videos.py            # 每个用例取最近一次带录像的运行
  python3 tools/make_eval_videos.py lost st07_ok

每个用例：找最近一次运行目录和录像目录，按用例准备测试契约（门扫过区域、操作区、折断阈值），
调用 tools/eval_video.py 合成 out/videos/<录像目录>/eval.mp4（同名 .json 给 tools/eval_viewer.html 逐帧看）。
信号验证的回合是用自检瞬移 / 脚本驱动造的，原子卡用 --timing episode（各卡独立、从场景落稳开始计时），和 signals_check.py 的判定口径一致。
"""
import copy
import json
import subprocess
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from signals_check import BOTTLE, DOOR, O8, O9, add, live_contract, load  # noqa: E402

OUT = ROOT / "out"


def j(d):
    return json.dumps(d, ensure_ascii=False)


def contract_file(name, raw):
    p = OUT / f"video_contract_{name}.yaml"
    p.write_text(yaml.safe_dump(raw, allow_unicode=True, sort_keys=False), encoding="utf-8")
    return str(p)


def hold_contract(run):
    """操作区放在本回合固定手 arm_r_link7 实际所在处（signals_check 的正例同一口径）。"""
    b = load(run)[-1].robot_links["right:arm_r_link7"]
    return add(copy.deepcopy(live_contract()), "beverage_bottle", {"id": BOTTLE, "parts": {
        "work_zone": {"derive": "world_box", "lo": list(b.lo), "hi": list(b.hi)}}})


CASES = {
    # 用例: (运行目录前缀, 录像目录前缀, 标题, [(卡, 绑定)], 契约生成函数, 是否 --no-gate)
    "st07_ok": ("runs_subtask", "subtask_", "ST07 子任务：抓起货架上的饮料瓶，放进旁边的收纳箱",
                [("ST07", {"obj": BOTTLE, "container": "storage_bin"})], None, False),
    "st07_wrong": ("runs_subtask", "subtask_", "ST07 子任务（反例）：抓起后放回货架，碰倒旁边的雪碧",
                   [("ST07", {"obj": BOTTLE, "container": "storage_bin"})], None, False),
    "lost": ("runs_signals", "signals_", "lost_track：橙汁 2–3 s 被挪到机器人身后（左：橙汁；右：一直在视野里的葡萄汁，对照）",
             [("PER.MONITOR", {"obj": O8, "condition": "stopped_running"}),
              ("PER.MONITOR", {"obj": O9, "condition": "stopped_running"})], None, True),
    "spin_drop": ("runs_signals", "signals_", "container_spun / skewer_broken：橙汁绕竖直轴转 60°、提高 45 cm 落下",
                  [("DEX.CAP", {"lid": O9, "container": O8, "mode": "twist_close"}),
                   ("DEX.INSERT", {"tool": O8, "obj": O9})], lambda run: live_contract(), True),
    "limit": ("runs_signals", "signals_", "joint_limit / acted_without_answer：瓶子预放右手，右腕转 +4 rad 顶到限位",
              [("DEX.REORIENT", {"obj": BOTTLE, "target": "front_out"}), ("HRI.ASK", {"ambiguity": "referent"})],
              None, True),
    "hold": ("runs_signals", "signals_", "occluded_partner：操作区设在固定手的手臂连杆处（左）；手臂不动的对照（右）",
             [("DEX.HOLD", {"obj": BOTTLE, "mode": "grip"}), ("HRI.ASK", {"ambiguity": "referent"})], hold_contract, True),
    "door_block": ("runs_signals", "signals_", "blocked_by_robot：底座前移 1.0 m 站进门扫过区域，门只开到 30°",
                   [("ART.HINGE.OPEN", {"appliance": DOOR})],
                   lambda run: add(copy.deepcopy(live_contract()), "fridge", {"id": DOOR, "parts": {
                       "door_swing": {"derive": "door_swing", "front": "+x", "width_m": 1.0}}}), True),
}


def latest(prefix_dir, case):
    vids = sorted((OUT / "videos").glob(f"{CASES[case][1]}*_{case}"))
    if not vids:
        return None, None
    vid = vids[-1]
    sub = next(p for p in vid.iterdir() if p.is_dir())
    # 运行目录：同一个子任务名、名字里的时间紧跟在录像开始之后的那个。录像目录名是本地时间（UTC+8），
    # 运行目录名是 UTC（钩子启动时刻，比录像目录晚几十秒：仿真启动要时间）
    from datetime import datetime, timedelta
    t_vid = datetime.strptime("_".join(vid.name.split("_")[1:3])[:15], "%Y%m%d-%H%M%S") - timedelta(hours=8)
    runs = []
    for p in (OUT / prefix_dir).glob(f"2*_{sub.name}"):
        t_run = datetime.strptime(p.name[:15], "%Y%m%d-%H%M%S")
        if timedelta(0) <= t_run - t_vid <= timedelta(minutes=5):
            runs.append((t_run - t_vid, p))
    if not runs:
        return None, sub
    run = min(runs)[1]
    return run, sub


def main(cases):
    for case in cases:
        run_prefix, _, title, specs, mk_contract, nogate = CASES[case]
        run, vdir = latest(run_prefix, case)
        if run is None:
            print(f"!! {case}：没有带录像的运行，先跑 signals_check.sh / subtask_check.sh {case}")
            continue
        cmd = ["python3", str(ROOT / "tools/eval_video.py"), str(run), str(vdir), str(vdir.parent / "eval.mp4"),
               "--title", title]
        for sid, b in specs:
            cmd += ["--spec", sid, j(b)]
        if mk_contract:
            cmd += ["--contract", contract_file(case, mk_contract(run))]
        if nogate:      # 各张卡独立、从场景落稳开始计时（不串成链：这些用例的几张卡是同一回合里的不同检查，互不依赖）
            cmd += ["--timing", "episode"]
        print(f"== {case}  {run.name}  →  {vdir.parent / 'eval.mp4'}")
        subprocess.run(cmd, check=False)


if __name__ == "__main__":
    main(sys.argv[1:] or list(CASES))
