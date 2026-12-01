"""生成 B 轨（原子控制轨）清单 configs/tracks/btrack_g2m.json：从 A 轨同一批 kosmo 清单里挑原子任务 × 2 个布局。

B 轨 = 现有 Agent2Act motion 模式（模型逐步给末端位姿 + 夹爪 + 底盘位移），只测“不借技能能不能直接控制机械臂”。
开局直接站在操作位（回合脚本 SWEEP_START_ALPHA=0：把底座传送到 specs/diagnosis/reference/kosmo_g2m.json 的参考站位），
省掉走位的几十次决策。每条带 atomic_checkpoint：原子动作看判定卡的这个检查点达没达成（tools/tracks/track_summary.py --atomic）。

  python3 tools/tracks/make_btrack.py            # 写 configs/tracks/btrack_g2m.json

候选（BMK 三轨测评设计 · B 轨）：开微波炉门（铰接开合）、抓起橘子（抓取 + 抬起）、把瓶子放进车（放入容器）、推车 1 m（非抓握）。
后两个依赖 K03 移动版 G2 参考解（还没 5/5），等它过了再加（ATOMIC 里补一行即可）。
"""
import json
import os
import sys

CODE = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
LAYOUTS = ("l0", "l1")
ATOMIC = [
    # (清单, 原子任务名, 判定卡检查点, 说明)
    ("configs/kosmo_g2m/open_microwave.json", "open_door", "door_60",
     "铰接开合：开局在参考站位，判定卡 K01 的 door_60（= 任务成功）"),
    ("configs/kosmo_g2m/move_orange.json", "pick_orange", "lifted",
     "抓取 + 抬起：开局即抓取站位（K02 起点就是抓取站位），判定卡 K02 的 lifted；指令仍是完整任务，只按 lifted 计原子成功"),
]


def build():
    out = []
    for man, name, cp, note in ATOMIC:
        for m in json.load(open(os.path.join(CODE, man))):
            if m["task"].rsplit("_", 1)[-1] in LAYOUTS:
                e = dict(m)
                e.update(track="B", atomic=name, atomic_checkpoint=cp, atomic_note=note, source_manifest=man)
                out.append(e)
    return out


if __name__ == "__main__":
    dst = sys.argv[1] if len(sys.argv) > 1 else os.path.join(CODE, "configs/tracks/btrack_g2m.json")
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    rows = build()
    json.dump(rows, open(dst, "w"), ensure_ascii=False, indent=1)
    print(dst, [r["task"] for r in rows])
