"""判定卡时限 t_max 的评测侧缩放（12-03）。

generative-sim-bmk 的卡按脚本参考解的时长定 t_max（抓 30 s、放 40–60 s），A 技能轨模型每串原子操作就要 15–20 仿真秒，
抓起再放的任务三串以上就超时 —— 成绩被时限截断，量不出能力（12-03 超市 r2：29 回合里 7 个以 timeout 结束，进度多在 0.67–0.75）。
时限合不合适取决于被测方的接口（A 轨技能 / B 轨直接给位姿 / 参考解），所以放在评测侧按轨道设，不改卡：
  BMK_T_MAX_SCALE  乘数（缺省 1）
  BMK_T_MAX_MIN    下限（秒，缺省 0）
p110_a2a_episode.sh 在 TRACK=A 跑 bmkgen 任务时缺省给 BMK_T_MAX_SCALE=3。结果里的 t_max_steps 是缩放后的值。"""
import os


def effective(t_max: float) -> float:
    try:
        scale = float(os.environ.get("BMK_T_MAX_SCALE") or 1.0)
        floor = float(os.environ.get("BMK_T_MAX_MIN") or 0.0)
    except ValueError:
        scale, floor = 1.0, 0.0
    return max(float(t_max) * scale, floor)
