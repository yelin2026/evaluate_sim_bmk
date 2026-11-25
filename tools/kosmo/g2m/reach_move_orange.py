"""移动底盘 G2（g2crsb90d）K02 v0.2"把橘子拿到卡座桌上"的离线可达核对（只用 CPU）。
手臂规划和参考解共用 orange_ik.py（多初值选肘部在外的分支、肘部 / 关节限位约束、关节轨迹），这里只按 manifest 的站位跑一遍：
  抓取站位：收手姿态 →（关节插值）预抓取（抓取点上方 12 cm）→ 竖直下到抓取点 → 抬 10 cm → 搬运位姿
  桌前站位：搬运位姿（关节角接着抓取段）→ 降 15 cm → 放置点上方 6 cm → 放下 → 竖直退 10 cm
腰 / 臂初始姿态 = KOSMO_G2M_ORANGE_STATES（腰同 open_the_door，手臂收手）。

  docker exec -u isaac-sim geniesim4 python3 $MSS_CTR/tools/kosmo/g2m/reach_move_orange.py $MSS_CTR/configs/kosmo_g2m/move_orange.json
  ... reach_move_orange.py --sweep     # 扫 橘子相对底座的位置 × 搬运位姿（选值写进 build_move_orange.py）
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import orange_ik as OI  # noqa: E402

HOME = np.array(OI.TUCK_L + OI.TUCK_R, float)


def to_base(st, p):
    x, y, yaw = st
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    d = (p[0] - x, p[1] - y)
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], p[2]])


def check(arm, P, top_z):
    o_b = to_base(P["grasp_stance"], [P["orange_xy"][0], P["orange_xy"][1], P["orange_z"]])
    c = to_base(P["stand"], [P["place_xy"][0], P["place_xy"][1], 0.0])
    return OI.plan_all(arm, o_b, HOME, P, (c[0], c[1], top_z))


def main():
    arm = OI.Arm()
    if "--sweep" in sys.argv:
        sweep(arm)
        return
    allok = True
    for m in json.load(open(sys.argv[1])):
        P = m["plan"]
        try:
            pk = check(arm, P, m["bindings"]["geo"]["goal_top_z"])
            print(f"{m['task']} OK：夹爪朝向 {pk['yaw']}°，抓取点（底座系）{np.round(pk['g'], 3).tolist()}，"
                  f"轨迹点 接近 {len(pk['approach']) + len(pk['descend'])} / 搬运 {len(pk['lift'])} / 放置 {len(pk['above']) + len(pk['down'])}，"
                  f"右肘 y 抓取 {arm.elbow_y(pk['descend'][-1]):.3f} / 搬运 {arm.elbow_y(pk['lift'][-1]):.3f} / 放下 {arm.elbow_y(pk['down'][-1]):.3f}"
                  f"（候选分支 {pk['n_cands']}）", flush=True)
        except OI.PlanError as e:
            allok = False
            print(f"{m['task']} 不可达：{e}", flush=True)
    print("全部可达" if allok else "有不可达的")


def sweep(arm):
    for dx in (0.50, 0.53, 0.56):
        for s in (0.0, 0.10, 0.20):
            ok = []
            for lift, back, lat in ((0.25, 0.15, -0.05), (0.25, 0.10, 0.0), (0.30, 0.10, 0.0), (0.25, 0.0, 0.0)):
                P = {"pad": 0.03, "lift": lift, "carry_back": back, "carry_lat": lat, "grasp_stance": (0, 0, 0), "orange_xy": (dx, -s),
                     "orange_z": 0.8695, "stand": (0, 0, 0), "place_xy": (0.54, -s)}
                try:
                    pk = check(arm, P, 0.74)
                    ok.append((lift, back, lat, pk["yaw"]))
                except OI.PlanError:
                    pass
            print(f"橘子在底座前 {dx} m、右 {s} m：可达 (抬高, 收回, 横移, 夹爪朝向) = {ok}", flush=True)


if __name__ == "__main__":
    main()
