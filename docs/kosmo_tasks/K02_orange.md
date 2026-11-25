# K02 改为“把橘子拿到卡座桌上”（2026-11-25，用户决定）

原 K02（把水吧台上的保温壶搬到卡座桌）太难：G1 / G2 的平行指都要准确捏住把手，搬运时壶容易在手里转动或滑脱。
用户决定把 K02 换成抓橘子，其余 BMK 设置不变。

## 新 K02 定义（G1、G2 共用；各窗口按这个改）
- 任务名：move_orange_to_table（替换 move_thermos_to_table）。判定卡仍是 specs/tasks/K02.yaml，version 升到 0.2.0。
- 指令：把水吧台上的橘子拿到 {goal_table} 号桌上 / 把那个橘子放到 {goal_table} 号桌上。
- 物体：橘子，资产 assets/fruit/orange/orange.usd（压缩包 fruit_261124.zip，sha256 21dd98d9…4b90e，解压在工作站 /data/yelin/access/fruit）。
  - 尺寸 7.4 × 7.4 × 6.4 cm，质量 0.174 kg，静 / 动摩擦 0.5 / 0.4，弹性 0.08。已过静态检查和双指抓取复测。
  - 场景里挂在 /World/Objects/Orange，绑定参数名 orange，类别 orange。
  - 同包的 orange2（侧放、更高）和 apple 暂不用。以后要加干扰物可以从这里选。
  - 旧的 assets/revo_orange* 是更早的版本，不用。
- 起点：放在水吧台台面上，就放在原来被抓的那只壶的前方（离台边约 0.25 m，壶不动），保证 G1 和 G2 的手都够得着。
  具体坐标按各自平台的可达性定，写进各自的 layout。
- 目标桌：沿用原 K02 每个 layout 的目标桌（G1：L0 T11 … L4 T08；G2 移动版沿用 g2m 已定的目标桌）。
- 检查点（进度分 = 达成数 / 4）：
  1. grasp：抓住；
  2. lifted：抬起 ≥ 5 cm；
  3. carried：抓着、离起点 ≥ 25 cm，且到目标桌 0.5 m 内；
  4. placed：在目标桌台面多边形内、底面高度在台面 ±2 cm、已松手，连续 1 s。
- 成功：placed 连续 2 s（t_hold）。去掉倾斜条件，因为橘子没有朝向。
- t_max：仍是 180 s。
- 违规：knock_over（水吧台上的壶等其他物体倒了 / 掉了，致命）、push > 2 cm（只计数）、drop_outside（橘子掉地上，致命）、fallen。
- 失败标签：never_grasped、dropped_in_transit、orange_on_floor、wrong_place、orange_rolled_off（放上桌后滚出台面）、still_holding、others_disturbed、robot_hit_furniture、robot_fell。
- 报告里的 BMK 名：K02 把橘子拿到卡座桌（a2a_report 的 TASK_ZH 词表跟着改）。

## 分工
- Isaac Sim 仿真场景搭建窗口：改判定卡 K02.yaml、bmk/kosmo_layout.py 的任务名和绑定，生成 G1 的 tasks/move_orange_to_table/L0–L4，做 BMK1–8 的同步。
- G2 移动版（原 g2m-thermos 会话）：改 tools/kosmo/g2m 的布局生成和参考解，生成 configs/kosmo_g2m/move_orange.json，参考解要求 5/5。
- 报告代码（a2a_report）：TASK_ZH 和词表里的保温壶改成橘子。
