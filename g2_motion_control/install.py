"""按环境变量把 G2 运控优化挂到 genie_sim 上（在仿真进程里、开始评测前调用一次）。和 bmk/adapters/geniesim_launch.py
里对应那几段等价，顺序也一样（底盘调参 → 等停稳 → 同步观测 → 导航加速 → 不空转）。没设的环境变量对应的优化不装。

    from g2_motion_control.install import install_from_env
    install_from_env(active_hooks)      # active_hooks 只有不空转那一项要用；不用可传 None

环境变量（缺省都不开）：
  BMK_CHASSIS_TUNE        '{"max_speed": 0.6, "max_accel": 0.6, "pace": 1.5}'  底盘伺服限速 / 限加速度 / 按段长走
  BMK_SETTLE_CHASSIS_TOL  '0.02,1.0,0.005'   按需等停稳：底盘位置 m、朝向 °、线速度 m/s（速度别放宽）
  BMK_ATOMIC_OBS          1                   关节和底盘 / 手臂底座位姿同一物理步取（设了上一项时自动开）
  BMK_NAV_FAST_FILE       <标志文件>           文件存在期间（导航中）观测不取图、不等停稳
  BMK_POLICY_DONE_FILE    <标志文件>           被测方宣布完成 / 放弃后再等 BMK_POLICY_DONE_GRACE_S（缺省 5）仿真秒
"""
from __future__ import annotations

import json
import os


def install_from_env(active=None) -> list[str]:
    done = []
    if os.environ.get("BMK_CHASSIS_TUNE"):
        from .chassis_tune import install_tune
        install_tune(json.loads(os.environ["BMK_CHASSIS_TUNE"]))
        done.append("chassis_tune")
    if os.environ.get("BMK_SETTLE_CHASSIS_TOL"):
        from .chassis_tune import install_settle
        install_settle(*(float(v) for v in os.environ["BMK_SETTLE_CHASSIS_TOL"].split(",")))
        done += ["settle", "atomic_obs"]
    if os.environ.get("BMK_ATOMIC_OBS") not in (None, "", "0") and "atomic_obs" not in done:
        from .chassis_tune import install_atomic_obs
        install_atomic_obs()
        done.append("atomic_obs")
    if os.environ.get("BMK_NAV_FAST_FILE"):
        from .nav_fast import install as nav_fast
        nav_fast(os.environ["BMK_NAV_FAST_FILE"])
        done.append("nav_fast")
    if os.environ.get("BMK_POLICY_DONE_FILE") and active is not None:
        from .policy_done import install_hook
        install_hook(active, os.environ["BMK_POLICY_DONE_FILE"], float(os.environ.get("BMK_POLICY_DONE_GRACE_S") or 5))
        done.append("policy_done")
    return done
