"""G1 的 A 轨（技能轨）Agent2Act 启动器：Agent2FootAct 的腿式底盘 + g2_agent 的技能，两层补丁叠在同一个 Agent2Act 进程里
（Agent2Act / genie_sim / Agent2FootAct 的源码都不改）。

  1. agent2act.bootstrap 的底盘执行器换成 Agent2FootAct 的 LeggedBaseMotionExecutor（同 agent2footact.serve）
  2. 照常跑 g2_agent 的 tools/skills/a2a_skill_serve.py（SKILL_ROBOT=g1_dex1：G1 的技能参数、每帧相机标定、腿式 navigate_to，
     见 g2_agent/skills/robot.py）。它给 BaseMotionExecutor 打的补丁（describe / generate）对子类同样生效

用法同 agent2footact.serve（当前目录 = genie_sim 的 source/agent2act，PYTHONPATH 带 <agent2act>/src 和 <Agent2FootAct>/src）：
  python3.12 tools/tracks/a2a_usage_serve.py tools/g1/a2a/g1_skill_serve.py --config a2a_config.json --port ...
"""
import os
import runpy
import sys
from pathlib import Path

CODE = Path(__file__).resolve().parents[3]


def main():
    a2a = Path(os.environ.get("A2A_DIR", "/workspace/source/agent2act"))
    src = str(a2a / "src")
    if src not in sys.path:
        sys.path.insert(0, src)
    os.environ.setdefault("SKILL_ROBOT", "g1_dex1")
    import agent2act.bootstrap as bootstrap
    from agent2footact.base import legged_executor_class

    bootstrap.BaseMotionExecutor = legged_executor_class()
    skill = CODE / "tools/skills/a2a_skill_serve.py"
    sys.argv = [str(skill)] + sys.argv[1:]
    runpy.run_path(str(skill), run_name="__main__")


if __name__ == "__main__":
    main()
