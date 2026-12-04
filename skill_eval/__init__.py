"""评测插件（给 g2_agent 的技能服务用，SKILL_EVAL_PLUGIN=skill_eval）：真值只在评测仓库里。
  truth_guard  技能解析参数 / 执行时一读真值就报错（规则 1）
  oracle       诊断层 D2 / 参考解的真值替换（GtProvider）
接口见 g2_agent/docs/INTERFACE.md 第 1 节。"""
from . import truth_guard  # noqa: F401
from . import oracle  # noqa: F401
