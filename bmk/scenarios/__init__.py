"""各原子操作的合成轨迹（反例测试用）。

本目录下每个模块定义 ATOMS = {原子操作编码: (参数绑定, {场景名: 生成函数}, {场景名: 预期})}，
预期为 (是否成功, 结束原因, 必须出现的标签集合, 不许出现的标签集合)。模块会被自动发现、汇总进 REGISTRY。
"""
import importlib
import pkgutil

REGISTRY = {}
EXPECTATIONS = {}
for _m in pkgutil.iter_modules(__path__):
    if _m.name.startswith("_"):
        continue
    _mod = importlib.import_module(f"{__name__}.{_m.name}")
    for _atom, (_bind, _cases, _expect) in getattr(_mod, "ATOMS", {}).items():
        if _atom in REGISTRY:
            raise RuntimeError(f"{_atom} 在多个合成轨迹模块里重复注册")
        REGISTRY[_atom] = (_bind, _cases)
        EXPECTATIONS[_atom] = _expect
