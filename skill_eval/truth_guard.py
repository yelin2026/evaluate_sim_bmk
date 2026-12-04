"""A 轨规则 1：技能内部不能读任何真值（物体位姿 / 尺寸、抓取标注、关节信息、判定状态）。

技能在解析参数和执行期间（`with active():`）一旦去读真值文件就直接抛 TruthAccessError，防止以后有人顺手加回去：
  - 钩子写的状态 / 判定（states.jsonl、result.json、frames.json）、真值文件（BMK_TARGET_FILE）、BMK 清单（SKILL_MANIFEST）、
    genie 资产里的抓取 / 交互标注（interaction/、grasp 标注）
  - skill_eval/oracle.py 的真值提供器（诊断层 D2 的真值替换在技能开始“之前”做，不在技能里）
唯一的例外：导航模块的定位（navigation/sources.py 的 TruthLocalizer 读底盘世界位姿，同导航；机器人自身位姿，不是场景真值）。
静态检查见 tests/test_skill_atoms.py：技能代码里不能出现 genie 的真值接口名（get_object_pose 等）。"""
from __future__ import annotations

import builtins
import contextlib
import io
import os
import sys
import threading

_state = threading.local()
_orig_open = None
_orig_io_open = None

# 允许读真值文件的调用方（文件路径片段）：只有导航定位读底盘位姿
ALLOWED_CALLERS = ("navigation/sources.py",)
# 技能执行时禁止读的文件（路径片段 / 文件名）
FORBIDDEN_NAMES = ("states.jsonl", "result.json", "frames.json", "/interaction/", "grasp_pose", "grasp_annotation")


class TruthAccessError(RuntimeError):
    pass


def is_active() -> bool:
    return getattr(_state, "depth", 0) > 0


@contextlib.contextmanager
def active():
    _state.depth = getattr(_state, "depth", 0) + 1
    try:
        yield
    finally:
        _state.depth -= 1


def _forbidden_paths():
    out = []
    for v in (os.environ.get("BMK_TARGET_FILE"),):
        if v:
            out.append(os.path.abspath(v))
    for f in (os.environ.get("SKILL_MANIFEST") or "").split(","):
        if f.strip():
            out.append(os.path.abspath(f.strip()))
    return out


def _caller_allowed() -> bool:
    f = sys._getframe(2)
    for _ in range(12):
        if f is None:
            break
        fn = f.f_code.co_filename.replace("\\", "/")
        if any(a in fn for a in ALLOWED_CALLERS):
            return True
        f = f.f_back
    return False


def check_path(path) -> None:
    if not is_active():
        return
    try:
        p = os.path.abspath(os.fspath(path))
    except TypeError:
        return
    if p in _forbidden_paths() or any(n in p for n in FORBIDDEN_NAMES):
        if _caller_allowed():
            return
        raise TruthAccessError(f"skills must not read ground truth during execution ({p})")


def check_call(what: str) -> None:
    """真值提供器（skill_eval/oracle.py）的入口调这个：技能执行期间调用就报错。"""
    if is_active():
        raise TruthAccessError(f"skills must not use ground truth during execution ({what})")


def install() -> None:
    """给 open / io.open 加检查（启动器调一次；只在技能执行期间生效，其余时候原样放行）。"""
    global _orig_open, _orig_io_open
    if _orig_open is not None:
        return
    _orig_open, _orig_io_open = builtins.open, io.open

    def guarded_open(file, *a, **kw):
        check_path(file)
        return _orig_open(file, *a, **kw)

    builtins.open = guarded_open
    io.open = guarded_open
