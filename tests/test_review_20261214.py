"""12-14 复查补的测试：C 轨出题的绑定物体、评测包运行器识别。"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools/kosmo/a2a_report"))

from bmk.offline_qa.generic import bound_objects  # noqa: E402
import report_auto as RA  # noqa: E402


def test_bound_objects_common_keys_unchanged():
    # 有常见键名时只用它们：桌子这类绑定不进来，已有 BMK 的题目集合不变
    m = {"bindings": {"obj": "Apple", "dst": "Counter", "geo": {"layout": "L0"}},
         "objects": [{"name": "Apple"}, {"name": "Counter"}]}
    assert bound_objects(m) == ["Apple"]


def test_bound_objects_custom_keys_filtered_by_objects():
    # 自定义键名（酒店整理包）：放宽到全部绑定，但只留清单 objects 里的物体；objects 是 dict 列表
    m = {"bindings": {"tissue": "Tissue", "remote": "Remote", "tray": "Tray", "desk": "/World/Room/desk",
                      "geo": {"goal": [0, 0]}},
         "objects": [{"name": "Tissue"}, {"name": "Remote"}, {"name": "Tray"}]}
    assert bound_objects(m) == ["Remote", "Tissue", "Tray"]


def test_bound_objects_custom_keys_without_objects_list():
    m = {"bindings": {"cup": "Cup", "geo": {}}}
    assert bound_objects(m) == ["Cup"]


def test_package_runner_needs_explicit_marker():
    # 没解析出模型名的 A2A / G1 回合不能被认成评测包
    assert not RA.is_package_runner({"planner_stack": "Agent2FootAct", "planner": {}})
    assert not RA.is_package_runner({"planner": {"model": None}})
    assert RA.is_package_runner({"runner": "package"})
    assert RA.is_package_runner({"planner_stack": "评测包自带运行器（--policy reference）"})


def test_dut_short_ignores_non_package_stacks():
    eps = [{"planner_stack": "Agent2FootAct", "planner": {}}]
    assert RA.dut_short_of(eps, "默认") == "默认"
    eps = [{"planner_stack": "评测包自带运行器（--policy reference）", "runner": "package"}]
    assert RA.dut_short_of(eps, "默认") == "评测包自带运行器"
