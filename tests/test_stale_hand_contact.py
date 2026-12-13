"""夹爪中心离物体包围盒很远时，残留的手部接触被去掉（2026-12-10 RoboDojo 酸奶入筐）"""
import importlib
import sys
import types

from bmk.state import AABB, GripperState, ObjState, WorldState


def _hook():
    return importlib.import_module("bmk.adapters.geniesim_hook")


def _state(grip_pos, contacts, held=None):
    yog = ObjState((-6.026, -0.927, 0.649), AABB((-6.07, -0.97, 0.617), (-5.98, -0.88, 0.682)), (1, 0, 0, 0))
    g = GripperState(closed=False, contacts=set(contacts), pos=grip_pos, held=held)
    return WorldState(t=55.0, objects={"RdYogurt": yog}, grippers={"right": g, "left": GripperState(closed=False)})


def test_far_contact_dropped():
    s = _state((-6.021, -0.945, 0.797), {"RdYogurt"}, held={"RdYogurt"})
    assert _hook().drop_far_hand_contacts(s, 0.08) == 1
    assert s.grippers["right"].contacts == set()
    assert not s.grippers["right"].held


def test_near_contact_kept():
    s = _state((-6.021, -0.945, 0.697), {"RdYogurt"})      # 夹爪中心离包围盒顶 1.5 cm：真接触
    assert _hook().drop_far_hand_contacts(s, 0.08) == 0
    assert s.grippers["right"].contacts == {"RdYogurt"}


def test_part_contact_and_switch_off():
    s = _state((-6.021, -0.945, 0.797), {"RdYogurt.lid"})
    assert _hook().drop_far_hand_contacts(s, 0.0) == 0       # 关掉
    assert _hook().drop_far_hand_contacts(s, 0.08) == 1      # 部位名按物体 id 找包围盒
