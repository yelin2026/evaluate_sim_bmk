"""契约 grip_delta：夹爪“闭合”阈值（2026-12-01，G2 crsB 夹爪抓 65 mm 柠檬只合拢 0.141 < 缺省 0.15）"""
from bmk.contract import AssetContract


def test_grip_delta_from_contract():
    assert AssetContract({"version": "t", "grip_delta": 0.03}).grip_delta == 0.03


def test_grip_delta_absent_keeps_hook_default():
    assert AssetContract({"version": "t"}).grip_delta is None
