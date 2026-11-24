"""资产契约：按类别给默认受力上限（附来源），实例没写时继承、写了以实例为准。"""
from pathlib import Path

from bmk.contract import AssetContract

ROOT = Path(__file__).resolve().parent.parent


def _c(**cats):
    return AssetContract({"version": "t", "categories": cats})


def test_instance_inherits_category_default():
    c = _c(beverage_bottle={"default_max_extra_force_n": 50, "force_source": "PET 顶压",
                            "instances": [{"id": "a"}, {"id": "b", "max_extra_force_n": 80, "force_source": "供应商实测"}]})
    a, b = c.instances["a"], c.instances["b"]
    assert a.max_extra_force_n == 50 and a.force_source == "类别默认：PET 顶压"
    assert b.max_extra_force_n == 80 and b.force_source == "供应商实测"


def test_no_default_means_not_judged():
    c = _c(chips_bag={"force_source": "待数据", "instances": [{"id": "x"}]}, bag={"instances": [{"id": "y", "max_extra_force_n": 100}]})
    assert c.instances["x"].max_extra_force_n is None and c.instances["x"].force_source == ""
    assert c.instances["y"].max_extra_force_n == 100 and c.instances["y"].force_source == "实例设定"


def test_placeholder_contract_defaults():
    c = AssetContract.load(ROOT / "contracts/placeholder_geniesim.yaml")
    bottles = c.by_category["beverage_bottle"]
    assert bottles and all(i.max_extra_force_n == 60 and i.force_source.startswith("类别默认：PET") for i in bottles)
    assert c.category_force["egg_box"][0] == 35 and c.category_force["bread"][0] == 5
    assert "chips_bag" not in c.category_force
    assert c.instances["storage_bin"].max_extra_force_n == 200          # 非商品保持实例值
