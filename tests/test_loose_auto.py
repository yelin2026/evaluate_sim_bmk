"""契约没写 loose_zones 时购物篮 / 购物车自动当散放区（12-03 超市 r3：提篮走时篮里的可乐歪了被判 knock_over）。"""
from bmk.contract import AssetContract


def _data(**extra):
    d = {"version": "bmkgen-0.1", "categories": {
        "basket": {"instances": [{"id": "Basket", "prim": "/W/Basket"}]},
        "cart": {"instances": [{"id": "ShoppingCart", "prim": "/W/Cart"}]},
        "storage_bin": {"instances": [{"id": "StorageBin", "prim": "/W/Bin"}]},
        "can": {"instances": [{"id": "Cola", "prim": "/W/Cola"}]}}}
    d.update(extra)
    return d


def test_auto_loose_zones_for_basket_and_cart():
    c = AssetContract(_data())
    assert set(c.loose_zones) == {"Basket.cavity", "ShoppingCart.cavity"}
    assert c.instances["Basket"].parts["cavity"]["derive"] == "aabb_shrink"
    assert "cavity" not in c.instances["StorageBin"].parts


def test_explicit_loose_zones_kept():
    assert AssetContract(_data(loose_zones=[])).loose_zones == []
    assert AssetContract(_data(loose_zones=["Basket.cavity"])).loose_zones == ["Basket.cavity"]
