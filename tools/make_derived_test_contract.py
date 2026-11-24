"""生成派生关系 / 污渍仿真验证用的测试契约（正式契约 + 测试装置），写到 out/derived_test_contract.yaml。

stock_and_straighten_shelf 场景里没有扫码窗、按键、挂钩、污渍，用按世界坐标标的测试区域顶替（2026-11-23 按回合录到的位姿定）：
- test_rig.window：货架层 2 深处（x -0.60 ~ -0.50）上方的扫描区，光线竖直向下；葡萄汁条码面取开局时朝上的那个局部方向
  → 葡萄汁滑进去应解码 1 次；--flip 把条码面反过来（朝下），应 0 次
- test_rig.button：右手抓起橙汁、抬高后停住的位置（夹爪中心 -0.065, -0.636, 1.019）外扩 1.5 cm → 应触发 1 次
- test_rig.rod：穿过抬高后橙汁顶部的钩杆 → 夹着时不算挂上；穿过滑到位后葡萄汁顶部 → 放在货架层上也不算挂上
- market00_shelf_012.spill：货架层 2 上葡萄汁滑过的一条（x -0.60 ~ -0.30，y -0.36 ~ -0.26）→ 干污渍，滑一趟擦掉约八成
"""
import argparse
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
ap = argparse.ArgumentParser()
ap.add_argument("--out", default=str(ROOT / "out/derived_test_contract.yaml"))
ap.add_argument("--flip", action="store_true", help="条码面反过来（对照：应扫不到）")
a = ap.parse_args()
sys.path.insert(0, str(ROOT))
from bmk.spec import load_yaml  # noqa: E402

c = load_yaml((ROOT / "contracts/placeholder_geniesim.yaml").read_text(encoding="utf-8"))
c["version"] += "+derived-test"
bb = c["categories"]["beverage_bottle"]["instances"]
for inst in bb:
    if inst["id"] == "genie_beverage_bottle_009_06":
        n = [0.0, 0.755, -0.656]           # 开局姿态（绕 x 转 131°）下朝上的局部方向
        inst.setdefault("parts", {})["barcode"] = {"normal": [-v for v in n] if a.flip else n}
for inst in c["categories"]["shelf_layer"]["instances"]:
    if inst["id"] == "market00_shelf_012":
        inst["parts"]["spill"] = {"derive": "world_box", "lo": [-0.60, -0.36, 1.019], "hi": [-0.30, -0.26, 1.039]}
c["categories"]["scan_window"] = {"instances": [{"id": "test_rig", "name_zh": "测试装置", "prim": "", "parts": {
    "window": {"derive": "world_box", "lo": [-0.60, -0.40, 1.04], "hi": [-0.50, -0.22, 1.25], "dir": [0, 0, -1]},
    "button": {"button": True, "derive": "world_box", "lo": [-0.080, -0.651, 1.004], "hi": [-0.050, -0.621, 1.034]},
    "rod": {"derive": "world_box", "lo": [-0.12, -0.645, 1.06], "hi": [-0.01, -0.635, 1.07]},
}}]}
c["categories"]["peg_hook"] = {"instances": [{"id": "test_rod2", "name_zh": "测试钩杆 2", "prim": "", "parts": {
    "rod": {"derive": "world_box", "lo": [-0.60, -0.315, 1.17], "hi": [-0.50, -0.305, 1.18]}}}]}
for inst in bb:
    if inst["id"] in ("genie_beverage_bottle_008", "genie_beverage_bottle_009_06"):
        inst["parts"]["hang_hole"] = {}
Path(a.out).parent.mkdir(parents=True, exist_ok=True)
Path(a.out).write_text(yaml.safe_dump(c, allow_unicode=True, sort_keys=False), encoding="utf-8")
print(a.out)
