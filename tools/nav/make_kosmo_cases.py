"""由 kosmo G2m 清单生成导航对照用例（configs/nav/kosmo_cases.json）：
  K01-L0..L4  开微波炉任务的开局 → 操作站位（configs/kosmo_g2m/open_microwave.json 的 robot → stance），NAV.P2P
  K02-L0..L4  抓橘子任务：右手拿着橘子（钩子 holding 初始化）从抓取站位 → 卡座桌前站位（move_orange.json 的 plan.start → plan.stand），NAV.CARRY
场景用各自的 genie_sim 任务（微波炉 / 橘子都在场景里），地图 configs/nav/maps/kosmo_teahouse。
  python3 tools/nav/make_kosmo_cases.py
"""
import json
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
cases = []
for m in json.load(open(REPO / "configs/kosmo_g2m/open_microwave.json")):
    L = m["layout"]
    cases.append({"id": f"K01-{L}", "kind": "k01_stance", "card": "NAV.P2P", "task": m["task"],
                  "start": m["robot"], "goal": m["stance"],
                  "desc": f"开微波炉 {L}：开局 {m['robot']} → 操作站位 {m['stance']}（参考解的站位）"})
for m in json.load(open(REPO / "configs/kosmo_g2m/move_orange.json")):
    L, P = m["layout"], m["plan"]
    cases.append({"id": f"K02-{L}", "kind": "k02_carry", "card": "NAV.CARRY", "task": m["task"],
                  "start": P["start"], "goal": P["stand"], "carry": {"obj": m["bindings"]["orange"], "hand": "right"},
                  "gripper_force": 4,
                  "desc": f"抓橘子 {L}：右手拿着橘子从抓取站位 {P['start']} → {m['bindings'].get('goal_table')} 桌前站位 {P['stand']}"})
out = {"scene": "kosmo 家电店茶水间（G2 移动版）", "map": "configs/nav/maps/kosmo_teahouse",
       "nav_params": {"allow_squeeze": True},     # 水吧台和岛台之间的过道只比底盘宽 5 cm
       "_doc": "tools/nav/make_kosmo_cases.py 生成；导航技能（--policy nav）和 base_move 式直线走（--policy direct）对照", "cases": cases}
(REPO / "configs/nav/kosmo_cases.json").write_text(json.dumps(out, ensure_ascii=False, indent=1))
print("\n".join(f"{c['id']} {c['start']} → {c['goal']}" for c in cases))
