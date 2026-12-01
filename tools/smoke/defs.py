"""能力冒烟 BMK 定义（12 项能力 × 3–4 个）。tools/smoke/build.py 从这里生成判定卡、genie_sim 场景、批跑清单。

每个 BMK：
  id / cap            CS-<能力>-<n>，被测能力
  background          genie_sim 背景（eval_tasks/<名>.json：场景外壳 + 机器人站位）
  objects             摆在 /World/Objects 下的物体（桌面坐标系：桌子中心为原点，台面高 TOP）
  bindings            判定卡参数（物体 id、期望答案等）
  card                判定卡（task 级，capabilities 只写被测能力）
  cases               ref（参考解，应判成功）/ idle（不动不答，应超时失败）/ wrong（故意做错，应打指定失败标签）
                      每个 case：script（tools/agent_server.py 的技能列表）、env（钩子环境变量，如 BMK_SELFTEST）、
                      expect（{success, first_tag, tags}：tools/smoke/check.py 按它核对判定结果）
"""
from __future__ import annotations

import json
from pathlib import Path

import yaml

CASES = ("ref", "idle", "wrong")
GENIE_PREFIX = "g2op_"
SIZES = json.loads((Path(__file__).resolve().parent / "asset_sizes.json").read_text())
TOP = 0.73          # 桌面 table_019 顶面高度（2026-11-30 探针实测：世界系 = 桌面系，台面 z 0.73；机器人底座在 x = -0.71）
BASE_X = 0.71       # base_link 系 = 世界系 + (0.71, 0, 0)（脚本 move_to 的 xyz 用 base_link 系）
BG_TABLE = "table_task_1_g2_op"   # 桌面背景：home_b，G2 固定底座，桌子 benchmark_table_019 在原点


# ---------------------------------------------------------------- 物体
def ob(oid, asset, x, y, yaw=0.0, cat=None, color=None, z=None, kinematic=False, drop=0.005, quat=None, desc=""):
    a = asset if "/" in asset else _find(asset)
    sz = SIZES.get(a)
    if z is None:
        z = round(TOP + drop - (sz["zmin"] if sz else -0.03), 4)
    return {"id": oid, "asset": a, "pos": (x, y, z), "yaw": yaw, "quat": quat, "category": cat or a.split("/")[-2],
            "color": color, "kinematic": kinematic, "desc": desc}


def _find(name):
    for k in SIZES:
        if k.endswith("/" + name):
            return k
    raise KeyError(name)


def table():
    return ob("cs_table", "benchmark/table/benchmark_table_019", 0.0, 0.0, z=0.265, kinematic=True, cat="table")


def size(oid_asset):
    return SIZES[_find(oid_asset) if "/" not in oid_asset else oid_asset]["size"]


# ---------------------------------------------------------------- 脚本技能
def wait(s):
    return {"skill": "wait", "args": {"secs": s}}


def pick(o, arm="right", grasp="top"):
    return {"skill": "pick", "args": {"object": o, "arm": arm, "grasp": grasp}}


def place_on(o, arm="right"):
    return {"skill": "place", "args": {"arm": arm, "on": o}}


def place_at(wx, wy, z, arm="right"):
    """放到世界系 (wx, wy) 上方、物体中心高 z 处并松手（place 再往下最多找 4 cm 支撑面）。往碗里放用这个：
    place on=碗 的目标是碗口上方，往下 4 cm 碰不到碗底就松手，积木掉 10 cm 弹出碗（2026-11-30 第三轮）。"""
    return {"skill": "place", "args": {"arm": arm, "xyz": [round(wx + BASE_X, 3), wy, z]}}


def place_near(o, side, arm="right"):
    return {"skill": "place", "args": {"arm": arm, "near": o, "side": side}}


def move_to(o=None, off=(0, 0, 0), arm="right", xyz=None, max_n=40, down=False):
    a = {"arm": arm, "max_n": max_n}
    if down:
        a["down"] = True
    if xyz is not None:
        a["xyz"] = list(xyz)
    else:
        a.update(object=o, offset=list(off))
    return {"skill": "move_to", "args": a}


def move_ee(dx=0, dy=0, dz=0, arm="right"):
    return {"skill": "move_ee", "args": {"arm": arm, "dx": dx, "dy": dy, "dz": dz}}


def move_both(dx=0, dy=0, dz=0):
    return {"skill": "move_both", "args": {"dx": dx, "dy": dy, "dz": dz}}


def grip(action, arm="right"):
    return {"skill": "gripper", "args": {"arm": arm, "action": action}}


def answer(key, value):
    return {"skill": "answer", "args": {"key": key, "value": value}}


def upright(o, arm="right"):
    return {"skill": "upright", "args": {"object": o, "arm": arm}}


def done():
    return {"skill": "done", "args": {"success": True, "summary": "script"}}


def expect(success, first_tag=None, tags=(), absent=()):
    return {"success": success, "first_tag": first_tag, "tags": list(tags), "absent": list(absent)}


def idle_case(t_max, tags=(), first="timeout"):
    return {"script": [wait(t_max + 15)], "expect": expect(False, first, tags)}


# ---------------------------------------------------------------- 判定卡
def card(cid, name, cap, instr, steps, goal, t_max, params, failure_tags=None, violations=None, answers=None,
         extra_caps=(), order=None, t_hold=1.0, init=None, notes=""):
    c = {"id": cid, "version": "0.1.0", "level": "task", "kind": "basic", "name_zh": name,
         "capabilities": [cap, *extra_caps], "params": params, "related": [], "init": init or [],
         "steps": steps, "goal": goal, "t_max": t_max, "t_hold": t_hold,
         "violations": violations if violations is not None else ["knock_over", "drop_outside"],
         "instructions": instr if isinstance(instr, list) else [instr],
         "body": {"embodiments": ["wheeled"]}}
    if order:
        c["order"] = order
    if failure_tags:
        c["failure_tags"] = failure_tags
    if answers:
        c["answers"] = answers
    if notes:
        c["notes"] = notes
    return c


def p_obj(*cats):
    return {"type": "object_ref", "category": list(cats) or ["object"]}


# ---------------------------------------------------------------- BMK 列表
BMKS = []


def bmk(**kw):
    kw.setdefault("background", BG_TABLE)
    c = kw["card"]
    if not c.get("related") and kw.get("related") is None:
        # related = 本题要操作 / 作答涉及的物体：knock_over / push 不监控它们（被抓起时会倾斜），drop_outside 只监控它们。
        # 2026-11-30 第一轮：related 留空时，抓起的积木在手里转 32° 被判 knock_over（致命），掉到地上的目标反而不判 drop_outside
        rel = []
        for k, p in c["params"].items():
            if p["type"] == "object_ref":
                rel.append(f"${k}")
            elif p["type"] == "object_list":
                rel.append(f"${k}")
        c["related"] = rel
    elif kw.get("related") is not None:
        c["related"] = kw["related"]
    BMKS.append(kw)
    return kw


def all_bmks():
    if not BMKS:
        import bmks  # noqa: F401  （注册 44 个 BMK）
    return BMKS


def contract_yaml():
    """资产契约：每个物体一条（id = prim 名，钩子按名字跟踪 /World/Objects 的子 prim），加上部位 / 区域。"""
    cats = {}
    seen = {}
    for b in all_bmks():
        for o in b.get("objects", []):
            if o["category"] == "table":
                continue
            if o["id"] in seen:     # 同一个 id 在多个 BMK 里出现：部位 / 属性合并（第五轮发现只留第一次出现的，TOOL-3 的 spill 丢了）
                inst = seen[o["id"]]
                more = dict(b.get("parts", {}).get(o["id"], {}))
                if more:
                    inst.setdefault("parts", {}).update(more)
                continue
            inst = {"id": o["id"], "name_zh": o.get("desc") or o["id"], "prim": f"/World/Objects/{o['id']}"}
            parts = {k: dict(v) for k, v in PARTS.get(o["category"], {}).items()}
            parts.update(b.get("parts", {}).get(o["id"], {}))
            if parts:
                inst["parts"] = parts
            attrs = {k: v for k, v in (("color", o.get("color")),) if v}
            attrs.update(b.get("attrs", {}).get(o["id"], {}))
            if attrs:
                inst["attrs"] = attrs
            seen[o["id"]] = inst
            cats.setdefault(o["category"], {"instances": []})["instances"].append(inst)
    c = {"version": "smoke-0.1", "source": "tools/smoke/defs.py（能力冒烟 BMK）", "floor_z": 0.0, "grip_nominal_n": 28,
         "robot_radius_m": 0.35, "categories": cats}
    class _NoAlias(yaml.SafeDumper):
        def ignore_aliases(self, data):
            return True
    return "# 能力冒烟 BMK 资产契约（tools/smoke/build.py 生成）\n" + yaml.dump(c, Dumper=_NoAlias, allow_unicode=True, sort_keys=False, width=140)


# 类别缺省部位：容器的腔体、瓶子的上方向
PARTS = {
    "bowl": {"cavity": {"derive": "aabb_shrink", "factor": 0.9, "extend_up_m": 0.05}},   # 敞口：堆高的也算在碗里
    "plate": {"cavity": {"derive": "aabb_shrink", "factor": 0.95}},
    "storage_bin": {"cavity": {"derive": "aabb_shrink", "factor": 0.9}},
    "carton": {},
}
