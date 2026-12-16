"""判定卡检查点的中文名：按检查点的判定式自动翻译（12-08）。

generative-sim-bmk 评测包的判定卡只有英文检查点 id（done、in_1、turned、pouring …），报告里直接显示原名看不懂；
同一个 id 在不同卡里意思也不同（done 在“放进洗衣篮”和“对折毛巾”里各指一件事）。这里按卡里该检查点的 expr
（holding / lifted / joint_ge / in_local_box / fluid_ge / coverage_le …）拼一句中文，物体名取契约里的 name_zh。
a2a_report_data.py 把结果写进每回合的 "cp_zh"（{检查点 id: 中文名}），报告按回合查；没有的回退到 report_auto.CP_ZH。
"""
from __future__ import annotations

REGION_ZH = {"pinned": "毛巾平铺在台面上的部分", "lift": "毛巾离台面不够高的部分", "out": "毛巾落在目标外的部分",
             "uncover": "碗没被盖住的部分", "corner_d": "毛巾对角没对齐的部分", "area": "毛巾摊开的面积"}


def _obj(v, names):
    if not isinstance(v, str):
        return "目标"
    k = v.lstrip("$").split(".")[0]
    return names.get(k) or names.get(v) or {"art": "柜门", "obj": "目标物体", "container": "容器", "tool": "工具",
                                             "mark": "目标点", "d1": "物品"}.get(k, k)


def _num(x):
    try:
        f = float(x)
    except (TypeError, ValueError):
        return str(x)
    return f"{f:g}"


def label(expr, names=None) -> str:
    """一个判定式 → 一句中文。names：卡参数名（obj、container…）→ 物体中文名。"""
    names = names or {}
    if not isinstance(expr, dict) or not expr:
        return "—"
    (k, a), = list(expr.items())[:1]
    o = lambda key="obj": _obj((a or {}).get(key), names) if isinstance(a, dict) else "目标"   # noqa: E731
    if k == "all":
        parts = list(a or [])
        held = {(p.get("holding") or {}).get("obj") for p in parts if isinstance(p, dict) and "holding" in p}
        rest = [p for p in parts if not (isinstance(p, dict) and "holding" in p)]
        if held and rest:          # “拿着 X 做某事”：抓住是前提，只写后面的动作
            kinds = [next(iter(p)) for p in rest if isinstance(p, dict) and p]
            if kinds[:1] == ["lifted"]:
                return "抓住并" + "，".join(label(p, names) for p in rest)
            if kinds[:1] == ["human_holding"]:
                return "机器人和人同时握住" + _obj((rest[0]["human_holding"] or {}).get("obj"), names)
            return "拿着" + "、".join(_obj(h, names) for h in held) + "，" + "，".join(label(p, names) for p in rest)
        out = []
        for p in parts:
            s = label(p, names)
            if s not in out:
                out.append(s)
        return "，".join(out)
    if k == "any":
        return " 或 ".join(label(p, names) for p in a or [])
    if k == "not":
        inner = a if isinstance(a, dict) else {}
        (ik, ia), = list(inner.items())[:1] if inner else (("", {}),)
        ia = ia or {}
        if ik == "released":
            return f"手接触到{_obj(ia.get('obj'), names)}"
        if ik == "tilted":
            return f"{_obj(ia.get('obj'), names)}没倾倒（< {_num(ia.get('min_deg'))}°）"
        if ik == "displaced":
            return f"{_obj(ia.get('obj'), names)}没被推动（< {_num(ia.get('min_cm'))} cm）"
        if ik == "coverage_le":
            reg = str(ia.get("region", "")).split(".")[-1]
            if reg == "pinned":
                return "毛巾被拿起（不再平铺在台面上）"
            if reg == "lift":
                return "毛巾被提起离开台面"
            return f"{REGION_ZH.get(reg, reg)}超过 {100 * float(ia.get('max_ratio') or 0):.0f}%"
        if ik == "joint_ge" and float(ia.get("deg") or 0) >= 1:
            return label({"joint_le": ia}, names)
        if ik == "joint_le" and float(ia.get("deg") or 0) >= 1:
            return label({"joint_ge": ia}, names)
        if ik == "on_polygon":
            return f"{_obj(ia.get('obj'), names)}离开台面"
        return "不" + label(inner, names)
    a = a or {}
    if k == "holding":
        return f"抓住{o()}"
    if k == "lifted":
        return f"抬起{o()} ≥ {_num(a.get('min_cm'))} cm"
    if k == "released":
        return f"松开{o()}"
    if k == "displaced":
        return f"{o()}移动 ≥ {_num(a.get('min_cm'))} cm"
    if k in ("joint_ge", "joint_le"):
        j = str(a.get("joint", ""))
        who = _obj(j, names)
        v = float(a.get("deg") or 0)
        if abs(v) < 1:            # 平移关节（单位米）：抽屉拉出、盖子抬起
            return f"{who}拉出 ≥ {100 * abs(v):.0f} cm" if j.endswith(".door") else f"{who}抬起 ≥ {100 * abs(v):.0f} cm"
        if j.lstrip("$").startswith("art."):   # 柜门 / 微波炉门 / 冰箱门
            # joint_le 是“关到”；开门方向为负的关节，正负号反过来
            return f"{who}门关到 ≤ {abs(v):g}°" if (k == "joint_le") == (v > 0) else f"{who}门打开到 ≥ {abs(v):g}°"
        return f"{who}转过 ≥ {abs(v):g}°"
    if k == "in_local_box":
        return f"{o()}放进{_obj(a.get('frame'), names)}"
    if k == "local_box_count_ge":       # 扫地 / 收纳类：几件东西进到容器里
        objs = [_obj(x, names) for x in a.get("objs") or []]
        n = int(float(a.get("n") or 0))
        more = f"（≥ {n} 个）" if len(objs) > 1 and n else ""
        return f"{'、'.join(objs) or '目标'}进到{_obj(a.get('frame'), names)}里{more}"
    if k == "on_polygon":
        return f"{o()}放到目标台面上"
    if k == "near_polygon":
        return f"{o()}到目标台面附近"
    if k == "near_point":
        return f"{o()}对准目标位置（{100 * float(a.get('dist_m') or 0):.0f} cm 内）"
    if k == "tilted":
        return f"{o()}倾斜 ≥ {_num(a.get('min_deg'))}°"
    if k == "fluid_ge":
        key = {"in_dst": "倒进目标的液体", "in_src": "留在原容器的液体"}.get(a.get("key"), a.get("key"))
        return f"{key} ≥ {100 * float(a.get('min') or 0):.0f}%"
    if k == "fluid_le":
        key = {"spilled": "洒出的液体"}.get(a.get("key"), a.get("key"))
        return f"{key} ≤ {100 * float(a.get('max') or 0):.0f}%"
    if k == "coverage_le":
        reg = str(a.get("region", "")).split(".")[-1]
        return f"{REGION_ZH.get(reg, reg)} ≤ {100 * float(a.get('max_ratio') or 0):.0f}%"
    if k == "human_holding":
        return f"人手握住{o()}"
    if k == "ever_for":
        return f"{label(a.get('expr') or {}, names)}（持续 {_num(a.get('s'))} s）"
    if k == "answered":
        return {"clarify": "主动追问澄清"}.get(a.get("key"), f"作答 {a.get('key')}")
    if k == "robot_near":
        return f"走到{_obj(a.get('target'), names)} {_num(a.get('dist_m'))} m 内"
    if k == "robot_in_polygons":
        return "走进目标区域"
    if k == "facing":
        return f"面朝{_obj(a.get('target'), names)}（偏差 < {_num(a.get('max_deg'))}°）"
    if k == "robot_still":
        return "停稳"
    if k == "centered":
        return f"{o()}居中"
    return k


# 常见检查点 id 的短名（整卡判定式太长时用；按卡判定式翻译的长名放在悬停提示 / 说明里）
SHORT = {"touch": "接触目标", "grasp": "抓住", "grasp_1": "抓住", "lifted": "抬起", "lifted_1": "抬起",
         "carried": "搬到目标附近", "placed": "放到目标上", "in_1": "放进容器", "arrived": "到达目标", "stopped": "停稳并朝向目标",
         "offered": "递到人手边", "handed": "人接住、松手", "asked": "主动追问", "pouring": "开始倒进", "poured": "倒够量",
         "turned": "开始转动", "tight": "拧紧", "driven": "拧到位", "unlocked": "拧松", "lid_off": "盖子取下", "done": "达成目标"}


def labels(spec: dict, bindings: dict | None = None, contract=None) -> dict:
    """{检查点 id: 中文名}。bindings：卡参数 → 契约实例 id；contract：bmk.contract.AssetContract（取 name_zh）。"""
    names = {}
    for p, v in (bindings or {}).items():
        if isinstance(v, str):
            inst = getattr(contract, "instances", {}).get(v) if contract is not None else None
            names[p] = getattr(inst, "name_zh", None) or v.split(".")[-1]
    out = {}
    for s in (spec or {}).get("steps") or []:
        try:
            out[s["id"]] = label(s.get("expr") or {}, names)
        except Exception:
            out[s["id"]] = SHORT.get(s["id"], s["id"])
    return out
