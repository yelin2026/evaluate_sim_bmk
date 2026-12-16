"""按回合数据自动写报告里的文字：五层总览卡片、“本次结论”。规则固定，每轮评测出的句式都一样，不靠人或 Claude 手写。
规则和措辞在这里改；格式约束在 report_spec.py（check_conclusions 会再检查一遍）。"""
import math
import re
from collections import Counter, defaultdict
from pathlib import Path

class _Names(dict):
    """查不到的键给默认值（12-04：五层报告原来只认 K01–K03 三张手写卡，generative-sim-bmk 的卡名、检查点一查就 KeyError）。"""

    def __init__(self, d, missing):
        super().__init__(d)
        self._missing = missing

    def __missing__(self, k):
        return self._missing(k)

    def get(self, k, default=None):
        return self[k] if k in self else self._missing(k)


KOSMO_TASKS = ("K01", "K02", "K03")
TASK_LIST = list(KOSMO_TASKS)          # 本轮报告按哪些任务列：茶水间数据 = K01–K03；其他数据 = 数据里实际有的卡（use_episodes 设）
TASK_ZH = _Names({"K01": "开微波炉", "K02": "把橘子拿到卡座桌", "K03": "饮料放进购物车"}, lambda k: str(k))
# K02 在 2026-11-25 从保温壶改成橘子（docs/kosmo_tasks/K02_orange.md）。报告按回合实际跑的 kosmo_task 起名，
# 旧数据不能被写成橘子：各脚本读完 episodes 后调 use_episodes(EP)。
K02_OBJ = {"move_thermos_to_table": "保温壶", "move_orange_to_table": "橘子"}
K02_NAME = {"move_thermos_to_table": "把保温壶搬到卡座桌（旧版）", "move_orange_to_table": "把橘子拿到卡座桌"}
K02_OBJ_ZH = ["橘子"]


def use_episodes(eps):
    """按数据里 K02 回合的 kosmo_task 设 K02 的名字和物体词；两种都有时并列写出。
    12-04：数据里有 K01–K03 以外的卡（generative-sim-bmk 评测包）时，任务名 / 基础或长程按回合里记的判定卡 name_zh / kind，
    TASK_LIST 换成数据里实际有的卡。"""
    specs = sorted({e.get("spec") for e in eps if e.get("spec")})
    if any(s not in KOSMO_TASKS for s in specs):
        TASK_LIST[:] = specs
        # 检查点名是 K02（橘子）/ K03（瓶子）写的；别的卡同名检查点用通用叫法
        CP_ZH.update({"grasp": "抓住目标", "lifted": "抬起", "carried": "搬到目标附近", "placed": "放稳在目标上",
                      "door_60": "门开到 60°"})
        for t in ("never_grasped",):
            PENALTY_ZH[t] = "没抓住目标"
        for e in eps:
            sp = e.get("spec")
            if sp and sp not in KOSMO_TASKS:
                if e.get("task_name_zh"):
                    TASK_ZH[sp] = e["task_name_zh"]
                KIND_ZH[sp] = "长程" if e.get("task_kind") == "long_horizon" else "基础"
    ks = sorted({e.get("kosmo_task") for e in eps if e.get("spec") == "K02" and e.get("kosmo_task") in K02_NAME})
    if not ks:
        return
    TASK_ZH["K02"] = " / ".join(K02_NAME[k] for k in ks)
    obj = "/".join(K02_OBJ[k] for k in ks)
    K02_OBJ_ZH[0] = obj
    CP_ZH["grasp"] = f"抓住{obj}"
    for t in ("never_grasped",):
        PENALTY_ZH[t] = f"没抓住{obj}"
KIND_ZH = _Names({"K01": "基础", "K02": "基础", "K03": "长程"}, lambda k: "基础")
CP_ZH = _Names({"touch": "碰到门或把手", "door_20": "门开到 20°", "door_45": "门开到 45°", "door_60": "门开到 60°（目标）",
         "grasp": "抓住橘子", "lifted": "抬起 ≥ 5 cm", "carried": "拿到目标台面 0.5 m 内", "placed": "放稳在目标台面上",
         "cart_held": "握住购物车", "cart_at_counter": "购物车到台前",
         "grasp_1": "抓住第 1 瓶", "lifted_1": "抬起第 1 瓶", "in_cart_1": "第 1 瓶进车",
         "grasp_2": "抓住第 2 瓶", "lifted_2": "抬起第 2 瓶", "in_cart_2": "第 2 瓶进车",
         "grasp_3": "抓住第 3 瓶", "lifted_3": "抬起第 3 瓶", "in_cart_3": "第 3 瓶进车",
         "arrived": "到达目标", "stopped": "停稳并朝向目标", "gripped": "握住", "both_hands": "双手握住",
         "upright": "扶正", "out_1": "取出", "in_1": "放进容器", "on_top": "叠放到上面", "crossed": "开过门槛"},
        lambda k: str(k))
# 检查点 → 单步大类（Instruction 层按大类统计）
CP_CAT = _Names({"touch": "接触 / 靠近", "door_20": "铰接开合", "door_45": "铰接开合", "door_60": "铰接开合",
          "grasp": "抓取", "grasp_1": "抓取", "grasp_2": "抓取", "grasp_3": "抓取",
          "lifted": "抬起", "lifted_1": "抬起", "lifted_2": "抬起", "lifted_3": "抬起",
          "carried": "搬运", "placed": "放置", "in_cart_1": "放入容器", "in_cart_2": "放入容器", "in_cart_3": "放入容器",
          "cart_held": "推车（G2 版不考）", "cart_at_counter": "推车（G2 版不考）"}, lambda k: _cp_cat(k))


def _cp_cat(k):
    """K01–K03 以外的检查点按名字归大类。"""
    k = str(k)
    for pre, cat in (("door", "铰接开合"), ("touch", "接触 / 靠近"), ("grasp", "抓取"), ("grip", "抓取"),
                     ("both_hands", "抓取"), ("lift", "抬起"), ("carr", "搬运"), ("cart", "推车"), ("in_", "放入容器"),
                     ("out", "取出"), ("place", "放置"), ("on_", "放置"), ("upright", "放置"), ("arriv", "导航"),
                     ("stop", "导航"), ("cross", "导航"), ("reach", "导航")):
        if k.startswith(pre):
            return cat
    return "其他"
# 首个失败检查点 → 失败归因
STAGE = {"touch": "没碰到目标", "door_20": "碰到了但拉不开门", "door_45": "门开度不够", "door_60": "门开度不够",
         "grasp": "抓取失败", "grasp_1": "抓取失败", "grasp_2": "抓取失败", "grasp_3": "抓取失败",
         "lifted": "抓住后没抬起 / 滑脱", "lifted_1": "抓住后没抬起 / 滑脱", "lifted_2": "抓住后没抬起 / 滑脱", "lifted_3": "抓住后没抬起 / 滑脱",
         "carried": "没拿到目标处", "placed": "没放稳 / 放错", "in_cart_1": "没放进车", "in_cart_2": "没放进车",
         "in_cart_3": "没放进车", "cart_held": "推车（不考）", "cart_at_counter": "推车（不考）"}
SKIP_CP = ("cart_held", "cart_at_counter")      # G2 版装饮料不推车：车一开始就停在台边
VIOL_ZH = {"drop_outside": "东西掉在目标外", "knock_over": "碰倒物体", "tipped": "杯子 / 容器倒了", "push": "推动了不该动的物体", "fallen": "机器人跌倒",
           "collision_scene": "撞到场景", "collision_human": "碰到人", "damage": "损坏物体"}
# 失败标签 / 扣分标签（判定卡 failure_tags；violation:* 用 VIOL_ZH）。K02 按 docs/kosmo_tasks/K02_orange.md（2026-11-25 改成橘子）
PENALTY_ZH = {"never_touched": "没碰到微波炉", "insufficient_opening": "门开度不够", "door_closed_again": "门开够后又关回去",
              "microwave_moved": "微波炉被拖动", "microwave_tipped": "微波炉被拉斜", "blocked_by_robot": "站在门扫过的区域里挡门",
              "never_grasped": "没抓住橘子", "dropped_in_transit": "搬运途中掉落", "orange_on_floor": "橘子掉在地上",
              "wrong_place": "放错位置", "orange_rolled_off": "放上桌后滚出台面", "still_holding": "到结束还没松手",
              "cart_not_at_counter": "购物车没到台前", "cart_tipped": "购物车倾倒", "cart_hit_counter": "购物车撞台",
              "drink_on_floor": "饮料掉在地上", "drink_dropped_in_transit": "饮料途中掉落", "drink_fell_out": "饮料掉出车外",
              "not_all_in_cart": "没有全部放进车", "others_disturbed": "碰动了其他物体", "robot_hit_furniture": "机器人撞到台面 / 桌子",
              "robot_fell": "机器人跌倒",
              "thermos_on_floor": "保温壶掉在地上", "thermos_tipped": "保温壶放倒 / 放歪"}


def penalty_zh(tag):
    if tag.startswith("violation:"):
        return "违规：" + VIOL_ZH.get(tag.split(":", 1)[1], tag.split(":", 1)[1])
    return PENALTY_ZH.get(tag, tag)


T_MAX_FALLBACK = {"K01": 60, "K02": 180, "K03": 300}
# 结束类别（a2a_report_data.end_class 判）：做完 / 失败（做错结束）/ 未完成（没做完就被截断）/ 无效
END_ZH = {"success": "做完", "failed": "失败", "unfinished_wall": "未完成：到墙钟预算", "unfinished_quota": "未完成：额度用完被停",
          "unfinished_planner": "未完成：规划器耗尽", "unfinished_segment": "未完成：平台分段步数上限",
          "unfinished_other": "未完成：其他", "invalid": "无效"}
UNF_ZH = {"unfinished_wall": "到墙钟预算", "unfinished_segment": "平台分段步数上限", "unfinished_quota": "额度用完被停",
          "unfinished_planner": "规划器耗尽", "unfinished_other": "其他"}
END_DEF = ("做完 = 判定卡判成功；失败 = 做错结束（致命违规，或到判定卡时限 t_max 还没完成）；"
           "未完成 = 没做完就被截断（墙钟预算到、额度用完被停、规划器耗尽、Genie Sim 分段步数上限到），不代表做错。")


def end_class(e):
    """回合的结束类别；老数据没有 end_class 时按成败退回 success / failed。"""
    if not e.get("valid", True):
        return "invalid"
    return e.get("end_class") or ("success" if e.get("success") else "failed")


def is_unfinished(e):
    return end_class(e).startswith("unfinished")


def class_counts(es):
    """(做完, 失败, 未完成) 个数。"""
    c = Counter(end_class(e) for e in es)
    return c["success"], c["failed"], sum(v for k, v in c.items() if k.startswith("unfinished"))


def unfinished_txt(es):
    """未完成按原因列，如 “到墙钟预算 3，额度用完被停 2”。"""
    c = Counter(end_class(e) for e in es if is_unfinished(e))
    return "，".join(f"{UNF_ZH.get(k, k)} {v}" for k, v in sorted(c.items(), key=lambda kv: -kv[1]))


def t_max(spec, code_dir=None):
    """判定卡时限（秒），从 specs/tasks/<spec>.yaml 的 t_max 读；读不到用默认值。"""
    if code_dir:
        f = Path(code_dir) / "specs" / "tasks" / f"{spec}.yaml"
        if f.exists():
            m = re.search(r"^t_max:\s*([\d.]+)", f.read_text(encoding="utf-8"), re.M)
            if m:
                return float(m.group(1))
    return T_MAX_FALLBACK.get(spec)


def wilson_hi(k, n, z=1.96):
    if not n:
        return None
    p = k / n
    d = 1 + z * z / n
    return min(1.0, (p + z * z / (2 * n) + z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n))) / d)


def progress(e):
    """进度分：达成的检查点 ÷ 检查点数（G2 版 K03 去掉两个推车检查点）。"""
    st = {k: v for k, v in (e.get("subtasks") or {}).items() if not (e["spec"] == "K03" and k in SKIP_CP)}
    if not st:
        return e.get("progress") or 0
    return sum(v is not None for v in st.values()) / len(st)


_KIND_FAIL = {"grasp": "没抓住", "reach": "没碰到目标", "lift": "抓住后没抬起", "articulate": "门 / 抽屉没开够",
              "twist": "没拧到位", "pour": "没倒够", "nav": "没走到 / 没停在目标处", "dialog": "没主动澄清",
              "handover": "没递到人手里", "place": "没放到目标位置"}


def fail_label(e):
    """没成功的回合卡在哪（跨任务汇总用）：有判定卡翻译名的（generative-sim-bmk）按首个没达成检查点的动作类别归，
    K01–K03 沿用现象名 STAGE（12-08：原来直接出英文检查点 id，done / in_1 看不懂）。"""
    ff = first_failed(e)
    if any("tipped" in str(p) for p in (e.get("penalties") or [])):      # 判违规结束的，原因是倒了，不是停在哪一步
        return "杯子 / 容器倒了"
    if e.get("cp_zh") and ff:
        from diag_data import _cp_kind
        if str(ff).startswith(("shut", "closed")):
            return "门 / 抽屉没关上"
        return _KIND_FAIL.get(_cp_kind(ff, e["cp_zh"].get(ff, "")), "其他")
    return STAGE.get(ff, ff or "未知")


def cp_name(e, cid):
    return (e.get("cp_zh") or {}).get(cid) or CP_ZH.get(cid, cid)


def first_failed(e):
    ff = e.get("first_failed_step")
    if e["spec"] == "K03" and ff in SKIP_CP:
        st = e.get("subtasks") or {}
        ff = next((c for c in st if c not in SKIP_CP and st.get(c) is None), ff)
    return ff


def efforts_txt(b):
    """推理强度按调用次数列，如 “low（1,140 次）、high（8 次）”。"""
    ef = b.get("efforts") or {}
    if isinstance(ef, list):
        return "、".join(ef)
    return "、".join(f"{k}（{v:,} 次）" for k, v in ef.items())


CAT_ZH = {"NAV": "导航", "GRASP": "抓取", "PLACE": "放置", "ART": "铰接 / 按键", "DEX": "灵巧操作", "DEF": "柔性物",
          "PER": "感知 / 作答", "HRI": "人机交互"}


def short(k):
    """任务短名：去掉卡名前面的编码（“GRASP.BASKET_HANDLE 握住购物篮提手” → “握住购物篮提手”）；K01–K03 不变。"""
    nm = str(TASK_ZH[k])
    m = re.match(r"^[A-Z][A-Z0-9_]*(\.[A-Z0-9_]+)+\s+(.+)$", nm)
    return m.group(2) if m else nm


def category(k):
    """任务大类：卡名编码的第一段（NAV-1 / GRASP.X …），没有编码的按判定卡 id 前缀认（见 scene_view.task_cat）；
    K01–K03 归“基础 / 长程”。12-08：原来只认“NAV.”这种写法，九类 BMK 的“NAV-1”全落到“基础”。"""
    from scene_view import task_cat
    return task_cat(k, TASK_ZH[k], KIND_ZH[k])


def clip(text, n=68):
    """要点不超过 report_spec 的长度上限：太长就截断，末尾加“…”。"""
    return text if len(text) <= n else text[:n - 1] + "…"


def name(e):
    return f"{short(e['spec'])} {e['layout']}"


def join_names(es, limit=4):
    """同一任务的布局合在一起写（“开微波炉 L1、L3；饮料放进购物车 L2”），任务名不重复，要点不超长。"""
    es = sorted(es, key=lambda e: (e["spec"], e["layout"]))
    shown, by = es[:limit], {}
    for e in shown:
        by.setdefault(e["spec"], []).append(e["layout"])
    s = "；".join(f"{short(k)} {'、'.join(ls)}" for k, ls in by.items())
    return s + (f" 等 {len(es)} 个" if len(es) > limit else "")


INST_KIND_ZH = {"grasp": "抓取", "reach": "接触 / 靠近", "lift": "抬起", "articulate": "铰接开合", "twist": "旋拧", "pour": "倒液体",
                "nav": "导航", "dialog": "对话 / 追问", "handover": "递交", "place": "放置"}
ATOM_MIN_N = 10      # 条件口径“轮到了”的样本少于这个数：标样本不足，不拿来下“做得最好”的结论


def cp_category(e, key):
    """检查点 → 原子动作大类。K01–K03 按 CP_CAT；判定卡检查点 id（done、in_1…）认不出的按判定条件归类（同诊断页）。
    推车类（G2 版不考）返回 None：不计数，但仍在链里（没达成时后面的检查点算没轮到）。"""
    cat = CP_CAT.get(key, key)
    if cat in ("其他", key) and e.get("cp_zh"):
        from diag_data import _cp_kind
        lab = e["cp_zh"].get(key, "")
        kind = _cp_kind(key, lab)
        # 柔性物体的终态检查点（盖住 / 对折 / 落进容器，判的是布料形状）：_cp_kind 认不出会落到“放置”，单列（12-14 n27 三个毛巾任务的 done）
        if kind == "place" and any(w in lab for w in ("毛巾", "布料", "衣服", "裤子")):
            return "柔性物体整理"
        cat = INST_KIND_ZH.get(kind, cat)
    return None if str(cat).startswith("推车") else cat


def atom_rates(valid):
    """原子动作成功率（Instruction 层，12-14）：每个检查点 × 回合算一个样本，按动作大类归并。
    原口径：达成过 / 全部样本。上游没做成时，下游动作根本没轮到，也被算成失败（抓取、放置被导航、接触拖低，
    排在链首的铰接开合反而显得高）。
    条件口径（主数）：只算轮到了的样本，即判定卡里排在它前面的检查点都达成了；分子 = 轮到了且达成。
    判定卡是链式的：12-14 查 n27_final_high 141 回合、four_cat 20 回合，没有“前面没达成、后面达成”的。
    stable / n_end：回合结束时仍成立（subtasks_end，老数据没有）。"""
    per = defaultdict(lambda: {"n": 0, "ever": 0, "att": 0, "ok": 0, "stable": 0, "n_end": 0, "eps": []})
    for e in valid:
        prev = True
        end = e.get("subtasks_end")
        for key, t in (e.get("subtasks") or {}).items():
            hit = t is not None
            c = cp_category(e, key)
            if c is not None:
                r = per[c]; r["n"] += 1; r["ever"] += hit
                if prev:
                    r["att"] += 1; r["ok"] += hit
                    if hit and e not in r["eps"]:
                        r["eps"].append(e)
                if isinstance(end, dict) and key in end:
                    r["n_end"] += 1; r["stable"] += bool(end.get(key))
            prev = prev and hit
    for r in per.values():
        r["rate"] = r["ever"] / r["n"] if r["n"] else None          # 原口径
        r["cond"] = r["ok"] / r["att"] if r["att"] else None        # 条件口径
    return dict(per)


def atom_best(rates, min_n=ATOM_MIN_N):
    """条件口径最好的原子动作（轮到的样本 ≥ min_n；都不够时退到 ≥ 3 并标 few）。"""
    for lo in (min_n, 3):
        cand = [(c, r) for c, r in rates.items() if r["att"] >= lo]
        if cand:
            c, r = max(cand, key=lambda x: (x[1]["cond"], x[1]["att"]))
            return c, r, lo < min_n
    return None


def five_cards(valid, summary):
    n = len(valid); succ = sum(e["success"] for e in valid)
    mean_p = sum(progress(e) for e in valid) / n if n else 0
    best = atom_best(atom_rates(valid))
    cap = (summary.get("capability_layer") or {}).get("capabilities") or {}
    measured = {k: c for k, c in cap.items() if c.get("score") is not None}
    graded = [c for c in measured.values() if c.get("grade")]
    fails = [e for e in valid if not e["success"]]
    att = Counter(fail_label(e) for e in fails)
    top = att.most_common(1)[0] if att else ("—", 0)
    d, f, u = class_counts(valid)
    return [
        ["task", "task", "Task", f"{succ}/{n} 成功", "严格成功率（全部有效回合）",
         f"做完 {d} · 失败 {f} · 未完成 {u}；只算判完的 {d}/{d + f}" if d + f else f"做完 {d} · 失败 {f} · 未完成 {u}"],
        ["subtask", "sub", "Subtask", f"{100 * mean_p:.0f}%", "平均进度分（达成检查点占比）",
         f"最远做到第 {max((sum(v is not None for k, v in (e.get('subtasks') or {}).items() if k not in SKIP_CP) for e in valid), default=0)} 个检查点"],
        ["instruction", "ins", "Instruction", f"{100 * best[1]['cond']:.0f}%" if best else "—",
         f"做得最好的原子动作：{best[0]}（轮到这一步时做成的比例）" if best else "原子动作成功率",
         (f"轮到 {best[1]['att']} 次做成 {best[1]['ok']} 次" + ("，样本不足" if best[2] else "")) if best else "样本不足"],
        ["capability", "cap", "Capability", f"{len(measured)} 项有分", "能力雷达（其余能力本轮覆盖不到）",
         f"{len(graded)} 项评级" if graded else "基线不足 30%，都不评级"],
        ["diagnosis", "dia", "Diagnosis", f"{top[1]}/{len(fails)}", "没成功的回合（含未完成）最多卡在", f"「{top[0]}」"],
    ]


def conclusions(valid, invalid, summary, code_dir=None):
    out = []
    n = len(valid); succ = sum(e["success"] for e in valid)
    by = defaultdict(list)
    for e in valid:
        by[e["spec"]].append(e)
    # 1. 总体：做完 / 失败 / 未完成分开说，没成功的里有多少其实是没做完
    d, f, u = class_counts(valid)
    _inv = [re.sub(r"^(g2op_manip_kosmo_|g2m_manip_kosmo_|g1a2a_|bmkgen_)", "", i["task"]) for i in invalid]
    inv = ("（无效：" + "、".join(_inv[:2]) + (f" 等 {len(_inv)} 个" if len(_inv) > 2 else "") + "）") if invalid else ""
    pts = [clip(f"{n + len(invalid)} 个回合有效 {n} 个{inv}；做完 {d}，失败 {f}，未完成 {u}")]
    if u:
        pts.append(f"未完成 = 没做完就被停，不算做错：{unfinished_txt(valid)}")
    pts.append(f"成功率：全部有效回合 {succ}/{n}；只算判完的回合（成功、致命违规或到时限）{d}/{d + f}")
    his = [wilson_hi(sum(x['success'] for x in es), len(es)) for es in by.values()]
    if len(by) < 8:      # 和各页同一个门槛（scene_view.CAT_MIN_TASKS）：少于 8 个任务不按大类汇总
        rates = "各任务：" + "，".join(f"{short(k)} {sum(x['success'] for x in es)}/{len(es)}" for k, es in sorted(by.items()))
        if max((len(es) for es in by.values()), default=0) < 10 and his:
            rates += f"；95% 区间上限 {100 * min(his):.0f}–{100 * max(his):.0f}%"
        pts.append(rates)
    else:   # 任务多：按大类汇总，再说全成功 / 全失败的任务各几个（逐个任务的成绩在 Task 层表格里）
        cat = defaultdict(lambda: [0, 0])
        for k, es in by.items():
            cat[category(k)][0] += sum(x["success"] for x in es); cat[category(k)][1] += len(es)
        allok = sum(1 for es in by.values() if all(x["success"] for x in es))
        none = sum(1 for es in by.values() if not any(x["success"] for x in es))
        pts.append(clip("按大类：" + "，".join(f"{c} {a}/{b}" for c, (a, b) in sorted(cat.items(), key=lambda kv: -kv[1][1]))
                        + f"；{len(by)} 个任务 {allok} 个全成功、{none} 个全失败"))
    if succ == 0:
        title = f"严格成功 0/{n}，没成功的 {n} 个里 {u} 个没做完" if u else f"{len(by)} 个任务都没有完成，严格成功 0/{n}"
    else:
        title = f"严格成功 {succ}/{n}" + (f"，另有 {u} 个没做完" if u else "")
    out.append({"title": title, "points": pts})
    # 2. 原子动作（条件口径：轮到这一步时做成的比例；12-14 起，原口径会把上游失败算到下游动作头上）
    rates = atom_rates(valid)
    best = atom_best(rates)
    if best:
        c, r, few = best
        pts = [f"原子动作成功率（轮到这一步时做成的比例）：" + "，".join(
            f"{cc} {rr['ok']}/{rr['att']}" for cc, rr in sorted(rates.items(), key=lambda kv: -kv[1]["att"]) if rr["att"])]
        pts = [clip(pts[0], 90)]
        skew = [(cc, rr) for cc, rr in rates.items() if rr["att"] >= ATOM_MIN_N and rr["rate"] is not None and rr["cond"] - rr["rate"] >= 0.2]
        if skew:
            pts.append(clip("按全部回合算偏低、其实是前面步骤没做成拖累的：" + "，".join(
                f"{cc} {100 * rr['rate']:.0f}% → {100 * rr['cond']:.0f}%" for cc, rr in sorted(skew, key=lambda x: x[1]["rate"]))))
        far = sorted(valid, key=lambda e: -progress(e))[:2]
        if far and progress(far[0]) > 0 and len(pts) < 3:
            far_txt = lambda fs: f"做得最远：{join_names(fs)}（进度 {', '.join(f'{100 * progress(e):.0f}%' for e in fs)}）"
            pts.append(clip(far_txt(far) if len(far_txt(far)) <= 70 else far_txt(far[:1])))
        # 做得最好 / 最差的动作写在“优势 / 不足”两栏（insights.pros_cons），这里只说那两栏没有的
        if skew:
            title = f"{'、'.join(cc for cc, _ in sorted(skew, key=lambda x: x[1]['rate'])[:2])}的低分主要是前面步骤拖累的"
        elif r["cond"] < 0.5:   # 样本够的原子动作都不到一半
            title = f"原子动作普遍做不成：样本够的里最好的{c}也只有 {r['ok']}/{r['att']}"
        else:
            title = "各原子动作的成功率" + ("（样本少）" if few else "")
        title = clip(title, 30)
        out.append({"title": title, "points": pts})
    # 3. 没成功的回合卡在哪（含未完成：卡在被停时做到的位置）
    fails = [e for e in valid if not e["success"]]
    att = defaultdict(list)
    for e in fails:
        att[fail_label(e)].append(e)
    viol = defaultdict(list)
    for e in valid:
        for v in e.get("violations") or []:
            viol[v.get("type") if isinstance(v, dict) else str(v)].append(e)
    if att:
        top = sorted(att.items(), key=lambda kv: -len(kv[1]))
        pts = [clip(f"「{a}」{len(es)} 个（未完成 {sum(map(is_unfinished, es))}）：{join_names(es, 2)}") for a, es in top[:2]]
        for t, es in sorted(viol.items(), key=lambda kv: -len(kv[1]))[:2]:
            pts.append(clip(f"{VIOL_ZH.get(t, t)}（{t}）{len(es)} 次：{join_names(es, 2)}"))
        out.append({"title": "没成功的回合卡在哪（含受接口影响的）", "points": pts[:4]})
    # 4. 最弱的任务
    if len(by) > 1:
        k, es = min(by.items(), key=lambda kv: sum(progress(e) for e in kv[1]) / len(kv[1]))
        mp = sum(progress(e) for e in es) / len(es)
        ffc = Counter(cp_name(e, first_failed(e)) for e in es if not e["success"])
        pts = [clip(f"平均进度 {100 * mp:.0f}%；卡在：" + "，".join(f"{c} {v} 个" for c, v in ffc.most_common(3)))]
        if k == "K01":
            d = max((e["metrics"].get("door_final_deg") or 0 for e in es), default=0)
            mv = [e for e in es if (e["metrics"].get("mw_disp_cm") or 0) > 1]
            pts.append(f"门最大开到 {d:.1f}°（目标 60°）")
            if mv:
                pts.append(f"{join_names(mv)} 把微波炉推动了 " + "、".join(f"{e['metrics']['mw_disp_cm']:.1f} cm" for e in mv))
        elif k == "K02":
            g = min((e["metrics"].get("min_goal_dist_m") for e in es if e["metrics"].get("min_goal_dist_m") is not None), default=None)
            if g is not None:
                pts.append(f"{K02_OBJ_ZH[0]}离目标最近 {g:.2f} m")
        elif k == "K03":
            inc = max((sum(1 for c in ("in_cart_1", "in_cart_2", "in_cart_3") if (e.get("subtasks") or {}).get(c) is not None) for e in es), default=0)
            pts.append(f"单回合最多放进 {inc} 瓶（共 3 瓶）")
        out.append({"title": clip(f"{short(k)}最弱，平均进度 {100 * mp:.0f}%", 30), "points": pts})
    # 5. 时间是否够用
    ratios = [(e["sim_s"] / t_max(e["spec"], code_dir)) for e in valid if t_max(e["spec"], code_dir)]
    b = summary.get("bridge") or {}
    dec = b["secs_total"] / b["calls"] if b.get("calls") else None
    if ratios:
        r = sum(ratios) / len(ratios)
        sims = [e["sim_s"] for e in valid]
        lims = sorted({int(t_max(s, code_dir)) for s in by})
        pts = [f"每回合推进 {min(sims):.0f}–{max(sims):.0f} 秒仿真（平均 {sum(sims) / len(sims):.0f} 秒），时限 {' / '.join(map(str, lims))} 秒"]
        if dec:
            pts.append(f"规划器每次决策平均 {dec:.0f} 秒")
        if b.get("efforts"):
            pts.append(f"规划器推理强度：{efforts_txt(b)}")
        out.append({"title": "时间不够，本轮成绩只能看作下限" if r < 0.5 else "大部分回合用满了时限", "points": pts})
    for c in out:   # 兜底：任务少、任务名长时个别要点会超 report_spec 的字数上限（12-08 小批次 76 字），统一截断
        c["points"] = [clip(p) for p in c["points"]]
    return out


def short_err(mode, end_cls=None):
    """视频标题用的错误类型（一个短语）：有致命违规就说违规（如“掉在目标外”），否则说卡在哪一步；没做完的说被什么截断。"""
    mode = mode or ""
    if mode == "成功":
        return "成功"
    if mode.startswith("未完成"):
        return mode.replace("未完成：", "未完成·").replace("未完成（", "未完成·").rstrip("）")
    if " + " in mode:                      # “卡点 + 违规”：违规更直观
        v = mode.split(" + ", 1)[1]
        return v.replace("东西", "")
    return mode.replace("：", "·")


MODEL_SHORT = {"claude-opus-5-5": "Opus 5.5", "gemini-4-argon": "Gemini 4 Argon", "gemini-4-hydrogen": "Gemini 4 Hydrogen"}


def model_short(m):
    return MODEL_SHORT.get(m or "", m or "—")


def planner_tag(e):
    """回合的规划器短标签：模型 · 推理强度。"""
    pl = e.get("planner") or {}
    return f"{model_short(pl.get('model'))} · {pl.get('effort') or '—'}" if pl.get("model") else ""


PKG_RUNNER_PREFIX = ("评测包自带运行器", "package runner")


def is_package_runner(e) -> bool:
    """这一局是评测包自带的运行器跑的（不经 Agent2Act、没有规划模型）。
    12-14 复查：原来按「解析不出模型名」反推，正常 A2A 批次只要模型名没解析出来就会被误标成评测包；
    现在只认回合自己写明的：episode.json 的 runner == "package"，或 planner_stack 以上面的前缀开头"""
    return e.get("runner") == "package" or str(e.get("planner_stack") or "").startswith(PKG_RUNNER_PREFIX)


def dut_short_of(eps, default):
    """被测方短名：各回合用到的模型（多个时并列，说明是混合批次）。"""
    ms = []
    for e in eps:
        m = (e.get("planner") or {}).get("model")
        if m and model_short(m) not in ms:
            ms.append(model_short(m))
    if not ms:
        # 评测包自带运行器跑的批次：没有模型，被测方就是回合写的那一套，别退回静态默认值
        # （不然标题和封面会写成 Opus 5.5 + Agent2Act，一个没跑过的系统，12-14）
        stacks = sorted({re.sub(r"（.*", "", e["planner_stack"]) for e in eps if is_package_runner(e)})
        return " / ".join(stacks) if stacks else default
    agent = "Agent2FootAct" if any(str(e.get("platform") or e.get("robot") or "").startswith("g1") or str(e.get("task", "")).startswith(("g1a2a_", "bmkgen_g1_"))
                                   for e in eps) else "Agent2Act"     # 12-09：G1 经 Agent2FootAct（G1 版 Agent2Act + 桥）
    return " / ".join(ms) + f" + {agent}" + ("（混合，按回合标）" if len(ms) > 1 else "")
