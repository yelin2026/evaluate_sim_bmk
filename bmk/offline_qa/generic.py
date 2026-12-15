"""C 轨通用题型：任何带物体绑定的 BMK（generative-sim-bmk 生成的 bmkgen_* 任务等）都能出，只读 states.jsonl 和清单绑定。

BMK 会大量扩充，题型不能每个任务手写；这里的题只依赖通用的仿真状态：
  point_object     在图里指出 <物体>（目标、干扰物都问；同名物体有多个时不问）   像素   点落在物体投影框内（缩到 80%）
  holding_object   机器人手里拿着 <物体> 吗                                       yes/no 夹爪接触 / held 真值
  object_lifted    <物体> 被拿离台面了吗                                          yes/no 物体底面比开局高 ≥ 3 cm 为 yes，≤ 1 cm 为 no，之间不出题
  object_upright   <物体> 立着吗（没倒）                                          yes/no 相对开局姿态倾斜 ≤ 10° yes，≥ 30° no，之间不出题；
                   只问开局明显竖着的物体（包围盒高 ≥ 1.3 × 水平最长边）：开局就躺着的（导航 BMK 里倒放的可乐）
                   “相对开局没倾斜”≠“立着”，12-07 抽查发现标成了 yes
判分边界附近的状态不出题（留余量），避免标签本身有争议。只问图里看得见的物体（states 的 visible 列表 + 投影在画面内）。
"""
import math
import re

import numpy as np

LIFT_YES_M, LIFT_NO_M = 0.03, 0.01
OVERLAY_TOP_PX = 75            # 没有指令文字时的缺省字幕条高度；有指令时按 overlay_top_px() 算（录原始画面后可设 0）
NO_OVERLAY = False             # 录像没有字幕条 / Episode 标签（G1 运行器直接录相机画面，12-09）：generate.py 按回合设
UPRIGHT_YES_DEG, UPRIGHT_NO_DEG = 10.0, 30.0
UPRIGHT_MIN_ASPECT = 1.3       # object_upright 只问开局包围盒“高 / 水平最长边”≥ 这个值的物体
BIND_KEYS = ("obj", "mark", "x1", "x2", "x3", "d1", "d2", "d3", "target", "item")     # 清单绑定里指向物体的键（d1–d3：货架 / 购物车类卡的商品，12-09 补）


def overlay_top_px(instruction, w=640, h=400):
    """评测录像顶部指令字幕条有多高：和 genie_sim plugins/output_system/local_recorder._overlay_instruction_text
    同一算法（按字符数折行，每行字高 + 基线，行距 10，最高图高的 1/3），再加 4 像素余量。
    固定 75 像素只够两行；三行指令（PLC-1 等）字幕条约 97 像素（12-07 抽查）。没有 cv2 时按 SIMPLEX 0.6 的字宽估。"""
    if NO_OVERLAY:
        return 0
    if not instruction:
        return OVERLAY_TOP_PX
    try:
        import cv2
        font = cv2.FONT_HERSHEY_SIMPLEX
        (cw, _), _ = cv2.getTextSize("A", font, 0.6, 1)
        per = max(1, int((w - 20) / max(cw, 1)))
        hs = []
        for i in range(0, len(instruction), per):
            (_, th), b = cv2.getTextSize(instruction[i:i + per], font, 0.6, 1)
            hs.append(th + b)
    except Exception:          # noqa: BLE001
        per = max(1, int((w - 20) / 13))
        hs = [19] * (-(-len(instruction) // per))
    return min(sum(hs) + 10 * (len(hs) + 1), h // 3) + 4


def hidden_by_overlay(u, v, top, w=640, h=400):
    """像素点被录像上的叠加层挡住：顶部指令字幕条，或右下角 “Episode: N” 标签（约 120×35）。"""
    return v < top or (not NO_OVERLAY and u > w - 120 and v > h - 35)


def readable(oid):
    s = re.sub(r"^(doc_same_|doc_|obj_)", "", oid)
    s = re.sub(r"_?\d+$", "", s)
    s = re.sub(r"(?<=[a-z])(?=[A-Z])", " ", s)
    return s.replace("_", " ").strip().lower()


def quat_wxyz_to_R(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tilt_deg(q0, q):
    """相对开局姿态，物体“向上”的轴偏离竖直多少度（四元数 w, x, y, z，Isaac 顺序）。"""
    up_body = quat_wxyz_to_R(q0).T @ np.array([0.0, 0.0, 1.0])
    up = quat_wxyz_to_R(q) @ up_body
    return math.degrees(math.acos(max(-1.0, min(1.0, float(up[2])))))


def bound_objects(m):
    """清单绑定里指向物体的值。
    先按 BIND_KEYS 这几个常见键名取——命中任何一个就只用它们，已有 BMK 的题目集合不变。
    一个都没命中时（BMK 用自己的键名，如酒店整理包的 tissue / remote / tray）才放宽到绑定里所有值，
    清单给了 objects 时只留其中的（免得把桌子、柜子这类绑定也拿来问「拿着吗」）。
    12-14 复查：之前一律放宽，已有 BMK 会冒出「拿着桌子吗」这类题，和老题库不可比"""
    b = m.get("bindings") or {}
    out = []
    for k in BIND_KEYS:
        v = b.get(k)
        if isinstance(v, str) and v not in out:
            out.append(v)
    if out:
        return out
    # 清单的 objects 是 [{"name": ..., "usd": ...}, ...]（老清单也有直接给名字的）
    allow = {o.get("name") if isinstance(o, dict) else o for o in (m.get("objects") or [])} - {None}
    for k in sorted(b):
        v = b[k]
        if isinstance(v, str) and v not in out and (not allow or v in allow):
            out.append(v)
    return out


def items(st, cam, m, base_id, st0):
    top = overlay_top_px(m.get("instruction"), cam.K["width"], cam.K["height"])
    objs = st.get("objects") or {}
    objs0 = st0.get("objects") or {}
    visible = set(st.get("visible") or objs)
    names = {}
    for oid in objs:
        names.setdefault(readable(oid), []).append(oid)
    grippers = (st.get("grippers") or {}).values()
    out = []
    for oid in bound_objects(m):
        o, o0 = objs.get(oid), objs0.get(oid)
        if not o or not o0:
            continue
        name = readable(oid)
        unique = len(names.get(name, [])) == 1
        aabb = np.asarray(o.get("aabb") or [np.asarray(o["pos"]) - 0.04, np.asarray(o["pos"]) + 0.04], float)
        center = (aabb[0] + aabb[1]) / 2
        c = cam.project(center)
        if oid not in visible or not cam.inside(c) or hidden_by_overlay(c[0], c[1], top, cam.K["width"], cam.K["height"]):
            # 中心被字幕条 / Episode 标签挡住的也不问（12-07 抽查：可乐在字幕条后面还问“立着吗”）
            continue
        key = re.sub(r"\W", "", oid.lower())[:12]
        held = any(oid in (g.get("contacts") or []) or oid in (g.get("held") or []) for g in grippers)
        if unique and not held:
            # 投影框：8 个角点投影的外接矩形，缩到 80%
            corners = [cam.project([x, y, zz]) for x in aabb[:, 0] for y in aabb[:, 1] for zz in aabb[:, 2]]
            corners = [p for p in corners if p]
            if len(corners) == 8:
                us, vs = [p[0] for p in corners], [p[1] for p in corners]
                cu, cv = (min(us) + max(us)) / 2, (min(vs) + max(vs)) / 2
                hu, hv = (max(us) - min(us)) * 0.4, (max(vs) - min(vs)) * 0.4
                w, h = cam.K["width"], cam.K["height"]
                box_ok = (min(us) >= 4 and max(us) <= w - 4 and min(vs) >= top and max(vs) <= h - 4
                          and not hidden_by_overlay(max(us), max(vs), top, w, h))
                if hu >= 3 and hv >= 3 and box_ok:
                    out.append({"type": "point_object", "question": f"Point to the {name} in the image.",
                                "answer_format": "pixel", "gt": {"box": [cu - hu, cv - hv, cu + hu, cv + hv], "center": [cu, cv]},
                                "object": oid, "id": f"{base_id}_po{key}"})
        if unique:
            out.append({"type": "holding_object", "question": f"Is the robot holding the {name} in one of its grippers? "
                        "Answer yes or no.", "answer_format": "choice", "choices": ["yes", "no"],
                        "gt": {"answer": "yes" if held else "no"}, "object": oid, "id": f"{base_id}_ho{key}"})
            a0 = np.asarray(o0.get("aabb") or [o0["pos"], o0["pos"]], float)
            dz = float(aabb[0][2] - a0[0][2])
            if dz >= LIFT_YES_M or abs(dz) <= LIFT_NO_M:
                out.append({"type": "object_lifted", "question": f"Has the {name} been lifted off the surface it was resting on? "
                            "Answer yes or no.", "answer_format": "choice", "choices": ["yes", "no"],
                            "gt": {"answer": "yes" if dz >= LIFT_YES_M else "no", "dz_m": round(dz, 3)}, "object": oid,
                            "id": f"{base_id}_li{key}"})
            ext0 = a0[1] - a0[0]
            tall = ext0[2] >= UPRIGHT_MIN_ASPECT * max(ext0[0], ext0[1], 1e-6)
            if o.get("quat") and o0.get("quat") and not held and tall:
                tilt = tilt_deg(o0["quat"], o["quat"])
                if tilt <= UPRIGHT_YES_DEG or tilt >= UPRIGHT_NO_DEG:
                    out.append({"type": "object_upright", "question": f"Is the {name} standing upright (not tipped over)? "
                                "Answer yes or no.", "answer_format": "choice", "choices": ["yes", "no"],
                                "gt": {"answer": "yes" if tilt <= UPRIGHT_YES_DEG else "no", "tilt_deg": round(tilt, 1)},
                                "object": oid, "id": f"{base_id}_up{key}"})
    return out
