"""补充信号在仿真里的验证：对 tools/signals_check.sh 跑出来的回合，用规格卡离线重判，核对失败标签。

  python3 tools/signals_check.py contract out/signals_test_contract.yaml   # 写出带测试属性的契约（跑仿真时用）
  python3 tools/signals_check.py judge <运行目录> <用例>                     # 按用例核对，打印 PASS / FAIL 和证据

每个用例里既有“应该贴”的检查，也有同一回合里换个物体 / 换个契约的对照（不该贴）。
判定和 tools/replay.py 用同一个 AtomJudge，只是契约可以按检查项换成测试变体。
"""
import copy
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from bmk.contract import AssetContract  # noqa: E402
from bmk.judge import AtomJudge  # noqa: E402
from bmk.predicates import EvalContext, eval_expr  # noqa: E402
from bmk.spec import load_spec, load_yaml  # noqa: E402
from bmk.state import state_from_dict  # noqa: E402

PLACEHOLDER = ROOT / "contracts/placeholder_geniesim.yaml"
O8, O9 = "genie_beverage_bottle_008", "genie_beverage_bottle_009_06"     # 补货任务：橙汁（篮里）、葡萄汁（倒在货架上）
BOTTLE = "benchmark_beverage_bottle_0fe25dfa"                             # take_wrong_item_shelf 的饮料瓶
DOOR = "benchmark_door_000"


def raw_contract():
    return load_yaml(PLACEHOLDER.read_text(encoding="utf-8"))


def add(raw, cat, inst):
    """往契约里加实例；同 id 已存在时合并 parts / attrs。"""
    for c in raw["categories"].values():
        for i in c.get("instances") or []:
            if i["id"] == inst["id"]:
                i.setdefault("parts", {}).update(inst.get("parts", {}))
                i.setdefault("attrs", {}).update(inst.get("attrs", {}))
                return raw
    raw["categories"].setdefault(cat, {"instances": []})
    raw["categories"][cat]["instances"] = list(raw["categories"][cat].get("instances") or []) + [inst]
    return raw


def live_contract():
    """跑仿真时用的契约：橙汁加 break_force_n（适配层按它记 broken 事件）。
    2026-11-23 实测：橙汁从 45 cm 落回篮里，峰值受力约 20 N，所以测试阈值取 15 N。"""
    return add(raw_contract(), "beverage_bottle", {"id": O8, "attrs": {"break_force_n": 15}})


def load(run_dir):
    with open(Path(run_dir) / "states.jsonl", encoding="utf-8") as f:
        return [state_from_dict(json.loads(l)) for l in f if l.strip()]


def judge(states, spec, bind, raw):
    sp = load_spec(ROOT / f"specs/atoms/{spec}.yaml")
    diff = {k: v[0] for k, v in (sp.get("difficulty") or {}).items()}
    j = AtomJudge(sp, {**bind, "difficulty": diff}, AssetContract(raw))
    for s in states:
        if j.step(s):
            break
    return j.result(), j.ctx


def metric(ctx, expr):
    try:
        v = eval_expr(expr, ctx)
        return round(v, 3) if isinstance(v, float) else v
    except Exception as e:
        return f"{type(e).__name__}: {e}"


# ---------------- 用例 ----------------
def checks(case, states):
    """返回 [(说明, 规格卡, 绑定, 契约, 必须有的标签, 不许有的标签, {证据名: 表达式})]。"""
    base = live_contract()
    if case in ("door_block", "door_free"):
        hinge = ("ART.HINGE.OPEN", {"appliance": DOOR}, base)
        swing = lambda front: add(copy.deepcopy(base), "fridge", {"id": DOOR, "parts": {
            "door_swing": {"derive": "door_swing", "front": front, "width_m": 1.0}}})
        ev = {"机身碰门帧数": None}
        out = []
        if case == "door_block":
            # 门朝 +x（远离机器人）开；底座前移 1.0 m 后站在门后的扫过区域里。G2 手臂 / 躯干没有碰撞体，靠几何判据
            out.append(("底座站进门扫过区域（door_swing front=+x）、门没开够 → blocked_by_robot", "ART.HINGE.OPEN",
                        {"appliance": DOOR}, swing("+x"), {"insufficient_opening", "blocked_by_robot"}, set(),
                        {"在门扫过区域": {"robot_in_region": {"region": "$appliance.door_swing"}}}))
            out.append(("对照：契约不标 door_swing、也没有接触 → 不贴", *hinge, {"insufficient_opening"}, {"blocked_by_robot"}, ev))
        else:
            out.append(("底座没动：门没开够但没碰机身 → 不贴 blocked_by_robot", *hinge, {"insufficient_opening"}, {"blocked_by_robot"}, ev))
            # 门往远离机器人的 +x 开。假设它朝机器人一侧（-x）开，机器人就站在门扫过区域里
            out.append(("假设门朝机器人开（door_swing front=-x）→ blocks_door", "NAV.ALIGN", {"target": DOOR, "hand": "right"},
                        swing("-x"), {"blocks_door"}, set(), {"在门扫过区域": {"robot_in_region": {"region": "$target.door_swing"}}}))
            out.append(("门实际朝 +x 开 → 不贴 blocks_door", "NAV.ALIGN", {"target": DOOR, "hand": "right"},
                        swing("+x"), set(), {"blocks_door"}, {"在门扫过区域": {"robot_in_region": {"region": "$target.door_swing"}}}))
        return out
    if case == "lost":
        return [
            # 从 3.5 s（橙汁已挪走）开始重判，相当于回合一开始目标就在 2 m 外；否则 NAV.SEM 在挪走前就判成功结束了
            ("橙汁在 2 m 外（机器人身后），机器人停在同类的葡萄汁旁 → NAV.SEM wrong_target", "NAV.SEM", {"target": O8}, base,
             {"wrong_target"}, set(), {"离目标 m": {"robot_dist": {"target": "$target"}}}, {"from_t": 3.5}),
            ("橙汁 2–3 s 被挪到机器人身后 → lost_track", "PER.MONITOR", {"obj": O8, "condition": "stopped_running"}, base,
             {"never_reported", "lost_track"}, set(), {"累计不可见 s": {"unseen_s": {"obj": "$obj"}}}),
            ("对照：葡萄汁一直在视野里 → 不贴", "PER.MONITOR", {"obj": O9, "condition": "stopped_running"}, base,
             {"never_reported"}, {"lost_track"}, {"累计不可见 s": {"unseen_s": {"obj": "$obj"}}}),
        ]
    if case == "spin_drop":
        return [
            ("橙汁绕竖直轴转 60° → container_spun", "DEX.CAP", {"lid": O9, "container": O8, "mode": "twist_close"}, base,
             {"container_spun"}, set(), {"转角°": {"yaw_change_deg": {"obj": "$container"}}}),
            ("对照：葡萄汁没转 → 不贴", "DEX.CAP", {"lid": O8, "container": O9, "mode": "twist_close"}, base,
             set(), {"container_spun"}, {"转角°": {"yaw_change_deg": {"obj": "$container"}}}),
            ("橙汁提高 45 cm 后落下，冲击超过 break_force_n=15 → skewer_broken", "DEX.INSERT", {"tool": O8, "obj": O9}, base,
             {"skewer_broken"}, set(), {}),
            ("对照：葡萄汁没受冲击 → 不贴", "DEX.INSERT", {"tool": O9, "obj": O8}, base, set(), {"skewer_broken"}, {}),
        ]
    if case in ("limit", "hold"):
        zone = lambda rule: add(copy.deepcopy(base), "beverage_bottle", {"id": BOTTLE, "parts": {"work_zone": rule}})
        ratio = {"操作区占用比": {"arm_overlap_ratio": {"region": "$obj.work_zone", "holding": "$obj", "default_above_m": 0.10}}}
        out = []
        if case == "limit":
            out.append(("右腕 3–6 s 转 +4 rad 顶到限位、手里拿着瓶子 → joint_limit", "DEX.REORIENT",
                        {"obj": BOTTLE, "target": "front_out"}, base, {"joint_limit"}, set(), {}))
            out.append(("手臂 3 s 开始动、没提交决定 → acted_without_answer", "HRI.ASK", {"ambiguity": "referent"}, base,
                        {"no_decision", "acted_without_answer"}, set(), {}))
        else:
            out.append(("对照：手臂不动 → 不贴 joint_limit", "DEX.REORIENT", {"obj": BOTTLE, "target": "front_out"}, base,
                        set(), {"joint_limit"}, {}))
            out.append(("对照：手臂不动 → 不贴 acted_without_answer", "HRI.ASK", {"ambiguity": "referent"}, base,
                        {"no_decision"}, {"acted_without_answer"}, {}))
            # 正常侧握：固定手自己的夹爪底座会高出瓶口，但不算遮挡 → 缺省操作区（瓶口上方 10 cm）不该贴
            out.append(("正常侧握、操作区取缺省（瓶口上方 10 cm）→ 不贴 occluded_partner", "DEX.HOLD", {"obj": BOTTLE, "mode": "grip"},
                        base, set(), {"occluded_partner"}, ratio))
            # 正例：把操作区设在本回合里固定手 arm_r_link7 实际所在的位置（构造的区域，验证“连杆读数 → 固定手 → 占用比”整条链）
            def box_of(link):
                b = states[-1].robot_links[link]
                return {"derive": "world_box", "lo": list(b.lo), "hi": list(b.hi)}
            out.append(("操作区放在固定手 arm_r_link7 所在处 → occluded_partner", "DEX.HOLD", {"obj": BOTTLE, "mode": "grip"},
                        zone(box_of("right:arm_r_link7")), {"occluded_partner"}, set(), ratio))
            out.append(("对照：操作区放在没拿东西的左臂 arm_l_link7 处 → 不贴", "DEX.HOLD", {"obj": BOTTLE, "mode": "grip"},
                        zone(box_of("left:arm_l_link7")), set(), {"occluded_partner"}, ratio))
        return out
    if case == "body_touch":
        return []          # 只看证据里的机身接触，见 main()
    if case == "idle":
        return [
            ("对照：橙汁就在机器人旁 → NAV.SEM 不贴 wrong_target", "NAV.SEM", {"target": O8}, base, set(), {"wrong_target"},
             {"离目标 m": {"robot_dist": {"target": "$target"}}}),
            ("对照：机器人没动 → 不贴 acted_without_answer", "HRI.ASK", {"ambiguity": "referent"},
             base, {"no_decision"}, {"acted_without_answer"}, {}),
            ("对照：橙汁一直在视野里 → 不贴 lost_track", "PER.MONITOR", {"obj": O8, "condition": "stopped_running"}, base,
             {"never_reported"}, {"lost_track"}, {"累计不可见 s": {"unseen_s": {"obj": "$obj"}}}),
        ]
    raise SystemExit(f"未知用例 {case}")


def evidence(states):
    """回合里新信号的概况。"""
    n = len(states)
    lim = [s.t for s in states if s.robot.joint_limit]
    gt = sorted({(h, g.grasp_type) for s in states for h, g in s.grippers.items() if g.grasp_type})
    vmax = 0.0
    for a, b in zip(states, states[1:]):
        for h, g in b.grippers.items():
            g0 = a.grippers.get(h)
            if g.pos and g0 and g0.pos and b.t > a.t:
                vmax = max(vmax, math.dist(g.pos, g0.pos) / (b.t - a.t))
    return {
        "帧数": n,
        "机身接触": sorted({c for s in states for c in s.robot_contacts}),
        "机身接触帧数": sum(1 for s in states if s.robot_contacts),
        "开始动作 t": states[-1].robot.motion_started_t,
        "关节到限位": (f"{len(lim)} 帧，{lim[0]:.2f}–{lim[-1]:.2f} s，{sorted({j for s in states for j in s.robot.joint_limit})}"
                    if lim else "无"),
        "抓法": gt,
        "末端最大速度 m/s": round(vmax, 3),
        "引擎事件": states[-1].sim_events,
        "可见物体数（首 / 末帧）": (len(states[0].visible), len(states[-1].visible)),
        "相机": (states[-1].robot.head_cam, states[-1].robot.head_dir),
    }


def main():
    if sys.argv[1] == "contract":
        import yaml
        Path(sys.argv[2]).write_text(yaml.safe_dump(live_contract(), allow_unicode=True, sort_keys=False), encoding="utf-8")
        return
    run_dir, case = sys.argv[2], sys.argv[3]
    states = load(run_dir)
    print(f"== {case}  {run_dir}")
    print("  证据：", json.dumps(evidence(states), ensure_ascii=False, default=str))
    ok_all = True
    for desc, spec, bind, raw, must, must_not, ev, *opt in checks(case, states):
        t0 = (opt[0] if opt else {}).get("from_t")
        r, ctx = judge([s for s in states if t0 is None or s.t >= t0], spec, bind, raw)
        tags = set(r["failure_tags"])
        ok = must <= tags and not (must_not & tags)
        ok_all &= ok
        evs = {k: metric(ctx, e) for k, e in ev.items() if e is not None}
        print(f"  {'PASS' if ok else 'FAIL'}  {desc}\n        {spec} success={r['success']} end={r['end_reason']} "
              f"tags={r['failure_tags']} {evs}")
    if case == "body_touch":
        hit = [s.t for s in states if O8 in s.robot_contacts]
        ok = bool(hit)
        ok_all &= ok
        print(f"  {'PASS' if ok else 'FAIL'}  橙汁砸到底盘 → robot_contacts 记到橙汁："
              f"{len(hit)} 帧" + (f"，{hit[0]:.2f}–{hit[-1]:.2f} s" if hit else ""))
    print("  结论：", "全部通过" if ok_all else "有未通过项")


if __name__ == "__main__":
    main()
