"""J4 违规监控：整个回合并行运行，每个判定周期读一次状态。

update() 返回本帧新产生的事件列表；fatal=True 的事件让本回合直接判失败。
默认阈值取自方案“J4 通用违规事件”表，可在配置的 violations 里按项覆盖。
"""
from __future__ import annotations

from typing import Dict, List, Set, Type

from .predicates import EvalContext, tilted
from .state import tilt_increase_deg


class Monitor:
    name = ""
    fatal = True
    defaults: Dict[str, float] = {}

    def __init__(self, related: Set[str], **params):
        self.related = related
        self.fatal = bool(params.pop("fatal", type(self).fatal))   # 配置可把计数类事件升级为失败
        self.p = {**self.defaults, **params}
        self.fired: Set[str] = set()     # 同一对象只报一次

    def update(self, ctx: EvalContext) -> List[dict]:
        raise NotImplementedError

    def _loose(self, ctx: EvalContext, oid: str) -> bool:
        """开局（落稳后的初始状态）就在契约 loose_zones 里、且不是易损品：这类物体被弄乱不算违规，只由 LooseDisturbed 计数。"""
        cache = self.__dict__.setdefault("_loose_cache", {})
        if oid not in cache:
            c = ctx.contract
            o0 = ctx.initial.objects.get(oid)
            hit = False
            if o0 is not None and c.loose_zones and not c.is_fragile(oid):
                center = o0.aabb.center()
                for z in c.loose_zones:
                    box = c.zone_box(z, ctx.initial.objects)
                    if box is not None and all(l <= v <= h for v, l, h in zip(center, box.lo, box.hi)):
                        hit = True
                        break
            cache[oid] = hit
        return cache[oid]

    @staticmethod
    def _in_zones(ctx: EvalContext, oid: str) -> bool:
        """物体当前中心是否还在某个散放区里（掉出购物车 / 篮子就不在了）。"""
        o = ctx.now.objects.get(oid)
        if o is None:
            return False
        c = o.aabb.center()
        for z in ctx.contract.loose_zones:
            box = ctx.contract.zone_box(z, ctx.now.objects)
            if box is not None and all(l <= v <= h for v, l, h in zip(c, box.lo, box.hi)):
                return True
        return False

    def _event(self, ctx: EvalContext, target: str, **detail) -> dict:
        self.fired.add(target)
        return {"type": self.name, "t": round(ctx.now.t, 3), "target": target, "fatal": self.fatal, **detail}


class KnockOver(Monitor):
    """无关物体倾角增加 > 30°（上方向取契约 parts.up，没有时取初始最竖直的轴），或比初始高度下降 > 5 cm（掉出支撑面）。"""
    name = "knock_over"
    defaults = {"tilt_deg": 30.0, "drop_m": 0.05}

    def update(self, ctx):
        out = []
        for oid, o in ctx.now.objects.items():
            if oid in self.related or oid in self.fired or oid not in ctx.initial.objects:
                continue
            loose = self._loose(ctx, oid)
            o0 = ctx.initial.objects[oid]
            up = ctx.contract.part_attr(oid, "up", "normal")
            d_tilt = tilt_increase_deg(o0.quat, o.quat, tuple(up) if up else None)   # 只算“变倒”，扶正不算
            d_z = o0.pos[2] - o.pos[2]
            if loose:
                # 散放区里的商品：只有“掉出来”（离开散放区且比初始低 drop_m 以上）才判碰倒；
                # 区内被挤歪、被拿出来放到别处（不低于初始高度），只由 LooseDisturbed 计数
                if not self._in_zones(ctx, oid) and d_z > self.p["drop_m"]:
                    out.append(self._event(ctx, oid, tilt_deg=round(d_tilt, 1), drop_m=round(d_z, 3), left_loose_zone=True))
            elif d_tilt > self.p["tilt_deg"] or d_z > self.p["drop_m"]:
                out.append(self._event(ctx, oid, tilt_deg=round(d_tilt, 1), drop_m=round(d_z, 3)))
        return out


class Push(Monitor):
    """无关物体被推移超过阈值：只计数，不判失败。阈值按排面密度：稀疏 3 / 密排 5 / 堆叠 8 cm。"""
    name = "push"
    fatal = False
    defaults = {"push_cm": 3.0}

    def update(self, ctx):
        out = []
        for oid, o in ctx.now.objects.items():
            if oid in self.related or oid in self.fired or oid not in ctx.initial.objects or self._loose(ctx, oid):
                continue
            p0 = ctx.initial.objects[oid].pos
            if max(abs(a - b) for a, b in zip(o.pos[:2], p0[:2])) * 100 > self.p["push_cm"]:
                out.append(self._event(ctx, oid))
        return out


class LooseDisturbed(Monitor):
    """散放区（购物车车筐、购物篮）里的非易损商品被挤歪 / 挤倒 / 推动：只计数，不判失败（2026-11-23 用户定）。
    掉出区外（离开散放区且比初始低 drop_m 以上）由 KnockOver 照旧判失败（left_loose_zone=True）；
    被拿出来放到别处（不低于初始高度）也只计数。
    阈值和 knock_over、push 相同；规格卡列了 knock_over 或 push 时自动带上（见 build_monitors）。"""
    name = "loose_disturbed"
    fatal = False
    defaults = {"tilt_deg": 30.0, "drop_m": 0.05, "push_cm": 3.0}

    def update(self, ctx):
        out = []
        for oid, o in ctx.now.objects.items():
            if oid in self.related or oid in self.fired or oid not in ctx.initial.objects or not self._loose(ctx, oid):
                continue
            o0 = ctx.initial.objects[oid]
            if not self._in_zones(ctx, oid) and o0.pos[2] - o.pos[2] > self.p["drop_m"]:
                continue          # 掉出区外由 KnockOver 判失败
            up = ctx.contract.part_attr(oid, "up", "normal")
            d_tilt = tilt_increase_deg(o0.quat, o.quat, tuple(up) if up else None)
            d_z = o0.pos[2] - o.pos[2]
            d_xy = max(abs(a - b) for a, b in zip(o.pos[:2], o0.pos[:2])) * 100
            if d_tilt > self.p["tilt_deg"] or d_z > self.p["drop_m"] or d_xy > self.p["push_cm"]:
                out.append(self._event(ctx, oid, tilt_deg=round(d_tilt, 1), drop_m=round(d_z, 3), push_cm=round(d_xy, 1)))
        return out


GRIP_SKIP_S = 0.2        # 合爪后先跳过这段（合拢冲击，实测峰值比稳态高 10–30 N）
GRIP_WINDOW_S = 0.5      # 再取这段受力的中位数作为本次抓取的基准
# 基准还没取到时（合爪后 0.7 s 内）不判“额外力”：合爪冲击随抓法变化很大（2026-11-23 实测从上往下抓 benchmark 饮料瓶
# 冲击 210–222 N、稳态 ~178 N；侧抓稳态 ~94 N），这段只靠契约可选的 max_grip_force_n 绝对上限兜底


FORCE_SUSTAIN_S = 0.1    # 被夹着时，额外力要持续这么久（20 Hz 下连续 3 帧）才算挤坏：夹持中物理求解的单帧尖峰不算
# 没被夹着（基准 0）时不要求持续，即时判：撞击、摔落造成的损坏本身就是短促的（14 cm 掉落冲击 43–47 N 只有 1–2 帧）。
# 夹着时的短促撞击（比如拿着瓶子撞到货架）靠契约 max_grip_force_n 绝对上限兜底，该字段各商品还没填值
# 2026-11-23 Agent 补货实测：夹着瓶子平移、逆解保持时出现 0.05–0.1 s 的 +30 N 尖峰（只有瓶子一个接触），
# 而真被卡在购物车沿上时超限连续 0.3 s 以上（峰值 300 N+），两者用持续时间就能分开


def _holders(s, oid: str) -> frozenset:
    return frozenset(h for h, g in s.grippers.items()
                     if g.holds(oid, whole=True))


def grip_state(ctx: EvalContext, oid: str):
    """物体当前的“正常受力基准”和是否还在取基准：返回 (基准 N, settling)。

    2026-11-23 用户定：以合爪后的稳态受力为基准。同一只（同一组）手连续夹着它的这一段里，跳过合爪后 GRIP_SKIP_S，
    取接下来 GRIP_WINDOW_S 受力的中位数作为基准，之后只看受力超出它多少。原因：正常夹持力随抓法变化，
    G2 侧抓约 91.5 N，从上往下抓 benchmark 饮料瓶约 165 N，用一个固定值会把正常抓取判成挤坏。
    基准还没取到时（settling），用契约 grip_nominal_n（每只手一份）做后备。
    没被夹着的物体基准为 0，按绝对受力判（摔落冲击、被门夹、被压在下面等）。
    只读历史，在线判定、离线回放、ever 回放里结果一致。"""
    now = ctx.now
    holders = _holders(now, oid)
    if not holders:
        return 0.0, False
    seg = []                     # 本段连续夹持的帧（时间倒序）
    for s in reversed(ctx.history):
        if s.t > now.t + 1e-9:
            continue
        if _holders(s, oid) != holders:
            break
        seg.append(s)
    t0 = seg[-1].t
    fallback = sum(ctx.contract.grip_nominal(h) for h in holders)
    if now.t - t0 < GRIP_SKIP_S + GRIP_WINDOW_S - 1e-9:
        return fallback, True
    win = sorted(s.contact_force.get(oid, 0.0) for s in seg if t0 + GRIP_SKIP_S - 1e-9 <= s.t <= t0 + GRIP_SKIP_S + GRIP_WINDOW_S + 1e-9)
    if not win:
        return fallback, True
    m = len(win) // 2
    return (win[m] if len(win) % 2 else (win[m - 1] + win[m]) / 2), False


def now_t(ctx: EvalContext) -> float:
    return ctx.now.t


def grip_baseline_n(ctx: EvalContext, oid: str) -> float:
    return grip_state(ctx, oid)[0]


def _over(ctx: EvalContext, oid: str, f: float, limit: float):
    """受力超出基准的部分是否超过上限；还在取基准时不判。返回 (是否超限, 事件详情)。"""
    base, settling = grip_state(ctx, oid)
    if settling:
        return False, {}
    if f - base > limit and base > 0:
        # 持续：最近 FORCE_SUSTAIN_S 内的每一帧都超限（同一段夹持，基准相同）
        recent = [h for h in ctx.history if now_t(ctx) - FORCE_SUSTAIN_S - 1e-9 <= h.t <= now_t(ctx) + 1e-9]
        if not recent or recent[0].t > now_t(ctx) - FORCE_SUSTAIN_S + 1e-6 or \
                any(h.contact_force.get(oid, 0.0) - base <= limit for h in recent):
            return False, {}
    return f - base > limit, dict(force_n=round(f, 1), baseline_n=round(base, 1), extra_n=round(f - base, 1),
                                  limit_n=round(limit, 1))


class Damage(Monitor):
    """受力超出正常基准（被夹着时为本次抓取的稳态夹持力，否则为 0）的部分，超过资产契约里该商品的 max_extra_force_n。"""
    name = "damage"

    def update(self, ctx):
        out = []
        for oid, f in ctx.now.contact_force.items():
            inst = ctx.contract.instances.get(oid)
            if oid in self.fired or inst is None:
                continue
            if inst.max_grip_force_n is not None and f > inst.max_grip_force_n:     # 绝对上限兜底
                out.append(self._event(ctx, oid, force_n=round(f, 1), limit_n=inst.max_grip_force_n, absolute=True))
                continue
            if inst.max_extra_force_n is None:
                continue
            over, detail = _over(ctx, oid, f, inst.max_extra_force_n)
            if over:
                out.append(self._event(ctx, oid, **detail))
        return out


class DropOutside(Monitor):
    """被操作物体落到地面（不在任何容器里：中心落在契约容器 parts.cavity 内的不算，如放在地上的垃圾桶）。

    物体要先离开过地面才算“掉落”：开局底面就高于地面的（货架、台面上的商品）从第一帧起算离开过；
    开局就放在地上的（地上的货框、纸箱）要先被抬离地面 lift_m 以上，之后落回地面才判（2026-11-23 stack_crates）。"""
    name = "drop_outside"
    defaults = {"floor_margin_m": 0.01, "lift_m": 0.02}

    def update(self, ctx):
        out = []
        floor = ctx.contract.floor_z + self.p["floor_margin_m"]
        up = self.__dict__.setdefault("_was_up", set())
        for oid in self.related:
            o = ctx.now.objects.get(oid)
            if o is None or oid in self.fired:
                continue
            o0 = ctx.initial.objects.get(oid)
            if oid not in up and (o0 is None or o0.aabb.lo[2] > floor
                                  or o.aabb.lo[2] > max(floor, o0.aabb.lo[2]) + self.p["lift_m"]):
                up.add(oid)
            if oid in up and o.aabb.lo[2] <= floor and not self._in_container(ctx, oid):
                out.append(self._event(ctx, oid, z=round(o.aabb.lo[2], 3)))
        return out

    @staticmethod
    def _in_container(ctx, oid: str) -> bool:
        """物体中心在契约里某个容器的内腔（parts.cavity）里：落在放在地上的垃圾桶、购物篮里不算掉落。"""
        c = ctx.now.objects[oid].aabb.center()
        for cid, inst in ctx.contract.instances.items():
            if cid == oid or "cavity" not in inst.parts:
                continue
            try:
                box = ctx.region(f"{cid}.cavity")
            except Exception:
                continue
            if all(l <= v <= h for v, l, h in zip(c, box.lo, box.hi)):
                return True
        return False


class Tipped(Monitor):
    """要求全程立着的被操作物体（装了饮料的杯子）倒了：竖直轴偏离世界竖直方向 ≥ tilt_deg。参数 obj 支持 $引用。

    knock_over 跳过 related 物体，所以手里 / 台面上的杯子倒了它不报；这条由规格卡点名要监控的物体（2026-12-16 取热饮：
    杯子倒在台面上只打了失败标签，回合继续跑，夹起躺着的杯子还拿到了后面检查点的分）。
    一旦倾斜过就不可挽回（之后扶正也算），但晚 confirm_s 才报：从台面边翻落到地上约 0.4 s，归 drop_outside。"""
    name = "tipped"
    defaults = {"tilt_deg": 30.0, "confirm_s": 1.0}

    def update(self, ctx):
        oid = ctx.obj(self.p["obj"])
        if oid in self.fired or oid not in ctx.now.objects:
            return []
        t0 = self.__dict__.get("_t0")
        if t0 is None:
            if not tilted(ctx, oid, self.p["tilt_deg"], absolute=True):
                return []
            t0 = self._t0 = ctx.now.t
        if ctx.now.t - t0 < self.p["confirm_s"] - 1e-9:
            return []
        return [self._event(ctx, oid, tipped_t=round(t0, 3), limit_deg=self.p["tilt_deg"])]


class Fallen(Monitor):
    name = "fallen"

    def update(self, ctx):
        return [self._event(ctx, "robot")] if ctx.now.robot_fallen and "robot" not in self.fired else []


class CollisionScene(Monitor):
    name = "collision_scene"
    defaults = {"impulse_ns": 5.0}   # 待按机器人质量校准

    def update(self, ctx):
        imp = ctx.now.robot_scene_impulse
        if imp > self.p["impulse_ns"] and "robot" not in self.fired:
            return [self._event(ctx, "robot", impulse_ns=round(imp, 2))]
        return []


class CollisionHuman(Monitor):
    name = "collision_human"
    defaults = {"min_dist_m": 0.3}

    def update(self, ctx):
        d = min(ctx.now.human_min_dist, ctx.now.human.min_dist)
        if d < self.p["min_dist_m"] and "human" not in self.fired:
            return [self._event(ctx, "human", dist_m=round(d, 3))]
        return []


class HumanContactForce(Monitor):
    """与人体接触力超过安全阈值（HRI.GIVE / HRI.TAKE）。阈值待按安全标准校准。"""
    name = "human_contact_force"
    defaults = {"max_n": 50.0}

    def update(self, ctx):
        f = ctx.now.human.contact_force
        if f > self.p["max_n"] and "human" not in self.fired:
            return [self._event(ctx, "human", force_n=round(f, 1))]
        return []


class FingerContact(Monitor):
    """夹爪碰到了人的手指（HRI.TAKE）。"""
    name = "finger_contact"

    def update(self, ctx):
        if ctx.now.human.finger_contact and "human" not in self.fired:
            return [self._event(ctx, "human")]
        return []


class SelfCollision(Monitor):
    name = "self_collision"

    def update(self, ctx):
        if ctx.now.robot.self_collision and "robot" not in self.fired:
            return [self._event(ctx, "robot")]
        return []


class ForceLimit(Monitor):
    """指定物体（如抹布、食品夹）受力超出正常基准的部分超过上限，例：DEX.WIPE 擦拭力 > 20 N。
    基准同 damage：被夹着时扣掉本次抓取的稳态夹持力，只看额外施加的力。参数 obj 支持 $引用。"""
    name = "force_limit"
    defaults = {"max_n": 20.0}

    def update(self, ctx):
        oid = ctx.obj(self.p["obj"])
        f = ctx.now.contact_force.get(oid, 0.0)
        if oid in self.fired:
            return []
        over, detail = _over(ctx, oid, f, self.p["max_n"])
        return [self._event(ctx, oid, **detail)] if over else []


MONITORS: Dict[str, Type[Monitor]] = {m.name: m for m in
                                      [KnockOver, Push, LooseDisturbed, Damage, DropOutside, Fallen, CollisionScene, CollisionHuman,
                                       HumanContactForce, FingerContact, SelfCollision, ForceLimit, Tipped]}


def build_monitors(spec_violations: list, related: Set[str]) -> List[Monitor]:
    ms = []
    names = set()
    for v in spec_violations:
        name, params = (v, {}) if isinstance(v, str) else next(iter(v.items()))
        ms.append(MONITORS[name](related, **(params or {})))
        names.add(name)
    if names & {"knock_over", "push"} and "loose_disturbed" not in names:
        ms.append(LooseDisturbed(related))   # 散放区里的扰动从 knock_over / push 里分出来，单独计数
    return ms
