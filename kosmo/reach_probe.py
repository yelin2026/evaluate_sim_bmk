"""Sub-test A: offline reachability for task 3 (no simulator).

python3 -I reach_probe.py <tools_dir> <task_usda>
Pass: every grasp / pre-grasp / lift / place target has position residual < 1 cm and rotation < 10 deg.
"""
import sys

sys.path.insert(0, sys.argv[1])
import numpy as np  # noqa: E402
import g1_kin as K  # noqa: E402

jp = K.load(sys.argv[2])
PELVIS_Z = 0.793
# drink centre in the palm frame when grasped. x 0.075 touched the drink ~9 mm before the end of the
# approach; y 0.045 left only ~1.3 cm between the straight fingers and the drink, and 1-2 cm tracking
# error at the island reach limit made the fingertips hit it (probe sub-test) -> 0.065
G_NOM = np.array([0.085, 0.065, 0.0])
PRE_BACK = 0.10  # pre-grasp: palm this far back along the fingers (was 0.12)


def run(base, drinks, slots, drop_z=0.82 + 0.15):
    bx, by = base
    ok = True
    print(f"== base {base}")
    for name, (x, y, z) in drinks.items():
        c = np.array([x - bx, y - by, z - PELVIS_Z])

        def extra(Tg):
            Tp = Tg.copy()
            Tp[:3, 3] -= Tg[:3, :3] @ np.array([PRE_BACK, 0, 0])
            Tp[:3, 3] += [0, 0, 0.04]
            Tl = Tg.copy()
            Tl[:3, 3] += [0, 0, 0.12]
            return [Tp, Tl]
        b = K.best_grasp(jp, c, G_NOM, waists=range(-30, 41, 10), yaws=range(-80, 41, 10), extra=extra)
        print(f"  grasp {name:11s} waist {b[1]:4d} yaw {b[2]:4d} res(pos m, rot deg) grasp/pre/lift "
              + " ".join(f"({p:.3f},{r:.1f})" for p, r in b[4]))
        ok &= all(p < 0.01 and r < 10 for p, r in b[4])
    for i, (sx, sy) in enumerate(slots):
        c = np.array([sx - bx, sy - by, drop_z - PELVIS_Z])
        b = K.best_grasp(jp, c, G_NOM, waists=range(-120, -29, 10), yaws=range(-180, 1, 15))
        print(f"  place slot{i} {c.round(2)} waist {b[1]:4d} yaw {b[2]:4d} res {b[4][0][0]:.3f} m {b[4][0][1]:.1f} deg")
        ok &= b[4][0][0] < 0.01 and b[4][0][1] < 10
    print("  PASS" if ok else "  FAIL")
    return ok




UP_RAISE = 0.25  # how far the "home_up" via point lifts the tucked palm; 0.45 for the 1.09 m island


def plan(base, drinks, slots, out_json, drop_z=0.82 + 0.15, high_z=0.82 + 0.40):
    """keyframes (joint dicts incl. waist) per drink: pre, grasp, lift, above, place"""
    import json
    bx, by = base
    P = {"base": base, "g_nom": G_NOM.tolist(), "drinks": {}}
    for (name, (x, y, z)), (sx, sy) in zip(drinks.items(), slots):
        c = np.array([x - bx, y - by, z - PELVIS_Z])

        def extra(Tg):
            Tp = Tg.copy()
            Tp[:3, 3] -= Tg[:3, :3] @ np.array([PRE_BACK, 0, 0])
            Tp[:3, 3] += [0, 0, 0.04]
            Tl = Tg.copy()
            Tl[:3, 3] += [0, 0, high_z - z]
            Th = Tp.copy()
            Th[:3, 3] += [0, 0, 0.15]
            return [Tp, Tl, Th]
        g = K.best_grasp(jp, c, G_NOM, waists=range(-10, 41, 10), yaws=range(-80, 41, 10), extra=extra)  # up to 40: drinks 0.2 m to the left (sideways motion now at transit height)
        cs = np.array([sx - bx, sy - by, drop_z - PELVIS_Z])

        def extra_p(Tpl):
            Ta = Tpl.copy()
            Ta[:3, 3] += [0, 0, high_z - drop_z]
            return [Ta]
        p = K.best_grasp(jp, cs, G_NOM, waists=range(-120, -29, 10), yaws=range(-180, 1, 15), extra=extra_p)
        qg, qp = g[3], p[3]
        P["drinks"][name] = {"grasp": qg[0], "pre": qg[1], "lift": qg[2], "pre_high": qg[3], "place": qp[0], "above": qp[1],
                             "res": {"grasp": g[4], "place": p[4]}, "waist": [g[1], p[1]], "yaw": [g[2], p[2]]}
        print(name, "grasp", g[1], g[2], g[4], "place", p[1], p[2], p[4], flush=True)
    # high via point in front of the chest: tucked palm raised 0.25 m
    T_home = K.fk(jp, {**K.TUCK, "waist_yaw_joint": 0.0})
    T_up = T_home.copy()
    T_up[:3, 3] += [0.05, 0.0, UP_RAISE]
    q_up, pe, re = K.ik(jp, T_up, {**K.TUCK, "waist_yaw_joint": 0.0}, iters=150, w_rot=0.0)  # position only
    print("home_up res", round(pe, 4), round(re, 2), "palm z (pelvis frame)", T_home[2, 3].round(3), "->", T_up[2, 3].round(3))
    P["home_up"] = q_up
    json.dump(P, open(out_json, "w"), indent=1)
    print("wrote", out_json)


CART_AHEAD = 0.66
# drop slots (along walk dir, along its left normal) from the cart centre. The handle end faces the robot
# (-walk dir); BMK1's fitted basket has its handle-side wall only 0.30 m from the centre (other end 0.40),
# so -0.26 would put a drink on that wall -> keep slots between -0.16 and 0.00
SLOT_AB = [(-0.16, 0.03), (-0.08, -0.07), (-0.04, 0.05)]  # 0.00 was 4.5 cm out of reach


def plan_layout(task_usda, out_json):
    """keyframes for a layout USD: robot at L['final'] facing L['face_yaw']; slots in the parked cart"""
    import json
    import math
    from pxr import Usd
    stage = Usd.Stage.Open(task_usda)  # keep a reference: the layer dies with a temporary stage
    L = json.loads(stage.GetRootLayer().customLayerData["layout_json"])
    fy, wy = math.radians(L["face_yaw"]), math.radians(L["walk_yaw"])
    u = np.array([math.cos(wy), math.sin(wy)])
    v = np.array([-u[1], u[0]])
    cart = np.array(L["goal"]) + CART_AHEAD * u
    slots = [cart + a * u + b * v for a, b in SLOT_AB]
    W2P = np.array([[math.cos(fy), math.sin(fy)], [-math.sin(fy), math.cos(fy)]])  # world xy -> pelvis xy
    base = np.array(L["final"])
    global UP_RAISE
    high_counter = max(d[3] for d in L["drinks"]) > 1.05
    UP_RAISE = 0.45 if high_counter else 0.25
    drinks_p = {}
    for n, x, y, z, _ in L["drinks"]:
        pxy = W2P @ (np.array([x, y]) - base)
        drinks_p[n] = (pxy[0], pxy[1], z)
    slots_p = [tuple(W2P @ (s_ - base)) for s_ in slots]
    # plan() works in a frame where the base is at the origin with yaw 0
    plan((0.0, 0.0), drinks_p, slots_p, out_json)
    P = json.load(open(out_json))
    P["high_counter"] = bool(high_counter)
    # transit height (pelvis frame) for all sideways palm motion: 0.15 m above the tallest drink top
    P["transit_z"] = float(max(d[3] + 0.0855 for d in L["drinks"]) + 0.15 - PELVIS_Z)
    P["base"], P["face_yaw"], P["slots_world"] = list(L["final"]), L["face_yaw"], [list(map(float, s_)) for s_ in slots]
    json.dump(P, open(out_json, "w"), indent=1)


if len(sys.argv) > 3:
    plan_layout(sys.argv[2], sys.argv[3])
else:
    cur_drinks = {"GrapeJuice": (-3.70, -0.24, 0.922), "OrangeJuice": (-3.70, -0.44, 0.922), "Cola": (-3.70, -0.64, 0.894)}
    run((-4.05, -0.44), cur_drinks, [(-4.12, -0.84), (-4.22, -0.92), (-4.12, -1.00)])
