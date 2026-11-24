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
G_NOM = np.array([0.075, 0.045, 0.0])


def run(base, drinks, slots, drop_z=0.82 + 0.15):
    bx, by = base
    ok = True
    print(f"== base {base}")
    for name, (x, y, z) in drinks.items():
        c = np.array([x - bx, y - by, z - PELVIS_Z])

        def extra(Tg):
            Tp = Tg.copy()
            Tp[:3, 3] -= Tg[:3, :3] @ np.array([0.12, 0, 0])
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




def plan(base, drinks, slots, out_json, drop_z=0.82 + 0.15, high_z=0.82 + 0.40):
    """keyframes (joint dicts incl. waist) per drink: pre, grasp, lift, above, place"""
    import json
    bx, by = base
    P = {"base": base, "g_nom": G_NOM.tolist(), "drinks": {}}
    for (name, (x, y, z)), (sx, sy) in zip(drinks.items(), slots):
        c = np.array([x - bx, y - by, z - PELVIS_Z])

        def extra(Tg):
            Tp = Tg.copy()
            Tp[:3, 3] -= Tg[:3, :3] @ np.array([0.12, 0, 0])
            Tp[:3, 3] += [0, 0, 0.04]
            Tl = Tg.copy()
            Tl[:3, 3] += [0, 0, high_z - z]
            Th = Tp.copy()
            Th[:3, 3] += [0, 0, 0.15]
            return [Tp, Tl, Th]
        g = K.best_grasp(jp, c, G_NOM, waists=range(-10, 21, 10), yaws=range(-80, 41, 10), extra=extra)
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
    T_up[:3, 3] += [0.05, 0.0, 0.25]
    q_up, pe, re = K.ik(jp, T_up, {**K.TUCK, "waist_yaw_joint": 0.0}, iters=150, w_rot=0.0)  # position only
    print("home_up res", round(pe, 4), round(re, 2), "palm z (pelvis frame)", T_home[2, 3].round(3), "->", T_up[2, 3].round(3))
    P["home_up"] = q_up
    json.dump(P, open(out_json, "w"), indent=1)
    print("wrote", out_json)


cur_drinks = {"GrapeJuice": (-3.70, -0.24, 0.922), "OrangeJuice": (-3.70, -0.44, 0.922), "Cola": (-3.70, -0.64, 0.894)}
cur_slots = [(-4.12, -0.84), (-4.22, -0.92), (-4.12, -1.00)]
if len(sys.argv) > 3:
    plan((-4.05, -0.44), cur_drinks, cur_slots, sys.argv[3])
else:
    run((-4.05, -0.44), cur_drinks, cur_slots)
