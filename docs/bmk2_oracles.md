# BMK-2: reference solutions (oracles) for open_microwave, move_orange_to_table (and the retired move_thermos_to_table)

Purpose: prove that every layout L0–L4 of the tasks can be completed by a Unitree G1 (29 DoF + Dex3,
fixed base) in the Kosmo scene, Isaac Sim 6.2, with physics running. Task 3 (cart drinks) is covered by the
parent session.

## move_orange_to_table (K02 0.2.0) — 15/15 pass

K02 switched from the thermos to an orange (95b4fe1, user decision 2026-11-25). Reference solution
`kosmo/oracle_move_orange.py`, judged against the K02 0.2.0 card (e96b569). Physics-only runs on P110, 2026-11-25,
5 layouts × 3 runs, deterministic (the three repeats give identical numbers).

| layout | run 1 | run 2 | run 3 | pass | placed (sim s) | orange end (x, y) on table | drop at release | roll in 2 s after release | pre-grasp push | others moved |
|---|---|---|---|---|---|---|---|---|---|---|
| L0 → T11 | ✅ | ✅ | ✅ | 3/3 | 26.6 | (-4.383, -6.991) | 0.4 mm | 0.9 mm | 0 | ≤ 0.9 cm |
| L1 → T10 | ✅ | ✅ | ✅ | 3/3 | 30.6 | (-6.447, -6.876) | 0.7 mm | 1.5 mm | 0 | ≤ 0.9 cm |
| L2 → T09 | ✅ | ✅ | ✅ | 3/3 | 37.4 | (-8.471, -7.001) | 2.4 mm | 1.6 mm | 0 | ≤ 0.9 cm |
| L3 → T07 | ✅ | ✅ | ✅ | 3/3 | 41.6 | (-8.094, -2.252) | 5.7 mm | 1.6 mm | 0 | ≤ 0.9 cm |
| L4 → T08 | ✅ | ✅ | ✅ | 3/3 | 54.6 | (-8.057, 2.604) | 7.7 mm | 1.6 mm | 0 | ≤ 0.9 cm |

All runs reach the four K02 steps (grasp at ~7.3 s, lifted ~0.3 s later, carried, placed). The goal held for
5.8 s at the end (≥ 2 s needed). The orange's bottom is within 0.2 mm of the table top, at least 0.24 m inside the
goal polygon edge. The pelvis stays ≥ 0.18 m from the furniture polygons (`robot_hit_furniture` needs < 0.10). No
`others_disturbed` (largest other move 0.9 cm, the settling kettle lids). Total simulated time 31–59 s, well under
`t_max` 180 s. Wall time 24–45 s per run. Raw results: workstation `out/bmk2_bench_orange/or_<L>_r<k>.json`.

**Judge (in the oracle, every frame, after K02 0.2.0):**
- grasp = the hand holds the orange;
- lifted = held and ≥ 5 cm above the start;
- carried = held, ≥ 25 cm from the start and ≤ 0.5 m from `geo.goal_polygon`;
- placed = centre inside the polygon, bottom (centre − 3.25 cm) within 2 cm of `goal_top_z`, released, for ≥ 1 s;
- success = placed for the last ≥ 2 s;
- fatal: another object tilted > 30° or dropped > 5 cm, or the orange on the floor;
- tags: `others_disturbed` (> 2 cm), `robot_hit_furniture` (pelvis < 0.10 m), `dropped_in_transit`;
- the oracle also fails itself if the hand pushes the orange > 2 cm before the grasp.

The checker `holding` is approximated by the oracle's grasp state (see the grasp-coupling note below), not by contacts.

**What it does:**
1. Step from the layout start (-4.15, y) to the grasp base (-4.02, y_orange − 0.10). That is 0.36 m behind the
   orange and 10 cm to its right, with the pelvis 0.18 m from the counter edge.
2. Right hand, palm down, fingers pointing left (+y):
   - raise the hand next to the body;
   - straight line over the counter edge;
   - straight down until the orange sits under the middle of the open fingers, with its centre 11.5 cm under the palm;
   - `FollowGrasp` (kinematic, the orange body follows the palm);
   - lift 20 cm, pull back 20 cm, carry pose.

   The top-down approach never comes near the kettles, so the 8 cm gap in L0/L1 is no problem.
3. Walk the same aisle routes as the thermos oracle to the open end of the goal table.
4. Lower until the bottom is 4 mm above the top, release, hand straight up, tuck, step back, settle 2.5 s.

| layout | grasp base (x, y) | table | stand (x, y), yaw | place point |
|---|---|---|---|---|
| L0 | (-4.02, -3.21) | T11 | (-4.300, -6.471), −90° | (-4.380, -6.991) |
| L1 | (-4.02, -3.35) | T10 | (-6.442, -6.360), −90° | (-6.442, -6.880) |
| L2 | (-4.02, -2.42) | T09 | (-8.467, -6.485), −90° | (-8.467, -7.005) |
| L3 | (-4.02, -0.90) | T07 | (-7.577, -2.256), 180° | (-8.097, -2.256) |
| L4 | (-4.02, 0.20) | T08 | (-7.540, 2.600), 180° | (-8.060, 2.600) |

**Reachability:** all five orange spots are fine for G1. No layout change is needed. Each needs a 13 cm step in
from the layout start x = −4.15 (the hand reaches 0.36 m ahead of the pelvis at counter height). A start at
x ≈ −4.02, y = y_orange − 0.10 would make the step unnecessary, but it isn't required.

**Lessons (orange):**
- The Dex3's open thumb hangs ~10 cm below the heel of the palm when the palm faces down. With the orange under
  the palm centre (x = 0.05 in the palm frame) the thumb pushed it 1.8 cm sideways on the way down. Under the
  middle of the fingers (x = 0.10) there is no contact.
- A joint-space move from the tuck to "above the counter edge" swung the hand through the orange's height and
  rolled it 16 cm. Raise the hand next to the body first, then go over in a straight line. The orange is part
  of the planner's sweep check up to the final descent.
- Releasing 4 mm above the table: the orange settles 0.4–7.7 mm lower (largest at T07/T08; the cause, e.g. the
  table height in `goal_top_z` vs the collider, was not checked) and rolls ≤ 1.6 mm within 2 s. Rolling is not a problem
  at this release height.

## open_microwave and move_thermos_to_table

**Result: 10 layouts × 3 runs = 30/30 pass.** (move_thermos_to_table is retired from the BMK since K02 0.2.0; kept for the old scenes.) Physics-only runs (no rendering) on P110,
2026-11-25, task USDs of commit 5d692b7 (BMK1 contact physics, door static friction 1.5).
The runs are deterministic: the three repeats give identical numbers.

## Pass table

| task | layout | run 1 | run 2 | run 3 | pass | key numbers |
|---|---|---|---|---|---|---|
| open_microwave | L0 | ✅ | ✅ | ✅ | 3/3 | door 70.3° at release → 65.9° after settling; microwave moved 1.7 cm (max 0.23 m/s); door–robot ≥ 0.11 m |
| open_microwave | L1 | ✅ | ✅ | ✅ | 3/3 | door 68.8° → 68.8°; microwave 0.2 cm; door–robot ≥ 0.09 m |
| open_microwave | L2 | ✅ | ✅ | ✅ | 3/3 | door 68.6° → 68.6°; microwave 0.7 cm; door–robot ≥ 0.13 m |
| open_microwave | L3 | ✅ | ✅ | ✅ | 3/3 | door 68.7° → 68.7°; microwave 0.4 cm; door–robot ≥ 0.12 m |
| open_microwave | L4 | ✅ | ✅ | ✅ | 3/3 | door 68.7° → 68.6°; microwave 0.4 cm; door–robot ≥ 0.12 m |
| move_thermos_to_table | L0 | ✅ | ✅ | ✅ | 3/3 | on T11 at (-4.441, -6.972), tilt 0.36°, bottom −0.9 mm; other objects moved ≤ 1.1 cm |
| move_thermos_to_table | L1 | ✅ | ✅ | ✅ | 3/3 | on T10 at (-6.650, -6.859), tilt 0.37°, bottom −1.0 mm; others ≤ 0.9 cm |
| move_thermos_to_table | L2 | ✅ | ✅ | ✅ | 3/3 | on T09 at (-8.671, -6.983), tilt 0.36°, bottom −0.9 mm; others ≤ 0.9 cm |
| move_thermos_to_table | L3 | ✅ | ✅ | ✅ | 3/3 | on T07 at (-8.014, -2.291), tilt 0.36°, bottom −0.9 mm; others ≤ 0.9 cm |
| move_thermos_to_table | L4 | ✅ | ✅ | ✅ | 3/3 | on T08 at (-7.984, 2.570), tilt 0.36°, bottom −0.7 mm; others ≤ 0.9 cm |

Per run: microwave ≈ 12 s simulated / 31 s wall; thermos 31–60 s simulated / 42–64 s wall (longer walks for T07/T08).
Raw results: workstation `out/bmk2_bench/<mw|th>_<L>_r<k>.json` (each holds the oracle's log lines).

## Success criteria used

- **open_microwave**: `door_hinge` ≥ 60° after the robot let go and the scene settled for 1.5 s, and no
  explosive contact. Explosive contact means the microwave moved more than 5 cm or faster than 0.5 m/s. Slow
  slides below that are reported, not failed. The door must also stay within 12° of the commanded arc while it is held.
- **move_thermos_to_table** (task spec): thermos upright (tilt < 15°), bottom within 2 cm of the table top,
  body axis inside the table top, every other rigid body under `/World/Objects` moved < 3 cm and tilted < 10°.

## What the oracles do

Shared code: `kosmo/oracle_plan.py` (offline planning, pure numpy/pxr) and `kosmo/oracle_sim.py` (Isaac runtime).
Scripted parts, the same convention as `render_task3.py`:
- fixed-base robot; walking = pelvis pose moved along a path plus a gait animation;
- arm and waist joints are set every frame from offline IK keyframes;
- grasp = `FollowGrasp` (see below).

Everything else is PhysX.

**open_microwave** (`kosmo/oracle_open_microwave.py`)
1. The left arm goes straight down, out of the door's swing. The robot takes a short scripted step from the layout
   stance to the planned stance (table below).
2. The right hand moves to a point 25 cm in front of the door bar, then approaches it in a straight line.
   The palm faces the door, 10 cm in front of the bar; the fingers stay in the door plane, tilted 70–90° towards the hinge.
3. Grasp, then a pull along the hinge arc to 69° in 3° IK keyframes, using waist yaw and pitch.
4. Release. The hand stays where it is (every retreat motion tried nudged the open door shut by 2–18°;
   `--retreat` keeps that option). The door is measured after settling.

| layout | stance d from door plane / s from hinge line (m) | finger tilt | pelvis xy, yaw |
|---|---|---|---|
| L0 | 0.60 / 0.25 | 70° | (-4.204, -2.777), 0° |
| L1 | 0.55 / 0.25 | 90° | (-4.312, -6.273), −90° |
| L2 | 0.55 / 0.25 | 90° | (-6.432, -6.273), −90° |
| L3 | 0.55 / 0.25 | 70° | (-7.373, 2.482), 180° |
| L4 | 0.55 / 0.25 | 70° | (-7.373, -2.168), 180° |

The planner checks the executed joint interpolation of every move offline before accepting a stance:
- the whole right arm stays ≥ 8 cm from the door slab at its current angle;
- the hand stays out of the cabinet box and above the table;
- no IK branch jumps between keyframes.

**move_thermos_to_table** (`kosmo/oracle_move_thermos.py`)
1. Short step to the grasp base (pelvis x = −4.02, about 0.17 m from the counter edge).
2. Pick: the hand goes over the counter edge, then above the kettles' tops, then straight down to the pre-grasp, then in to
   the grasp. The palm is 13.5 cm from the body axis, below the handle. Grasp, lift 30 cm (above the neighbours), pull straight back 20 cm, carry pose.
3. Walk the aisle route to the open end of the target booth table and face it (routes in `oracle_plan.th_route`).
4. Place: above → down until the bottom is 4 mm over the table → release → retreat → tuck → step back.
   The planner checks the pick path's executed interpolation against the other kettles, the target's own handle and the microwave.

| layout | grasp base (x, y), palm yaw | table | stand (x, y), yaw |
|---|---|---|---|
| L0 | (-4.02, -3.111), −70° | T11 | (-4.300, -6.471), −90° |
| L1 | (-4.02, -3.246), −30° | T10 | (-6.442, -6.360), −90° |
| L2 | (-4.02, -2.068), −50° | T09 | (-8.467, -6.485), −90° |
| L3 | (-4.02, -0.748), 30° | T07 | (-7.577, -2.256), 180° |
| L4 | (-4.02, 0.252), 30° | T08 | (-7.540, 2.600), 180° |

## Findings worth reusing

- **Layout changes made during BMK-2.** move_thermos L2/L3 originally used rear-row kettles, about 0.67 m from the
  closest pelvis position. That is beyond G1 reach (≈ 0.40 m from the shoulder, ≈ 0.55 m from the pelvis with 26° waist pitch), and the front kettles block the approach.
  The parent moved them to free counter spots (c525241): L2 (-3.66, -2.32), L3 (-3.66, -0.80).
- **Microwave stance.** The `layouts.py` stance (0.87 m from the microwave centre, shifted 0.10 m to the handle side,
  i.e. d = 0.69, s = 0.32) is out of arm reach of the handle. What works is d = 0.55–0.60, s ≈ 0.25, i.e. 0.73–0.78 m from the
  centre, nearly centred (shift ≈ 0.03 m). The oracle steps in from the layout stance, so the layouts were left unchanged.
- **Grasp coupling.** PhysX joints palm↔object authored by script stayed inert in the oracle runs: the object was left
  behind both when the joint was created at grasp time and when it was pre-authored and enabled then, although a stripped-down test worked.
  So `FollowGrasp` is scripted: the held thermos root follows the palm every physics substep, and the door hinge angle
  follows the bar point held in the hand. It keeps the `attach()` / `release()` interface, so bmk1's friction grasp can replace it.
- **Dex3 geometry.** The finger links reach ~12 cm past the palm origin and the thumb sticks out ~5 cm on the palm side.
  With less than ~10 cm palm standoff the hand pushes the object (or the microwave) before the grasp.
- **Joint interpolation between collision-free keyframes is not collision-free.** It swept through the neighbouring kettles and
  through the microwave. Plan dense Cartesian waypoints and check what is actually executed.

## How to run

```bash
# plans (CPU, once per USD change), into kosmo/oracle_plans/
python3 -I kosmo/oracle_plan.py <kosmo_dir> plan kosmo/oracle_plans mw L0 L1 L2 L3 L4   # inside geniesim4
python3 -I kosmo/oracle_plan.py <kosmo_dir> plan kosmo/oracle_plans th L0 L1 L2 L3 L4
python3 -I kosmo/oracle_plan.py <kosmo_dir> plan kosmo/oracle_plans or L0 L1 L2 L3 L4   # run from the repo copy (imports bmk/)
# physics runs on P110 from the Mac (needs tools/p110/run_on_p110.sh next to it)
bash kosmo/oracle_p110.sh mw L0 3
bash kosmo/oracle_p110.sh th L0 3
bash kosmo/oracle_p110.sh or L0 3
python3 kosmo/oracle_table.py <dir with the result jsons>
```
On the workstation, `kosmo/run_oracles.sh` does the same inside `tools/gpu_slot.sh` (slow on the shared GPU).

Limits: the grasp is a scripted coupling; walking is scripted (fixed-base robot); microwave L0–L4 are opened
to ~69° (90° would need a second, pushing phase: past ~67° the door's outer face turns away from the robot).
