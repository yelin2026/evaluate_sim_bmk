# Kosmo task variants: initial-state distribution and train / eval split (BMK 3)

Seeded perturbations of the 15 hand-designed layouts (3 tasks × L0–L4, `kosmo/layouts.py`), checked geometrically when
sampled and in physics afterwards, plus a train / held-out split.

| File | What |
|---|---|
| `kosmo/variant_cfg/common.yaml`, `<task>.yaml` | randomization ranges (per-layout overrides under `layouts:`) |
| `kosmo/variants.py` | (task, layout, seed) → `<kosmo>/tasks/<task>/variants/<L>_s<seed:04d>.usda` |
| `kosmo/validate_variants.py` | Isaac Sim physics check (settle 2 s, drift / tilt / door / interpenetration) |
| `kosmo/make_splits.py` | reject statistics + writes `kosmo/splits.yaml` from validation reports |
| `kosmo/splits.yaml` | train / eval split (format agreed with the eval framework) |

## Ranges

| | open_microwave | move_orange_to_table | cart_drinks_to_cart |
|---|---|---|---|
| robot start | disc 5 cm, yaw ±10° | disc 5 cm, yaw ±10° | disc 5 cm, yaw ±5° (cart moves rigidly with the robot) |
| task object | microwave disc 4 cm, yaw ±10° (L0: fixed, see below) | orange disc 4 cm, no yaw (round); the 4 kettles stay | drinks: order shuffled, row spacing ×0.85–1.20, row shift ±5 cm along the counter, ±1.5 cm / ±2 cm per drink, yaw free; goal/final stop follows the row centre |
| distractors | 0–2 within 0.55 m of the microwave | 0–2 near the orange or on the goal table (≥ 0.18 m from the goal point) | 0–2 near the drinks |

Distractor pool (flat-bottomed only; round fruit rolled in round 1): cup ×2, tissue, dairy carton, medicine bottle,
book, bowl from `genie_sim_assets/objects/benchmark`. Prims `/World/Objects/Distractor0..1`, mass 0.2 kg.

Geometric checks on every sample (rejection sampling, up to 400 tries, deterministic per seed):
- footprint on free cells of `tasks/free_space.json` (fraction ≥ min(0.97, the hand layout's own fraction)); cells under
  the movable scene objects' scene.usda poses are freed; counter cells hidden under the wall cabinets count as free for
  task objects except the L0 microwave; distractors need cells actually seen flat, with a 2 cm margin
- objects lifted onto bumps of the scanned top (highest surface hit under the footprint + 1 mm)
- no overlap between movable objects (kettles / orange / bottles as discs), gap ≥ 1 cm (never closer than the hand layout);
  distractors keep 5 cm from everything incl. the static island boxes / signs
- robot disc (r 0.17 m) and cart footprint not on counter / table cells
- microwave: door sweep 0–106° clear of surface obstacles, objects and robot (≥ 0.36 m from the pelvis), robot ≥ 0.80 m in
  front of the door, bearing ≤ 18°

Variant layer content: sublayers `../<L>.usda`; overrides `/World/Robot` pose + `root_joint` frame, the re-posed objects,
defines the distractors. Root `customLayerData`: `layout_json` (the layout dict with sampled values, so every existing
script works unchanged), `init_joint_positions_deg` (copied), `variant_json` (seed, deltas, tries, config sha).
Same seed → byte-identical file. The runner takes it as `--level variants/L2_s0007`.

```bash
# in geniesim4 (plain python3 has pxr):
python3 kosmo/variants.py --all --seeds 0-29 --manifest out/variants_manifest.json
python3 kosmo/variants.py --all --zero            # check the unperturbed layouts against the same rules
# physics (Isaac; workstation: inside tools/gpu_slot.sh, or on P110 via tools/p110/run_on_p110.sh):
python3 kosmo/validate_variants.py --usd $KOSMO/tasks/<task>/L?.usda $KOSMO/tasks/<task>/variants/*.usda --out val.json
python3 kosmo/make_splits.py val*.json            # prints reject stats, writes kosmo/splits.yaml (later reports win)
```

## Physics validation

Each scene: open the task layer, set the G1 init joint pose, step 0.5 s (pre-settle, robot and objects take their
contacts), then 2 s more at 120 Hz. Per tracked object (microwave, kettles, orange, drinks, cart, distractors):
drift of the root body over the 2 s < 5 mm, tilt change < 3°, stays upright (< 5° of what it was), door / articulated
child links move < 5° from the authored state; contact report during the first 0.1 s: no object or robot link more than
5 mm inside anything. The unperturbed layout `<L>.usda` is checked first, and the limits for a variant are
`max(absolute, base + 3 mm / 2°)`, so a property of the scene itself (the cart creeps ~5 mm on some floors) doesn't reject
every variant. Variants are overlaid on the loaded base as a session sublayer (~2–5 s per variant instead of ~70 s per
stage load). Crash = reject; the run resumes after a crash.

Final (seeds 0–29, K01 + K03, P110):

| task | L0 | L1 | L2 | L3 | L4 | total |
|---|---|---|---|---|---|---|
| open_microwave (K01) | 30/30 | 30/30 | 30/30 | 30/30 | 30/30 | 150/150 |
| cart_drinks_to_cart (K03) | 29/30 | 30/30 | 30/30 | 28/30 | 29/30 | 146/150 |
| **all** | | | | | | **296/300, reject 1.3 %** |

The cart rejects: L0 s10 (left foot 5 mm into the floor mesh, L0–L2 starts moved back in 0236acc) and L3 s4, s11, L4 s27: robot start jittered toward −X brings the left hand into the booth (8–28 mm);
s11 also tips the cart. Kept in the ranges (rejected seeds are simply not used).

How it got there (each round = all layouts × 20–30 seeds):

| round | reject | main causes → fix |
|---|---|---|
| 1 | 36 % | cart drifts in the base layouts too → base-relative limits; distractors under the cabinets / next to the island boxes → strict seen-flat cells, 2 cm edge margin, scene boxes as obstacles, no round fruit; L0 microwave into the backsplash → no "overhead free" cells for it |
| 2 | 2.7 % (cart, thermos) | microwave run crashed (RTX descriptors) → resumable validator |
| 3 | microwave L0 8/30 | door swing from the uneven counter under the cabinets; microwave 10 mm inside the unseen top → +12 mm drop, pre-settle |
| 4 | 19 % | microwave L0 6/30 (door 6–55°); cart L3/L4 0/30: the base layouts themselves (new booth-table version) had the robot's left arm in the booth → parent moved the start (ef1acd4) |
| 5–6 | 1.0 % | microwave L0: even 2 cm / ±3° gave 8/30 → **L0 microwave fixed at the hand pose** (robot start + distractors only), 30/30 |

Known: the L0 microwave base itself is marginal — the door drifts 3.9° in 2.5 s on the uneven counter under the wall
cabinets (L1–L4: 0°). It passes the absolute 5° limit; worth a scene fix (level the counter or a door latch).

K02 (`move_orange_to_table`, replaced the thermos task on 2026-11-25): the sampler supports it (`variant_cfg/
move_orange_to_table.yaml`, orange disc 4 cm, no yaw; 150 variants generated, sampler acceptance ≥ 0.97), but by user
decision K02 uses the 5 hand layouts only, so its variants were not validated and are not in the split.

## Split

`kosmo/splits.yaml` (written by `make_splits.py`; format agreed with the eval framework):

- per task one **held-out layout** (`eval.unseen_layout`, never trained on), chosen so that its parts are each covered
  by a train layout but the combination is new: K01 L4 (T07 table, door +X; that orientation is seen on T08 in L3),
  K02 L4 (orange by the sink → T08), K03 L4 (T08 table, shuffled drink order; booth approach seen in L3/T07)
- `eval.seen_layout`: the other 4 layouts, **20 seeds each** = the first 20 (ascending) of seeds 0–29 that passed the
  physics check → K01 300 + K03 300 eval episodes per policy (incl. 100 + 100 unseen-layout)
- `train`: the 4 seen layouts, seeds ≥ 1000 generated on demand with `variants.py` (no collision with eval seeds);
  validate them the same way or drop the rejected ones
- K02 `fixed_layouts: true`: train L0–L3, eval L0–L3 (seen) + L4 (unseen), each the unperturbed `<L>.usda`

Run one: `tools/g1/run_episode.py --task <task> --level variants/L2_s0007` (or `--level L2` for the unperturbed layout).
`results.json` → `runner.level` records the variant.
