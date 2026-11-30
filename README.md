# [evaluate_sim_bmk](https://github.com/yelin2026/evaluate_sim_bmk)

MaxInsights simulation code. It runs in the Genie Sim container `geniesim4` (Isaac Sim 6.2).

## Simulated BMK evaluation

This repo evaluates robot policies in genie_sim + Isaac Sim:
- **Tasks:** three AgiBot G2 mobile tasks in the kosmo appliance store. K01 opens the microwave, K02 brings an orange to a booth table, K03 pushes a cart and loads drinks. Each task has 5 layouts.
- **Policy under test:** Agent2Act + Gemini 4 Argon (via Vertex AI) by default, or a ground-truth reference solver.
- **Output:** a five-layer evaluation report (Task / Subtask / Capability / Diagnosis / Time) and evaluation videos.

Docs:
- [docs/USAGE.md](docs/USAGE.md): features, the image, how to run, outputs, FAQ.
- [docs/INSTALL.md](docs/INSTALL.md): installing on a new machine.

### Quick start

Our modified genie_sim (public repo [github.com/yelin2026/genie_sim_maxinsights](https://github.com/yelin2026/genie_sim_maxinsights)) is a **git submodule at `genie_sim_maxinsights/`**, pinned to the matching commit. Clone with `--recursive` to get both in one step. The eval code imports genie_sim at runtime, so upstream AgiBot genie_sim will not work.

```bash
git clone --recursive https://github.com/yelin2026/evaluate_sim_bmk.git && cd evaluate_sim_bmk   # already cloned without it: git submodule update --init
cp configs/site/example.env configs/site/<machine>.env    # data dir, assets, RUNNER, GPUs, Gemini auth (GENIE_SIM_DIR defaults to ./genie_sim_maxinsights)
export BMK_SITE=<machine>
bash tools/bmk.sh install      # create dirs, then self-check; fix every ✗ before going on
bash tools/bmk.sh proxy        # Gemini → Vertex AI proxy (skip for reference-solver runs)
bash tools/bmk.sh smoke        # acceptance: reference solver on K01 L0, ~10 min
bash tools/bmk.sh run "<deadline>" "_l[0-4]$"     # one round, 15 episodes
bash tools/bmk.sh report round1 <run_id>         # report + videos
```

These are not in git and must be set up separately (see INSTALL.md §2):
- **geniesim4 image:** `registry.agibot.com/genie-sim/geniesim4:latest`, about 32 GB.
- **genie_sim base assets:** about 16 GB.
- **kosmo scene assets:** about 5 MB.
- **Vertex AI credentials.**

Verified sites:

| Site | Mode | Config |
|---|---|---|
| P110 | containerd | `configs/site/p110.env` |
| MaxMerlin devbox mm-dev4 | host | `configs/site/mm-dev4.env` |

**Licensing:** genie_sim_maxinsights keeps all of AgiBot's license files. Agent2Act is MPL-2.0, per file: the modified files are distributed as source and keep their notices. Check with legal before sharing outside the company.

## Other contents

## kosmo/: Kosmo appliance-store scene + Unitree G1 task scenes
Scene data is not in this repo:
- Host: `/home/yelin/codes/genie_sim_assets/background/kosmo_appliances/`
- Container: `/geniesim_assets/background/kosmo_appliances`

The G1 assets are in `genie_sim_assets/robot/unitree_g1/`. The source is the HF dataset `unitreerobotics/unitree_sim_isaaclab_usds`.

| File | Purpose |
|---|---|
| build_tasks.py | Builds the task-scene USDs (scene.usda + G1 + task objects) into `tasks/` |
| render_task.py | Showcase videos for tasks 1 and 2 (third-person view + G1 head camera) |
| render_task3.py | Task 3: push the shopping cart, then put the drinks into the cart one by one (scripted motion). `--mode dry` runs physics only, without rendering |
| g1_kin.py | G1 right-arm FK/IK, built from the USD joint parameters |
| reach_probe.py | Offline reachability check and pick-and-place keyframe planning |
| free_space_probe.py | Ray-casts counters and tables to find free areas |
| compose.sh | Composes frame sequences into an mp4 with Chinese captions |

## Running
```bash
tools/run_in_container.sh '/isaac-sim/python.sh $CODE/kosmo/render_task3.py $KOSMO/tasks/cart_drinks_to_cart.usda /tmp/kosmo_out/t3 --mode dry'
```

## Eval framework (bmk/ and related directories): migrated from maxinsight_sim
`bmk/ specs/ contracts/ schema/ tests/ configs/ docs/ pytest.ini` and the eval scripts under `tools/` come from `/home/yelin/codes/maxinsight_sim` at commit b515d03 (2026-11-24); its uncommitted kosmo/G2 changes were not included. The original README is at `docs/eval_framework.md`.

Migration plan: run the full pipeline with AgiBot robots first, using the native Genie Sim runner (assets in `/data/shared_data/agibot_robot_assets/`), then move to Unitree G1 (Dex1 gripper plus a walking policy, using our own Isaac runner).

### Running in the container
The geniesim4 container cannot mount this repo (mounts cannot be added after the container is created), so `tools/_env.sh` provides:
- `mss_sync`: rsyncs the code (without `.git` / `out`) to `/home/yelin/codes/genie_sim/output/maxinsights_sim_self`. The container sees it as `$MSS_CTR = /workspace/output/maxinsights_sim_self`.
- Run outputs are written to the mirror's `out/`. The repo's `out` is a symlink to it, so results show up under `<repo>/out`.

Every host-side script under `tools/` (`*_check.sh`, `*_bench.sh`, `task_probe.sh`) runs `mss_sync` first. To run something by hand in the container, sync first:
`bash -c '. tools/_env.sh; mss_sync'`. Then use `$MSS_CTR/...` paths inside the container.
The old container mount `/maxinsight_sim` still points at the old repo. Paths recorded under it in old run logs still resolve (`bmk.spec.local_path`).

Still to do: bring over the kosmo/G2 integration from the 「Isaac Sim 资产集成到 genie_sim」 window (hook generalization, contract entries, `tools/kosmo/`) once it is committed.

Tests (inside the container, against a copy of the repo): `python3 -m pytest -q -p no:cacheprovider`. 742 passed on 2026-11-24.
