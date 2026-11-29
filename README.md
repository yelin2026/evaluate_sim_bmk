# maxinsights_sim_self

My simulation development code. It runs in the Genie Sim container `geniesim4` (Isaac Sim 6.2).

**Simulated BMK evaluation**: what it does, the image it runs in and how to use it are in [docs/USAGE.md](docs/USAGE.md). Installing it on a new machine is covered in [docs/INSTALL.md](docs/INSTALL.md). Site configs are in `configs/site/`; the entry point is `tools/bmk.sh`.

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
