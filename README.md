# maxinsights_sim_self

My simulation development code. It runs in the Genie Sim container `geniesim4` (Isaac Sim 6.2).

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
