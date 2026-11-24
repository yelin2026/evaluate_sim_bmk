# Running simulations on P110

P110 is maxflow-p6000-bm-001 (8× RTX PRO 6000 96 GB). The workstation's single RTX 5090 is shared, so simulations run here instead.
The **source of truth stays on the GPU workstation**: code is edited and committed only in `/home/yelin/codes/maxinsights_sim_self` there, and the kosmo assets and task USDs are also generated there.
P110 holds a run mirror only, under `/mnt/data/yelin`:

| Path on P110 | What it holds |
|---|---|
| `geniesim4/rootfs` | The geniesim4 image (Isaac Sim 6.2 + ROS2 Jazzy), unpacked from Docker Hub `yonhdee/genie_sim:geniesim4` by `pull_image_rootfs.py`. P110 has no docker, and containerd's store is on a 45 GB system disk. The geniesim packages are pip-installed `--user -e` into the rootfs `/root/.local`. |
| `sim/genie_sim` | Clean checkout of AgibotTech/genie_sim at a3995e9 (same as the workstation). The workstation's local changes under `source/` are mirrored on every run. |
| `sim/genie_sim_assets` | The kosmo scene, unitree_g1 and the task objects (copied from the workstation), plus the genie_sim asset closures downloaded on P110 with `geniesim assets download` (ModelScope, revision as on the workstation). |
| `sim/runs/<id>/code` | The repo copy for one run. |
| `sim/out/<id>` | Outputs of one run. |
| `sim/cache` | Shader caches. |

## Commands (run on the Mac)

```bash
bash run_on_p110.sh [--fetch] '<command>'
```
1. Copies the current workstation repo, kosmo `tasks/` and genie_sim local changes to P110.
2. Runs the command in the geniesim4 environment on a free GPU (`p110_gpu_run.sh`).
3. With `--fetch`, copies the outputs back to the workstation, into `out/p110/<id>`.

Inside the command these variables are set:
- `$CODE`: the repo copy
- `$KOSMO`: the kosmo scene directory
- `$OUT`: this run's output directory
- `$P110_GPU`: the GPU id

genie_sim is at `/workspace` and its assets are at `/geniesim_assets`. Add `export PATH=$HOME/.local/bin:$PATH` to get the `geniesim` CLI.

Model bridges (e.g. `tools/claude_messages_bridge.py`) must run on the workstation, because only it has the Claude Code login. Start one on port `19900+GPU` and keep this running on the Mac:
```bash
bash tunnel_bridges.sh
```

## Notes
- GPUs 1/4/5 run other people's training. Only 0/2/3/6/7 are used: an idle one (< 2 GB used) is picked and locked per run.
- Containers share the host network, so parallel runs must take their ports from `$P110_GPU`.
- The GPU is reached through `nvidia-container-runtime` as the runc binary, with `NVIDIA_VISIBLE_DEVICES` set. `ctr --gpus` needs CDI specs, which this host doesn't have and we don't install. `--rlimit-nofile 65535` is set because RTX needs more than 2450 file descriptors.
- The first Isaac start on a GPU compiles shaders (about 3 min); later starts use `sim/cache`.
