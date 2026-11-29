# 仿真 BMK 测评 · 发布包

在 genie_sim + Isaac Sim 上评测机器人策略的一整套工具：
- **跑什么**：kosmo 家电店三个智元 G2 移动版任务（K01 开微波炉、K02 橘子拿到卡座桌、K03 推车装饮料），每个任务 5 个布局。
- **怎么跑**：多 GPU 批量跑回合，按规格卡判定。
- **产出**：五层测评报告（Task / Subtask / Capability / Diagnosis / 时间），带诊断层 D1 溯因、D2 真值替换、D3 难度扫描，加上评测视频。
- **被测方**：缺省 Agent2Act + Gemini 4 Argon（经 Vertex AI），也可以换成参考解或其他模型。
- **换机**：机器相关设置在一个站点配置文件里，支持 containerd 容器和无 docker 的宿主机两种运行方式。

## 包里有什么

| 文件 | 内容 |
|---|---|
| `maxinsights_sim_self-<版本>.tar.gz` | 评测代码（git 标签 `<版本>` 的完整导出） |
| `genie_sim-<版本>.tar.gz` | **修改版 genie_sim 完整源码**（约 200 MB，带 md5 清单和 `GENIE_SIM_VERSION.txt`）。评测代码运行时 import 的就是这份 |
| `genie_sim_overlay-<版本>.tar.gz` | 只含我们改动的部分（Agent2Act 补丁、kosmo 任务配置），用来更新一份已有的同基线 genie_sim（可选） |
| `kosmo_assets-<版本>.tar.gz` | kosmo 家电店场景、布局、物理参数（`background/kosmo_appliances/{tasks,genie_g2,physics}`），带 md5 清单 |
| `USAGE.md` | **使用说明**：主要功能、运行的镜像、使用步骤、输出说明、常见问题 |
| `INSTALL.md` | 换机安装：机器要求、要事先准备的东西、安装、验收 |
| `SHA256SUMS` | 各包的校验和（`sha256sum -c SHA256SUMS`） |

包里**不含**、要另外准备的：
- geniesim4 镜像：`registry.agibot.com/genie-sim/geniesim4:latest`，约 32 GB。
- genie_sim 基础资产：约 16 GB，从工作站 `/home/yelin/codes/genie_sim_assets` 拷。
- Vertex AI 凭证。

## 最快跑起来

```bash
sha256sum -c SHA256SUMS
tar -xzf maxinsights_sim_self-<版本>.tar.gz && cd maxinsights_sim_self
cp configs/site/example.env configs/site/<机器>.env     # 改数据目录、genie_sim / 资产路径、RUNNER、GPU、Gemini 认证
export BMK_SITE=<机器>
bash tools/genie_sim_overlay.sh apply ../genie_sim-<版本>.tar.gz <空目录>     # 修改版 genie_sim，站点 GENIE_SIM_DIR 指到这里
bash tools/genie_sim_overlay.sh apply ../kosmo_assets-<版本>.tar.gz <资产目录>/background/kosmo_appliances
bash tools/bmk.sh install          # 建目录 + 自检，每项 ✓ 再往下
bash tools/bmk.sh proxy            # Gemini → Vertex AI 代理（只跑参考解可跳过）
bash tools/bmk.sh smoke            # 验收：参考解跑 K01 L0，约 10 分钟
bash tools/bmk.sh run "<截止时间>" "_l[0-4]$"     # 一轮 15 个回合
bash tools/bmk.sh report round1 <run_id>         # 五层测评报告 + 视频
```

详细步骤见 `USAGE.md` §4。

## 已验证的机器

| 机器 | 运行方式 | 站点配置 | 验证 |
|---|---|---|---|
| P110（8× RTX PRO 6000，用 0/2/3/6/7 号卡） | containerd + rootfs | `configs/site/p110.env` | 2026-11-29 验收 |
| MaxMerlin 开发机 mm-dev4（4× RTX PRO 6000） | 宿主机模式 | `configs/site/mm-dev4.env` | 2026-11-29 从零安装 → 验收 → 出报告 → Gemini 回合成功 |

## 当前的评测结果（截至 2026-11-29，Gemini 4 Argon + Agent2Act）

- **主轮：** 严格成功 3/15。其中 K01 2/5、K02 0/5、K03 1/5。
- **参考解（O5）：** 14/15，三个场景都可行。
- **诊断层：** 各真值开关在每组 5–15 个回合时都还没到“瓶颈”的显著性。K01 上，开局越靠近站位，模型反而越差：它不管离多远都先前进约 1.2–1.4 m。

详见五层测评报告：https://claude.ai/artifact/AX8XvXYybAWj6MeWBhs4Z4

## 与 genie_sim 的关系、第三方许可

- **评测代码运行时 import genie_sim，所以发布包自带修改版 genie_sim 的完整源码**（`genie_sim-<版本>.tar.gz`）。不能拿智元的上游版本代替。评测代码调用 genie_sim 的方式：
  - 判定钩子用 Python 导入钩子挂进 genie_sim 的回合循环；
  - 起仿真用 `geniesim benchmark run`，被测方用 genie_sim 里的 Agent2Act；
  - 参考解调它的逆解。

  ctr 模式把这份源码挂成容器里的 `/workspace`；host 模式把 `/workspace` 链接到它。`doctor` 检查链接方向并按清单逐个校验文件；每批的 `run_config.json` 记录用的是哪份 genie_sim。
- **这份 genie_sim** = 智元 genie_sim 提交 a3995e9 + 9 个改过的原有文件 + 236 个新增文件（明细见包里的 `GENIE_SIM_VERSION.txt`）：
  - 改过的原有文件：8 个属于 Agent2Act（`adapters/planners/{motion_context,prompts,responses}.py`、`adapters/simulators/corobot.py`、`application/runtime.py`、`bootstrap.py`、`domain/{models,validation}.py`），1 个属于 geniesim_benchmark（`benchmark/config/robot_init_states.py`）；
  - 新增文件：我们写的 kosmo 任务配置。
- **许可：** genie_sim 包里保留了智元的全部许可文件（`LICENSE`、`THIRD_PARTY_LICENSES/`、`source/agent2act/LICENSE`、`source/agent2act/LICENSES/MPL-2.0.txt` 等）。Agent2Act 采用 Mozilla Public License 2.0，按文件生效：分发修改过的文件要附上源码并保留许可声明，这个包本身就是源码。其余部分以各目录的许可文件为准。**发给公司外部前请法务确认。**

## 已知限制

- 宿主机模式在 MaxMerlin 开发机上把 Isaac 钉到非 0 号卡会崩，缺省所有槽都放在 0 号卡。
- 报告里标“本轮未测”的几块还没跑出过数据：子任务隔离模式、指令变体分级、人类遥操作基线。
- 额度暂停 / 续跑看门狗只支持 ctr 站点，只有 Claude 规划器的夜间批跑要用。
