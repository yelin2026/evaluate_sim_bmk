# Agent2Act 运行配置

`g2_opus55.json`：Opus 5.5 + genie_sim 自带的 Agent2Act，G2 OmniPicker。由 genie_sim（a3995e9）`source/agent2act/examples/g2_llm_recipe.json` 复制，只改了：

| 项 | 官方示例 | 这里 | 原因 |
|---|---|---|---|
| planner.type / model | embodied / gpt-6-astra | anthropic / claude-opus-5-5 | 按 examples/README 的 Claude 写法 |
| planner.endpoint | OpenAI Responses | http://127.0.0.1:18996/v1/messages | 本机桥 `tools/claude_messages_bridge.py`：工作站只有 Claude Code 登录令牌，没有 API 密钥，经 `claude -p` 调 Opus（和 agent_server、RAX 同一个令牌） |
| planner.api_key_env | AGENT2ACT_LIVE_LLM_KEY | null | 桥不要密钥 |
| 深度 | 深度像素查询工具（enable_raw_depth_query） | 深度图当图片发（send_raw_depth_image） | 桥经 `claude -p` 转发，不支持 Agent2Act 的工具调用 |
| server.port | 8999 | 18999 | 8999 禁用 |
| robot.robot_type / embodiment | G2_omnipicker / 内置预设 g2_omnipicker | g2a_sim / g2a_sim_omnipicker.json（内置预设的副本，只改 robot_type） | 同一版 genie_sim 的评测端让所有 G2 都发 robot_type="g2a_sim"（name_utils.py），官方配置按 G2_omnipicker 校验，第一帧就报“request robot_type must match configured robot profile”（2026-11-24 实测） |

其余（五候选 IK、夹爪中心、三相机标定、执行参数）不动。在容器里 `/workspace/source/agent2act` 下运行（URDF 等相对路径以它为准）。
和官方直接调 API 的差别（写进测试报告）：模型经 Claude Code 看图（Read 工具读图片文件），系统提示整段替换；深度用图片而不是逐像素查询。

`g2_opus55_low.json`：同上，规划器推理强度 low（2026-11-24 夜间批跑为省 Claude Code 额度用）。

`g2_opus55_v2.json`（2026-11-25 起的缺省）：在 low 版基础上改三项，原因是第一轮 15 回合全部失败的复盘（docs/kosmo_tasks/a2a_g2_eval_log.md）：

| 项 | low 版 | v2 | 原因 |
|---|---|---|---|
| execution.execute_steps | 10 | 45 | 每次决策只执行规划动作的前 10 步（0.33 s）、其余丢弃；Opus 每次决策约 21 s，仿真 1 分钟要墙钟约 1 小时，回合都走不到判定卡时限。45 步 = 1.5 s |
| execution.terminal_on_planning_exhaustion | true | false | 五个候选动作全被拒（如手臂当前关节角越界）时整回合结束（装饮料 L4 第 8 s 就这样结束）；改为原地保持、下次再规划，回合长度交给判定卡 |
| planner.reasoning_effort | low | high | 恢复默认强度；low 只是为省额度 |
