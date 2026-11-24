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
