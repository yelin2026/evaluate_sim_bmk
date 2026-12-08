"""子任务隔离模式用：换掉 genie_sim 下发给 Agent2Act 的任务指令，再照常运行后面的启动脚本（一般是 tools/tracks/a2a_usage_serve.py）。

  A2A_INSTRUCTION_OVERRIDE=<指令> python3.12 tools/kosmo/a2a_instr_serve.py <启动脚本> <它的参数>...

隔离回合从中途存档开跑、只考一个检查点（tools/kosmo/diag_followup.py），指令换成该检查点的子目标说法。补丁装在
corobot.decode_request 上，先于后面脚本自己的补丁（A 轨技能服务、真值提示）装，它们再包一层时照样生效。
不改 genie_sim / Agent2Act 源码（同 a2a_oracle_serve.py 的做法）。"""
import os
import runpy
import sys

if __name__ == "__main__":
    sys.path.insert(0, "src")
    text = os.environ.get("A2A_INSTRUCTION_OVERRIDE", "").strip()
    if text:
        from agent2act.adapters.simulators import corobot
        orig = corobot.decode_request

        def decode_request(request, spec):
            obs = orig(request, spec)
            try:
                obs.instruction = text
            except Exception:          # 不可变数据类
                import dataclasses
                obs = dataclasses.replace(obs, instruction=text)
            return obs

        corobot.decode_request = decode_request
    target = sys.argv[1]
    sys.argv = [target] + sys.argv[2:]
    runpy.run_path(target, run_name="__main__")
