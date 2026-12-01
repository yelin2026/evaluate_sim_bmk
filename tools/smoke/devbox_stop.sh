#!/usr/bin/env bash
# 停掉本机所有能力冒烟批跑（只按精确 pid 杀，命令行里带 smoke_<case>_ 的批跑 / 回合 / 推理服务及其 Isaac 进程组）
pids=$(ps -eo pid,args | grep -E "runs/smoke[0-9]*_(ref|idle|wrong)(_[AB])?_2026" | grep -v grep | awk '{print $1}')
pg=$(ps -eo pgid,args | grep -E "geniesim benchmark run (g2op_cs_|g2crsbwuji)" | grep -v grep | awk '{print $1}' | sort -u)
echo "pids: $(echo $pids | wc -w)  sim groups: $(echo $pg | wc -w)"
[ -n "$pids" ] && kill $pids 2>/dev/null
for g in $pg; do kill -- -$g 2>/dev/null; done
sleep 5
for g in $pg; do kill -9 -- -$g 2>/dev/null; done
ps -eo args | grep -E "g2op_cs_|smoke_(ref|idle|wrong)" | grep -v grep | wc -l
