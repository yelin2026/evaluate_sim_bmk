#!/usr/bin/env bash
# 工作站上跑（不依赖 Mac）：每 45 分钟用 gcloud ADC 换一个 1 小时有效的 Vertex access_token，经专用密钥推到 P110。
# 专用密钥 ~/.ssh/vertex_push_p110 在 P110 的 authorized_keys 里被 command= 限死为 /root/.config/vertex/recv_token.sh：
# 只能写令牌文件，不能登录、不能执行别的命令。refresh_token 不离开工作站；令牌只经管道传，不落盘（工作站侧）、不打印。
#   setsid nohup bash tools/p110/push_vertex_token_ws.sh > ~/.cache/vertex_push.log 2>&1 < /dev/null &
set -uo pipefail
P=${P110_ADDR:-root@47.85.126.110}
SSHO=(-T -i "$HOME/.ssh/vertex_push_p110" -o IdentitiesOnly=yes -o BatchMode=yes -o StrictHostKeyChecking=yes
      -o UserKnownHostsFile="$HOME/.ssh/known_hosts_p110_push" -o ConnectTimeout=20)
MINT='import json,urllib.request,urllib.parse,os
d=json.load(open(os.path.expanduser("~/.config/gcloud/application_default_credentials.json")))
r=json.loads(urllib.request.urlopen("https://oauth2.googleapis.com/token",data=urllib.parse.urlencode({"client_id":d["client_id"],"client_secret":d["client_secret"],"refresh_token":d["refresh_token"],"grant_type":"refresh_token"}).encode(),timeout=60).read())
print(r["access_token"]); print(d.get("quota_project_id",""))'
while true; do
  if out=$(python3 -c "$MINT" | ssh "${SSHO[@]}" "$P" 2>&1) && [ "$out" = ok ]; then
    echo "[token] $(date '+%F %T') 已推送"; sleep 2700
  else
    echo "[token] $(date '+%F %T') 推送失败（${out:0:120}），1 分钟后重试"; sleep 60
  fi
done
