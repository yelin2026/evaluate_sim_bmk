#!/usr/bin/env bash
# Mac 上跑：每 45 分钟让工作站用 gcloud ADC 换一个 1 小时有效的 Vertex access_token，推到 P110 的
# /root/.config/vertex/token（600 权限），P110 上的 tools/vertex_gemini_proxy.py --token-file 读它。
# refresh_token 不离开工作站；令牌只经管道传，不落 Mac 磁盘、不打印。Ctrl-C 停。
set -uo pipefail
WS=${WS_HOST:-gpu}; P=${P110_HOST:-P110}
MINT='import json,urllib.request,urllib.parse,os
d=json.load(open(os.path.expanduser("~/.config/gcloud/application_default_credentials.json")))
r=json.loads(urllib.request.urlopen("https://oauth2.googleapis.com/token",data=urllib.parse.urlencode({"client_id":d["client_id"],"client_secret":d["client_secret"],"refresh_token":d["refresh_token"],"grant_type":"refresh_token"}).encode(),timeout=60).read())
print(r["access_token"]); print(d.get("quota_project_id",""))'
while true; do
  if ssh -o ConnectTimeout=20 "$WS" "python3 -c '$MINT'" | ssh -o ConnectTimeout=20 "$P" \
     'umask 077; mkdir -p /root/.config/vertex; read -r t; read -r pr; [ -n "$t" ] && printf %s "$t" > /root/.config/vertex/token.tmp && mv /root/.config/vertex/token.tmp /root/.config/vertex/token && printf %s "$pr" > /root/.config/vertex/token.project'; then
    echo "[token] $(date +%T) 已推送"; sleep 2700
  else
    echo "[token] $(date +%T) 推送失败，1 分钟后重试"; sleep 60
  fi
done
