#!/usr/bin/env bash
# 工作站上跑：每 45 分钟用本机 gcloud ADC 换一个 1 小时有效的 Vertex 访问令牌，推到若干台仿真机（站点配置 GEMINI_AUTH=token-file）。
# 长期凭证 refresh_token 不离开工作站；令牌只经管道传，不落盘（工作站侧）、不打印。仿真机上写 <令牌文件>（权限 600）
# 和 <令牌文件>.project（Vertex 项目），tools/vertex_gemini_proxy.py --token-file 每次请求重读。
#   setsid nohup bash tools/vertex_token_push.sh mm-dev4:/home/dev/.config/vertex/token [别的 ssh别名:路径 …] \
#     > ~/.cache/vertex_token_push.log 2>&1 < /dev/null &
# 为什么要它：账号开了“定期重新登录”策略时，仿真机自己的 ADC 过一段时间就失效（invalid_rapt，11-29 mm-dev4），
# 只有工作站上那份定期有人登录。P110 用的是带 command= 限制的专用密钥版本 tools/p110/push_vertex_token_ws.sh。
set -uo pipefail
[ $# -ge 1 ] || { sed -n '2,9p' "$0"; exit 2; }
MINT='import json,urllib.request,urllib.parse,os
d=json.load(open(os.path.expanduser("~/.config/gcloud/application_default_credentials.json")))
r=json.loads(urllib.request.urlopen("https://oauth2.googleapis.com/token",data=urllib.parse.urlencode({"client_id":d["client_id"],"client_secret":d["client_secret"],"refresh_token":d["refresh_token"],"grant_type":"refresh_token"}).encode(),timeout=60).read())
print(r["access_token"]); print(d.get("quota_project_id",""))'
while true; do
  fail=0
  # 先换令牌（只在内存里），换不到就整轮不推：12-14 换令牌 400 时 python 不输出，远端 read 读到空串照样写文件、
  # 照样回 ok —— 好令牌被空文件盖掉，日志还记“已推送”
  if ! minted=$(python3 -c "$MINT" 2>&1) || [ "$(printf '%s\n' "$minted" | head -1 | wc -c)" -lt 20 ]; then
    echo "[token] $(date '+%F %T') 换令牌失败，本轮不推（${minted:0:160}）"
    sleep 60; continue
  fi
  for t in "$@"; do
    host=${t%%:*}; path=${t#*:}
    # 远端：第一行令牌写 <path>，第二行项目写 <path>.project；先写临时文件再改名，代理读不到半截；令牌为空不写
    if out=$(printf '%s\n' "$minted" | ssh -T -o BatchMode=yes -o ConnectTimeout=20 "$host" \
        "umask 077; mkdir -p \"\$(dirname '$path')\"; { read -r tok && [ -n \"\$tok\" ] || { echo empty; exit 1; }; read -r prj; printf %s \"\$tok\" > '$path.new' && mv '$path.new' '$path'; printf '%s\n' \"\$prj\" > '$path.project'; echo ok; }" 2>&1) && [ "$out" = ok ]; then
      echo "[token] $(date '+%F %T') → $host 已推送"
    else
      echo "[token] $(date '+%F %T') → $host 推送失败（${out:0:120}）"; fail=1
    fi
  done
  [ $fail = 0 ] && sleep 2700 || sleep 60
done
