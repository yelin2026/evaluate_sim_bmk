#!/usr/bin/env bash
# genie_sim 改动包：我们对 genie_sim（智元开源仓库）的本地改动——kosmo 任务配置（eval_tasks / llm_task）、Agent2Act 补丁等——
# 不在任何 git 仓库里，换机时要整包带过去。只收 source/ 下相对 genie_sim 基线提交改过或新增的文件，
# 不收 create_bmk 生成的 bmkgen_* 任务和缓存。
#
#   bash tools/genie_sim_overlay.sh pack  <genie_sim 目录> <输出 .tar.gz>     打包（在工作站上：/home/yelin/codes/genie_sim）
#   bash tools/genie_sim_overlay.sh apply <包.tar.gz> <genie_sim 目录>        装到目标机：核对基线提交，解包，按清单校验
#   bash tools/genie_sim_overlay.sh check <包.tar.gz 或 清单> <genie_sim 目录> 只校验（tools/bmk.sh doctor 用装包时留下的清单）
#   bash tools/genie_sim_overlay.sh pack-assets <kosmo_appliances 目录> <输出 .tar.gz>
#        kosmo 资产包（tasks / genie_g2 / physics，约 5 MB）：P110 靠启动脚本每次从工作站同步，新机器要整包带过去；
#        apply / check 同上，目标目录是 <资产目录>/background/kosmo_appliances（这种包没有基线提交，不核对）
# 包里的 BMK_OVERLAY_MANIFEST.txt：第一行 “base <genie_sim 提交>”，其余每行 “<md5>  <路径>”。装好后清单拷到
# <genie_sim 目录>/.bmk_overlay_manifest，doctor 据此判断改动包在不在、有没有被改动过。
set -euo pipefail
cmd=${1:?pack|apply|check}

case "$cmd" in
  pack)
    G=${2:?genie_sim 目录}; OUT=${3:?输出 .tar.gz}
    OUT=$(cd "$(dirname "$OUT")" && pwd)/$(basename "$OUT")
    cd "$G"
    base=$(git rev-parse HEAD)
    tmp=$(mktemp -d)
    git ls-files -m -o --exclude-standard -- source | grep -v '__pycache__\|/bmkgen_\|\.pyc$' > "$tmp/files"
    # 改过的上游文件所在项目的许可文件一起带上（Agent2Act 是 MPL-2.0：分发改过的文件要附源码并保留许可声明）
    for d in $(git ls-files -m -- source | grep -v '__pycache__\|/bmkgen_' | cut -d/ -f1-2 | sort -u); do
      find "$d" -maxdepth 2 -type f \( -name 'LICENSE*' -o -path "$d/LICENSES/*" \) 2>/dev/null || true
    done >> "$tmp/files"
    [ -f LICENSE ] && echo LICENSE >> "$tmp/files"
    { echo "base $base"; xargs -a "$tmp/files" -d '\n' md5sum; } > "$tmp/BMK_OVERLAY_MANIFEST.txt"
    tar -czf "$OUT" -T "$tmp/files" -C "$tmp" BMK_OVERLAY_MANIFEST.txt
    echo "改动包 $OUT：$(wc -l < "$tmp/files") 个文件，基线 genie_sim ${base:0:7}，$(du -h "$OUT" | cut -f1)"
    rm -rf "$tmp"
    ;;
  pack-assets)
    K=${2:?kosmo_appliances 目录}; OUT=${3:?输出 .tar.gz}
    OUT=$(cd "$(dirname "$OUT")" && pwd)/$(basename "$OUT")
    cd "$K"
    tmp=$(mktemp -d)
    find tasks genie_g2 physics -type f ! -name '*.pyc' ! -path '*__pycache__*' | sort > "$tmp/files"
    { echo "base none"; xargs -a "$tmp/files" -d '\n' md5sum; } > "$tmp/BMK_OVERLAY_MANIFEST.txt"
    tar -czf "$OUT" -T "$tmp/files" -C "$tmp" BMK_OVERLAY_MANIFEST.txt
    echo "kosmo 资产包 $OUT：$(wc -l < "$tmp/files") 个文件，$(du -h "$OUT" | cut -f1)"
    rm -rf "$tmp"
    ;;
  apply)
    PKG=${2:?包}; G=${3:?genie_sim 目录}
    man=$(tar -xzOf "$PKG" BMK_OVERLAY_MANIFEST.txt)
    want=$(echo "$man" | awk 'NR==1{print $2}')
    have=$(cd "$G" && git rev-parse HEAD 2>/dev/null || echo 无)
    if [ "$want" != none ] && [ "$want" != "$have" ]; then
      echo "genie_sim 基线不一致：包要 ${want:0:7}，$G 是 ${have:0:7}。先 git -C $G checkout $want（或用同一基线重新打包）"; exit 2
    fi
    tar -xzf "$PKG" -C "$G" --exclude=BMK_OVERLAY_MANIFEST.txt
    echo "$man" > "$G/.bmk_overlay_manifest"
    bash "$0" check "$G/.bmk_overlay_manifest" "$G"
    ;;
  check)
    SRC=${2:?包或清单}; G=${3:?genie_sim 目录}
    if [[ "$SRC" == *.tar.gz ]]; then man=$(tar -xzOf "$SRC" BMK_OVERLAY_MANIFEST.txt); else man=$(cat "$SRC"); fi
    n=$(echo "$man" | tail -n +2 | wc -l)
    bad=$(cd "$G" && echo "$man" | tail -n +2 | md5sum -c --quiet 2>/dev/null | grep -c . || true)
    if [ "$bad" = 0 ]; then echo "$(basename "$G") 改动包一致：$n 个文件（基线 $(echo "$man" | awk 'NR==1{print substr($2,1,7)}')）"
    else echo "$(basename "$G") 改动包不一致：$n 个文件里 $bad 个不同（cd $G && tail -n +2 <清单> | md5sum -c --quiet 看是哪些）"; exit 1; fi
    ;;
  *) sed -n '2,12p' "$0"; exit 2 ;;
esac
