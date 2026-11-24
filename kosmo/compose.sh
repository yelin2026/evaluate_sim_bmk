#!/usr/bin/env bash
# compose.sh <frames_dir with third/ head/> <out.mp4> <title> "<t0,t1,caption>" ...
set -euo pipefail
IN=$1; OUT=$2; TITLE=$3; shift 3
F=/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc
VF="[0:v][1:v]hstack=2,pad=iw:ih+60:0:60:black,drawtext=fontfile=$F:text=$TITLE:x=20:y=14:fontsize=30:fontcolor=white"
VF="$VF,drawtext=fontfile=$F:text=第三人称视角:x=20:y=76:fontsize=24:fontcolor=white:box=1:boxcolor=black@0.5:boxborderw=6"
VF="$VF,drawtext=fontfile=$F:text=G1 头部相机（D435 位置）:x=980:y=76:fontsize=24:fontcolor=white:box=1:boxcolor=black@0.5:boxborderw=6"
for c in "$@"; do
  IFS=, read -r a b txt <<< "$c"
  VF="$VF,drawtext=fontfile=$F:text=$txt:x=(w-text_w)/2:y=h-60:fontsize=30:fontcolor=white:box=1:boxcolor=black@0.6:boxborderw=10:enable=between(t\\,$a\\,$b)"
done
ffmpeg -loglevel error -y -framerate 30 -i "$IN/third/%05d.png" -framerate 30 -i "$IN/head/%05d.png" -filter_complex "$VF" -c:v libx264 -pix_fmt yuv420p -crf 20 -movflags +faststart "$OUT"
echo wrote $OUT
