#!/usr/bin/env bash
# 从一轮评测数据生成两份报告：五层测评报告 + 仿真链路测试报告。
#   bash tools/kosmo/a2a_report/make_reports.sh <数据目录> [输出目录]
# 数据目录要先有：summary.json、episodes.jsonl（a2a_report_data.py 生成）、capability.svg、clips/（全长视频 tools/eval_video.py，片段和 clips_plan.json 由 pick_clips.py 生成）。
# 文字全部按规则自动生成（report_auto.py）；不随每轮变的固定说明在 meta_static.py。只用标准库，python ≥ 3.8 即可（PY=<解释器> 指定，缺省 python3）。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
D="${1:?数据目录}"; OUT="${2:-$D/report}"
PY=${PY:-python3}
# meta_static.py 按 BMK_REPORT_DATA 换成按数据算的说明（meta_dynamic.py）；直接调本脚本时没设，补上（12-08：漏了会退回 kosmo 茶水间的固定说明）
export BMK_REPORT_DATA="${BMK_REPORT_DATA:-$D}"
"$PY" "$HERE/build_meta.py" "$D" >/dev/null
# Diagnosis 7.9 诊断结论：大模型按本页数据写（数据没变就沿用上次的；失败不拦报告，页面写明原因）
"$PY" "$HERE/diag_llm.py" "$D" || echo "[make_reports] 诊断结论没写成（diag_llm.py），报告照出"
# 逐个 BMK 卡片的素材（代表回合 + 参考解录像放到 clips/card_*.mp4 / ref_*.mp4（原画，不压缩），clips/cards.json）；已转过的不重转
"$PY" "$HERE/bmk_cards.py" "$D" --ffmpeg "${FFMPEG:-ffmpeg}" || echo "[make_reports] 逐个 BMK 卡片素材没出成（bmk_cards.py），卡片页会写原因"
# 录像闪烁检查：有物体反复闪就在这里列出时间和位置，结果写 clips/flicker.json（要 numpy、scipy；缺了只提示，不拦报告）
"$PY" "$HERE/../../flicker_check.py" "$D"/clips/card_*.mp4 "$D"/clips/ref_*.mp4 --ffmpeg "${FFMPEG:-ffmpeg}" --json "$D/clips/flicker.json" || echo "[make_reports] 录像闪烁检查没通过或没跑成，见上面的 FLICKER 行"
"$PY" "$HERE/gen_report.py" "$D" "$OUT/five_layer/index.html"
# 创建这批 BMK 时的报告（build_meta.py 找到的）：链接到 five_layer/bmk_report/，版本表“评测集”指向它（视频 100+ MB，不拷）
CR=$("$PY" -c 'import json,sys; print(json.load(open(sys.argv[1])).get("bmk_create_report_dir") or "")' "$D/meta.json")
if [ -n "$CR" ] && [ -d "$CR" ]; then ln -sfn "$CR" "$OUT/five_layer/bmk_report"; fi
"$PY" "$HERE/gen_pipeline_report.py" "$D" "$OUT/pipeline/index.html"
mkdir -p "$OUT/five_layer/clips"   # 只拷报告里引用的片段（pick_clips.py 出的 _fail / _success；旧数据是 _last11s），不拷全长视频
rm -f "$OUT/five_layer/clips/"*.mp4   # 清掉上次留下的片段（选片变了不残留）
cp -f "$D"/clips/*_fail.mp4 "$D"/clips/*_success.mp4 "$D"/clips/*_last11s.mp4 "$OUT/five_layer/clips/" 2>/dev/null || true
cp -fl "$D"/clips/card_*.mp4 "$D"/clips/ref_*.mp4 "$OUT/five_layer/clips/" 2>/dev/null || cp -f "$D"/clips/card_*.mp4 "$D"/clips/ref_*.mp4 "$OUT/five_layer/clips/" 2>/dev/null || true   # 原画录像大：同盘先硬链
# 单文件版（视频内嵌）：发给打不开 claude.ai 链接的人
"$PY" "$HERE/standalone.py" "$OUT/five_layer/index.html" "$OUT/five_layer_standalone.html"
"$PY" "$HERE/standalone.py" "$OUT/pipeline/index.html" "$OUT/pipeline_standalone.html"
echo "五层测评报告：$OUT/five_layer/index.html（视频在 clips/）"
echo "仿真链路测试报告：$OUT/pipeline/index.html"
