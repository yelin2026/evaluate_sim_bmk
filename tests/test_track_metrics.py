"""模型榜单指标（步数、输入 / 输出 token、用时）的离线测试：用量归一化（Gemini / Anthropic / OpenAI 三种格式）和
track_summary 的榜单汇总（假回合目录）。"""
import json
import os
import sys

import pytest

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools", "tracks"))
import llm_usage  # noqa: E402
import track_summary as TS  # noqa: E402


def test_normalize_gemini_counts_thinking_as_output():
    r = {"usageMetadata": {"promptTokenCount": 30000, "candidatesTokenCount": 400, "thoughtsTokenCount": 1600,
                           "totalTokenCount": 32000}}
    assert llm_usage.normalize(r) == {"input_tokens": 30000, "output_tokens": 2000, "thinking_tokens": 1600}


def test_normalize_anthropic_adds_cache_to_input():
    r = {"usage": {"input_tokens": 1200, "output_tokens": 900, "cache_read_input_tokens": 20000,
                   "cache_creation_input_tokens": 3000}}
    n = llm_usage.normalize(r)
    assert n["input_tokens"] == 24200 and n["output_tokens"] == 900 and n["cached_tokens"] == 20000


def test_normalize_openai_and_missing():
    r = {"usage": {"prompt_tokens": 500, "completion_tokens": 120, "completion_tokens_details": {"reasoning_tokens": 80}}}
    assert llm_usage.normalize(r) == {"input_tokens": 500, "output_tokens": 120, "thinking_tokens": 80}
    assert llm_usage.normalize({"choices": []}) == {}
    assert llm_usage.normalize(None) == {}


def _episode(run, task, success, progress, usage, wall_s, decisions, track="A -"):
    d = run / task
    (d / "hook" / "x").mkdir(parents=True)
    (d / "hook" / "x" / "result.json").write_text(json.dumps({"result": {
        "success": success, "end_reason": "success" if success else "timeout", "progress": progress,
        "checkpoints": [{"id": "a", "achieved_t": 1.0 if progress > 0 else None}]}}))
    (d / "start_epoch").write_text("1000")
    (d / "end_epoch").write_text(str(1000 + wall_s))
    (d / "track").write_text(track)
    (d / "llm_usage.jsonl").write_text("".join(json.dumps(u) + "\n" for u in usage))
    (d / "agent2act.jsonl").write_text("".join(json.dumps({"status": st}) + "\n" for _ in range(decisions)
                                               for st in ("planned", "issued")))                # 每次决策两条
    return str(d) + "/"


def test_leaderboard_has_steps_tokens_duration(tmp_path):
    run = tmp_path / "run1"
    g = lambda i, o: {"model": "gemini-4-argon", "outcome": "ok", "input_tokens": i, "output_tokens": o, "duration_s": 30}
    eps = [TS.episode(_episode(run, "open_microwave_l0", True, 1.0, [g(30000, 2000)] * 4, 600, 4)),
           TS.episode(_episode(run, "open_microwave_l1", False, 0.5,
                               [g(30000, 2000)] * 6 + [{"model": "gemini-4-argon", "outcome": "failed", "duration_s": 280}],
                               1200, 6))]
    board = TS.leaderboard(eps)
    assert len(board) == 1
    r = board[0]
    assert r["model"] == "gemini-4-argon" and r["rank"] == 1
    assert r["rate"] == 0.5 and r["score"] == 75.0
    assert r["steps_mean"] == 5.0                                      # (4 + 6) / 2
    assert r["input_tokens_mean"] == 150000.0 and r["output_tokens_mean"] == 10000.0
    assert r["llm_calls_failed_mean"] == 0.5
    assert r["duration_min_mean"] == 15.0                              # (10 + 20) / 2
    assert r["tokens_per_success"] == 320000 and r["duration_min_per_success"] == 30.0
    md = TS.leaderboard_md(board)
    assert "150.0K / 10.0K" in md and "15m 00s" in md


def test_leaderboard_ranks_by_rate_then_score(tmp_path):
    eps = []
    for model, succ, prog in (("m1", False, 0.9), ("m2", True, 1.0), ("m3", False, 0.2)):
        run = tmp_path / model
        u = [{"model": model, "outcome": "ok", "input_tokens": 10, "output_tokens": 1, "duration_s": 1}]
        eps.append(TS.episode(_episode(run, "move_orange_l0", succ, prog, u, 60, 1)))
    board = TS.leaderboard(eps)
    assert [(r["model"], r["rank"]) for r in board] == [("m2", 1), ("m1", 2), ("m3", 3)]


def test_proxy_log_backfills_tokens_by_timing(tmp_path):
    import datetime as dt
    run = tmp_path / "run_old"
    d = _episode(run, "open_microwave_l2", True, 1.0, [], 300, 2)
    os.remove(os.path.join(d, "llm_usage.jsonl"))
    start = int(dt.datetime(2026, 12, 2, 11, 5, 0, tzinfo=dt.timezone.utc).timestamp())
    open(os.path.join(d, "start_epoch"), "w").write(str(start))
    open(os.path.join(d, "end_epoch"), "w").write(str(start + 300))
    open(os.path.join(d, "server.log"), "w").write(
        "11:06:36 INFO a llm_http_started sequence=1\n"
        "11:07:41 INFO a llm_http_finished sequence=1 outcome=ok duration_s=64.92 http_status=200\n"
        "11:08:00 INFO b llm_http_finished sequence=2 outcome=ok duration_s=10.00 http_status=200\n")
    t1 = start + 2 * 60 + 41
    proxy = tmp_path / "calls.jsonl"
    proxy.write_text("".join(json.dumps(r) + "\n" for r in [
        {"model": "gemini-4-argon", "wall": t1 + 0.6, "secs": 64.5, "in_tokens": 22000, "out_tokens": 800, "thought_tokens": 200},
        {"model": "gemini-4-argon", "wall": t1 + 0.4, "secs": 20.0, "in_tokens": 999, "out_tokens": 9},   # 别的回合（用时对不上）
        {"model": "gemini-4-argon", "wall": start + 180.3, "secs": 10.2, "in_tokens": 21000, "out_tokens": 500}]))
    eps = [TS.episode(d)]
    TS.fill_from_proxy(eps, [str(proxy)])
    e = eps[0]
    assert e["token_source"] == "proxy_match" and e["token_matched"] == "2/2"
    assert e["input_tokens"] == 43000 and e["output_tokens"] == 1500 and e["thinking_tokens"] == 200
    assert e["model"] == "gemini-4-argon"                               # 代理记录里没有推理强度



def test_model_label_includes_reasoning_effort(tmp_path):
    u = [{"model": "gemini-4-argon", "effort": "low", "outcome": "ok", "input_tokens": 1, "output_tokens": 1, "duration_s": 1}]
    e = TS.episode(_episode(tmp_path / "r", "open_microwave_l0", False, 0.0, u, 60, 1))
    assert e["model"] == "gemini-4-argon (low)"
