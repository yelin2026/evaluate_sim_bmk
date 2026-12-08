"""7.8 诊断结论：大模型输出的校验（数字必须来自事实、字数、条数）和页面渲染。"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools/kosmo/a2a_report"))
import diag_llm  # noqa: E402
import diag_report  # noqa: E402

FACTS = '{"成功": 27, "有效回合": 139, "抓空率": "22%", "合爪": 139, "抓空": 30}'


def _out(ev="139 次合爪抓空 30 次（22%）"):
    f = {"title": "抓取对不准", "evidence": ev, "cause": "接近位姿偏差", "next": "合爪前先对齐"}
    return {"headline": "成功 27/139，抓取是主因", "findings": [f, f, f], "priorities": ["先修抓取"]}


def test_check_accepts_numbers_from_facts():
    assert diag_llm.check(_out(), FACTS) == []


def test_check_rejects_invented_numbers_and_bad_shape():
    errs = diag_llm.check(_out("抓空率 35%"), FACTS)
    assert any("35" in e for e in errs)
    assert diag_llm.check({"headline": "x", "findings": []}, FACTS)
    assert diag_llm.check("not json", FACTS)


def test_render_conclusion_and_fallback():
    html = diag_report.conclusion_html({"ok": True, "model": "Gemini 4 Argon", "written_at": "2026-12-08", "result": _out()})
    assert "7.8 诊断结论" in html and "下次改" in html and "先修抓取" in html
    na = diag_report.conclusion_html({"ok": False, "why": "调用失败 HTTP 429"})
    assert "没写成" in na and "429" in na
    assert "没写成" in diag_report.conclusion_html(None)
