"""flow.actions.wait_voice: a flow step waits for a recognised voice sentence via /api/interact recent."""
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import actions as A  # noqa: E402
from flow import steps as S  # noqa: E402
from flow.session import FlowSession  # noqa: E402


class WaitVoiceTest(unittest.TestCase):
    def ctx(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        return S.Context(sess=FlowSession(Path(d.name)), really=True)

    def test_a_new_sentence_with_one_of_the_words_matches(self):
        seq = [dict(recent=[]),
               dict(recent=[dict(id=1, source="voice", input="开始分拣", status="accepted", reason="已启动")])]
        calls = {"n": 0}

        def fake(ctx):
            r = seq[min(calls["n"], len(seq) - 1)]
            calls["n"] += 1
            return r

        with patch.object(A, "_interact", fake):
            out = A.wait_voice(self.ctx(), words="开始/开始分拣", timeout_s=2)
        self.assertEqual(out.result, "matched")
        self.assertIn("开始分拣", out.summary)

    def test_a_sentence_before_the_wait_does_not_match(self):
        recent = dict(recent=[dict(id=1, source="voice", input="开始", status="accepted")])
        with patch.object(A, "_interact", lambda ctx: recent):
            out = A.wait_voice(self.ctx(), words="开始", timeout_s=0.2)
        self.assertEqual(out.result, "timeout")

    def test_a_dry_run_matches_without_waiting(self):
        out = A.wait_voice(S.Context(sess=FlowSession(Path(tempfile.mkdtemp()))), words="开始", timeout_s=0.1)
        self.assertEqual(out.result, "matched")


if __name__ == "__main__":
    unittest.main()
