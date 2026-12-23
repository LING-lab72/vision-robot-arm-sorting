"""LED / buzzer feedback of the flow (2026-12-23): scan yellow, grasp held green + one beep, failed red."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from flow import steps as ST  # noqa: E402


class Backend:
    def __init__(self):
        self.calls = []

    def signal(self, path, body):
        self.calls.append((path, body))


def ctx(backend):
    return SimpleNamespace(make_backend=lambda: backend, really=True)


class FeedbackTest(unittest.TestCase):
    def test_green_and_one_beep_for_a_held_grasp(self):
        b = Backend()
        ST._feedback(ctx(b), colour="green", beep_ms=120)
        self.assertEqual(b.calls, [("/api/led", {"colour": "green"}), ("/api/beep", {"ms": 120})])

    def test_yellow_for_a_scan_and_red_for_a_failure(self):
        b = Backend()
        ST._feedback(ctx(b), colour="yellow")
        ST._feedback(ctx(b), colour="red")
        self.assertEqual(b.calls, [("/api/led", {"colour": "yellow"}), ("/api/led", {"colour": "red"})])

    def test_nothing_sent_in_a_dry_run_and_a_missing_board_does_not_raise(self):
        ST._feedback(SimpleNamespace(make_backend=lambda: None, really=False), colour="green", beep_ms=120)

        class Boom:
            def signal(self, path, body):
                raise OSError("no board")

        ST._feedback(ctx(Boom()), colour="green", beep_ms=120)      # swallowed, the step still succeeds


if __name__ == "__main__":
    unittest.main()
