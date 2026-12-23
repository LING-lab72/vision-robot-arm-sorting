"""Continuous moves (docs/current/42 §4): the console's trajectory and how flow/moves.py joins a plan's steps."""
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src" / "teleop"))
sys.path.insert(0, str(ROOT / "src"))

from core import Controller, SimArm  # noqa: E402
from flow import execute as EX, moves as MV  # noqa: E402
from flow.session import FlowSession  # noqa: E402


class LagArm(SimArm):
    """Reads back `lag` degrees short on J2 until told it settled (a servo still arriving)."""

    def __init__(self, lag=0.0):
        super().__init__()
        self.lag = lag
        self.commands = []

    def write6(self, pose, duration_ms):
        self.commands.append(list(pose))
        super().write6(pose, duration_ms)

    def read(self):
        p = list(super().read())
        p[1] -= self.lag
        return p


class TrajectoryTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)

    def controller(self, lag=0.0):
        arm = LagArm(lag)
        return Controller(self.tmp.name, arm), arm

    def run_traj(self, c, waypoints, stops=(), speeds=None):
        sleeps = []
        with patch("core.time.sleep", side_effect=lambda s: sleeps.append(s)):
            out = (c.trajectory("a", waypoints, list(stops)) if speeds is None
                   else c.trajectory("a", waypoints, list(stops), speeds))
        return out, sleeps

    def test_passes_through_without_the_settle_and_stops_where_asked(self):
        c, arm = self.controller()
        m = c.cfg["motion"]
        out, sleeps = self.run_traj(c, [[90, 115, 5, 5, None, None], [90, 125, 5, 5, None, None],
                                        [None, None, None, None, None, 60], [90, 105, 5, 5, None, 30]], stops=[2])
        t = out["trajectory"]
        self.assertEqual(t["poses"][2], [90, 125, 5, 5, 95, 60])        # null keeps the waypoint before's value
        self.assertEqual([r[:6] for r in t["reached"]], t["poses"])
        self.assertEqual(arm.commands[-1], [90, 105, 5, 5, 95, 30])
        settle = (m["segment_ms"] + m["settle_ms"]) / 1000
        passing = (m["segment_ms"] + m.get("pass_settle_ms", 0)) / 1000
        stops = sum(1 for s in sleeps if abs(s - settle) < 1e-9)
        self.assertEqual(stops, 2)                                       # the J6 waypoint and the last
        self.assertEqual(sum(1 for s in sleeps if abs(s - passing) < 1e-9), len(arm.commands) - 2)

    def test_the_whole_chain_is_checked_before_anything_moves(self):
        c, arm = self.controller()
        with self.assertRaises(Exception):
            self.run_traj(c, [[90, 115, 5, 5, None, None], [90, 115, -40, 5, None, None]])
        self.assertEqual(arm.commands, [])
        with self.assertRaises(ValueError):
            c.plan_trajectory([[90, 115, 5]])
        p = c.plan_trajectory([[90, 115, 5, 5, None, None], [80, 115, 5, 5, None, None]])
        self.assertEqual(p["stops"], [1])
        self.assertGreater(p["segments"], 1)
        self.assertEqual(arm.commands, [])

    def test_a_lag_passes_between_stops_but_not_at_one(self):
        c, _ = self.controller(lag=5.0)          # more than readback_tolerance_deg (4), less than pass (8)
        with self.assertRaises(ValueError):       # the last waypoint is a stop: held to the normal tolerance
            self.run_traj(c, [[90, 115, 5, 5, None, None], [90, 125, 5, 5, None, None]])
        c2, arm2 = self.controller(lag=5.0)
        c2.cfg["motion"]["readback_tolerance_deg"] = 6   # the stop now accepts it: the passes did before
        out, _ = self.run_traj(c2, [[90, 115, 5, 5, None, None], [90, 125, 5, 5, None, None]])
        self.assertEqual(arm2.commands[-1][:4], [90, 125, 5, 5])
        self.assertEqual(out["trajectory"]["stops"], [1])

    def test_a_speed_per_waypoint_changes_the_segment_timing(self):
        """oneshot (2026-12-18): a slow leg rides inside one trajectory with the fast legs."""
        from motion_policy import motion_for
        c, arm = self.controller()
        slow = motion_for(10, c.base_cfg["motion"])
        fast = motion_for(40, c.base_cfg["motion"])
        out, sleeps = self.run_traj(c, [[90, 115, 5, 5, None, None], [90, 125, 5, 5, None, None]],
                                    speeds=[10, 40])
        # leg 0 (to 90,115) at 10 deg/s: fine segments, passing sleeps; leg 1 at 40 deg/s: one coarse segment + settle
        passing = (slow["segment_ms"] + slow.get("pass_settle_ms", 0)) / 1000
        settle = (fast["segment_ms"] + fast["settle_ms"]) / 1000
        self.assertGreaterEqual(sum(1 for s in sleeps if abs(s - passing) < 1e-9), 2)
        self.assertEqual(sum(1 for s in sleeps if abs(s - settle) < 1e-9), 1)
        self.assertGreater(len(arm.commands), 2)
        self.assertEqual(out["trajectory"]["speeds"], [10.0, 40.0])
        self.assertEqual(out["trajectory"]["stops"], [1])
        with self.assertRaises(ValueError):
            self.run_traj(c, [[90, 115, 5, 5, None, None]], speeds=[10, 20])
        with self.assertRaises(ValueError):
            self.run_traj(c, [[90, 115, 5, 5, None, None]], speeds=[99])
        p = c.plan_trajectory([[90, 115, 5, 5, None, None], [90, 125, 5, 5, None, None]], speeds=[10, 40])
        self.assertGreater(p["seconds"], 0)


PLAN_STEPS = [("pick", "to hover", "move", None), ("pick", "open", "gripper", "open"), ("pick", "descend", "move", None),
              ("pick", "grip", "gripper", "grip"), ("pick", "lift", "move", None), ("place", "carry 1/2", "move", None),
              ("place", "carry 2/2", "move", None), ("place", "lower", "move", None), ("place", "release", "gripper", "j6"),
              ("place", "back off", "move", None), ("transit", "transit", "move", None)]


def steps():
    cmds = [[100, 60, 50, 20, 200, 122], [100, 60, 50, 20, 200, 30], [100, 50, 35, 50, 200, 30], [100, 50, 35, 50, 200, 133],
            [100, 60, 50, 20, 200, 133], [110, 70, 40, 10, 200, 133], [112, 72, 38, 8, 200, 133], [112, 80, 20, 20, 200, 133],
            [112, 80, 20, 20, 200, 100], [112, 72, 38, 8, 200, 100], [90, 105, 5, 5, 92, 100]]
    return [dict(plan=p, name=n, kind=k, action=a, command=c, check=dict(ok=True))
            for (p, n, k, a), c in zip(PLAN_STEPS, cmds)]


class RunsTest(unittest.TestCase):
    def test_steps_mode_sends_every_step_alone(self):
        s = steps()
        self.assertEqual(MV.runs(s, range(len(s)), "steps"), [[i] for i in range(len(s))])

    def test_continuous_joins_between_the_grip_and_the_lower(self):
        s = steps()
        self.assertEqual(MV.runs(s, range(len(s)), "continuous"), [[0, 1, 2], [3], [4, 5, 6, 7], [8, 9, 10]])
        self.assertEqual(MV.runs(s, range(len(s)), "continuous", correct=False), [[0, 1, 2], [3], [4, 5, 6, 7, 8, 9, 10]])
        self.assertEqual(MV.stops(s, [0, 1, 2]), [1, 2])               # the opening, and the run's end
        self.assertEqual(MV.waypoint(s[1]), [None] * 5 + [30])
        self.assertEqual(MV.waypoint(s[0]), [100, 60, 50, 20, 200, None])
        with self.assertRaises(ValueError):
            MV.runs(s, range(3), "fast")

    def test_oneshot_groups_every_move_between_the_gripper_steps(self):
        s = steps()
        self.assertEqual(MV.runs(s, range(len(s)), "oneshot"),
                         [[0], [1], [2], [3], [4, 5, 6, 7], [8], [9, 10]])
        order = MV.oneshot_order(s, list(range(len(s))))
        self.assertEqual(order[:4], [1, 0, 2, 3])                 # the pick's open goes before the approach
        self.assertEqual(MV.runs(s, order, "oneshot"),
                         [[1], [0, 2], [3], [4, 5, 6, 7], [8], [9, 10]])
        # speeds per waypoint: air (prefix) 40, slow 15 (both the descent and the bin entry), the rest precise 40
        self.assertEqual(MV.waypoint_speeds(s, [4, 5, 6, 7], air=40, precise=40, slow=15,
                                            prefixes=["lift", "carry"], slow_enabled=True), [40, 40, 40, 40])
        s2 = [dict(x, name=n) for x, n in zip(s, ["lift", "open", "descend approach", "descend slow", "grip",
                                                  "carry 1/2", "carry 2/2", "lower", "lower slow", "release", "transit"])]
        self.assertEqual(MV.waypoint_speeds(s2, [2, 3], air=40, precise=40, slow=15, prefixes=["lift", "carry"],
                                            slow_enabled=True), [40, 15])


class StickyArm(EX.DryRun):
    """J6 ignores a grip from the open value until it has been jogged (2026-09-25 session / 2026-12-18 stack)."""
    name = "sticky"

    def __init__(self):
        super().__init__([100, 60, 50, 20, 200, 122])
        self.woken = False
        self.calls = []

    def gripper(self, action, j6, preclose_j6=None, speed_deg_s=None):
        self.calls.append((action, j6))
        if action == "grip":
            if self.woken:
                self.pose[5] = float(j6) - 5.0        # the pads stop on the block: holding
                self._grip = "holding"
            else:
                self._grip = "not_closed"             # J6 stayed at the open value
            return "grip"
        if action == "wake":
            self.pose[5] = float(j6)
            self.woken = True
            return "wake"
        return super().gripper(action, j6, preclose_j6, speed_deg_s=speed_deg_s)


class GripWakeTest(unittest.TestCase):
    def test_a_grip_that_does_not_close_is_woken_by_small_j6_jogs(self):
        with tempfile.TemporaryDirectory() as d:
            sess = FlowSession(Path(d))
            plan = dict(ok=True, steps=steps(), plans=[], task=dict(start=[100, 60, 50, 20, 200], start_j6=122))
            sess.save("plan.json", plan)
            arm = StickyArm()
            r = EX.execute(sess, backend=arm, motion="steps", correct=False)
            self.assertTrue(r["ok"], r["stopped"])
            grip = next(row for row in r["rows"] if row["name"] == "grip")
            resend = grip["grip_resend"]
            self.assertEqual(resend["j6_after_resend"], 30.0)      # both grip attempts left J6 open
            self.assertTrue(resend["wake_jogs"])                   # +5 deg jogs, each one moved
            self.assertEqual(resend["j6_after_wake_grip"], 128.0)  # then the grip closed on the block
            self.assertEqual(grip["grip_result"], "holding")


class ExecuteContinuousTest(unittest.TestCase):
    def test_a_stack_plan_settles_tighter(self):
        """2026-12-18 实机叠塔: the general settle (2.5 deg) let a 2 deg J2 shortfall (8 mm) stand and the block
        was set down into the base instead of on its top. A stack plan settles to 1.0 deg with 3 tries."""
        st = dict(threshold_deg=2.5, extra_deg=3.0, tries=2)
        tight = EX.settle_for(dict(task=dict(to={"stack_on": "b3"})), st)
        self.assertEqual((tight["threshold_deg"], tight["tries"], tight["extra_deg"]), (1.0, 3, 3.0))
        self.assertEqual(EX.settle_for(dict(task=dict(to={"bin": "bin2"})), st), st)
        self.assertEqual(EX.settle_for(dict(task={}), st), st)
        self.assertIsNone(EX.settle_for(dict(task=dict(to={"stack_on": "b3"})), None))

    def test_a_dry_run_in_continuous_mode_logs_every_step(self):
        with tempfile.TemporaryDirectory() as d:
            sess = FlowSession(Path(d))
            plan = dict(ok=True, steps=steps(), plans=[], task=dict(start=[100, 60, 50, 20, 200], start_j6=122))
            sess.save("plan.json", plan)
            for motion in ("steps", "continuous", "oneshot"):
                r = EX.execute(sess, backend=EX.DryRun([100, 60, 50, 20, 200, 122]), motion=motion, correct=False)
                self.assertTrue(r["ok"], r["stopped"])
                self.assertEqual(r["motion"], motion)
                expected = [1, 0, 2, 3, 4, 5, 6, 7, 8, 9, 10] if motion == "oneshot" else list(range(11))
                self.assertEqual([row["i"] for row in r["rows"]], expected)
                self.assertEqual(r["rows"][-1]["readback"][:5], [90, 105, 5, 5, 92])
                if motion == "oneshot":
                    self.assertTrue(all(row.get("speed_deg_s") == 20.0 for row in r["rows"]))
            grip = next(row for row in r["rows"] if row["name"] == "grip")
            self.assertEqual(grip["grip_result"], "holding")
            start = json.loads((Path(d) / "execution.jsonl").read_text().splitlines()[-len(r["rows"]) - 2])
            self.assertEqual(start["runs"], [[0, 2], [4, 7], [9, 10]])       # oneshot: the open went first


if __name__ == "__main__":
    unittest.main()
