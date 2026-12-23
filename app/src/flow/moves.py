"""How a plan's steps are sent to the arm: one at a time, or joined into continuous runs (docs/current/42 §4).

`steps` (the way since 2026-11-16): every step is its own console move; the arm stops after each, the flow reads
back, corrects towards the command (stages._settle) and checks it before the next.

`continuous`: the steps between the points where something has to be judged go to the console as one trajectory
(/api/trajectory): the console checks the whole chain first, then sends it segment after segment without the
settle wait, stopping only at the run's stops. The path is the same joint-space line through the same commands;
what goes is the stop, the readback round trip and the correction at every intermediate pose. A run

  * holds moves and gripper openings (open / wide / any J6 opening: a release is a J6 target, not jogs);
  * never holds a `grip`: the console judges the grip (holding / empty) and the check step needs it, so a grip is
    sent alone, as in `steps`;
  * ends with a place's `lower` when the readback correction is on (planning/correct.py works at the set-down);
  * stops (settles, normal tolerance) at every gripper step -- the fingers open fully before the arm goes on --
    and at its last step; the flow then settles and checks the last step as in `steps`.

Scans keep their stops: a picture needs the arm still (pipeline/observe.py, adapters/capture.py).
"""
from __future__ import annotations

from typing import Sequence

MODES = ("steps", "continuous", "oneshot")
PASS_TOLERANCE_DEG = 8.0         # the flow's check of a passed-through step (the console's motion.pass_tolerance_deg)


def joinable(step: dict) -> bool:
    return step["kind"] == "move" or (step["kind"] == "gripper" and step.get("action") != "grip")


def joinable_oneshot(step: dict) -> bool:
    """`oneshot` (2026-12-18): only moves join. Every gripper step (open / any J6 opening / grip) is its own
    action: in a joint trajectory J6 is segmented like a joint, and the pads should get their own command."""
    return step["kind"] == "move"


SLOW_STEPS = ("descend slow", "lower slow")


def is_slow(step: dict) -> bool:
    """A short last stretch the flow sends at the slow speed (GR5): the grasp's descent, and the bin entry."""
    return step.get("name") in SLOW_STEPS


def _lower(step: dict) -> bool:
    return str(step.get("name", "")).startswith("lower")


def ends_run(steps: Sequence[dict], i: int, correct: bool) -> bool:
    """The run ends at the step that reaches the set-down pose -- the last `lower*` before the release -- so the
    readback correction (planning/correct.py) runs there and not 2 cm above it."""
    s = steps[i]
    if not (correct and s["plan"] == "place" and _lower(s)):
        return False
    nxt = steps[i + 1] if i + 1 < len(steps) else None
    return not (nxt is not None and nxt.get("kind") == "move" and _lower(nxt))


def runs(steps: Sequence[dict], chosen: Sequence[int], mode: str = "steps", correct: bool = True) -> list[list[int]]:
    """The chosen step indices grouped into what is sent together; in `steps` mode one step per group."""
    if mode not in MODES:
        raise ValueError(f"motion mode {mode!r}: one of {', '.join(MODES)}")
    if mode == "steps":
        return [[i] for i in chosen]
    join = joinable_oneshot if mode == "oneshot" else joinable
    out, cur = [], []
    for i in chosen:
        s = steps[i]
        if not join(s):
            if cur:
                out.append(cur)
                cur = []
            out.append([i])
            continue
        cur.append(i)
        if ends_run(steps, i, correct):
            out.append(cur)
            cur = []
    if cur:
        out.append(cur)
    return out


def waypoint(step: dict) -> list:
    """The trajectory waypoint of a step: a move keeps J6 at its last command (null), a gripper step moves J6 only."""
    c = [float(v) for v in step["command"]]
    if step["kind"] == "move":
        return [round(v) for v in c[:5]] + [None]
    return [None] * 5 + [round(c[5])]


def stops(steps: Sequence[dict], run: Sequence[int]) -> list[int]:
    """Positions within the run (0-based) where the arm stops: every gripper step, and the last."""
    out = [n for n, i in enumerate(run) if steps[i]["kind"] == "gripper"]
    return sorted(set(out) | {len(run) - 1})


def is_air(step: dict, prefixes=()) -> bool:
    name = step.get("name", "")
    if step.get("kind") != "move" or name.startswith(('descend', 'lower', 'back off vertical')):
        return False
    return any(name == p or name.startswith(p + " ") for p in prefixes)


def policy(step: dict, prefixes=(), slow: bool = False) -> str:
    """'slow' (the last stretch of a descent / bin entry), 'air' (transit legs) or 'precise' (the rest)."""
    if slow and is_slow(step):
        return "slow"
    return "air" if is_air(step, prefixes) else "precise"


def waypoint_speeds(steps: Sequence[dict], group: Sequence[int], air: float, precise: float,
                    slow: float | None, prefixes=(), slow_enabled: bool = False) -> list[float]:
    """One speed per waypoint for a `oneshot` trajectory: the console accepts `speeds` next to `waypoints`, so a
    slow descent rides inside the same trajectory as the fast transit legs instead of being its own run."""
    return [slow if policy(steps[i], prefixes, slow_enabled) == "slow"
            else air if policy(steps[i], prefixes, slow_enabled) == "air" else precise for i in group]


def oneshot_order(steps: Sequence[dict], chosen: Sequence[int]) -> list[int]:
    """For an `oneshot` run the pick's gripper opening happens before the arm moves: `open` only changes J6 and at
    the start pose nothing is near the fingers. The approach then goes as one trajectory (to hover -> descend
    approach -> descend slow) instead of stopping at hover to open. The rest keeps its order."""
    order = list(chosen)
    for pos, i in enumerate(order):
        s = steps[i]
        if s.get("kind") != "gripper" or s.get("plan") != "pick" or s.get("name") != "open":
            continue
        j = pos
        while j > 0 and steps[order[j - 1]].get("plan") == "pick" and steps[order[j - 1]].get("kind") == "move":
            j -= 1
        if j < pos:
            order.insert(j, order.pop(pos))
        break
    return order


def policy_runs(steps, chosen, mode, correct, prefixes, slow=False):
    """SP3: join consecutive air legs, split continuous runs at precision-policy boundaries."""
    out = []
    for group in runs(steps, chosen, mode, correct):
        for i in group:
            air = is_air(steps[i], prefixes)
            policy = lambda s: 'slow' if slow and is_slow(s) else ('air' if is_air(s, prefixes) else 'precise')
            previous = policy(steps[out[-1][-1]]) if out else None
            current = policy(steps[i])
            if out and i == out[-1][-1] + 1 and (air or current == 'slow') and current == previous:
                out[-1].append(i)
            elif out and i != group[0] and current == previous:
                out[-1].append(i)
            else:
                out.append([i])
    return out
