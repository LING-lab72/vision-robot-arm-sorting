"""Where the heavy computing runs (docs/current/53): here, or on the host's compute service.

The flow calls `plan()` and `build_map()` instead of `solve.plan` / `solve.collision_map`. With

    "planning": {"remote": {"url": "http://192.168.137.102:8770", "timeout_s": 3.0, "fallback": "local"}}

in the board's `planning_tuning.json` the request goes to the host, which runs the same `app/` code. The answer
is used only when the host's `code_version` and `config_hash` match ours; on any failure (no answer, timeout,
mismatch, bad body) the same computation runs here and the reason comes back in the returned record, so a
`flow.jsonl` shows which side computed.

The tuning travels with the request: the host's own `planning_tuning.json` is the repo default, the board's
carries the field values (place_offset_m, planned_bin_xy_m, air/slow_descend), and the plan must not change
because it runs elsewhere.
"""
from __future__ import annotations

import hashlib
import json
import time
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]        # app/src
APP = ROOT.parent                                # app
CODE_DIRS = ("planning", "solve")
CONFIG_FILES = ("motion_planning.json", "arm_limits.json", "bins_acrylic_v2_pair.json")
DEFAULT_TIMEOUT_S = 3.0


def _sha(*chunks) -> str:
    h = hashlib.sha256()
    for chunk in chunks:
        h.update(chunk)
    return h.hexdigest()[:16]


def code_version() -> str:
    """The compute code (planning/ + solve/): host and board must run the same bytes to share a plan."""
    parts = []
    for name in CODE_DIRS:
        for p in sorted((ROOT / name).rglob("*.py")):
            parts.append(p.relative_to(ROOT).as_posix().encode())
            parts.append(p.read_bytes())
    return _sha(*parts)


def config_hash() -> str:
    """The configs a plan depends on besides the tuning (which travels with the request). Honours
    ARM_CONFIG_DIR, so a site overlay counts as the config in use."""
    from planning import config as C
    return _sha(*[(C.CONFIG_DIR / n).read_bytes() for n in CONFIG_FILES if (C.CONFIG_DIR / n).exists()])


def settings() -> dict | None:
    """`planning.remote` from the tuning file, or None when the flow computes locally."""
    from planning import tuning as TU
    cfg = (TU.load().raw.get("planning") or {}).get("remote")
    if not isinstance(cfg, dict) or not cfg.get("url"):
        return None
    return cfg


def tuning_raw() -> dict:
    from planning import tuning as TU
    return json.loads(json.dumps(TU.load().raw))


def _client_identity() -> dict:
    """What the board tells the host it runs; a test (or another deployment) can stand in for it."""
    return dict(code_version=code_version(), config_hash=config_hash())


def _post(kind: str, payload: dict, timeout: float) -> dict:
    cfg = settings() or {}
    url = str(cfg["url"]).rstrip("/") + f"/api/v1/{kind}"
    body = dict(payload, client=_client_identity())
    req = urllib.request.Request(url, data=json.dumps(body).encode("utf-8"),
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            raw = resp.read()
    except urllib.error.HTTPError as exc:                     # 409 mismatch, 400 bad body, 500 failed
        detail = exc.read().decode("utf-8", "replace")
        try:
            why = json.loads(detail).get("error") or detail[:200]
        except ValueError:
            why = detail[:200]
        raise RuntimeError(f"host refused ({exc.code}): {why}") from exc
    answer = json.loads(raw.decode("utf-8"))
    if not answer.get("ok"):
        raise RuntimeError(f"host refused: {answer.get('error')}")
    host = answer.get("server") or {}
    if host.get("code_version") != code_version():
        raise RuntimeError(f"code differs: host {host.get('code_version')} vs local {code_version()}")
    if host.get("config_hash") != config_hash():
        raise RuntimeError(f"config differs: host {host.get('config_hash')} vs local {config_hash()}")
    return answer


def plan(cmap, task: dict, attempts: list | None = None) -> tuple[dict, dict]:
    """(plan dict, {"route": "remote"|"local", "seconds"|"reason"}). `attempts` is filled either way."""
    cfg = settings()
    if cfg and "plan" in (cfg.get("tasks") or ("plan", "map")):
        began = time.perf_counter()
        try:
            answer = _post("plan", dict(collision_map=cmap.to_dict(), task=task, tuning=tuning_raw()),
                           float(cfg.get("timeout_s", DEFAULT_TIMEOUT_S)))
            if attempts is not None:
                attempts.extend(answer.get("attempts") or [])
            return answer["result"], dict(route="remote", url=cfg.get("url"),
                                          seconds=round(time.perf_counter() - began, 3))
        except Exception as exc:          # noqa: BLE001 - any failure falls back, the reason is the record
            out = _plan_local(cmap, task, attempts)
            return out, dict(route="local", url=cfg.get("url"), reason=f"{type(exc).__name__}: {exc}",
                             seconds=round(time.perf_counter() - began, 3))
    return _plan_local(cmap, task, attempts), dict(route="local", reason="not configured")


def build_map(located: dict, extra_boxes=(), cell_m: float | None = None, tuning=None):
    """(CollisionMap, {"route": ..., ...}) from a located scene."""
    from planning.collision_map import CollisionMap
    cfg = settings()
    if cfg and "map" in (cfg.get("tasks") or ("plan", "map")):
        began = time.perf_counter()
        try:
            answer = _post("map", dict(located=located, extra_boxes=list(extra_boxes or ()), cell_m=cell_m,
                                       tuning=tuning_raw()),
                           float(cfg.get("timeout_s", DEFAULT_TIMEOUT_S)))
            m = CollisionMap.load(answer["result"])
            return m, dict(route="remote", url=cfg.get("url"), seconds=round(time.perf_counter() - began, 3))
        except Exception as exc:          # noqa: BLE001
            m = _map_local(located, extra_boxes, cell_m, tuning)
            return m, dict(route="local", url=cfg.get("url"), reason=f"{type(exc).__name__}: {exc}",
                           seconds=round(time.perf_counter() - began, 3))
    return _map_local(located, extra_boxes, cell_m, tuning), dict(route="local", reason="not configured")


# ------------------------------------------------------------------------------------------- local fallbacks
def _plan_local(cmap, task: dict, attempts: list | None = None) -> dict:
    import solve
    return solve.plan(cmap, task, [] if attempts is None else attempts)


def _map_local(located: dict, extra_boxes, cell_m, tuning):
    import solve
    return solve.collision_map(located, extra_boxes, cell_m, tuning)


# ---------------------------------------------------------------------------------------------- host helpers
def run_plan(cmap, task: dict, tuning: dict | None = None, attempts: list | None = None) -> dict:
    """The host side of /api/v1/plan: the same solve.plan, with the board's tuning as overrides."""
    import solve
    task = dict(task)
    if tuning:
        from planning.tuning import _merge
        task["tuning"] = _merge(tuning, task.get("tuning") or {})
    return solve.plan(cmap, task, [] if attempts is None else attempts)


def run_map(located: dict, extra_boxes, cell_m, tuning: dict | None = None):
    """The host side of /api/v1/map."""
    import solve
    t = None
    if tuning:
        from planning import tuning as TU
        t = TU.load(overrides=tuning)
    return solve.collision_map(located, list(extra_boxes or ()), cell_m, t)
