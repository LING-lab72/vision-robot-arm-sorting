"""compute: the host service's plan/map, the board's routing and its local fallback (docs/current/53)."""
import json
import sys
import threading
import unittest
from http.server import ThreadingHTTPServer
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "src" / "tools"))

import compute  # noqa: E402
from planning import scene as S  # noqa: E402
from planning.collision_map import CollisionMap  # noqa: E402
from planning.tuning import default as tuning_default  # noqa: E402

TZ = tuning_default().table_z


def map_and_task():
    m = CollisionMap.from_boxes([S.block(0.0, 0.20, 0.0, "a")], TZ)
    m.add_object(S.bin_boxes((0.095, 0.14), 0.0, "bin2"),
                 dict(name="bin2", kind="bin", centre_m=[0.095, 0.14], size_m=[0.084, 0.084, 0.042]))
    return m, {"pick": "a", "to": {"bin": "bin2", "mode": "set"}}


def serve():
    """The host service in a thread on a free port."""
    import compute_server
    srv = ThreadingHTTPServer(("127.0.0.1", 0), compute_server.Handler)
    t = threading.Thread(target=srv.serve_forever, daemon=True)
    t.start()
    return srv, f"http://127.0.0.1:{srv.server_address[1]}"


class ComputeTest(unittest.TestCase):
    def setUp(self):
        self.old = compute.settings
        self.addCleanup(setattr, compute, "settings", self.old)

    def route(self, cfg):
        compute.settings = lambda: cfg

    def test_local_when_not_configured(self):
        self.route(None)
        m, task = map_and_task()
        out, info = compute.plan(m, task)
        self.assertTrue(out["ok"], out["reasons"])
        self.assertEqual(info["route"], "local")

    def test_the_host_computes_the_same_plan(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        self.route(dict(url=url, timeout_s=10))
        m, task = map_and_task()
        local, _ = compute.plan(m, task)                      # not configured yet -> local
        self.route(dict(url=url, timeout_s=10))
        remote, info = compute.plan(m, task)
        self.assertEqual(info["route"], "remote", info)
        self.assertTrue(remote["ok"], remote["reasons"])
        self.assertEqual([s["name"] for s in remote["steps"]], [s["name"] for s in local["steps"]])
        self.assertEqual([s["command"] for s in remote["steps"]], [s["command"] for s in local["steps"]])

    def test_the_host_builds_the_same_map(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        located = {"table_z_m": TZ, "objects": [
            dict(id=1, name="a", kind="block", centre_m=[0.0, 0.20], yaw_deg=0.0, size_m=[0.03, 0.03, 0.03])]}
        local, _ = compute.build_map(located)
        self.route(dict(url=url, timeout_s=10))
        remote, info = compute.build_map(located)
        self.assertEqual(info["route"], "remote", info)
        self.assertTrue(np.array_equal(remote.height, local.height))
        self.assertTrue(np.array_equal(remote.labels, local.labels))

    def test_a_dead_host_falls_back_to_local(self):
        self.route(dict(url="http://127.0.0.1:9", timeout_s=1))
        m, task = map_and_task()
        out, info = compute.plan(m, task)
        self.assertEqual(info["route"], "local")
        self.assertIn("reason", info)
        self.assertTrue(out["ok"], out["reasons"])

    def test_a_mismatched_host_is_refused_and_the_reason_kept(self):
        srv, url = serve()
        self.addCleanup(srv.shutdown)
        self.route(dict(url=url, timeout_s=10, tasks=["plan", "map"]))
        old = compute._client_identity
        compute._client_identity = lambda: dict(code_version="0000000000000000", config_hash=compute.config_hash())
        try:
            m, task = map_and_task()
            out, info = compute.plan(m, task)
        finally:
            compute._client_identity = old
        self.assertEqual(info["route"], "local")
        self.assertIn("version_mismatch", info["reason"])
        self.assertTrue(out["ok"], out["reasons"])


if __name__ == "__main__":
    unittest.main()
