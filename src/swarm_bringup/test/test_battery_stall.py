"""WP-23: battery stall detector logic against a fake PX4 console (no simulator)."""
import json
import tempfile
import unittest

from swarm_bringup import battery_stall_detector as bsd


class Fake:
    """module_fixes / vehicle_fixes say whether that recovery step brings fresh samples back."""

    def __init__(self, module_fixes=True, vehicle_fixes=True):
        self.state, self.age = "ok", 0.0
        self.module_fixes, self.vehicle_fixes = module_fixes, vehicle_fixes
        self.calls = []
        self.proc = 100

    def pid(self, i):
        return self.proc

    def sample(self, i):
        return self.state, (self.age if self.state == "ok" else None)

    def module_status(self, i):
        return "running"

    def armed(self, i):
        return False

    def restart_module(self, i):
        self.calls.append("module")
        if self.module_fixes:
            self.state, self.age = "ok", 0.0
        return {"stop_rc": 0, "start_rc": 0}

    def restart_vehicle(self, i):
        self.calls.append("vehicle")
        if self.vehicle_fixes:
            self.state, self.age = "ok", 0.0
        return {"ok": True}


class DetectorTest(unittest.TestCase):
    def make(self, fake):
        self.t = 0.0
        d = bsd.Detector(fake, [0], tempfile.mkdtemp(), clock=lambda: self.t, sleep=self._sleep)
        d.log = lambda text: None
        return d

    def _sleep(self, s):
        self.t += s

    def poll(self, d, n=1):
        for _ in range(n):
            d.poll(0)
            self.t += bsd.POLL_S

    def events(self, d):
        return [json.loads(line) for line in open(d.events_path)]

    def names(self, d):
        return [e["event"] for e in self.events(d)]

    def test_fresh_is_silent(self):
        f = Fake(); d = self.make(f); self.poll(d, 20)
        self.assertEqual(self.events(d), [])
        self.assertEqual(f.calls, [])

    def test_stale_while_running_is_logged_and_module_restarted(self):
        f = Fake(); d = self.make(f); self.poll(d)
        f.age = bsd.STALE_S + 1
        self.poll(d)
        self.assertEqual(f.calls, [], "one stale poll is not a stall")
        self.poll(d)
        self.assertEqual(self.names(d), ["stall_detected", "module_restart", "recovered"])
        self.assertEqual(self.events(d)[0]["module_status"], "running")
        self.assertEqual(self.events(d)[-1]["method"], "module_restart")

    def test_topic_gone_counts_as_stall(self):
        f = Fake(); d = self.make(f); self.poll(d)
        f.state = "never"; self.poll(d, bsd.STRIKES)
        self.assertIn("recovered", self.names(d))

    def test_boot_grace_then_never_published(self):
        f = Fake(); f.state = "never"; d = self.make(f)
        self.poll(d, int(bsd.BOOT_GRACE_S) - 1)
        self.assertEqual(f.calls, [])
        self.poll(d, bsd.STRIKES + 2)
        self.assertEqual(f.calls, ["module"])

    def test_escalates_to_vehicle_restart(self):
        f = Fake(module_fixes=False); d = self.make(f); self.poll(d)
        f.state = "never"; self.poll(d, bsd.STRIKES)
        self.assertEqual(f.calls, ["module"] * bsd.MODULE_ATTEMPTS + ["vehicle"])
        self.assertEqual(self.events(d)[-1]["method"], "vehicle_restart")

    def test_unrecoverable_is_recorded_and_not_looped(self):
        f = Fake(module_fixes=False, vehicle_fixes=False); d = self.make(f); self.poll(d)
        f.state = "never"; self.poll(d, 50)
        self.assertEqual(self.names(d).count("recovery_failed"), 1)
        self.assertEqual(f.calls.count("vehicle"), 1)
        f.state, f.age = "ok", 0.0; self.poll(d)
        self.assertEqual(self.names(d)[-1], "fresh_again")

    def test_instance_down_is_logged_not_restarted(self):
        f = Fake(); d = self.make(f); self.poll(d)
        f.state = "down"; self.poll(d, 5)
        self.assertEqual(self.names(d), ["instance_down"])
        self.assertEqual(f.calls, [])

    def test_new_px4_process_gets_boot_grace(self):
        f = Fake(); d = self.make(f); self.poll(d)
        f.proc, f.state = 101, "never"; self.poll(d, 10)
        self.assertEqual(self.names(d), ["instance_restarted"])
        self.assertEqual(f.calls, [])


class ParseTest(unittest.TestCase):
    def sample(self, rc, out):
        p = bsd.Px4("/nonexistent")
        p._run = lambda *a: (rc, out)
        return p.sample(0)

    def test_listener_outputs(self):
        # output shapes captured from PX4 v1.16.2 in the sim container
        self.assertEqual(self.sample(0, "TOPIC: battery_status\n battery_status\n    timestamp: 32664000 (0.004000 seconds ago)\n"), ("ok", 0.004))
        self.assertEqual(self.sample(0, "never published\n"), ("never", None))
        self.assertEqual(self.sample(255, "ERROR [px4] PX4 server not running\n"), ("down", None))
        self.assertEqual(self.sample(None, "TimeoutExpired"), ("error", None))
        self.assertEqual(self.sample(0, "garbage"), ("error", None))


if __name__ == "__main__":
    unittest.main()
