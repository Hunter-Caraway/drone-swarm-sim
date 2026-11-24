"""REQ-ID-1..3 manifest checks (unittest-compatible)."""
import copy, os, unittest
import yaml
from swarm_bringup import manifest as mf

ROOT = os.environ.get("REPO_ROOT") or os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
PATH = os.path.join(ROOT, "config", "vehicles.yaml")


class TestManifest(unittest.TestCase):
    def setUp(self):
        self.doc = yaml.safe_load(open(PATH))

    def test_repo_manifest_loads_three_vehicles(self):
        m = mf.load(PATH)
        self.assertEqual([v.id for v in m.vehicles], ["uav_1", "uav_2", "uav_3"])
        self.assertEqual(m.vehicles[0].px4_instance, 0)
        self.assertEqual(m.vehicles[0].namespace, "/uav_1")          # REQ-ID-2: explicit even for instance 0
        self.assertEqual(m.world_name, "rubble_district")

    def test_role_independent_of_identity(self):                   # REQ-ID-3
        a = mf.parse(self.doc)
        d = copy.deepcopy(self.doc); d["vehicles"][0]["initial_role"] = "scout"; d["vehicles"][1]["initial_role"] = "leader"
        b = mf.parse(d)
        for x, y in zip(a.vehicles, b.vehicles):
            self.assertEqual((x.id, x.namespace, x.px4_instance, x.mav_system_id, x.frames), (y.id, y.namespace, y.px4_instance, y.mav_system_id, y.frames))

    def test_rejects_bad_manifests(self):
        def bad(mut):
            d = copy.deepcopy(self.doc); mut(d)
            with self.assertRaises(mf.ManifestError):
                mf.parse(d)
        bad(lambda d: d["vehicles"][0].__setitem__("namespace", "/"))             # implicit/default namespace
        bad(lambda d: d["vehicles"][0].__setitem__("namespace", "/uav_9"))        # namespace != id
        bad(lambda d: d["vehicles"][1].__setitem__("id", "uav_1"))                # duplicate id
        bad(lambda d: d["vehicles"][1].__setitem__("mav_system_id", 9))
        bad(lambda d: d["vehicles"][2].__setitem__("dds_client_key", 1))
        bad(lambda d: d["vehicles"][0].pop("spawn_pose_enu"))
        bad(lambda d: d["vehicles"][0].__setitem__("initial_role", "bogus"))


if __name__ == "__main__":
    unittest.main()
