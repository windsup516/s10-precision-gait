import copy
import unittest
import audit
from reproduce import compare


class Tests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases, cls.data = audit.read()
        cls.summary = audit.statistics(cls.cases, cls.data)

    def altered(self, n, patch):
        row = copy.deepcopy(self.data["release"][n])
        row.update(patch)
        with self.assertRaises(ValueError):
            audit.validate(self.cases[n], row)

    def test_ids(self):
        self.altered(6, {"id": 26})

    def test_protocol(self):
        self.altered(10, {"axis": 2 if self.cases[10]["axis"] != 2 else 0})
        self.altered(0, {"intended": 0})

    def test_no_nan(self):
        self.altered(7, {"rms": [float("nan")] * 16})

    def test_flip_curb(self):
        self.altered(343, {"clear": False})
        self.altered(343, {"rear": 1.13})
        self.altered(343, {"mm": 50})

    def test_fake_stability(self):
        self.altered(4, {"stable": False})
        self.altered(4, {"z_min": 0.25})
        self.altered(4, {"tilt_deg": 47.0})

    def test_wrong_command(self):
        self.altered(294, {"exit": "reverse"})
        self.altered(294, {"release": 121})

    def test_torque_integrity(self):
        self.altered(15, {"peak": [0.0] * 16})
        self.altered(16, {"rms": [1.0] * 15})

    def test_impossible_windows(self):
        self.altered(7, {"nonpos10": 9000})
        self.altered(7, {"worst50": -1.0, "nonpos50": 0})

    def test_hash_only_change(self):
        ref = self.data["release"][10]
        changed = {**ref, "roll": "f" * 64}
        self.assertEqual(compare(ref, changed), (["roll"], 0.0))

    def test_change_in_numeric_vector(self):
        x = self.data["stock"][3]
        z = copy.deepcopy(x)
        z["rms"][0] += 1.5
        self.assertAlmostEqual(compare(x, z)[1], 1.5)

    def test_direct_switching_and_stop_differ(self):
        ex = self.summary["versions"]["release"]["exit"]
        self.assertEqual(ex["zero"]["mode_active_in_tail"], 12)
        self.assertEqual(ex["zero"]["max_last_active_tick"], 120)
        for k in ("normal", "diagonal", "reverse"):
            self.assertEqual(ex[k]["mode_active_in_tail"], 0)

    def test_normal_speed_is_full_trace_parity(self):
        curb = self.summary["curb"]
        self.assertEqual(curb["normal"]["equal_roll_ctrl_load"], 33)
        self.assertEqual(curb["slow"]["gained"], [343, 399])
        self.assertFalse(any(c["lost"] for c in curb.values()))
        self.assertEqual(curb["no_step"]["cases"], 6)

    def test_every_sample_retained(self):
        self.assertEqual(len(self.cases), 426)
        self.assertEqual(sum(map(len, self.data.values())), 852)
        self.assertEqual(set(self.data), {"stock", "release"})


class ReplayIntegrityTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import check_replay
        cls.verify = staticmethod(check_replay.verify)
        cls.cases, cls.data = audit.read()
        cls.rows = [{"version": v, "result": row, "trace_diff": []}
                    for v in cls.data for row in cls.data[v]]

    def test_grouping_irrelevant(self):
        forward = self.verify(self.rows, self.data)
        backward = self.verify(reversed(self.rows), self.data)
        self.assertEqual(forward, backward)
        for tag in forward:
            self.assertEqual(forward[tag]["exact_matches"], 426)
            self.assertEqual(forward[tag]["trace_checks"], 1278)

    def test_missing_record(self):
        with self.assertRaisesRegex(ValueError, "missing"):
            self.verify(self.rows[:-1], self.data)

    def test_repeated_id_same_count(self):
        with self.assertRaisesRegex(ValueError, "duplicate"):
            self.verify(self.rows[1:] + self.rows[-1:], self.data)

    def test_altered_numeric_summary(self):
        r = copy.deepcopy(self.rows[0])
        r["result"]["peak"][5] += 1e-6
        with self.assertRaisesRegex(ValueError, "not an exact match"):
            self.verify([r], self.data)

    def test_unreported_control_change(self):
        r = copy.deepcopy(self.rows[0])
        r["result"]["ctrl"] = "0" * 64
        with self.assertRaisesRegex(ValueError, "inconsistent trace report"):
            self.verify([r], self.data)

    def test_paired_endpoints(self):
        ids = [c["id"] for c in self.cases if c["kind"] in ("start", "restart")]
        self.assertEqual(len(ids), 288)
        for n in ids:
            a, b = (self.data[k][n] for k in ("stock", "release"))
            self.assertGreater(b["actual"], 0)
            self.assertLess(abs(b["err"]), abs(a["err"]))


if __name__ == "__main__":
    unittest.main()
