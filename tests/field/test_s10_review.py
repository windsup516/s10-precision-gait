"""Synthetic recordings only. These fixtures are not measured robot data."""

import contextlib
import csv
import json
import math
import sqlite3
import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from s10_review import (
    NS,
    compare,
    digest,
    movement,
    trial,
)


def fixture(root, tag, *, axis="y", gain=2.0, order="<", timing=40, problem="", sign=1):
    """A two-second command starts one second into a five-second recording."""
    f = root / (tag + ".db3")
    g = root / (tag + ".csv")
    with contextlib.closing(sqlite3.connect(f)) as db, g.open("w", newline="") as sink:
        out = csv.writer(sink)
        out.writerow(["t_ns", "x_m", "y_m", "yaw_rad"])
        db.executescript("""
        CREATE TABLE topics(id INTEGER PRIMARY KEY,name TEXT,type TEXT,serialization_format TEXT);
        CREATE TABLE messages(id INTEGER PRIMARY KEY,topic_id INTEGER,timestamp INTEGER,data BLOB);
        INSERT INTO topics VALUES(1,'/STEER','drdds/msg/Steer','cdr'),(2,'/JOINTS_DATA','drdds/msg/JointsData','cdr');
        """)
        if problem == "duplicates":
            db.execute("INSERT INTO topics VALUES(3,'/STEER','drdds/msg/Steer','cdr')")
        if problem == "type":
            db.execute("UPDATE topics SET type='drdds/msg/JointsDataCmd' WHERE id=2")
        if problem == "encoding":
            db.execute("UPDATE topics SET serialization_format='text' WHERE id=2")
        head = b"\0\1\0\0" if order == "<" else b"\0" * 4
        for i in range(60 + timing + 1):
            ns = 10 * NS + 50_000_000 * i
            tick = ns if problem != "stamp" or i != 25 else ns - 50_000_000
            if problem == "drift":
                tick -= i * 2_000_000
            meta = head + struct.pack(order + "QiI", i, *divmod(tick, NS))
            cmd = [0.0] * 6
            a = {"x": 0, "y": 1, "yaw": 5}[axis]
            if (
                20 <= i < 20 + timing
                or (problem == "multi" and i == 70)
                or (problem == "stop" and i >= 20)
            ):
                cmd[a] = 0.05
            if problem == "wrong" and i == 22:
                cmd[2] = 0.02
            if problem == "nan" and i == 15:
                cmd[0] = math.nan
            data = meta + struct.pack(order + "6f", *cmd)
            if not (problem == "commandhole" and 22 <= i <= 23):
                db.execute(
                    "INSERT INTO messages(topic_id,timestamp,data) VALUES(1,?,?)", (ns, data)
                )
            packet = bytearray(meta)
            ratio = max(0, min(1, (i - 20) / timing))
            for j in range(16):
                idx = 15 - j if (problem == "labels" or (problem == "change" and i == 30)) else j
                label = b"" if problem == "blank" else ("m%03d" % idx).encode()
                v = 25 + j + ratio * gain
                drv = 26 + j + ratio
                if j == 0:
                    if problem == "constant":
                        drv = 26
                    if problem == "zerodrv":
                        drv = 0
                    if problem == "inf" and i == 23:
                        drv = math.inf
                    if problem == "spike" and i == timing + 24:
                        v += 3
                word = int(problem == "status" and i == 31 and j == 8)
                packet.extend(struct.pack(order + "4sHH5f", label, j, word, 1.0, 2.0, 3.0, v, drv))
            if problem == "truncated" and i == 53:
                packet.pop()
            if problem == "endianness" and i == 56:
                packet[1] = 3
            if not (problem == "jointhole" and i in (20, 21, 22)):
                db.execute(
                    "INSERT INTO messages(topic_id,timestamp,data) VALUES(2,?,?)", (ns, packet)
                )
            # A start heading near pi exercises the branch cut and body-frame transform.
            a0 = math.pi - 0.03
            x = (axis == "x") * ratio * 0.1 * sign
            y = (axis == "y") * ratio * 0.1 * sign
            yaw = math.remainder(a0 + (axis == "yaw") * ratio * 0.1 * sign, 2 * math.pi)
            if not (problem == "posehole" and i in (28, 29)):
                out.writerow(
                    [
                        ns,
                        3 + x * math.cos(a0) - y * math.sin(a0),
                        5 + x * math.sin(a0) + y * math.cos(a0),
                        yaw,
                    ]
                )
        db.commit()
    return f, g


class TestReview(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.base = Path(folder.name)
        self.a, self.ap = fixture(self.base, "stock", gain=3.0, sign=-1)
        self.b, self.bp = fixture(self.base, "candidate", gain=2.0)

    def test_good(self):
        before = {p.name: digest(p) for p in self.base.glob("*")}
        info = compare(self.a, self.b, "y", self.ap, self.bp)
        self.assertEqual(before, {p.name: digest(p) for p in self.base.glob("*")})
        self.assertEqual(info["largest_initial_gap"], 0.0)
        self.assertEqual(len(info["candidate_minus_stock"]), 32)
        for j, r in enumerate(info["candidate_minus_stock"]):
            self.assertEqual(r["slot"], j // 2)
            self.assertEqual(r["peak_rise_delta"], -1 if j % 2 == 0 else 0)
        self.assertAlmostEqual(info["candidate"]["motion"]["min_1s_delta"], 0.05, places=9)
        self.assertAlmostEqual(info["stock"]["motion"]["target_axis_net"], -0.10, places=9)
        self.assertEqual(info["verdict"], "review_only_not_hardware_acceptance")

    def test_unwrap_xy(self):
        for name in ("yaw", "x"):
            p, q = fixture(self.base, name, axis=name, order=">")
            _, r = trial(p, q, name)
            self.assertAlmostEqual(r["motion"]["target_axis_net"], 0.1, places=9)
            self.assertAlmostEqual(r["motion"]["target_axis_average"], 0.05, places=9)

    def test_through_stop_and_status(self):
        for problem in ("status", "spike", "constant"):
            p, q = fixture(self.base, problem, problem=problem)
            r = compare(self.a, p, "y", self.ap, q)
            if problem == "spike":
                self.assertEqual(
                    [(z["slot"], z["channel"]) for z in r["larger_rise_channels"]],
                    [(0, "motion_temp")],
                )
                self.assertAlmostEqual(r["candidate_minus_stock"][0]["peak_rise_delta"], 2.0)
            else:
                self.assertTrue(r["notes"])

    def test_missing_pose(self):
        z = compare(self.a, self.b, "y")
        self.assertNotIn("motion", z["candidate"])
        self.assertIn("movement unavailable: no independent pose", z["notes"])

    def test_missing_pair(self):
        with self.assertRaises(ValueError):
            compare(self.a, self.b, "y", self.ap)
        with self.assertRaises(ValueError):
            compare(self.a, self.b, "y", self.ap, self.ap)

    def test_same_bag(self):
        with self.assertRaises(ValueError):
            compare(self.a, self.a, "y")

    def test_repackaged_joint_stream(self):
        copy = self.base / "repacked.db3"
        copy.write_bytes(self.a.read_bytes())
        with contextlib.closing(sqlite3.connect(copy)) as db:
            db.execute("PRAGMA user_version=7")
        self.assertNotEqual(digest(copy), digest(self.a))
        with self.assertRaisesRegex(ValueError, "identical joint messages"):
            compare(self.a, copy, "y")

    def test_renamed_and_reformatted_pose(self):
        copy = self.base / "same.csv"
        copy.write_bytes(self.ap.read_bytes().replace(b"\r\n", b"\n"))
        self.assertNotEqual(digest(copy), digest(self.ap))
        with self.assertRaisesRegex(ValueError, "identical pose samples"):
            compare(self.a, self.b, "y", self.ap, copy)

    def test_timing_and_initial_status(self):
        with contextlib.closing(sqlite3.connect(self.b)) as db:
            rows = db.execute("SELECT id,data FROM messages WHERE topic_id=2").fetchall()
            for idx, data in rows:
                updated = bytearray(data)
                struct.pack_into("<H", updated, 26, 7)
                db.execute("UPDATE messages SET data=? WHERE id=?", (updated, idx))
            db.commit()
        d = compare(self.a, self.b, "y")
        z = d["candidate"]
        self.assertEqual((z["start_ns"], z["stop_ns"]), (11 * NS, 13 * NS))
        self.assertEqual(z["initial_status_words"][0], 7)
        self.assertEqual(z["joint_names_hex"][0], b"m000".hex())
        self.assertEqual(z["status_changed_slots"], [])
        self.assertTrue(any("different initial joint" in note for note in d["notes"]))

    def test_wrong_axis(self):
        with self.assertRaises(ValueError):
            compare(self.a, self.b, "x")

    def test_duration(self):
        p, _ = fixture(self.base, "dur", timing=42)
        with self.assertRaisesRegex(ValueError, "50 ms"):
            compare(self.a, p, "y")

    def test_wal(self):
        Path(str(self.a) + "-wal").touch()
        with self.assertRaisesRegex(ValueError, "close recording"):
            compare(self.a, self.b, "y")

    def test_malformed(self):
        for kind in (
            "stamp",
            "drift",
            "nan",
            "wrong",
            "multi",
            "stop",
            "labels",
            "change",
            "zerodrv",
            "inf",
            "truncated",
            "endianness",
            "jointhole",
            "commandhole",
            "posehole",
            "type",
            "encoding",
            "duplicates",
        ):
            with self.subTest(problem=kind):
                h, p = fixture(self.base, "f_" + kind, problem=kind)
                with self.assertRaises(ValueError):
                    compare(self.a, h, "y", self.ap, p)

    def test_interpolation_and_window(self):
        p = self.base / "shift.csv"
        with p.open("w", newline="") as s:
            w = csv.writer(s)
            w.writerow(["t_ns", "x_m", "y_m", "yaw_rad"])
            # A nonmonotonic trajectory with positive total displacement and a negative 1 s window.
            for i in range(43):
                t = 2 * NS + i * 50_000_000 - 25_000_000
                x = 0.13 - abs(i - 19) * 0.003 if i < 19 else 0.13 - (i - 19) * 0.001
                w.writerow([t, x, 0.0, 0.0])
        v = movement(p, 2 * NS, 4 * NS, "x")
        self.assertTrue(v["raw_positive_net"])
        self.assertAlmostEqual(v["min_1s_delta"], -0.02)

    def test_metadata(self):
        p, _ = fixture(self.base, "anon", problem="blank")
        q, _ = fixture(self.base, "anon2", gain=7.0, problem="blank")
        r = compare(p, q, "y")
        self.assertTrue(any("confirm slot" in text for text in r["notes"]))

    def test_status_no_command(self):
        p = Path(__file__).with_name("s10_review.py")
        args = [
            sys.executable,
            "-B",
            str(p),
            "--stock",
            str(self.a),
            "--candidate",
            str(self.b),
            "--axis",
        ]
        z = subprocess.run([*args, "x"], capture_output=True)
        self.assertEqual(z.returncode, 2)
        self.assertEqual(z.stdout, b"")
        z = subprocess.run([*args, "y"], capture_output=True, check=True)
        self.assertEqual(len(json.loads(z.stdout)["candidate_minus_stock"]), 32)


if __name__ == "__main__":
    unittest.main()
