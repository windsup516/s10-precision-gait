"""Compare paired recordings for a single positive S10 input, entirely offline.

No ROS runtime, serial connection, robot commands or network access. Only the
fixed-size XCDR1 definitions at SDK aebe93a7 are supported. Times are bag
receipt timestamps in ns; external pose must already share this clock.
"""

from __future__ import annotations

import argparse
import bisect
import contextlib
import csv
import hashlib
import json
import math
import sqlite3
import statistics
import struct
import sys
from pathlib import Path

SDK = "aebe93a7db39ecfec01af40ba269b8456b733d94"
NS = 1_000_000_000
PRE, POST = NS, 2 * NS
AXES = {"x": 0, "y": 1, "yaw": 5}
CHANNELS = ("motion_temp", "driver_temp")
TYPES = {"/STEER": "drdds/msg/Steer", "/JOINTS_DATA": "drdds/msg/JointsData"}
LIMIT = 100_000_000  # one tenth of a second, only a data-quality check
EPS = 1e-6


def check(cond, why):
    if not cond:
        raise ValueError(why)


def digest(path):
    h = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def header(blob, size):
    check(isinstance(blob, bytes) and len(blob) == size, "unexpected message length")
    check(
        blob[:4] in (b"\x00\x00\x00\x00", b"\x00\x01\x00\x00"),
        "need plain CDR1, no padding or options",
    )
    fmt = "<" if blob[1] else ">"
    _, sec, nsec = struct.unpack_from(fmt + "QiI", blob, 4)
    check(nsec < NS, "invalid stamp.nanosec")
    return fmt, sec * NS + nsec


def steer(blob):
    fmt, _ = header(blob, 44)
    command = struct.unpack_from(fmt + "6f", blob, 20)
    check(all(map(math.isfinite, command)), "nonfinite steer")
    return command


def temperatures(blob):
    # CDR header (4), MetaType (16), 16 records of char[4], 2 uint16s, 5 float32s.
    fmt, stamp = header(blob, 468)
    values, names, status = [], [], []
    for i in range(16):
        name, _, word, _, _, _, motor, driver = struct.unpack_from(
            fmt + "4sHH5f", blob, 20 + i * 28
        )
        check(math.isfinite(motor) and math.isfinite(driver), "nonfinite temperature")
        values.extend((motor, driver))
        names.append(name)
        status.append(word)
    return stamp, tuple(names), tuple(status), values


def messages(con, topic):
    rows = con.execute(
        "SELECT id,type,serialization_format FROM topics WHERE name=?", (topic,)
    ).fetchall()
    check(
        len(rows) == 1 and rows[0][1:] == (TYPES[topic], "cdr"),
        "missing, ambiguous or unsupported topic: " + topic,
    )
    prev = None
    for t, blob in con.execute(
        "SELECT timestamp,data FROM messages WHERE topic_id=? ORDER BY id", (rows[0][0],)
    ):
        check(type(t) is int and t >= 0, "bad bag timestamp")
        if prev is not None:
            check(
                0 < t - prev <= LIMIT,
                topic + " time gap, repeated or non-monotonic receipt timestamp",
            )
        prev = t
        yield t, blob


def interval(con, axis):
    # Require a single contiguous command bracketed by neutral data.
    first = last = start = stop = None
    n = 0
    for t, blob in messages(con, "/STEER"):
        if first is None:
            first = t
        last = t
        v = steer(blob)
        zero = all(abs(x) <= EPS for x in v)
        target = all(abs(x - (0.05 if j == AXES[axis] else 0.0)) <= EPS for j, x in enumerate(v))
        check(zero or target, "not a neutral or requested single-axis 0.05 input")
        if target:
            check(stop is None, "more than one active interval")
            start = t if start is None else start
            n += 1
        elif start is not None and stop is None:
            stop = t
    check(start is not None and stop is not None, "missing command or return to zero")
    check(start - first >= PRE and last - stop >= POST, "need neutral input before and after trial")
    check(NS <= stop - start <= 600 * NS, "active duration must be between 1 and 600 s")
    return start, stop, n


def heat(con, start, stop):
    bins = [[] for _ in range(32)]
    ends = [[] for _ in range(32)]
    peaks, lows = [-math.inf] * 32, [math.inf] * 32
    prev = first = last = names = status = None
    changed, count = set(), 0
    stream = hashlib.sha256()
    lag_min, lag_max = math.inf, -math.inf
    for t, blob in messages(con, "/JOINTS_DATA"):
        stamp, labels, words, values = temperatures(blob)
        if first is None:
            first, names, status = t, labels, words
        last = t
        check(names == labels, "joint names/order changed within bag")
        check(
            stamp > 0 and (prev is None or 0 < stamp - prev <= LIMIT),
            "missing, stale or skipped joint sensor stamps",
        )
        prev = stamp
        if t < start - PRE or t > stop + POST:
            continue
        # Fixed-size raw sensor messages include their original timestamps.
        # This also catches a reused joint stream in a repackaged database.
        stream.update(blob)
        count += 1
        lag_min = min(lag_min, t - stamp)
        lag_max = max(lag_max, t - stamp)
        changed.update(i for i, (a, b) in enumerate(zip(status, words)) if a != b)
        for k, temp in enumerate(values):
            if t < start:
                bins[k].append(temp)
            else:
                if stop - NS <= t < stop:
                    ends[k].append(temp)
                peaks[k] = max(peaks[k], temp)
                lows[k] = min(lows[k], temp)
    check(
        first is not None and first <= start - PRE and last >= stop + POST,
        "incomplete joint coverage",
    )
    check(lag_max - lag_min <= LIMIT, "joint receipt vs sensor clock varies by over 100 ms")
    heatmap = []
    for k in range(32):
        check(len(bins[k]) >= 9 and len(ends[k]) >= 9, "insufficient initial/final samples")
        base = statistics.median(bins[k])
        end = statistics.median(ends[k])
        check(
            not (max(bins[k]) == min(bins[k]) == lows[k] == peaks[k] == 0),
            "empty all-zero temperature channel",
        )
        heatmap.append(
            dict(
                slot=k // 2,
                channel=CHANNELS[k % 2],
                baseline=base,
                end=end,
                peak=peaks[k],
                peak_rise=peaks[k] - base,
                end_rise=end - base,
                constant=min(bins[k]) == max(bins[k]) == lows[k] == peaks[k],
            )
        )
    return names, dict(
        n_joint_samples=count,
        joint_stream_sha256=stream.hexdigest(),
        joint_names_hex=[label.hex() for label in names],
        initial_status_words=list(status),
        receipt_minus_stamp_range_ns=lag_max - lag_min,
        status_changed_slots=sorted(changed),
        channels=heatmap,
    )


def movement(path, start, stop, axis):
    fingerprint = digest(path)
    ts, pts = [], []
    samples = hashlib.sha256()
    with path.open("r", newline="", encoding="utf-8-sig") as f:
        data = csv.reader(f)
        check(next(data, None) == ["t_ns", "x_m", "y_m", "yaw_rad"], "wrong pose CSV header")
        for row in data:
            check(len(row) == 4, "wrong pose column count")
            t = int(row[0])
            x, y, w = map(float, row[1:])
            check(
                0 <= t < 2**63 and all(map(math.isfinite, (x, y, w))), "invalid pose or timestamp"
            )
            samples.update(struct.pack(">Qddd", t, x, y, w))
            if ts:
                check(0 < t - ts[-1] <= LIMIT, "pose time gap or timestamp order")
                step = math.remainder(w - pts[-1][2], 2 * math.pi)
                check(abs(step) < math.pi - 1e-9, "ambiguous yaw wrapping")
                w = pts[-1][2] + step
            ts.append(t)
            pts.append((x, y, w))
    check(digest(path) == fingerprint, "pose file changed")
    check(ts and ts[0] <= start and ts[-1] >= stop, "pose does not cover input interval")

    def at(t):
        j = bisect.bisect_left(ts, t)
        if ts[j] == t:
            return pts[j]
        fraction = (t - ts[j - 1]) / (ts[j] - ts[j - 1])
        return tuple(a + (b - a) * fraction for a, b in zip(pts[j - 1], pts[j]))

    x0, y0, yaw0 = at(start)
    c, s = math.cos(yaw0), math.sin(yaw0)

    def delta(t):
        x, y, yaw = at(t)
        return dict(x=(x - x0) * c + (y - y0) * s, y=(y - y0) * c - (x - x0) * s, yaw=yaw - yaw0)

    net = delta(stop)
    # Piecewise-linear extrema occur at knots or at knots shifted by the window.
    knots = {start, stop - NS}
    knots.update(t for t in ts if start <= t <= stop - NS)
    knots.update(t - NS for t in ts if start + NS <= t <= stop)
    worst = min(delta(t + NS)[axis] - delta(t)[axis] for t in knots)
    check(all(math.isfinite(z) for z in (*net.values(), worst)), "invalid pose arithmetic")
    return dict(
        pose_sha256=fingerprint,
        pose_samples_sha256=samples.hexdigest(),
        net_x_m=net["x"],
        net_y_m=net["y"],
        net_yaw_rad=net["yaw"],
        target_axis_net=net[axis],
        target_axis_average=net[axis] / ((stop - start) / NS),
        min_1s_delta=worst,
        raw_positive_net=net[axis] > 0,
    )


def trial(bag, pose, axis):
    path = Path(bag).resolve(strict=True)
    check(path.suffix == ".db3" and path.is_file(), "need a single closed ROS2 SQLite3 .db3 file")
    check(
        not any(Path(str(path) + ext).exists() for ext in ("-wal", "-shm", "-journal")),
        "close recording and checkpoint SQLite before review",
    )
    fingerprint = digest(path)
    uri = path.as_uri() + "?mode=ro&immutable=1"
    with contextlib.closing(sqlite3.connect(uri, uri=True)) as con:
        con.execute("PRAGMA query_only=ON")
        con.execute("PRAGMA trusted_schema=OFF")
        start, stop, n = interval(con, axis)
        names, data = heat(con, start, stop)
    check(digest(path) == fingerprint, "bag changed")
    data.update(
        bag_sha256=fingerprint, start_ns=start, stop_ns=stop, active_ns=stop - start, input_count=n
    )
    if pose is not None:
        data["motion"] = movement(Path(pose), start, stop, axis)
    return names, data


def compare(stock, candidate, axis, stock_pose=None, candidate_pose=None):
    check(axis in AXES, "unknown axis")
    check(
        (stock_pose is None) == (candidate_pose is None),
        "supply two independent pose files or neither",
    )
    sn, b = trial(stock, stock_pose, axis)
    cn, c = trial(candidate, candidate_pose, axis)
    check(sn == cn, "different joint labels/order between runs")
    check(b["bag_sha256"] != c["bag_sha256"], "same recording supplied twice")
    check(
        b["joint_stream_sha256"] != c["joint_stream_sha256"],
        "identical joint messages in comparison interval; verify independently",
    )
    check(
        abs(b["active_ns"] - c["active_ns"]) <= 50_000_000, "active times differ by more than 50 ms"
    )
    if stock_pose is not None:
        check(
            b["motion"]["pose_samples_sha256"] != c["motion"]["pose_samples_sha256"],
            "identical pose samples; verify independently",
        )
    deltas = []
    notes = []
    if len(set(sn)) != 16 or any(not n.strip(b"\0 ") for n in sn):
        notes.append("confirm slot mapping: bag joint labels not distinct/nonempty")
    if stock_pose is None:
        notes.append("movement unavailable: no independent pose")
    if b["initial_status_words"] != c["initial_status_words"]:
        notes.append("different initial joint status words; inspect the original recordings")
    if b["status_changed_slots"] or c["status_changed_slots"]:
        notes.append("joint status changed; inspect the original recordings")
    for i, (a, z) in enumerate(zip(b["channels"], c["channels"])):
        row = dict(slot=i // 2, channel=CHANNELS[i % 2], constant=a["constant"] or z["constant"])
        for key in ("baseline", "peak", "peak_rise", "end_rise"):
            row[key + "_delta"] = z[key] - a[key]
        deltas.append(row)
    if any(r["constant"] for r in deltas):
        notes.append("constant temperature channel; check resolution or missing data")
    if any(r["peak_rise_delta"] > 0 for r in deltas):
        notes.append(
            "larger observed temperature rise: inspect individual channels, initial conditions and resolution"
        )
    return dict(
        format="s10-pair-v1",
        sdk=SDK,
        axis=axis,
        dds_input=0.05,
        stock=b,
        candidate=c,
        candidate_minus_stock=deltas,
        larger_rise_channels=[r for r in deltas if r["peak_rise_delta"] > 0],
        largest_initial_gap=max(abs(r["baseline_delta"]) for r in deltas),
        notes=notes,
        verdict="review_only_not_hardware_acceptance",
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--axis", choices=tuple(AXES), required=True)
    for name in ("stock", "candidate", "stock-pose", "candidate-pose"):
        ap.add_argument("--" + name, required="pose" not in name, type=Path)
    args = ap.parse_args()
    try:
        report = compare(**vars(args))
        print(json.dumps(report, ensure_ascii=False, allow_nan=False, indent=2))
    except (ValueError, sqlite3.Error, OSError, csv.Error, OverflowError, struct.error) as e:
        print("incomplete: " + str(e), file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
