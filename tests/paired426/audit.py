"""Standard-library audit of 2 x 426 recorded trials. No robot or SDK required."""
import collections
import gzip
import hashlib
import json
import math
from pathlib import Path
import re
from statistics import median
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
TAGS = ("stock", "release")
AXES = ("x", "y", "yaw")
SPEC = "26219aa73688c928e6f640f036e06c71f795ec7a7d71b06c3ab68494c76b258c"
GROUPS = {"start": 144, "restart": 144, "long": 6, "exit": 48, "curb": 84}


def require(ok, what):
    if not ok:
        raise ValueError(what)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def finite(obj):
    if isinstance(obj, (int, float)):
        return math.isfinite(obj)
    if isinstance(obj, list):
        return all(map(finite, obj))
    if isinstance(obj, dict):
        return all(map(finite, obj.values()))
    return True


def validate(c, r):
    msg = "case " + str(c["id"]) + ": "
    require(finite(r), msg + "nonfinite value")
    require(all(c[k] == r[k] for k in ("id", "axis", "kind", "tag")), msg + "metadata")
    require(all(re.fullmatch("[0-9a-f]{64}", r[field]) for field in ("roll", "ctrl", "load")),
            msg + "trace digest")
    require(len(r["rms"]) == len(r["peak"]) == 16, msg + "torque shape")
    require(all(0 <= a <= b + 1e-10 for a, b in zip(r["rms"], r["peak"])), msg + "torque")
    intended = c["dur"] * 0.02 * c.get("speed", 0.05)
    require(abs(r["intended"] - intended) < 1e-10, msg + "target")
    require(abs(r["actual"] - intended - r["err"]) < 1e-10, msg + "error")
    require(abs(r["err"]) <= r["peak_err"] + 1e-10, msg + "peak error")
    require(0 <= r["active"] <= 1 and r["offmax"] >= 0, msg + "mode / cross axis")
    stable = r["z_min"] > 0.25 and math.radians(r["tilt_deg"]) < 0.75
    require(r["stable"] is stable, msg + "stability")
    for n in (10, 50):
        count = r[f"nonpos{n}"]
        low = r[f"worst{n}"]
        require(type(count) is int and 0 <= count <= c["dur"] - n + 1, msg + "window count")
        require((low <= 0) == (count > 0), msg + "window sign")
        require(low <= r[f"after1s{n}"] + 1e-12, msg + "window ordering")
    if c["kind"] == "curb":
        require(c["mm"] == r["mm"] and c["speed"] == r["speed"], msg + "curb settings")
        require(r["clear"] is (stable and r["rear"] > 1.13), msg + "curb outcome")
    else:
        require(r["exit"] == c.get("after", "zero"), msg + "exit command")
        require(type(r["release"]) is int and 0 <= r["release"] <= 120, msg + "mode ticks")


def read():
    spec = (HERE / "spec.json").read_bytes()
    require(digest(spec) == SPEC, "protocol hash")
    cases = json.loads(spec)["cases"]
    require([c["id"] for c in cases] == list(range(426)), "protocol ids")
    require(collections.Counter(c["kind"] for c in cases) == GROUPS, "group counts")
    headers = b"".join((ROOT / "include" / f).read_bytes()
                       for f in ("precision_gait.hpp", "calibration.hpp"))
    records = {}
    for tag, mode in zip(TAGS, ("stock", "assist")):
        raw = gzip.decompress((HERE / (tag + ".jsonl.gz")).read_bytes())
        m = json.loads((HERE / (tag + ".meta.json")).read_text())
        require(m["src"] == digest(headers), tag + " headers")
        require(m["runner"] == digest((HERE / "paired_test.py").read_bytes()), "runner")
        require(m["bench"] == digest((ROOT / "eval/bench.py").read_bytes()), "bench")
        require(m["spec"] == SPEC and m["mode"] == mode, tag + " source")
        require(digest(raw) == m["rows_hash"], tag + " record checksum")
        rows = [json.loads(z) for z in raw.splitlines()]
        require(len(rows) == m["records"] == len(cases), tag + " record count")
        for c, r in zip(cases, rows):
            validate(c, r)
        records[tag] = rows
    return cases, records


def statistics(cases, data):
    result = {"protocol": SPEC, "versions": {}, "curb": {}, "torque": {}}
    for tag, rows in data.items():
        v = {"stable": sum(r["stable"] for r in rows), "random": {}, "long": {}}
        for axis, name in enumerate(AXES):
            sample = [r for r in rows if r["kind"] in ("start", "restart") and r["axis"] == axis]
            require(len(sample) == 96, "random sample count")
            v["random"][name] = {
                "net_positive": sum(r["actual"] > 0 for r in sample),
                "median_abs_error_mm_or_mrad": round(1000 * median(abs(r["err"]) for r in sample), 6),
                "max_abs_error_mm_or_mrad": round(1000 * max(abs(r["err"]) for r in sample), 6),
                "nonpositive_200ms": sum(r["worst10"] <= 0 for r in sample),
                "nonpositive_1s": sum(r["worst50"] <= 0 for r in sample),
                "nonpositive_200ms_post1s": sum(r["after1s10"] <= 0 for r in sample),
                "nonpositive_1s_post1s": sum(r["after1s50"] <= 0 for r in sample),
            }
            v["long"][name] = {
                r["tag"]: round(r["actual"], 7) for r in rows
                if r["kind"] == "long" and r["axis"] == axis
            }
        v["exit"] = {}
        for kind in ("normal", "reverse", "diagonal", "zero"):
            sample = [r for r in rows if r["kind"] == "exit" and r["exit"] == kind]
            require(len(sample) == 12, "transition samples")
            v["exit"][kind] = {
                "mode_active_in_tail": sum(r["release"] != 0 for r in sample),
                "max_last_active_tick": max(r["release"] for r in sample),
                "max_peak_Nm": round(max(r["exit_peak"] for r in sample), 6),
                "max_end500ms_mm": round(max(r["settle_mm"] for r in sample), 6),
            }
        result["versions"][tag] = v
    for group, n in (("no_step", 6), ("slow", 45), ("normal", 33)):
        ids = [c["id"] for c in cases if c["kind"] == "curb"
               and ("no_step" if not c["mm"] else "slow" if c["speed"] == 0.05 else "normal") == group]
        require(len(ids) == n, "curb sample size")
        old = {i for i in ids if data["stock"][i]["clear"]}
        new = {i for i in ids if data["release"][i]["clear"]}
        result["curb"][group] = {
            "cases": len(ids), "stock": len(old), "release": len(new),
            "gained": sorted(new - old), "lost": sorted(old - new),
            "equal_roll_ctrl_load": sum(
                all(data["stock"][i][k] == data["release"][i][k] for k in ("roll", "ctrl", "load"))
                for i in ids
            ),
        }
    for group in ("nominal", "loaded", "random"):
        increases = []
        for axis, name in enumerate(AXES):
            ids = [c["id"] for c in cases if c["axis"] == axis and
                   ((c["kind"] == "long" and c["tag"] == group)
                    or (c["kind"] in ("start", "restart") and group == "random"))]
            require(len(ids) == (96 if group == "random" else 1), "torque sample count")
            ticks = sum(cases[i]["dur"] for i in ids)
            for j in range(16):
                rms = [math.sqrt(sum(data[k][i]["rms"][j] ** 2 * cases[i]["dur"]
                                     for i in ids) / ticks) for k in TAGS]
                if rms[1] > rms[0]:
                    increases.append({
                        "axis": name, "joint": j, "stock_Nm": round(rms[0], 7),
                        "release_Nm": round(rms[1], 7),
                    })
        result["torque"][group] = {"above_stock_of_48": len(increases), "increases": increases}
    return result


def main():
    summary = statistics(*read())
    if sys.argv[1:] == ["--json"]:
        print(json.dumps(summary, indent=2, sort_keys=True, allow_nan=False))
        return
    require(not sys.argv[1:], "use --json for machine-readable output")
    require(summary == json.loads((HERE / "summary.json").read_text()), "summary mismatch")
    print("426 aligned pairs, 852 records. Protocol and input digests match.")
    for tag, part in summary["versions"].items():
        print(tag, "stable:", part["stable"])
        for name, r in part["random"].items():
            print(name, "of 96, positive:", r["net_positive"], "endpoint median (mm or mrad):",
                  r["median_abs_error_mm_or_mrad"], "nonpositive 200 ms / 1 s:",
                  r["nonpositive_200ms"], r["nonpositive_1s"])
    for k, r in summary["curb"].items():
        print(k, r)
    for k, r in summary["torque"].items():
        print(k, "RMS higher than stock:", r["above_stock_of_48"], "/ 48 (not temperature)")


if __name__ == "__main__":
    main()
