"""Replay this fixed sample (or all cases) on a fresh SDK build. Never opens robot transport."""
import argparse
import gzip
import hashlib
import json
import math
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
SAMPLE = [6, 7, 8, 14, 16, 17, 294, 298, 302, 305, 343, 344, 363, 399, 425, 3]
TRACES = ("roll", "ctrl", "load")


def compare(old, fresh):
    # Hash mismatches are reported even when individual numerical summaries agree.
    if set(fresh) != set(old):
        raise ValueError("Unexpected result schema")
    def maxdiff(a, b):
        if type(a) is list and type(b) is list:
            if len(a) != len(b):
                raise ValueError("Different vector lengths")
            return max(maxdiff(x, y) for x, y in zip(a, b))
        if type(a) is float and type(b) is float:
            if not (math.isfinite(a) and math.isfinite(b)):
                raise ValueError("Nonfinite result")
            return abs(a - b)
        return 0.0 if type(a) is type(b) and a == b else math.inf
    return (
        [k for k in TRACES if old[k] != fresh[k]],
        max(maxdiff(old[k], fresh[k]) for k in old if k not in TRACES),
    )


def replay():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sdk", type=Path)
    group = parser.add_mutually_exclusive_group()
    group.add_argument("--all", action="store_true", help="426 cases per controller")
    group.add_argument("--ids", nargs="+", type=int, choices=range(426), metavar="ID")
    parser.add_argument("--out", type=Path, required=True, help="new output file")
    args = parser.parse_args()
    ids = list(range(426)) if args.all else (args.ids or SAMPLE)
    if len(set(ids)) != len(ids):
        parser.error("Do not repeat case IDs")
    import paired_test
    sys.path.insert(0, str(ROOT / "eval"))
    import bench
    sdk = bench.package(args.sdk.resolve())
    data = (HERE / "spec.json").read_bytes()
    if hashlib.sha256(data).hexdigest() != (HERE / "spec.sha256").read_text().split()[0]:
        raise ValueError("Protocol mismatch")
    cases = json.loads(data)["cases"]
    mismatches = 0
    with args.out.open("x", encoding="utf-8") as log:
        for tag, mode in (("stock", "stock"), ("release", "assist")):
            with gzip.open(HERE / (tag + ".jsonl.gz"), "rt", encoding="utf-8") as f:
                reference = [json.loads(line) for line in f]
            if [x["id"] for x in reference] != list(range(426)):
                raise ValueError("Reference ID mismatch")
            for i in ids:
                result = paired_test.run(bench, sdk, cases[i], mode)
                # Compare the same serialized data types as the original writer.
                fresh = json.loads(json.dumps(result, allow_nan=False))
                trace_diff, delta = compare(reference[i], fresh)
                row = {"version": tag, "trace_diff": trace_diff, "result": fresh}
                print(json.dumps(row, separators=(",", ":"), allow_nan=False), file=log, flush=True)
                mismatches += bool(trace_diff or delta)
                print(tag, i, "changed traces:", trace_diff, "max summary difference:", delta, flush=True)
    print("records", 2 * len(ids), "nonidentical", mismatches)
    return int(mismatches != 0)


if __name__ == "__main__":
    sys.exit(replay())
