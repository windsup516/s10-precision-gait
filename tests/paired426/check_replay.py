"""Independently join one full JSONL replay or a set of disjoint partial replays."""
import argparse
import hashlib
import json
from pathlib import Path

import audit
from reproduce import compare, TRACES


def unpack(paths):
    for path in paths:
        with path.open(encoding="utf-8") as stream:
            for line in stream:
                yield json.loads(line)


def verify(rows, reference):
    by_key = {}
    for rec in rows:
        audit.require(set(rec) == {"version", "trace_diff", "result"}, "replay schema")
        tag, row = rec["version"], rec["result"]
        audit.require(tag in reference, "unknown controller")
        n = row["id"]
        audit.require(type(n) is int and 0 <= n < len(reference[tag]), "case id")
        key = (tag, n)
        audit.require(key not in by_key, f"duplicate {key}")
        different, delta = compare(reference[tag][n], row)
        audit.require(rec["trace_diff"] == different, f"inconsistent trace report at {key}")
        audit.require(not different and delta == 0, f"not an exact match: {key} {different} {delta}")
        by_key[key] = row

    report = {}
    for tag in sorted(reference):
        count = len(reference[tag])
        ordered = []
        for n in range(count):
            audit.require((tag, n) in by_key, f"missing {(tag, n)}")
            ordered.append(by_key[tag, n])
        normalized = "".join(json.dumps(r, sort_keys=True, allow_nan=False,
                                       separators=(",", ":")) + "\n" for r in ordered)
        report[tag] = dict(cases=count, trace_checks=count * len(TRACES),
                           exact_matches=count,
                           normalized_sha256=hashlib.sha256(normalized.encode()).hexdigest())
    return report


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("files", type=Path, nargs="+", help="output(s) of reproduce.py")
    args = parser.parse_args()
    cases, reference = audit.read()
    print(json.dumps(verify(unpack(args.files), reference), indent=2, sort_keys=True))
