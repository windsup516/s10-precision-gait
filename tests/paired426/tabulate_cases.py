"""Write one compact CSV record per pair, leaving controls visible."""
import csv
import sys
from audit import read, TAGS, AXES


def write(out):
    cases, data = read()
    w = csv.writer(out, lineterminator="\n")
    columns = ("net_mm_or_mrad", "err_mm_or_mrad", "min200_mm_s_or_mrad_s",
               "min1000_mm_s_or_mrad_s", "lateral_or_planar_mm",
               "max_tilt_deg", "peak_Nm_in_motion", "stable", "cleared")
    w.writerow(["id", "kind", "scenario", "axis", "command", "seconds", "curb_mm", "exit",
                *[tag + "_" + k for tag in TAGS for k in columns],
                "equal_pose_trace", "equal_control_trace", "equal_torque_trace"])
    for c in cases:
        row = [c["id"], c["kind"], c["tag"], AXES[c["axis"]], c.get("speed", 0.05),
               round(c["dur"] * 0.02, 3), c.get("mm", ""), c.get("after", "")]
        a, b = (data[t][c["id"]] for t in TAGS)
        for x in (a, b):
            row.extend(round(1000 * x[k], 7) for k in ("actual", "err", "worst10", "worst50", "offmax"))
            row.extend([round(x["tilt_deg"], 7), round(max(x["peak"]), 7), int(x["stable"]),
                        int(x["clear"]) if "clear" in x else ""])
        row.extend(int(a[k] == b[k]) for k in ("roll", "ctrl", "load"))
        w.writerow(row)


if __name__ == "__main__":
    write(sys.stdout)
