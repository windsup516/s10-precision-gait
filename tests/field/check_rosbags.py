"""Independent check against an SDK checkout and the rosbags serializer; synthetic recordings only."""

import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

from s10_review import NS, SDK, compare, steer, temperatures


def check(sdk):
    types = get_typestore(Stores.ROS2_JAZZY)
    names = {}
    for item in ("MetaType", "JointData", "JointsDataValue", "JointsData", "SteerValue", "Steer"):
        key = "drdds/msg/" + item
        raw = subprocess.check_output(
            ["git", "-C", str(sdk), "show", f"{SDK}:src/drdds/msg/{item}.msg"]
        )
        types.register(get_types_from_msg(raw.decode(), key))
        names[item] = types.types[key]
    time = types.types["builtin_interfaces/msg/Time"]

    def create(folder, axis, gain):
        with Writer(folder, version=9) as db:
            sname = "drdds/msg/Steer"
            jname = "drdds/msg/JointsData"
            cs = db.add_connection("/STEER", sname, typestore=types)
            cj = db.add_connection("/JOINTS_DATA", jname, typestore=types)
            for i in range(201):
                now = 1_800_000_000 * NS + i * 25_000_000
                meta = names["MetaType"](i, time(*divmod(now, NS)))
                xy = [0.0] * 6
                if 40 <= i < 120:
                    xy[axis] = 0.05
                a = names["Steer"](meta, names["SteerValue"](*xy))
                joints = []
                for j in range(16):
                    temp = 23.0 + j + gain * (i >= 60)
                    label = np.array([65, 65, 65, 65 + j], dtype=np.uint8)
                    joints.append(
                        names["JointData"](
                            label, j, 4, 1.0, 2.0, 3.0, temp, 31.0 + j + 2 * (i >= 50)
                        )
                    )
                b = names["JointsData"](meta, names["JointsDataValue"](joints))
                sd = types.serialize_cdr(a, sname)
                jd = types.serialize_cdr(b, jname)
                db.write(cs, now, sd)
                db.write(cj, now, jd)
                if i in (0, 71, 200):
                    for little in (True, False):
                        encoded = bytes(types.serialize_cdr(b, jname, little_endian=little))
                        stamp, _, _, numbers = temperatures(encoded)
                        assert stamp == now and numbers[30] == joints[15].motion_temp
                        assert (
                            abs(
                                steer(bytes(types.serialize_cdr(a, sname, little_endian=little)))[
                                    axis
                                ]
                                - xy[axis]
                            )
                            < 1e-7
                        )
        return next(folder.glob("*.db3"))

    with tempfile.TemporaryDirectory() as path:
        for a, index in [("x", 0), ("y", 1), ("yaw", 5)]:
            x = create(Path(path) / ("stock-" + a), index, 2.0)
            y = create(Path(path) / ("candidate-" + a), index, 3.0)
            d = compare(x, y, a)
            assert d["stock"]["active_ns"] == 2 * NS
            assert [(x["slot"], x["channel"]) for x in d["larger_rise_channels"]] == [
                (i, "motion_temp") for i in range(16)
            ]
            print(a, "one pair of ROS2 SQLite fixtures, 32 channels, both endian decoders OK")


if __name__ == "__main__":
    if not __debug__:
        raise SystemExit("assertions required")
    check(Path(sys.argv[1]))
