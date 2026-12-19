"""Record flat 30 s S10 simulations. The original bench and controller are unchanged."""
import argparse
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np

AXES = ("x", "y", "yaw")
CHECK = ("qpos","qvel","cmd","mode","goal","wheel","torque","xyh")

def record(bench, sdk, source, out, axis, variant):
    sim = bench.Bench(sdk, variant)
    try:
        if (bench.DT, bench.DECIMATION, bench.PERIOD) != (.001, 20, .02):
            raise ValueError("S10 timestep or control rate changed")
        names = [sim.m.actuator(i).name for i in range(16)]
        if any(sim.m.jnt_dofadr[sim.m.joint(name).id]!=i+6 for i,name in enumerate(names)):
            raise ValueError("unexpected joint order")
        step = bench.mj.mj_step
        samples = np.empty((30000,16),dtype=np.float64)
        count = 0
        def observe(model,data):
            nonlocal count
            step(model,data)
            samples[count] = data.qfrc_actuator[6:22]
            count += 1
        u = np.eye(3)[AXES.index(axis)]*.05
        with patch.object(bench.mj, "mj_step", observe):
            r = sim.run(u,30)
        if count != len(samples) or not np.isfinite(samples).all():
            raise ValueError("missing or invalid sample")
        np.testing.assert_array_equal(r["torque"], samples[19::20])
        with np.load(source/"results"/f"flat-{variant}-{axis}.npz",allow_pickle=False) as ref:
            for k in CHECK:
                np.testing.assert_array_equal(r[k][:500],ref[k],err_msg=k)
        path=out/f"{axis}-{variant}.npz"
        np.savez_compressed(path,names=names,load=samples,**r)
        print(path.name,count,'steps','first 500 frames match','max',abs(samples).max(), flush=True)
    finally:
        sim.policy.close()

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("sdk",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--source",type=Path,default=Path(__file__).resolve().parents[1])
    a=p.parse_args()
    sys.path.insert(0,str(a.source.resolve()/"eval"))
    import bench
    a.out.mkdir(parents=True,exist_ok=True)
    sdk = bench.package(a.sdk.resolve())
    for axis in AXES:
        for v in ("stock","assist"):
            record(bench,sdk,a.source,a.out,axis,v)
if __name__ == "__main__":
    main()
