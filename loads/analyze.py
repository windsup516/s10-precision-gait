"""Recompute joint and motion tables using NumPy alone."""
from pathlib import Path
import argparse
import csv
import numpy as np

AXES = ("x", "y", "yaw")
NAMES = [f"{leg}_{kind}_joint" for leg in ("fl","fr","hl","hr")
         for kind in ("hipx","hipy","knee","wheel")]
CHECK = ("qpos","qvel","cmd","mode","goal","wheel","torque","xyh")

def rms(x, axis=None):
    return np.sqrt(np.mean(x*x, axis=axis))

def check(a, source, axis, kind):
    k = AXES.index(axis)
    np.testing.assert_array_equal(a["names"], NAMES)
    if a["load"].shape!=(30000,16) or a["load"].dtype != np.float64:
        raise ValueError("expected 30000 by 16 float64 torque data")
    for key in a:
        if key!="names" and not np.isfinite(a[key]).all():
            raise ValueError(f"non-finite samples in {key}")
    np.testing.assert_array_equal(a["time"],.02*np.arange(1,1501))
    np.testing.assert_array_equal(a["torque"],a["load"][19::20])
    np.testing.assert_array_equal(a["cmd"],np.tile(.05*np.eye(3)[k],(1500,1)))
    np.testing.assert_array_equal(a["mode"],np.full(1500,k if kind=="assist" else -1))
    with np.load(source/"results"/f"flat-{kind}-{axis}.npz",allow_pickle=False) as ref:
        for key in CHECK:
            np.testing.assert_array_equal(a[key][:500],ref[key],err_msg=f"{axis} {kind} {key}")

def summarize(a,axis,kind):
    load=a["load"]
    t=a["time"]
    error=a["xyh"]-t[:,None]*a["cmd"]
    idx=np.unravel_index(abs(load).argmax(),load.shape)
    omega=a["qvel"][:,3:6].copy()
    omega[:,2]-=a["cmd"][:,2]
    steady=omega[t>=2.]
    if a["contact"].sum()<=0:
        raise ValueError("no ground reaction")
    return dict(axis=axis,variant=kind,x_m=a["xyh"][-1,0],y_m=a["xyh"][-1,1],yaw_rad=a["xyh"][-1,2],
                peak_planar_error_m=np.linalg.norm(error[:,:2],axis=1).max(),peak_yaw_error_rad=abs(error[:,2]).max(),
                omega_error_rms_rad_s=np.sqrt(np.mean(np.sum(steady**2,axis=1))),
                slip_mm_s=1e3*a["slip"].sum()/a["contact"].sum(),rms_Nm=rms(load),
                highest_joint_rms_Nm=rms(load,0).max(),peak_50Hz_Nm=abs(a["torque"]).max(),
                peak_1000Hz_Nm=abs(load[idx]),peak_joint=NAMES[idx[1]],peak_sample_ms=idx[0]+1)

def per_joint(load):
    v=abs(load)
    # One-second moving window, shifted by one millisecond each time.
    ss=np.cumsum(np.r_[0.,load*load])
    window=np.sqrt(np.maximum(0.,(ss[1000:]-ss[:-1000])/1000.))
    return dict(rms_Nm=rms(load),peak_Nm=v.max(),peak_sample_ms=v.argmax()+1,
                first10_rms_Nm=rms(load[:10000]),last10_rms_Nm=rms(load[-10000:]),
                last_minus_first_Nm=rms(load[-10000:])-rms(load[:10000]),
                worst_1s_rms_Nm=window.max(),worst_1s_end_ms=window.argmax()+1000,
                peak_50Hz_Nm=v[19::20].max(),rms_50Hz_Nm=rms(load[19::20]))

def table(path,rows):
    def fmt(x):
        return f"{x:.9f}" if isinstance(x,(np.floating,float)) else x
    with path.open("w",newline="",encoding="utf-8") as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator="\n")
        w.writeheader()
        for row in rows:
            w.writerow({k:fmt(v) for k,v in row.items()})

def analyze(source,raw,out):
    motion,joints,history=[],[],[]
    for axis in AXES:
        pair={}
        for kind in ("stock","assist"):
            with np.load(raw/f"{axis}-{kind}.npz",allow_pickle=False) as data:
                a={k:data[k] for k in data.files}
            check(a,source,axis,kind)
            motion.append(summarize(a,axis,kind))
            pair[kind]=a["load"]
            for sec in range(30):
                win=a["load"][sec*1000:(sec+1)*1000]
                row=dict(axis=axis,variant=kind,end_s=sec+1)
                row.update(zip(NAMES,rms(win,0)))
                history.append(row)
        for i,name in enumerate(NAMES):
            row=dict(axis=axis,joint=name)
            for kind in ("stock","assist"):
                vals=per_joint(pair[kind][:,i])
                row.update({kind+"_"+k:v for k,v in vals.items()})
            for field in ("rms_Nm","peak_Nm","worst_1s_rms_Nm"):
                base=row["stock_"+field]
                new=row["assist_"+field]
                row["delta_"+field]=new-base
                row["ratio_"+field.removesuffix("_Nm")]=new/base if base>0 else ""
            joints.append(row)
    out.mkdir(exist_ok=True,parents=True)
    for key,rows in (("motion",motion),("joints",joints),("seconds",history)):
        table(out/(key+".csv"),rows)
        print(key,len(rows))

if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("raw",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--source",type=Path,default=Path(__file__).resolve().parents[1])
    a=p.parse_args()
    analyze(a.source,a.raw,a.out)
