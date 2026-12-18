"""Short regression on the vendor track. This is not a full lap."""
import argparse
import numpy as np
from pathlib import Path
from bench import Bench, ROOT, PERIOD, package, HOME, ZERO, mj
from evaluate import save_rows, summarize

def on_track(sdk,out):
    rows=[]
    for variant in ('stock','assist'):
        b=Bench(sdk,variant,track=True)
        for name,c,seconds in [('entry',[.58,0.,0.],13.),('straight',[.05,0.,0.],10.),
                               ('side',[0.,.05,0.],10.),('spin',[0.,0.,.05],10.)]:
            # Align +x with the first straight. The course runs approximately north.
            b.reset(seconds=0.)
            b.d.qpos[3:7] = [np.sqrt(.5),0.,0.,np.sqrt(.5)]
            mj.mj_forward(b.m,b.d)
            for i in range(round(4./PERIOD)):
                b.tick(ZERO)
            trace=b.run(np.array(c),seconds)
            row=summarize(trace,variant,name,('x','y','yaw')[np.argmax(c)],c)
            row.update(max_z=trace['qpos'][:,2].max(),world_x=trace['qpos'][-1,0],
                       world_y=trace['qpos'][-1,1],world_z=trace['qpos'][-1,2])
            rows.append(row)
            print(variant,name,'end',np.round(trace['xyh'][-1],4),
                  'height span',round(row['min_z'],4),round(row['max_z'],4),flush=True)
        b.policy.close()
    save_rows(out/'track.csv',rows)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('sdk')
    p.add_argument('--out',type=Path,default=ROOT/'build/traces')
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    on_track(package(args.sdk),args.out)
