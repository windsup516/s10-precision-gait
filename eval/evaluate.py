"""Write paired raw traces and one row per test to CSV. No network required."""
import argparse
import csv
import hashlib
import json
import os
import platform
import time
import sys
from pathlib import Path

import numpy as np
import onnxruntime as ort
import mujoco as mj
from bench import Bench, ROOT, PERIOD, SCALES, ZERO, J, W, package
from overlay import REV

CASES = {
    'flat': {},
    'mu06': dict(friction=.6), 'mu13': dict(friction=1.3),
    'load15': dict(load=1.5), 'load30': dict(load=3.),
    'lag05': dict(lag=5), 'lag12': dict(lag=12),
    'gain090': dict(motor=.90), 'gain110': dict(motor=1.10),
    'gyro': dict(bias=.003,noise=.005,seed=812),
    'offsetP': dict(com=.015), 'offsetM': dict(com=-.015),
    'wheelDrag': dict(frictionloss=.025),
    'combined': dict(load=1.,friction=.75,lag=5,motor=.95,bias=.002,noise=.004,seed=7),
}
AXES=('x','y','yaw')
TARGET=.05
def norm(x): return np.linalg.norm(x,axis=-1)
def rms(x,axis=None): return np.sqrt(np.mean(x*x,axis=axis))
def digest(*xs):
    h=hashlib.sha256()
    for x in xs:
        h.update(np.ascontiguousarray(x).tobytes())
    return h.hexdigest()

def summarize(r,variant,name,axis,goal):
    p=r['xyh']
    target = np.array(goal)
    delta = p-r['time'][:,None]*target
    pose = r['qpos']
    tau = r['torque']
    q = r['qvel']
    middle = r['time']>=2.
    steady = r['vw'][middle]
    row = dict(case=name,variant=variant,axis=axis,duration=r['time'][-1],
               x=p[-1,0],y=p[-1,1],yaw=p[-1,2],
               peak_xy_error=norm(delta[:,:2]).max(),peak_yaw_error=np.max(abs(delta[:,2])),
               min_z=pose[:,2].min(),max_tilt=np.arccos(np.clip(1.-2.*(pose[:,4]**2+pose[:,5]**2),-1.,1.)).max(),
               rms_tau=rms(tau),peak_joint_rms=rms(tau,0).max(),peak_tau=np.max(abs(tau)),
               rms_omega=rms(norm(q[middle,3:6]-np.array([0,0,goal[2]]))),
               max_leg_speed=np.abs(q[:,6:][:,J]).max(),
               peak_action_step=np.abs(np.diff(r['goal'][:,J],axis=0)).max(),
               slip=(r['slip'].sum()/max(1.e-12,r['contact'].sum())),
               min_foot_clearance_peak=r['clear'][middle].max(0).min(),
               min_air_fraction=(r['contact'][middle]<2.).mean(0).min(),
               active_s=(r['mode']>=0).sum()*PERIOD,
               pose_sha=digest(pose,q),action_sha=digest(r['goal'],r['wheel']))
    for i,k in enumerate(AXES):
        row['mean_'+k]=steady[:,i].mean()
        row['std_'+k]=steady[:,i].std()
        row['command_'+k]=r['cmd'][0,i]
        row['goal_'+k]=goal[i]
    for i in range(16): row[f'tau_rms_{i:02d}']=rms(tau[:,i])
    for i,k in enumerate(('fl','fr','hl','hr')):
        row['lift_'+k]=r['clear'][middle,i].max()
        row['air_'+k]=(r['contact'][middle,i]<2).mean()
    return row

def save_rows(path,rows):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k:format(v,'.10g') if isinstance(v,(np.floating,float)) else v for k,v in row.items()})

def cases(sdk,out,full):
    rows=[]
    for name,opt in CASES.items():
        if not full and name!='flat':continue
        for variant in ('stock','assist'):
            b=Bench(sdk,variant,**opt)
            for k,axis in enumerate(AXES):
                if k: b.reset()
                target=np.eye(3)[k]*TARGET
                r=b.run(target)
                row=summarize(r,variant,name,axis,target)
                rows.append(row)
                if name=='flat': np.savez_compressed(out/f'{name}-{variant}-{axis}.npz',**r)
            b.policy.close()
        print(name,'xyz',*(round(rows[-3+i][a],4) for i,a in enumerate(AXES)),
              'max lateral yaw',round(rows[-2]['peak_yaw_error'],4),flush=True)
    for variant in ('stock','scaled'):
        b=Bench(sdk,variant)
        for i,axis in enumerate(AXES):
            if i:b.reset()
            target=np.eye(3)[i]*TARGET
            r=b.run(target/SCALES)
            rows.append(summarize(r,variant,'policyUnits',axis,target))
        b.policy.close()
    save_rows(out/'paired.csv',rows)
    return rows

def other_cases(sdk,out,full):
    rows=[]
    for name,options,v,seconds in [
            ('flatFast',{},.40,6.),('reverse',{},-.15,6.),
            ('curb02',dict(obstacle=.02),.45,6.),('curb04',dict(obstacle=.04),.45,6.),
            ('curb06',dict(obstacle=.06),.45,6.),('curb08',dict(obstacle=.08),.45,6.),
            ('curb10',dict(obstacle=.10),.45,6.),('curb12',dict(obstacle=.12),.45,6.),
            ('curb04low',dict(obstacle=.04),.05,22.)]:
        if not full and name not in ('flatFast','curb04'): continue
        u=np.array([v,0.,0.])
        for variant in ('stock','assist'):
            b=Bench(sdk,variant,**options)
            r=b.run(u,seconds)
            row=summarize(r,variant,name,'x',u)
            row['cleared']=bool(row['x']>1.40 and row['min_z']>.25 and row['max_tilt']<.75)
            rows.append(row)
            if name in ('curb04','curb04low'):np.savez_compressed(out/f'{name}-{variant}.npz',**r)
            b.policy.close()
        print(name,'stock/assist x',round(rows[-2]['x'],3),round(rows[-1]['x'],3),
              'identical',rows[-2]['pose_sha']==rows[-1]['pose_sha'],flush=True)
    save_rows(out/'curbs.csv',rows)
    return rows

def transitions(sdk,out):
    sequences={}
    for i,name in enumerate(AXES):
        c=np.eye(3)[i]*TARGET
        sequences['repeat_'+name]=[(4.7,c),(3.,ZERO),(4.7,c),(3.,ZERO)]
    sequences['switch']=[(4.,c) for c in np.eye(3)*TARGET]+[(3.,ZERO)]
    sequences['handoff']=[(4.,[0.,.05,0.]),(4.,[.35,0.,0.]),(3.,ZERO)]
    sequences['mixed']=[(4.,[.20,.05,.10]),(4.,[0.,-.05,.1]),(3.,ZERO)]
    rows=[]
    for name,seq in sequences.items():
        commands=np.vstack([np.tile(np.array(c),(round(d/PERIOD),1)) for d,c in seq])
        for variant in ('stock','assist'):
            b=Bench(sdk,variant)
            r=b.run(lambda t:commands[round(t/PERIOD)],len(commands)*PERIOD)
            np.savez_compressed(out/f'{name}-{variant}.npz',**r)
            idx=0
            for j,(seconds,cmd) in enumerate(seq):
                n=round(seconds/PERIOD)
                k=idx+n
                p=r['xyh']
                t0=p[idx-1] if idx>0 else np.zeros(3)
                dx,dy,dtheta=p[k-1]-t0
                a,beta=math_cos_sin(t0[2])
                tail=p[k-1]-p[idx+25]
                rows.append(dict(case=name,variant=variant,segment=j+1,seconds=seconds,
                        xcmd=cmd[0],ycmd=cmd[1],wcmd=cmd[2],dx=dx*a+dy*beta,dy=dy*a-dx*beta,
                        dyaw=dtheta,post_half_s_m=norm(tail[:2]),post_half_s_rad=tail[2],
                        peak_speed=norm(r['vw'][idx:k,:2]).max(),
                        peak_spin=np.abs(r['vw'][idx:k,2]).max(),
                        min_z=r['qpos'][idx:k,2].min(),
                        peak_goal_change=np.max(abs(np.diff(r['goal'][max(0,idx-1):k],axis=0))),
                        active_s=(r['mode'][idx:k]>=0).sum()*PERIOD,
                        pose_sha=digest(r['qpos'][idx:k],r['qvel'][idx:k])))
                idx=k
            b.policy.close()
        print('checked',name,flush=True)
    save_rows(out/'transitions.csv',rows)
    return rows

def math_cos_sin(theta):
    return np.cos(theta),np.sin(theta)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('sdk')
    p.add_argument('--full',action='store_true')
    p.add_argument('--out',type=Path,default=ROOT/'build/traces')
    p.add_argument('--part',choices=['all','cases','other','transitions'],default='all')
    args=p.parse_args()
    sdk=package(args.sdk)
    out=args.out.resolve()
    out.mkdir(parents=True,exist_ok=True)
    if args.part in ('all','cases'):
        env=dict(sdk=REV,python=platform.python_version(),machine=platform.machine(),system=platform.system(),
                 mujoco=mj.__version__,numpy=np.__version__,onnxruntime=ort.__version__,
                 controller_sha=digest(*[np.frombuffer((ROOT/'include'/h).read_bytes(),dtype='uint8')
                     for h in ('precision_gait.hpp','calibration.hpp')]),full=args.full)
        (out/'env.json').write_text(json.dumps(env,indent=2)+'\n')
        cases(sdk,out,args.full)
    if args.part in ('all','other'): other_cases(sdk,out,args.full)
    if args.part in ('all','transitions'):transitions(sdk,out)
if __name__=='__main__':main()
