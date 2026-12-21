"""Fresh paired checks for S10. No transport, firmware, or robot calls."""
from pathlib import Path
import os, sys, json, hashlib, time, math, argparse
import numpy as np
from unittest.mock import patch
here=Path(__file__).resolve().parent
def sha(b):return hashlib.sha256(b).hexdigest()
def run(bench,sdk,c,mode):
 a=c['axis'];kind=c['kind'];dur=c['dur'];pre=c.get('pre',0);gap=c.get('gap',0);i=pre+gap
 iscurb=kind=='curb';trail=0 if iscurb else 120
 vel=c.get('speed',.05)
 z=np.eye(3)[a]*vel
 u=np.zeros((i+dur+trail,3))
 u[:pre]=z;u[i:i+dur]=z
 if kind=='exit':
  u[dur:]=dict(zero=0,normal=[.45,0,0],reverse=-z,diagonal=[.05,.05,0])[c['after']]
 s=bench.Bench(sdk,mode,obstacle=c.get('mm',0)/1000,**c['opts'])
 try:
  origin=s.d.qpos[:2].copy()
  heading=bench.yaw(s.d.qpos)
  step=bench.mj.mj_step
  tau=np.empty((len(u)*20,16),dtype=np.float64)
  rear=np.empty(len(u))
  j=0
  def measure(m,d):
   nonlocal j
   step(m,d);tau[j]=d.qfrc_actuator[6:22]
   if iscurb and j%20==19:rear[j//20]=min(d.xpos[s.wh[2:],0])
   j+=1
  with patch.object(bench.mj,'mj_step',measure):
   r=s.run(lambda t:u[round(t/.02)],.02*len(u))
  assert len(tau)==j and np.array_equal(tau[19::20],r['torque'])
  assert np.isfinite(tau).all() and all(np.isfinite(arr).all() for arr in r.values())
 finally:s.policy.close()
 start=np.r_[origin,heading]
 q=r['qpos']
 w=np.vstack([start,np.c_[q[:,:2],np.zeros(len(q))]])
 w[1:,2]=np.unwrap(np.r_[heading,[bench.yaw(x) for x in q]])[1:]
 pos=w[i:i+dur+1]-w[i]
 h=w[i,2];cos=math.cos(h);sin=math.sin(h)
 pos[:,:2]=pos[:,:2]@np.array([[cos,-sin],[sin,cos]])
 if i==0:np.testing.assert_allclose(r['xyh'][:dur],pos[1:],rtol=0,atol=2e-13)
 t=pos[:,a]
 offaxis=abs(pos[:,1-a]) if a!=2 else np.linalg.norm(pos[:,:2],axis=1)
 err=t-vel*np.arange(len(t))*.02
 tilt=np.arccos(np.clip(1.-2.*(q[:,4]**2+q[:,5]**2),-1.,1.))
 stable=bool(q[:,2].min()>.25 and tilt.max()<.75)
 seg=slice(i,i+dur); torque=tau[20*i:20*(i+dur)]
 r0=dict(id=c['id'],axis=a,kind=kind,tag=c['tag'],stable=stable,z_min=q[:,2].min(),tilt_deg=np.degrees(tilt.max()),
    actual=t[-1],intended=vel*dur*.02,err=err[-1],peak_err=abs(err).max(),offmax=offaxis.max(),
    heading_deviation=abs(pos[:,2]-(a==2)*vel*.02*np.arange(len(pos))).max(),
    active=float(np.mean(r['mode'][seg]==a)),rms=np.sqrt((torque**2).mean(axis=0)).tolist(),peak=abs(torque).max(axis=0).tolist(),
    min_lift=r['clear'][seg].max(axis=0).min(),step=abs(np.diff(r['goal'][seg][:,bench.J],axis=0)).max(),
    roll=sha(q.tobytes()),ctrl=sha(r['goal'].tobytes()+r['wheel'].tobytes()),load=sha(torque.tobytes()))
 for n in (10,50):
  speed=(t[n:]-t[:-n])/(.02*n)
  r0['worst'+str(n)]=speed.min()
  r0['nonpos'+str(n)]=int((speed<=0).sum())
  r0['after1s'+str(n)]=speed[50:].min()
 if iscurb:
  r0.update(clear=bool(stable and (rear[-25:]>1.13).all()),rear=rear[-25:].min(),mm=c['mm'],speed=vel)
 else:
  i2=i+dur
  a2=r['mode'][i2:]
  r0.update(exit=c.get('after','zero'),settle_mm=1000*np.linalg.norm(w[-1,:2]-w[-26,:2]),settle_deg=np.degrees(abs(w[-1,2]-w[-26,2])),
    release=int(np.flatnonzero(a2>=0)[-1]+1) if (a2>=0).any() else 0,
    exit_peak=abs(tau[20*i2:]).max(),exit_step=abs(np.diff(r['goal'][i2-1:i2+40,:][:,bench.J],axis=0)).max(),
    after_m=np.linalg.norm(w[-1,:2]-w[i2,:2]))
 return r0
def main():
 p=argparse.ArgumentParser()
 p.add_argument('root',type=Path);p.add_argument('name');p.add_argument('--stock',action='store_true')
 p.add_argument('--part',type=int,default=0);p.add_argument('--parts',type=int,default=1)
 args=p.parse_args();root=args.root.resolve();mode='stock' if args.stock else 'assist'
 sys.path.insert(0,str(root/'eval'));import bench
 assert bench.ROOT==root and (bench.PERIOD,bench.DECIMATION,bench.DT)==(.02,20,.001)
 sdk=bench.package(Path(os.environ['B'])/'sprint/vendor-sdk')
 data=(here/'spec.json').read_bytes();digest=sha(data)
 assert digest==(here/'spec.sha256').read_text().split()[0]
 cases=json.loads(data)['cases']
 head=dict(spec=digest,runner=sha(Path(__file__).read_bytes()),bench=sha((root/'eval/bench.py').read_bytes()),mode=mode,
   src=sha(b''.join((root/'include'/k).read_bytes() for k in ['precision_gait.hpp','calibration.hpp'])),dll=sha((root/'build'/(mode+'.so')).read_bytes()))
 out=here/args.name;out.mkdir(exist_ok=True)
 meta=out/'meta.json'
 if meta.exists():assert json.loads(meta.read_text())==head
 else:meta.write_text(json.dumps(head,indent=1))
 start=time.monotonic()
 for c in cases:
  if c['id']%args.parts!=args.part:continue
  name=out/('%03d.json'%c['id'])
  if name.exists():
   assert json.loads(name.read_text())['id']==c['id'];continue
  result=run(bench,sdk,c,mode)
  txt=json.dumps(result,allow_nan=False)
  with name.open('x') as fp:fp.write(txt+'\n')
  if c['id']<6 or c['id']%10==0 or c['id']>419:print(args.name,c['id'],round(time.monotonic()-start,1),round(result['actual'],5),result['stable'],flush=True)
if __name__=='__main__':main()
