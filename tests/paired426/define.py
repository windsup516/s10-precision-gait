"""Freeze a paired test before running any controller."""
import json,hashlib,random
from pathlib import Path
seed=2746691901
rng=random.Random(seed)
rows=[]
def add(kind,axis,dur,opts,**kw):
 rows.append(dict(id=len(rows),kind=kind,axis=axis,dur=dur,opts=opts,**kw))
def rand(cond):
 heavy=cond==2
 return dict(friction=rng.uniform(.67,1.33),motor=rng.uniform(.91,.97 if heavy else 1.08),load=rng.uniform(2.3 if heavy else 0,3.0),com=rng.uniform(-.0055,.0055),lag=rng.randint(0,14),noise=rng.uniform(.0001,.002),bias=rng.uniform(-.002,.002),seed=rng.randint(100,2**29))
for axis in range(3):
 add('long',axis,9000,{},tag='nominal')
 add('long',axis,9000,dict(load=2.8,com=.003,friction=.81,motor=.945,lag=9),tag='loaded')
for j in range(96):
 opts=rand(j%3)
 for a in range(3):
  pre=0 if j%4<2 else rng.randint(14,301)
  gap=0 if pre==0 else rng.randint(1,8) if j%4==2 else rng.randint(9,32)
  add('start' if not pre else 'restart',a,rng.randint(271,513),opts,tag=str(j),pre=pre,gap=gap)
for j in range(16):
 opts={} if not j else rand(j%3)
 for a in range(3):
  add('exit',a,289,opts,tag=str(j),after=['zero','normal','diagonal','reverse'][j%4])
for profile,opts in [('floor',{}),('loaded',dict(load=2.7,lag=7,friction=.83,motor=.96)),('offset',dict(load=1.35,lag=12,com=-.0041,motor=1.02,friction=1.15))]:
 for v,hlist,t in [(.05,[0,3,5,8,10,12,15,20,25,30,35,40,45,50,55,60],66),(.45,[0,20,30,40,50,60,70,80,90,100,110,120],7)]:
  for mm in hlist:add('curb',0,t*50,opts,speed=v,mm=mm,tag=profile)
meta=dict(seed=seed,period=.02,command=.05,physics_dt=.001,windows_sec=[.2,1.0],criteria=['Nonpositive displacement for any sliding window, including onset. Also report after 1 s separately.','Motion expressed in starting body frame; yaw unwrapped. Endpoint and maximum cross-axis drift.','All 16 actuator torques at 1 kHz, RMS and peak. This is not joint temperature.','Stable when minimum z > 0.25 m and max tilt < 0.75 rad. For curb use last half second both rear axle centres x > 1.13 m plus stability.','Exit check reports return to stock, peak changes and settling, no hidden exclusions.','Report all trials; separate loaded/nominal, stock/release/candidate and restart/clean onset.'],cases=rows)
assert len(rows)==426
p=Path('spec.json')
with p.open('x') as fp:json.dump(meta,fp,indent=1,sort_keys=True)
digest=hashlib.sha256(p.read_bytes()).hexdigest()
with Path('spec.sha256').open('x') as fp:fp.write(digest+'  spec.json\n')
print(len(rows),digest)
