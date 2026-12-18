"""Offline, paired rollouts through the upstream C++ runner. No ROS transport."""
from pathlib import Path
import argparse
import ctypes as ct
import math
import sys
import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'tools'))
from overlay import package

DT = .001
DECIMATION = 20
PERIOD = DT * DECIMATION
ZERO = np.zeros(3, dtype=np.float64)
SCALES = np.array([1.5,.5,.6])
HOME = np.array([.05,-.35,.65,0,-.05,-.35,.65,0,.05,.35,-.65,0,-.05,.35,-.65,0])
LEG = ('fl','fr','hl','hr')
J = np.array([0,1,2,4,5,6,8,9,10,12,13,14])
W = np.array([3,7,11,15])

class Policy:
    def __init__(self, sdk, variant):
        if variant not in ('stock','assist','scaled'):
            raise ValueError(variant)
        self.lib = ct.CDLL(str(ROOT/'build'/(variant+'.so')))
        self.lib.create_policy.argtypes = [ct.c_char_p]
        self.lib.create_policy.restype = ct.c_void_p
        self.lib.reset_policy.argtypes = self.lib.destroy_policy.argtypes = [ct.c_void_p]
        self.lib.reset_policy.restype = self.lib.destroy_policy.restype = None
        self.lib.policy_step.argtypes = [ct.c_void_p]*5
        self.lib.policy_step.restype = ct.c_int
        self.instance = self.lib.create_policy(bytes(sdk/'policy/policy.onnx'))
        if not self.instance:
            raise RuntimeError('Failed to instantiate the SDK policy runner')
        self.output = np.empty((5,16),dtype=np.float64)
        self.step = self.lib.policy_step
    def reset(self):
        self.lib.reset_policy(self.instance)
    def close(self):
        if self.instance is not None:
            self.lib.destroy_policy(self.instance)
            self.instance = None
    def __del__(self):
        if getattr(self,'instance',None) is not None:
            self.close()
    def act(self, q, dq, command):
        u = np.ascontiguousarray(command,dtype=np.float64)
        if u.shape!=(3,) or q.shape!=(23,) or dq.shape!=(22,):
            raise ValueError('Expected a three-axis command and the original floating-base S10')
        if q.dtype != np.float64 or dq.dtype != np.float64 or not q.flags.c_contiguous or not dq.flags.c_contiguous:
            raise ValueError('Expected contiguous float64 joint arrays')
        mode = self.step(self.instance,q.ctypes.data,dq.ctypes.data,u.ctypes.data,self.output.ctypes.data)
        if mode < -1 or not np.isfinite(self.output).all():
            raise RuntimeError('Invalid policy step')
        return mode,self.output

def make_world(sdk, friction=1.,load=0.,obstacle=0.,bank=0.,track=False,frictionloss=0.,com=0.):
    base = sdk/'S10_description/s10_mjcf/mjcf'
    if track:
        m = mj.MjModel.from_xml_path(str(base/'S10_track.xml'))
    elif not (obstacle or bank):
        m = mj.MjModel.from_xml_path(str(base/'S10.xml'))
    else:
        root = ET.parse(base/'S10.xml').getroot()
        root.find('compiler').set('meshdir',str((base/'../meshes').resolve())+'/')
        w = root.find('worldbody')
        if obstacle:
            ET.SubElement(w,'geom',name='curb',type='box',size=f'.08 2 {obstacle*.5}',pos=f'.96 0 {obstacle*.5}')
        if bank:
            w.find('geom[@name="floor"]').set('euler',f'{bank} 0 0')
        m = mj.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'))
    if (m.nq,m.nu,m.nv)!=((30,16,28) if track else (23,16,22)):
        raise RuntimeError('Unexpected MJCF layout')
    for i in range(16):
        assert m.joint(i+1).name == m.actuator(i).name
    m.opt.timestep = DT
    if friction!=1.: m.geom_friction[:,0] = friction
    if frictionloss: m.dof_frictionloss[6:][W] = frictionloss
    if load or com:
        k = m.body('base_link').id
        m.body_mass[k] += load
        m.body_ipos[k,1] += com
        mj.mj_setConst(m,mj.MjData(m))
    return m

def yaw(q):
    w,x,y,z = q[3:7]
    return math.atan2(2*(w*z+x*y),1-2*(z*z+y*y))

class Bench:
    def __init__(self, sdk, variant, motor=1., lag=0, bias=0., noise=0., seed=12, **opts):
        self.m = make_world(sdk,**opts)
        self.d = mj.MjData(self.m)
        self.policy = Policy(sdk,variant)
        self.wh = np.array([self.m.body(s+'_wheel').id for s in LEG])
        # All non-visual collision geoms belonging to the four wheels.
        self.index = {i:k for k,b in enumerate(self.wh)
                      for i in range(self.m.ngeom)
                      if self.m.geom_bodyid[i]==b and self.m.geom_contype[i]}
        assert set(self.index.values())==set(range(4))
        self.motor,self.lag,self.bias,self.noise = motor,lag,bias,noise
        if not (0<=lag<=DECIMATION):
            raise ValueError('Delay in integer milliseconds must be in [0,20]')
        self.seed = seed
        self.track = opts.get('track',False)
        self.prev = np.zeros((5,16))
        self.wrench = np.zeros(6)
        self.jac = np.empty((3,self.m.nv))
        self.reset()
    def reset(self, seconds=4.):
        self.rng = np.random.default_rng(self.seed)
        self.policy.reset()
        self.prev.fill(0.)
        mj.mj_resetData(self.m,self.d)
        self.d.qpos[2] = .43
        if self.track: self.d.qpos[1] = -2.5
        self.d.qpos[7:23] = HOME
        mj.mj_forward(self.m,self.d)
        for _ in range(round(seconds/PERIOD)):
            self.tick(ZERO)
        return self
    def tick(self,u):
        d = self.d
        vel = d.qvel
        if self.noise or self.bias:
            vel = vel.copy()
            if self.noise: vel[3:6] += self.rng.normal(0.,self.noise,3)
            vel[5] += self.bias
        mode,output = self.policy.act(d.qpos[:23],vel[:22],u)
        pos = d.qpos[7:23]
        rate = d.qvel[6:22]
        for i in range(DECIMATION):
            target,speed,kp,kd,ff = self.prev if i<self.lag else output
            d.ctrl[:] = self.motor*(kp*(target-pos)+kd*(speed-rate)+ff)
            mj.mj_step(self.m,d)
        if self.lag: self.prev[:] = output
        return mode
    def contacts(self):
        d = self.d
        load = np.zeros(4)
        slip = np.zeros(4)
        for i,c in enumerate(d.contact):
            a,b = c.geom
            k = self.index.get(a,self.index.get(b,-1))
            if k<0: continue
            mj.mj_contactForce(self.m,d,i,self.wrench)
            f = self.wrench[0]
            if f<=0: continue
            # Project the wheel axle into the tangent plane before measuring
            # loaded sideways slip. The ground is stationary in our scenarios.
            body = self.wh[k]
            mj.mj_jac(self.m,d,self.jac,None,c.pos,body)
            axis = d.xmat[body].reshape(3,3)[:,1]
            normal = c.frame[:3]
            tangent = axis - (axis@normal)*normal
            tangent /= max(1.e-9,np.linalg.norm(tangent))
            slip[k] += abs(tangent@(self.jac@d.qvel))*f
            load[k] += f
        return load,slip
    def run(self,command,seconds=10.):
        n = round(seconds/PERIOD)
        d = self.d
        origin = d.qpos[:3].copy()
        angle = yaw(d.qpos)
        r = {k:np.empty((n,w)) for k,w in
            [('qpos',23),('qvel',22),('xyh',3),('cmd',3),('vw',3),('torque',16),
             ('goal',16),('wheel',4),('contact',4),('slip',4),('clear',4)]}
        r['mode'] = np.empty(n,dtype=int)
        r['time'] = PERIOD*np.arange(1,n+1)
        for i in range(n):
            u = command(i*PERIOD) if callable(command) else command
            r['mode'][i] = self.tick(u)
            r['cmd'][i] = u
            r['qpos'][i] = d.qpos[:23]
            r['qvel'][i] = d.qvel[:22]
            a = yaw(d.qpos)
            x,y = d.qvel[:2]
            r['vw'][i] = (x*math.cos(a)+y*math.sin(a),-x*math.sin(a)+y*math.cos(a),d.qvel[5])
            r['xyh'][i] = d.qpos[0]-origin[0],d.qpos[1]-origin[1],a-angle
            r['torque'][i] = d.qfrc_actuator[6:22]
            r['goal'][i] = self.policy.output[0]
            r['wheel'][i] = self.policy.output[1,W]
            r['contact'][i],r['slip'][i] = self.contacts()
            # Lowest point on a cambered cylinder, relative to z=0.
            vertical = d.xmat[self.wh,7]
            r['clear'][i] = d.xpos[self.wh,2]-.081*np.sqrt(np.maximum(0.,1.-vertical**2))-.0185*np.abs(vertical)
        r['xyh'][:,2] = np.unwrap(r['xyh'][:,2])
        a,b = math.cos(angle),math.sin(angle)
        r['xyh'][:,:2] = r['xyh'][:,:2] @ np.array([[a,-b],[b,a]])
        if not np.isfinite(r['qpos']).all():
            raise RuntimeError('Invalid model pose')
        return r

if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('sdk')
    args=p.parse_args()
    np.set_printoptions(precision=4,suppress=True)
    sdk=package(args.sdk)
    for variant in ('stock','assist','scaled'):
        b = Bench(sdk,variant)
        for i in range(3):
            b.reset()
            cmd = np.eye(3)[i]*.05
            r = b.run(cmd/SCALES if variant=='scaled' else cmd)
            print(variant,i,r['xyh'][-1], 'modes',np.unique(r['mode']),
                  'max yaw error',round(max(abs(r['xyh'][:,2]-r['time']*cmd[2])),4),
                  'clearance',r['clear'].max(0),'air',(r['contact']<2).mean(0), flush=True)
        b.policy.close()
