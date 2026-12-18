"""Independent sanity checks of measured rollouts and registry coverage."""
from pathlib import Path
import csv
import hashlib
import json
import sys
import numpy as np
ROOT = Path(__file__).resolve().parents[1]
def rows(path):
    with path.open() as f: return list(csv.DictReader(f))
def check(d):
    env=json.loads((d/'env.json').read_text())
    digest=hashlib.sha256()
    for file in ('precision_gait.hpp','calibration.hpp'):
        digest.update((ROOT/'include'/file).read_bytes())
    assert digest.hexdigest()==env['controller_sha'], 'Re-run after changing controller parameters'
    metrics=rows(d/'paired.csv')
    assert len(metrics)==(90 if env['full'] else 12)
    assert len({(x['case'],x['axis'],x['variant']) for x in metrics})==len(metrics)
    axes=['x','y','yaw']
    for k,axis in enumerate(axes):
        for variant in ['stock','assist']:
            rec=next(x for x in metrics if x['case']=='flat' and x['axis']==axis and x['variant']==variant)
            with np.load(d/f'flat-{variant}-{axis}.npz') as trace:
                assert trace['qpos'].shape==(500,23)
                assert trace['torque'].shape==(500,16)
                assert all(np.isfinite(x).all() for x in trace.values())
                assert np.allclose(trace['cmd'],np.eye(3)[k]*.05,atol=1.e-8)
                assert abs(float(rec[axis])-trace['xyh'][-1,k])<1.e-7
                assert abs(float(rec['rms_tau'])-np.sqrt(np.mean(trace['torque']**2)))<1.e-7
                assert (trace['mode']==(-1 if variant=='stock' else k)).all()
                if variant=='assist':
                    assert abs(trace['xyh'][-1,k]-.5)<.055, axis
                    assert float(rec['min_z'])>.32
                    if k>0:
                        assert (trace['clear'][100:].max(0)>.005).all()
                        assert (trace['contact'][100:]<2.).mean(0).min()>.06
        print('Recomputed and checked flat-ground pair:',axis)
    for row in metrics:
        if row['variant']=='stock':continue
        assert float(row['min_z'])>.30,(row['case'],row['axis'])
        assert float(row[row['axis']])>0.,(row['case'],row['axis'])
    print('Positive response and minimum simulated height checked for',len(metrics)//2,'paired low-speed tests')
    curbs=rows(d/'curbs.csv')
    fast=0
    for row in curbs:
        if row['variant']=='stock' or row['case']=='curb04low':continue
        baseline=next(y for y in curbs if y['variant']=='stock' and y['case']==row['case'])
        for key in ('action_sha','pose_sha'):
            assert row[key]==baseline[key],(row['case'],key)
        assert float(row['active_s'])==0
        fast+=1
    print('Exact match during unassisted tests:',fast)
    trans=rows(d/'transitions.csv')
    assert len(trans)==44
    for row in trans:
        if row['variant']!='assist':continue
        assert float(row['min_z'])>.30,row
        if row['case'].startswith('repeat_') and row['segment'] in ('2','4'):
            assert float(row['post_half_s_m'])<.025
            assert abs(float(row['post_half_s_rad']))<.025
        if row['case']=='mixed':
            match=next(x for x in trans if x['case']=='mixed' and x['variant']=='stock' and x['segment']==row['segment'])
            assert match['pose_sha']==row['pose_sha']
    print('Checked transition segments:',len(trans))
    if (d/'track.csv').exists():
        tr=rows(d/'track.csv')
        assert len(tr)==8
        entry=[x for x in tr if x['case']=='entry']
        assert len(entry)==2 and entry[0]['pose_sha']==entry[1]['pose_sha']
        print('Same trajectory on the official track entrance')
if __name__=='__main__':
    check(Path(sys.argv[1]) if len(sys.argv)>1 else ROOT/'build/traces')
