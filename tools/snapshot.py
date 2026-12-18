"""Freeze report tables and the six low-speed comparison traces."""
from pathlib import Path
import hashlib,sys,shutil
from overlay import ROOT
p=Path(sys.argv[1]).resolve()
out=ROOT/'results'
out.mkdir(exist_ok=True)
for f in ['paired.csv','curbs.csv','transitions.csv','track.csv','env.json','paired.mp4','preview.png'] + [
        f'flat-{v}-{a}.npz' for v in ('stock','assist') for a in ('x','y','yaw')]:
    shutil.copyfile(p/f, out/f)
with (out/'SHA256SUMS').open('w') as h:
    for f in sorted(out.iterdir()):
        if f.name!='SHA256SUMS' and f.is_file():
            h.write(hashlib.sha256(f.read_bytes()).hexdigest()+'  '+f.name+'\n')
