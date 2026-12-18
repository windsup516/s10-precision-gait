"""Render paired MuJoCo traces at true speed. Requires Pillow and ffmpeg."""
import argparse
import math
import os
import subprocess
from pathlib import Path
import numpy as np
import mujoco as mj
from PIL import Image, ImageDraw, ImageFont
from bench import package, ROOT, PERIOD
W,H=1280,720
BG='#0B1521'
WHITE='#F3F8FD'
GRAY='#9BADC0'
BLUE='#9DCCFF'
ACCENT='#4EE9BC'
GOLD='#FFCC76'
FONT_PATH=next((p for p in [os.environ.get('REPLAY_FONT',''),'/System/Library/Fonts/Supplemental/Arial.ttf',
    '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf','/usr/share/fonts/truetype/liberation2/LiberationSans-Regular.ttf'] if p and Path(p).is_file()),None)
def font(size):
    return ImageFont.truetype(FONT_PATH,size) if FONT_PATH else ImageFont.load_default(size)
F14,F16,F18,F22,F25,F32=[font(n) for n in (14,16,18,22,25,32)]
def write(draw,xy,text,fill=WHITE,f=F18,anchor='la'):
    draw.text(xy,text,fill=fill,font=f,anchor=anchor)
def paint(sdk,folder,out,still=False):
    width,height=602,352
    model=mj.MjModel.from_xml_path(str(sdk/'S10_description/s10_mjcf/mjcf/S10.xml'))
    model.vis.global_.offwidth=width
    model.vis.global_.offheight=height
    model.vis.quality.offsamples=2
    model.vis.headlight.ambient[:]=[.53,.53,.56]
    opt=mj.MjvOption()
    opt.geomgroup[1]=0
    data=mj.MjData(model)
    cam=mj.MjvCamera()
    cam.distance=1.68
    cam.elevation=-24
    frames=0
    if not still:
        proc=subprocess.Popen(['ffmpeg','-nostdin','-loglevel','error','-y','-f','rawvideo',
                    '-pix_fmt','rgb24','-s',f'{W}x{H}','-r','25','-i','pipe:0','-an','-vcodec','libx264',
                    '-threads','2','-preset','veryfast','-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(out)],
                    stdin=subprocess.PIPE)
    with mj.Renderer(model,height=height,width=width) as ren:
        for k,(label,key,unit) in enumerate([('Forward','x','m'),('Side step','y','m'),('Turn','yaw','rad')]):
            if still and k!=1:continue
            trace=[]
            for variant in ('stock','assist'):
                with np.load(folder/f'flat-{variant}-{key}.npz') as a:
                    trace.append({p:a[p] for p in ('qpos','xyh','time','contact','clear')})
            cam.azimuth=[92.,176.,134.][k]
            cam.lookat[:]=[[.12,0,.24],[-.045,.17,.24],[-.08,.00,.24]][k]
            for n in ([359] if still else range(1,500,2)):
                im=Image.new('RGB',(W,H),BG)
                d=ImageDraw.Draw(im)
                t=trace[0]['time'][n]
                write(d,(30,21),'S10   /   '+label,WHITE,F32)
                write(d,(30,64),'Paired MuJoCo replay     +0.05 '+unit+'/s     1x speed     Fixed camera',GRAY,F18)
                write(d,(1247,23),f'{t:05.2f} s   /   10.00 s',WHITE,F25,'ra')
                write(d,(1247,64),f'Target now    {t*.05:.3f} {unit}',GOLD,F18,'ra')
                for j,r in enumerate(trace):
                    left=28+j*622
                    ink=[BLUE,ACCENT][j]
                    d.rounded_rectangle((left,98,left+602,468),radius=8,fill='#17283B')
                    data.qpos[:]=r['qpos'][n]
                    mj.mj_forward(model,data)
                    ren.update_scene(data,camera=cam,scene_option=opt)
                    im.paste(Image.fromarray(ren.render()),(left,108))
                    d.rectangle((left,103,left+601,107),fill=ink)
                    write(d,(left,476),['Stock SDK','Precision assist'][j],ink,F22)
                    write(d,(left+600,476),f'{r["xyh"][n,k]:+.3f} {unit}',WHITE,F25,'ra')
                    write(d,(left,511),'Wheel load > 2 N',GRAY,F16)
                    for l,leg in enumerate(('FL','FR','HL','HR')):
                        x=left+149+62*l
                        load=r['contact'][n,l]
                        d.ellipse((x,515,x+10,525),fill=ink if load>2 else '#42516A')
                        write(d,(x+17,511),leg,WHITE,F16)
                    if k==1:
                        write(d,(left+600,511),f'Yaw   {math.degrees(r["xyh"][n,2]):+.2f} deg',GRAY,F16,'ra')
                    else:
                        write(d,(left+600,511),f'Side   {r["xyh"][n,1]:+.3f} m',GRAY,F16,'ra')
                    xx=lambda sec:left+sec*60.
                    yy=lambda value:651-165.*value
                    for val in [0.,.25,.5]:d.line((left,yy(val),left+600,yy(val)),fill='#20344B')
                    for l in range(0,60,2):
                        d.line((xx(l/6),yy(l/120),xx((l+1)/6),yy((l+1)/120)),fill=GOLD,width=2)
                    coords=[(xx(a),yy(b)) for a,b in zip(r['time'][:n+1],r['xyh'][:n+1,k])]
                    d.line(coords,fill=ink,width=3)
                    x,y=coords[-1]
                    d.ellipse((x-4,y-4,x+4,y+4),fill=ink)
                    write(d,(left,679),'0 s',GRAY,F14)
                    write(d,(left+600,679),'10 s',GRAY,F14,'ra')
                    write(d,(left+305,678),'Dashed reference    /    measured position',GRAY,F14,'ma')
                if still:im.save(out)
                else:proc.stdin.write(im.tobytes())
                frames+=1
            print('Rendered',key,frames,flush=True)
    if not still:
        proc.stdin.close()
        if proc.wait()!=0:raise RuntimeError('ffmpeg failed')
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('sdk')
    p.add_argument('traces',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('--still',action='store_true')
    a=p.parse_args()
    paint(package(a.sdk),a.traces,a.output,a.still)
