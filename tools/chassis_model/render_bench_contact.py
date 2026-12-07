#!/usr/bin/env python3
"""Render the captured rerun; show real poses and a clearly labelled geometry comparison."""
import os
os.environ.setdefault('MUJOCO_GL','egl')
import csv
import json
from pathlib import Path
import subprocess
import numpy as np
import mujoco
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).resolve().parent
WIDTH,HEIGHT=800,600
FONT='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
font=ImageFont.truetype(FONT,17)
small=ImageFont.truetype(FONT,15)
large=ImageFont.truetype(FONT,23)


def read_rows(name):
    with (ROOT/f'bench_contact_{name}.csv').open() as f:
        return [{k:(v if k in ('phase','base_on_bench') else float(v)) for k,v in r.items()}
                for r in csv.DictReader(f)]


def main():
    name='diagnostic_1ms'
    poses=np.load(ROOT/f'bench_contact_{name}_poses.npz')['qpos']
    rows=read_rows(name)
    report=json.loads((ROOT/'bench_contact_diagnosis.json').read_text())[name]
    m=mujoco.MjModel.from_xml_path('/tmp/bench_scene.xml')
    m.vis.global_.offwidth=WIDTH
    m.vis.global_.offheight=HEIGHT
    # Keep static scene and captured poses identical; visual-only colors aid reading.
    bench=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'bench')
    m.geom_rgba[bench]=[.20,.38,.54,.78]
    d=mujoco.MjData(m)
    pitch=m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,'base_pitch')]
    camera=mujoco.MjvCamera()
    camera.lookat[:]=[0.,.015,-.135]
    camera.distance=.90
    camera.azimuth=0.
    camera.elevation=-7.
    option=mujoco.MjvOption()
    renderer=mujoco.Renderer(m,height=HEIGHT,width=WIDTH)

    def frame(i,level=False):
        r=rows[i]
        d.qpos[:]=poses[i]
        if level:d.qpos[pitch]=0.
        mujoco.mj_forward(m,d)
        renderer.update_scene(d,camera=camera,scene_option=option)
        contact=r['geometry_bench_force_N']>5. and not level
        if contact:
            # Highlight the nearest body/bench point from the independent geometry probe.
            pos=np.array([r['geometry_closest_body_x'],r['geometry_closest_body_y'],r['geometry_closest_body_z']])
            idx=renderer.scene.ngeom
            mujoco.mjv_initGeom(renderer.scene.geoms[idx],mujoco.mjtGeom.mjGEOM_SPHERE,
                np.array([.006,.006,.006]),pos,np.eye(3).ravel(),np.array([1.,.04,.03,1.]))
            renderer.scene.ngeom+=1
        a=Image.fromarray(renderer.render())
        draw=ImageDraw.Draw(a,'RGBA')
        draw.rectangle((0,0,WIDTH,112),fill=(255,255,255,235))
        title='Frozen pose with pitch set to zero' if level else 'Rerun: 1 ms diagnostic K + new C handover'
        draw.text((12,7),title,font=font,fill='black')
        draw.text((12,34),f"t = {r['t']:.3f} s    pitch = {0. if level else np.degrees(r['pitch']):+.2f} deg    blend = {r['blend']:.2f}",font=font,fill='black')
        gap=r['geometry_gap_if_pitch_zero_m'] if level else r['geometry_gap_m']
        draw.text((12,60),f"Body / bench gap = {1000*gap:+.2f} mm    mean leg height = {500*(r['height_l']+r['height_r']):.1f} mm",font=font,fill='black')
        label='Geometry comparison only; no dynamics rerun' if level else f"Bench normal force = {r['geometry_bench_force_N']:.1f} N"+('   CONTACT' if contact else '')
        draw.text((12,86),label,font=small,fill=(200,15,10) if contact else 'black')
        draw.rectangle((0,HEIGHT-48,WIDTH,HEIGHT),fill=(255,255,255,235))
        draw.text((12,HEIGHT-42),'Planar MuJoCo replay; diagnostic gains are not approved for firmware.',font=small,fill='black')
        draw.text((12,HEIGHT-22),'Red marker: body underside contacting bench edge. Playback: 5x slower.',font=small,fill='black')
        return a

    out=ROOT/'bench_contact_slowmotion.mp4'
    command=['ffmpeg','-hide_banner','-loglevel','error','-y','-f','rawvideo','-pix_fmt','rgb24',
             '-s',f'{WIDTH}x{HEIGHT}','-r','20','-i','-','-an','-c:v','libx264','-preset','fast',
             '-crf','22','-pix_fmt','yuv420p','-movflags','+faststart',str(out)]
    process=subprocess.Popen(command,stdin=subprocess.PIPE)
    # 200 frames cover 2 s of simulation and 10 s of playback.
    for i in range(1200,3201,10):
        process.stdin.write(frame(i).tobytes())
    process.stdin.close()
    if process.wait()!=0:raise RuntimeError('ffmpeg encoding failed')
    event=report['events'][0]
    stamps=[report['takeover']['t'],event['first']['t'],event['peak']['t']]
    collage=Image.new('RGB',(WIDTH*2,HEIGHT*3+40),'white')
    draw=ImageDraw.Draw(collage)
    draw.text((12,7),'Actual simulation pose',font=large,fill='black')
    draw.text((WIDTH+12,7),'Same position, pitch = 0 (geometry comparison)',font=large,fill='black')
    for j,t in enumerate(stamps):
        i=int(round(t*1000))
        collage.paste(frame(i),(0,40+j*HEIGHT))
        collage.paste(frame(i,True),(WIDTH,40+j*HEIGHT))
    collage.save(ROOT/'bench_contact_frames.png')
    renderer.close()
    print(out,flush=True)


if __name__=='__main__':main()
