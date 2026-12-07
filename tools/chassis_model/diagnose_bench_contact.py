#!/usr/bin/env python3
"""Reproduce bench recontact and record geometry independently of the controller.

All extra geometry calculations use a separate MjData. The running simulation
is observed without forwarding, stepping, or changing its state.
"""
import os
os.environ.setdefault('MUJOCO_GL','egl')
os.environ.setdefault('MPLCONFIGDIR','/tmp/mplconfig_bench_contact')
import csv
import json
from pathlib import Path
import numpy as np
import mujoco
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from sim_balance import run_bench_standup,load_firmware_lqr_table

ROOT=Path(__file__).resolve().parent


class Probe:
    def __init__(self):
        self.rows=[]
        self.poses=[]
        self.contacts=[]
        self.model=None

    def __call__(self,m,d,t):
        if self.model is None:
            self.model=m
            self.preview=mujoco.MjData(m)
            self.bench=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_GEOM,'bench')
            self.body=mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,'base_link')
            self.base_geoms=[i for i in range(m.ngeom) if m.geom_bodyid[i]==self.body and m.geom_contype[i]]
            self.pitch=m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,'base_pitch')]
            self.z=m.jnt_qposadr[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,'base_z')]
        self.poses.append(d.qpos.copy())
        contacts=[]
        for ci in range(d.ncon):
            c=d.contact[ci]
            if self.bench not in (c.geom1,c.geom2): continue
            other=c.geom1 if c.geom2==self.bench else c.geom2
            wrench=np.zeros(6)
            mujoco.mj_contactForce(m,d,ci,wrench)
            contacts.append(dict(t=t,body=mujoco.mj_id2name(m,mujoco.mjtObj.mjOBJ_BODY,int(m.geom_bodyid[other])),
                                 force_N=float(wrench[0]),distance_m=float(c.dist),
                                 position=c.pos.tolist(),normal=c.frame[:3].tolist()))
        self.contacts.extend(contacts)
        p=self.preview
        p.qpos[:]=d.qpos
        mujoco.mj_kinematics(m,p)
        minimum=(1.,None,None)
        for geom in self.base_geoms:
            segment=np.zeros(6)
            distance=mujoco.mj_geomDistance(m,p,geom,self.bench,1.,segment)
            if distance<minimum[0]: minimum=(distance,geom,segment.copy())
        distance,geom,segment=minimum
        local=p.xmat[self.body].reshape(3,3).T@(segment[:3]-p.xpos[self.body])
        point_level=p.xpos[self.body]+local # yaw is separately logged, not assumed for distance.
        base_origin=p.xpos[self.body].copy()
        p.qpos[self.pitch]=0.
        mujoco.mj_kinematics(m,p)
        level_distance=min(mujoco.mj_geomDistance(m,p,g,self.bench,1.,None) for g in self.base_geoms)
        self.rows.append(dict(t=t,body_z=float(base_origin[2]),body_y=float(base_origin[1]),
            pitch_rad=float(d.qpos[self.pitch]),gap_m=float(distance),gap_if_pitch_zero_m=float(level_distance),
            closest_body_x=float(segment[0]),closest_body_y=float(segment[1]),closest_body_z=float(segment[2]),
            closest_bench_x=float(segment[3]),closest_bench_y=float(segment[4]),closest_bench_z=float(segment[5]),
            local_point_y=float(local[1]),local_point_z=float(local[2]),
            point_pitch_drop_m=float(point_level[2]-segment[2]),
            bench_force_N=sum(c['force_N'] for c in contacts if c['body']=='base_link')))


def event_summary(samples,probe):
    start=next(i for i,r in enumerate(samples) if r['phase']=='HANDOVER')
    # Group force episodes separated by <10 ms: don't count solver chatter as separate impacts.
    active=np.array([p['bench_force_N'] for p in probe.rows])
    armed=False
    clear=0
    hits=[]
    for i,(s,p) in enumerate(zip(samples,probe.rows)):
        clear=clear+1 if p['bench_force_N']<1. and s['wheel_ground_count']==2 else 0
        if clear>=20: armed=True
        if armed and p['bench_force_N']>5.: hits.append(i)
    groups=[]
    for i in hits:
        if not groups or i-groups[-1][-1]>10: groups.append([i])
        else: groups[-1].append(i)
    def record(i):
        s,p=samples[i],probe.rows[i]
        return dict(t=s['t'],phase=s['phase'],blend=s['blend'],pitch_deg=float(np.degrees(s['pitch'])),
                    height_mm=500*(s['height_l']+s['height_r']),height_ref_mm=500*(s['height_ref_l']+s['height_ref_r']),
                    body_z_mm=1000*p['body_z'],speed_mps=s['speed'],
                    force_N=p['bench_force_N'],gap_mm=1000*p['gap_m'],
                    gap_if_pitch_zero_mm=1000*p['gap_if_pitch_zero_m'],
                    point_pitch_drop_mm=1000*p['point_pitch_drop_m'],
                    contact_world_y_mm=1000*p['closest_body_y'],
                    contact_local_y_mm=1000*p['local_point_y'],
                    leg_forces_N=[s['force_l'],s['force_r']])
    events=[]
    for g in groups:
        peak=max(g,key=lambda i:active[i])
        events.append(dict(first=record(g[0]),peak=record(peak),end_s=samples[g[-1]]['t']))
    return dict(takeover=record(start),events=events,
                body_contacts=sorted(set(c['body'] for c in probe.contacts)),
                contact_points_at_peak=[c for c in probe.contacts
                    if events and abs(c['t']-max(events,key=lambda e:e['peak']['force_N'])['peak']['t'])<.0001])


def main():
    grid,k,ud,trim,_=load_firmware_lqr_table()
    j=json.loads((ROOT/'lqr_gain_diagnostic.json').read_text())
    jobs=[('current_C',grid,k,ud,trim),
          ('diagnostic_1ms',np.array(j['leg_length_grid_m']),np.array(j['K']),np.array(j['ud_wheel_then_hip']),None)]
    report={}
    fig,axes=plt.subplots(3,2,figsize=(14,10),sharex=True)
    for (name,gain_grid,gain,feedforward,pitch_trim),color in zip(jobs,('#1769aa','#d1495b')):
        samples=[];probe=Probe()
        run_bench_standup(gain,feedforward,gain_grid,bench_height=.100,
            init_left=(.147,np.radians(3.)),init_right=(.148,np.radians(-3.)),dur=4.,verbose=False,
            trajectory_out=samples,trim_pitch_tab=pitch_trim,snapshot_callback=probe)
        result=event_summary(samples,probe)
        report[name]=result
        np.savez_compressed(ROOT/f'bench_contact_{name}_poses.npz',qpos=np.array(probe.poses))
        joined=[dict(**s,**{'geometry_'+k:v for k,v in p.items() if k!='t'}) for s,p in zip(samples,probe.rows)]
        with (ROOT/f'bench_contact_{name}.csv').open('w',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(joined[0]))
            writer.writeheader();writer.writerows(joined)
        print(name,json.dumps(result,ensure_ascii=False),flush=True)
        t=np.array([s['t'] for s in samples])
        axes[0,0].plot(t,np.degrees([s['pitch'] for s in samples]),color=color,label=name)
        axes[0,1].plot(t,[500*(s['height_l']+s['height_r']) for s in samples],color=color,label=name+' actual')
        axes[0,1].plot(t,[500*(s['height_ref_l']+s['height_ref_r']) for s in samples],color=color,ls='--',alpha=.7)
        axes[1,0].plot(t,[p['gap_m']*1000 for p in probe.rows],color=color,label=name+' actual')
        axes[1,0].plot(t,[p['gap_if_pitch_zero_m']*1000 for p in probe.rows],color=color,ls='--',label=name+' pitch=0 pose')
        axes[1,1].plot(t,[p['bench_force_N'] for p in probe.rows],color=color,label=name)
        axes[2,0].plot(t,[p['body_z']*1000 for p in probe.rows],color=color)
        axes[2,1].plot(t,[s['speed'] for s in samples],color=color)
        for e in result['events']:
            for ax in axes.flat:ax.axvspan(e['first']['t'],e['end_s'],color=color,alpha=.09)
    for ax,title,ylabel in zip(axes.flat,('Pitch','Mean height: solid actual / dashed reference',
            'Body-to-bench gap: actual / zero-pitch pose','Body / bench normal force',
            'Body origin height','Body speed'),('deg','mm','mm','N','mm','m/s')):
        ax.set_title(title);ax.set_ylabel(ylabel);ax.set_xlim(.8,3.5);ax.grid(alpha=.2)
    axes[1,0].axhline(0.,color='black',lw=.8)
    axes[1,0].set_ylim(-1,20)
    axes[0,0].legend();axes[1,0].legend(fontsize=8)
    for ax in axes[-1,:]:ax.set_xlabel('Time (s)')
    fig.suptitle('Bench recontact: same controller, independently measured collision geometry')
    fig.tight_layout();fig.savefig(ROOT/'bench_contact_diagnosis.png',dpi=150);plt.close(fig)
    (ROOT/'bench_contact_diagnosis.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
