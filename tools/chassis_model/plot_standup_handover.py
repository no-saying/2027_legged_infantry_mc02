#!/usr/bin/env python3
"""Compare legacy handover, the new C handover, and the 1 ms diagnostic gains.

The handover executes actual C; the rest of the simulator is a manual Python port.
PASS requires the final two seconds to meet pose, height, speed and support limits.
"""
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/mplconfig_standup')

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from sim_balance import load_firmware_lqr_table, run_bench_standup


def run_case(K, ud, grid, trim_pitch, mode):
    samples=[]
    passed=run_bench_standup(
        K,ud,grid,bench_height=.100,
        init_left=(.147,np.radians(3.)),init_right=(.148,np.radians(-3.)),
        dur=10.,verbose=False,trim_pitch_tab=trim_pitch,
        trajectory_out=samples,handover_mode=mode)
    return samples,passed


def metrics(samples, passed):
    tail=[r for r in samples if r['t']>=samples[-1]['t']-2.]
    start=next((r for r in samples if r['phase'] in ('HANDOVER','LQR_BAL')),None)
    # A real recontact needs force; a zero-force MuJoCo contact record is insufficient.
    released=False
    clear_ticks=0
    recontacts=0
    was_hit=False
    recontact_max=0.
    for row in samples:
        clear_ticks=clear_ticks+1 if row['bench_normal']<1. and row['wheel_ground_count']==2 else 0
        if clear_ticks>=20:
            released=True
        hit=released and row['bench_normal']>5.
        if hit:
            recontact_max=max(recontact_max,row['bench_normal'])
            if not was_hit:
                recontacts+=1
        was_hit=hit
    return dict(
        passed=bool(passed), simulated_until_s=samples[-1]['t'],
        settled_tail_passed=bool(len(tail)>=2000 and all(
            r['phase']=='LQR_BAL' and r['wheel_ground_count']==2 and r['bench_normal']<1.
            and abs(r['pitch'])<.15 and abs(r['swing_l'])<.15 and abs(r['swing_r'])<.15
            and abs(r['speed'])<.10 and abs(r['height_l']-.190)<.005
            and abs(r['height_r']-.190)<.005 for r in tail)),
        handover_no_recontact_passed=bool(released and recontact_max<=5.),
        takeover_s=start['t'] if start else None,
        takeover_lengths_m=[start['leg_l'],start['leg_r']] if start else None,
        takeover_wheel_loads_N=[start['normal_load_l'],start['normal_load_r']] if start else None,
        recontacts_after_20ms_release=recontacts, recontact_peak_N=recontact_max,
        tail_pitch_max_deg=float(np.degrees(max(abs(r['pitch']) for r in tail))),
        tail_swing_max_deg=float(np.degrees(max(max(abs(r['swing_l']),abs(r['swing_r'])) for r in tail))),
        tail_speed_max_mps=max(abs(r['speed']) for r in tail),
        tail_height_range_mm=[1000*min(min(r['height_l'],r['height_r']) for r in tail),
                              1000*max(max(r['height_l'],r['height_r']) for r in tail)],
        tail_both_wheel_fraction=float(np.mean([r['wheel_ground_count']==2 for r in tail])))


def main():
    root=Path(__file__).resolve().parent
    grid,K,ud,trim_pitch,_=load_firmware_lqr_table()
    jobs=[('legacy_C','Legacy handover / current C gains',K,ud,grid,trim_pitch,'legacy'),
          ('new_C','New C handover / current C gains',K,ud,grid,trim_pitch,'firmware')]
    diagnostic=json.loads((root/'lqr_gain_diagnostic.json').read_text())
    jobs.append(('new_1ms','New C handover / 1 ms diagnostic gains',
                 np.array(diagnostic['K']),np.array(diagnostic['ud_wheel_then_hip']),
                 np.array(diagnostic['leg_length_grid_m']),None,'firmware'))
    cases=[]
    report={'diagnostic_status':diagnostic['status'],
            'control_period_s':diagnostic['control_period_s'],
            'diagnostic_valid_rows':sum(diagnostic['equilibrium_valid']),
            'limitations':'Planar MuJoCo; ideal base state; handover is C, other control loops are Python ports; no motor/CAN delays.',
            'cases':{}}
    for key,label,gain,feedforward,lengths,trim,mode in jobs:
        samples,passed=run_case(gain,feedforward,lengths,trim,mode)
        cases.append((key,label,samples))
        report['cases'][key]=metrics(samples,passed)
        print(key,json.dumps(report['cases'][key],ensure_ascii=False),flush=True)
    out=root/'standup_handover_1ms.png'
    with out.with_suffix('.csv').open('w',newline='',encoding='utf-8') as f:
        writer=csv.DictWriter(f,fieldnames=['case']+list(cases[0][2][0]))
        writer.writeheader()
        for key,_,samples in cases:
            writer.writerows({'case':key,**row} for row in samples)
    out.with_suffix('.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    fig,ax=plt.subplots(3,2,figsize=(14,11),sharex=True)
    fig.suptitle('Standup handover: measured-load admission and continuous height ramp',fontsize=14)
    for (key,label,samples),color in zip(cases,('#7c8794','#1769aa','#cc492f')):
        t=np.array([r['t'] for r in samples])
        ax[0,0].plot(t,np.degrees([r['pitch'] for r in samples]),color=color,label=label)
        ax[0,1].plot(t,np.degrees([r['swing_l'] for r in samples]),color=color,label=label+' (L)')
        ax[0,1].plot(t,np.degrees([r['swing_r'] for r in samples]),color=color,ls='--',alpha=.7)
        ax[1,0].plot(t,[500*(r['height_l']+r['height_r']) for r in samples],color=color)
        ax[1,1].plot(t,[r['speed'] for r in samples],color=color)
        ax[2,0].plot(t,[r['bench_normal'] for r in samples],color=color)
        ax[2,1].plot(t,[r['blend'] for r in samples],color=color)
    for axes,title,ylabel in zip(ax.flat,
        ('Body pitch','Leg swing (solid L, dashed R)','Mean vertical leg height',
         'Body speed','Body / bench normal force','Handover progress'),
        ('deg','deg','mm','m/s','N','alpha')):
        axes.set_title(title)
        axes.set_ylabel(ylabel)
        axes.grid(alpha=.25)
    ax[1,0].axhline(190.,color='gray',ls=':',lw=1)
    ax[1,1].axhspan(-.1,.1,color='green',alpha=.07)
    ax[0,0].legend(fontsize=8)
    for axes in ax[-1,:]:
        axes.set_xlabel('Time (s)')
    fig.tight_layout()
    fig.savefig(out,dpi=150)
    plt.close(fig)
    print(out,flush=True)


if __name__=='__main__':
    main()
