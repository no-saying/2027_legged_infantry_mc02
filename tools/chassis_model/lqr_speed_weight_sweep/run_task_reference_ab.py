#!/usr/bin/env python3
"""Compare chassis.c reference release against one-time position latching.

The active HEAD gain table and compiled C balance/handover/task blocks are held
constant. The only experimental change in latch_once is preserving the first
valid position reference after the production gate has latched it once.
"""
import csv
import gzip
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import find_peaks

from run_compare import summarize
from sim_balance import (CONTROL_DT, PHYSICS_DT, PHYSICS_SUBSTEPS,
                         load_firmware_lqr_table, run_bench_standup)


ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[2]
OUT = ROOT / 'task_reference_ab'
OUT.mkdir(parents=True, exist_ok=True)
SOURCES = [
    REPO/'application/chassis/chassis.c',
    REPO/'application/chassis/chassis_def.h',
    REPO/'application/chassis/balance_task/balance_control.c',
    REPO/'application/chassis/balance_task/balance_control.h',
    REPO/'application/chassis/balance_task/standup_handover.c',
    REPO/'application/chassis/balance_task/standup_handover.h',
    REPO/'application/chassis/model/lqr_ident_table.c',
    REPO/'application/chassis/model/lqr_ident_table.h',
    REPO/'application/chassis/model/lqr_gain.c',
    REPO/'application/chassis/model/chassis_model.c',
    REPO/'application/chassis/model/leg_geometry.c',
    REPO/'application/chassis/model/model_generated.c',
    REPO/'tools/chassis_model/sim_balance.py',
    REPO/'tools/chassis_model/balance_host.py',
    REPO/'tools/chassis_model/handover_host.py',
    REPO/'tools/chassis_model/task_host.py',
    REPO/'tools/chassis_model/lqr_speed_weight_sweep/run_task_reference_ab.py',
    Path('/home/yeht/ZZU_LEG_CODE/model/mjcf/urdf总装_mujoco.xml'),
]


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def transition_events(rows, name):
    events = []
    previous = None
    for row in rows:
        value = bool(row[name])
        if previous is not None and value != previous:
            events.append({'t_s': float(row['t']), 'locked': value})
        previous = value
    return events


def peak_summary(rows, start, stop):
    selected = [row for row in rows if start <= float(row['t']) <= stop]
    if len(selected) < 3:
        return {'samples': len(selected)}
    t = np.asarray([float(row['t']) for row in selected])
    speed = np.asarray([float(row['speed']) for row in selected])
    pitch = np.asarray([float(row['pitch']) for row in selected])
    peaks, _ = find_peaks(speed, prominence=.002, distance=100)
    valleys, _ = find_peaks(-speed, prominence=.002, distance=100)
    peak_ids = sorted(set(peaks.tolist()+valleys.tolist()))
    return {
        'start_s': float(t[0]), 'end_s': float(t[-1]),
        'speed_rms_mps': float(np.sqrt(np.mean(speed**2))),
        'speed_peak_abs_mps': float(np.max(np.abs(speed))),
        'pitch_peak_abs_deg': float(np.degrees(np.max(np.abs(pitch)))),
        'speed_extrema': [{'t_s': float(t[i]), 'speed_mps': float(speed[i])}
                          for i in peak_ids],
        'extrema_intervals_s': np.diff(t[peak_ids]).tolist() if len(peak_ids)>1 else [],
    }


def run_case(K, ud, grid, trim, name, task_logic, pushes):
    rows=[]
    passed=run_bench_standup(
        K,ud,grid,bench_height=.100,
        init_left=(.1797,np.radians(3.)),
        init_right=(.1798,np.radians(-3.)),
        dur=20.,verbose=False,trim_pitch_tab=trim,trajectory_out=rows,
        balance_backend='firmware_c',remove_bench_on_phase2=False,
        handover_pushes=pushes,task_logic=task_logic)
    csv_path=OUT/f'{name}.csv.gz'
    with gzip.open(csv_path,'wt',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    tail=peak_summary(rows,10.,float(rows[-1]['t']))
    first_latch=next((float(row['t']) for row in rows if row['position_ref_valid']),None)
    result={
        'name':name,'task_logic':task_logic,'external_pushes_relative_to_phase2':pushes,
        'samples':len(rows),'simulated_until_s':float(rows[-1]['t']),
        'settled_tail':bool(summarize(rows)['settled_tail']),
        'position_reference_first_latch_s':first_latch,
        'position_reference_transitions':transition_events(rows,'position_ref_valid'),
        'tail_ten_seconds':tail,
        'speed_peak_abs_mps':float(max(abs(float(row['speed'])) for row in rows)),
        'pitch_peak_abs_deg':float(np.degrees(max(abs(float(row['pitch'])) for row in rows))),
        'wheel_torque_peak_abs_Nm':float(max(max(abs(float(row['wheel_l'])),abs(float(row['wheel_r']))) for row in rows)),
        'lqr_swing_recovery_boundary':any(bool(row['swing_recover_required']) for row in rows),
        'output_csv':str(csv_path.relative_to(REPO)),
        'output_csv_sha256':sha(csv_path),
    }
    print(name,json.dumps(result,ensure_ascii=False),flush=True)
    return rows,result


def plot_comparison(all_rows):
    fig,axes=plt.subplots(4,1,figsize=(14,13),sharex=True,constrained_layout=True)
    colors={'firmware':'#d95f02','latch_once':'#1b9e77'}
    for scenario,series in all_rows.items():
        for logic,rows in series.items():
            label=f'{scenario} / {logic}'
            color=colors[logic]
            t=np.asarray([float(row['t']) for row in rows])
            axes[0].plot(t,[float(row['speed']) for row in rows],color=color,
                         ls='-' if scenario=='contact' else '--',label=label,lw=1)
            axes[1].plot(t,np.degrees([float(row['pitch']) for row in rows]),color=color,
                         ls='-' if scenario=='contact' else '--',lw=1)
            axes[1].plot(t,np.degrees([float(row['pitch_ref']) for row in rows]),
                         color=color,alpha=.35,ls=':')
            axes[2].plot(t,[float(row['position'])-float(row['position_ref']) for row in rows],
                         color=color,ls='-' if scenario=='contact' else '--',lw=1)
            valid=np.asarray([bool(row['position_ref_valid']) for row in rows])
            axes[3].step(t,valid.astype(float)+(0. if scenario=='contact' else 1.2),
                         where='post',color=color,ls='-' if scenario=='contact' else '--')
    axes[0].axhline(0.,color='black',lw=.5)
    axes[0].set_ylabel('Body speed (m/s)')
    axes[1].set_ylabel('Pitch and pitch ref (deg)')
    axes[2].set_ylabel('Position error (m)')
    axes[3].set_ylabel('Reference latch\ncontact 0/1; push 1.2/2.2')
    axes[3].set_xlabel('Time (s)')
    for ax in axes: ax.grid(alpha=.25)
    axes[0].legend(ncol=2,fontsize=8)
    axes[3].set_yticks([0,1,1.2,2.2],['released','latched','released','latched'])
    axes[0].set_title('Same HEAD K and C balance/handover; only post-latch reference release differs')
    path=OUT/'comparison.png'
    fig.savefig(path,dpi=160)
    plt.close(fig)


def main():
    grid,K,ud,trim,_=load_firmware_lqr_table()
    source_hash=sha(REPO/'tools/chassis_model/lqr_gain_diagnostic.json')
    if source_hash!='08c42b06a9a345b7dbba711c602fe03cbbba9dda1e6ccf83712c880d3a11e1df':
        raise RuntimeError('Active diagnostic is not the dbbe13e HEAD gain source')
    report={
        'baseline_commit':'dbbe13eb20a0ac7b7b7d690e0a74048b897f5ac3',
        'gain_source_sha256':source_hash,
        'active_table_source_sha256':sha(REPO/'application/chassis/model/lqr_ident_table.c'),
        'physics_timestep_s':PHYSICS_DT,'physics_substeps_per_control':PHYSICS_SUBSTEPS,
        'control_period_s':CONTROL_DT,'duration_s':20.,'bench_height_m':.100,
        'backend':'C balance_control.c + C standup_handover.c + selected chassis.c reference and output limit blocks; Python leg-length and world dynamics.',
        'limitations':'Planar MuJoCo, ideal state, no actuator/CAN delay; adapter stops at swing_recover boundary; leg-length/estimator/FSM task is not full C firmware.',
        'controlled_difference':'latch_once preserves the first valid bal_s_ref after the original chassis.c gate first latches. All other code, table, initial conditions, physical model, and push remain identical.',
        'source_sha256':{str(path.relative_to(REPO) if path.is_relative_to(REPO) else path):sha(path)
                         for path in SOURCES},
        'external_model_sha256':sha(SOURCES[-1]),
        'cases':{},
    }
    trajectories={}
    for scenario,pushes in (('contact',()),('push20N',((5.,.1,-20.),))):
        trajectories[scenario]={}
        for logic in ('firmware','latch_once'):
            name=f'{scenario}_{logic}'
            rows,result=run_case(K,ud,grid,trim,name,logic,pushes)
            report['cases'][name]=result
            trajectories[scenario][logic]=rows
            (OUT/'results.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    plot_comparison(trajectories)
    print('comparison plot:',OUT/'comparison.png',flush=True)


if __name__=='__main__':
    main()
