#!/usr/bin/env python3
"""Add reproducible source hashes and interpolated pole diagnostics to results."""
import csv
import gzip
import hashlib
import json
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from scipy.signal import find_peaks

from sim_balance import load_firmware_lqr_table


ROOT=Path(__file__).resolve().parent
REPO=ROOT.parents[3]
DATA=np.load(ROOT/'identified_model_1ms.npz')
MODEL_JSON=json.loads((ROOT/'identified_model_1ms.json').read_text())


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def read_rows(path):
    with gzip.open(path,'rt') as stream:
        return list(csv.DictReader(stream))


def scheduled_radii(gains):
    grid=DATA['grid']; As=DATA['A']; Bs=DATA['B']
    radii=[]
    for length in np.linspace(.178,.190,121):
        index=int(np.clip(np.searchsorted(grid,length)-1,0,len(grid)-2))
        alpha=float(np.clip((length-grid[index])/(grid[index+1]-grid[index]),0,1))
        A=As[index]+alpha*(As[index+1]-As[index])
        B=Bs[index]+alpha*(Bs[index+1]-Bs[index])
        K=gains[index]+alpha*(gains[index+1]-gains[index])
        radii.append(float(np.max(np.abs(np.linalg.eigvals(A-B@K)))))
    return {'length_range_m':[.178,.190],'sample_count':len(radii),
            'rho_min':min(radii),'rho_max':max(radii)}


def update_case_metrics(case):
    relative=Path(case['trajectory'])
    path=relative if relative.is_absolute() else REPO/relative
    if not path.is_file():
        path=ROOT/relative.name
    rows=read_rows(path)
    case['trajectory']=str(path.relative_to(REPO))
    case['trajectory_sha256']=sha(path)
    case['first_position_lock_s']=next((float(row['t']) for row in rows
                                        if row['position_ref_valid']=='True'),None)
    case['speed_error_clamp_unique']=sorted({round(float(row['speed_err_limit']),6)
                                              for row in rows})
    event=[row for row in rows if abs(float(row['external_force_y']))>1e-9]
    case['push_start_s']=float(event[0]['t']) if event else None
    post=[row for row in rows if event and float(row['t'])>=case['push_start_s']]
    case['peak_pitch_after_push_deg']=(float(np.degrees(max(
        abs(float(row['pitch'])) for row in post))) if post else None)
    case['peak_speed_after_push_mps']=(max(abs(float(row['speed'])) for row in post)
                                       if post else None)
    t=np.asarray([float(row['t']) for row in rows])
    v=np.asarray([float(row['speed']) for row in rows])
    tail=t>=max(float(t[0]),float(t[-1])-2.0)
    tail_rows=[]
    for row,tick in zip(rows,t):
        if tick>=t[tail][0]: tail_rows.append(row)
    pitch_tail=max(abs(float(row['pitch'])) for row in tail_rows)
    locked_tail=sum(row['position_ref_valid']=='True' for row in tail_rows)
    saturated_tail=sum(max(abs(float(row['wheel_l'])),abs(float(row['wheel_r'])))>=2.999
                       for row in tail_rows)
    case['tail_last_2s']={
        'start_s':float(t[tail][0]), 'end_s':float(t[-1]),
        'speed_rms_mps':float(np.sqrt(np.mean(v[tail]**2))),
        'speed_peak_abs_mps':float(np.max(np.abs(v[tail]))),
        'pitch_peak_abs_deg':float(np.degrees(pitch_tail)),
        'position_reference_locked_fraction':float(locked_tail/len(tail_rows)),
        'wheel_saturation_fraction':float(saturated_tail/len(tail_rows)),
    }
    peaks,_=find_peaks(v,distance=250,prominence=.01)
    case['positive_speed_peaks_last_8s']=[]
    for index in peaks:
        if t[index]>=max(float(t[0]),float(t[-1])-8.):
            case['positive_speed_peaks_last_8s'].append(
                {'t_s':float(t[index]),'speed_mps':float(v[index])})


def plot_long_push(report):
    fig,axes=plt.subplots(4,2,figsize=(14,10),sharex='col',constrained_layout=True)
    cases=(('minus20','−20 N'),('plus20','+20 N'))
    colors={'HEAD':'#c23b22','Rwheel4':'#2274a5'}
    for col,(suffix,title) in enumerate(cases):
        for controller,color in colors.items():
            key=f'{controller}_push_{suffix}_20s'
            path=REPO/report['cases'][key]['trajectory']
            rows=read_rows(path)
            t=np.asarray([float(row['t']) for row in rows])
            speed=np.asarray([float(row['speed']) for row in rows])
            pitch=np.degrees([float(row['pitch']) for row in rows])
            swing=np.degrees([max(abs(float(row['swing_l'])),
                                  abs(float(row['swing_r']))) for row in rows])
            wheel=np.asarray([max(abs(float(row['wheel_l'])),
                                  abs(float(row['wheel_r']))) for row in rows])
            axes[0,col].plot(t,speed,color=color,label=controller,lw=.9)
            axes[1,col].plot(t,pitch,color=color,lw=.9)
            axes[2,col].plot(t,swing,color=color,lw=.9)
            axes[3,col].plot(t,wheel,color=color,lw=.9)
        for ax in axes[:,col]:
            ax.axvspan(4.263,4.363,color='gray',alpha=.18)
            ax.grid(alpha=.25)
        axes[0,col].set_title(f'{title} push at 4.263 s')
        axes[0,col].set_ylabel('speed (m/s)')
        axes[1,col].set_ylabel('pitch (deg)')
        axes[2,col].set_ylabel('max swing (deg)')
        axes[3,col].set_ylabel('max wheel torque (N·m)')
        axes[3,col].set_xlabel('time (s)')
    axes[0,0].legend(loc='upper right')
    fig.suptitle('Active HEAD K vs full Rwheel=4 DARE table; current C task gates')
    output=ROOT/'head_vs_rwheel4_push_20s.png'
    fig.savefig(output,dpi=150)
    plt.close(fig)
    return output


def main():
    path=ROOT/'results.json'
    report=json.loads(path.read_text())
    active_grid,active_K,_,_,_=load_firmware_lqr_table()
    report['limitations']=(
        'Planar MuJoCo; ideal state; no motor/CAN delay. Balance and handover are C; '
        'current chassis.c reference/swing/soft-limit task blocks are compiled into the host; '
        'stand-up and axial leg force remain Python. Linearization equilibrium check is 0/21, '
        'so DARE poles are diagnostics and cannot authorize a firmware table.')
    report['current_firmware_task_logic']={
        'speed_error_limit':'0.12 until handover still_time reaches 1.0 s, then 1.0; mirrors chassis.c and current standup_handover.c cap.',
        'position_reference':'follows during blend, locks once at alpha=1, then remains latched.',
        'swing_recovery_trigger_rad':.6981317,
        'lqr_outward_swing_soft_limit_rad':.6981317,
    }
    report['static_trim_check']={
        'valid_nodes':int(sum(MODEL_JSON['equilibrium_valid'])),
        'total_nodes':len(MODEL_JSON['equilibrium_valid']),
        'max_50ms_wheel_rim_speed_mps':float(max(
            row['wheel_rim_speed_max'] for row in MODEL_JSON['stationary_trim_check_50ms'])),
        'max_abs_trim_wheel_torque_Nm':float(max(
            abs(v) for trim in MODEL_JSON['trim_force_moment_wheel_theta_pitch_dz']
            for v in trim[4:6])),
        'consequence':'Candidate poles are linearized about drifting trims with saturated wheels.'}
    report['source_sha256']={
        'application/chassis/chassis.c':sha(REPO/'application/chassis/chassis.c'),
        'application/chassis/balance_task/balance_control.c':sha(REPO/'application/chassis/balance_task/balance_control.c'),
        'application/chassis/balance_task/standup_handover.c':sha(REPO/'application/chassis/balance_task/standup_handover.c'),
        'application/chassis/model/lqr_ident_table.c':sha(REPO/'application/chassis/model/lqr_ident_table.c'),
        'tools/chassis_model/sim_balance.py':sha(REPO/'tools/chassis_model/sim_balance.py'),
        'tools/chassis_model/task_host.py':sha(REPO/'tools/chassis_model/task_host.py'),
        'linearization_json':sha(ROOT/'identified_model_1ms.json'),
        'linearization_npz':sha(ROOT/'identified_model_1ms.npz'),
    }
    tables={
        'HEAD':active_K,
        'Rwheel4':np.asarray(json.loads((ROOT/'Q50_Qsd40_Rwheel4.json').read_text())['K']),
        'Rwheel256':np.asarray(json.loads((ROOT/'Q50_Qsd40_Rwheel256.json').read_text())['K']),
    }
    report['interpolated_phase2_model_poles']={name:scheduled_radii(value)
                                                for name,value in tables.items()}
    report['cases']={key:value for key,value in report['cases'].items()}
    for case in report['cases'].values(): update_case_metrics(case)
    plot_path=plot_long_push(report)
    report['comparison_plot']=str(plot_path.relative_to(REPO))
    path.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps({'interpolated_phase2_model_poles':report['interpolated_phase2_model_poles'],
        'trim':report['static_trim_check'],
        'long_push':{name:case['tail_last_2s'] for name,case in report['cases'].items()
                     if name.endswith('_20s')}},ensure_ascii=False,indent=2))


if __name__=='__main__':main()
