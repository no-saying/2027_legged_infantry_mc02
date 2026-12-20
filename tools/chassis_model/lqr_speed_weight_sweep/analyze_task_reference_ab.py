#!/usr/bin/env python3
"""Summarize saved reference-gate A/B trajectories and wheel contributions."""
import csv
import gzip
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import find_peaks

ROOT=Path(__file__).resolve().parent/'task_reference_ab'
REPORT=ROOT/'results.json'
TIME_WINDOWS=((5,6),(6,8),(8,10),(10,12),(12,14),(14,16),(16,18),(18,20))


def read(name):
    with gzip.open(ROOT/f'{name}.csv.gz','rt') as stream:
        return list(csv.DictReader(stream))


def window_stats(rows,start,stop):
    selected=[row for row in rows if start<=float(row['t'])<stop]
    if not selected: return {'samples':0}
    speed=np.asarray([float(row['speed']) for row in selected])
    pitch=np.asarray([float(row['pitch']) for row in selected])
    poserr=np.asarray([float(row['position'])-float(row['position_ref']) for row in selected])
    valid=np.asarray([row['position_ref_valid']=='True' for row in selected])
    wheel=np.asarray([max(abs(float(row['wheel_l'])),abs(float(row['wheel_r'])))
                      for row in selected])
    return {'samples':len(selected),'speed_rms_mps':float(np.sqrt(np.mean(speed**2))),
        'speed_peak_abs_mps':float(np.max(np.abs(speed))),
        'pitch_peak_abs_deg':float(np.degrees(np.max(np.abs(pitch)))),
        'position_error_range_m':[float(np.min(poserr)),float(np.max(poserr))],
        'reference_locked_fraction':float(np.mean(valid)),
        'wheel_saturation_fraction':float(np.mean(wheel>=2.999))}


def dominant_period(rows,start,stop):
    selected=[row for row in rows if start<=float(row['t'])<stop]
    t=np.asarray([float(row['t']) for row in selected])
    speed=np.asarray([float(row['speed']) for row in selected])
    peaks,_=find_peaks(speed,distance=250,prominence=.01)
    if len(peaks)<2: return {'positive_peak_count':int(len(peaks)),'periods_s':[]}
    return {'positive_peak_count':int(len(peaks)),
            'positive_peak_times_s':t[peaks].tolist(),
            'positive_peak_speeds_mps':speed[peaks].tolist(),
            'periods_s':np.diff(t[peaks]).tolist()}


def torque_audit(rows,start,stop):
    selected=[row for row in rows if start<=float(row['t'])<stop]
    terms={
        'position':'term_wl_position','speed':'term_wl_speed','pitch':'term_wl_pitch',
        'pitch_rate':'term_wl_pitch_rate',
        'leg_swing':None,
        'yaw':'term_wl_yaw','yaw_rate':'term_wl_yaw_rate',
        'integral':'u_wl_integral','prelimit_total':'u_wl_prelimit',
        'final_output':'wheel_l',
    }
    output={}
    for label,column in terms.items():
        if column is None:
            values=np.asarray([sum(float(row[f'term_wl_{state}']) for state in
                ('swing_l','swing_rate_l','swing_r','swing_rate_r')) for row in selected])
        else: values=np.asarray([float(row[column]) for row in selected])
        index=int(np.argmax(np.abs(values)))
        output[label]={'peak_abs_Nm':float(abs(values[index])),
            'peak_signed_Nm':float(values[index]),'time_s':float(selected[index]['t'])}
    reconstructed=np.asarray([sum(float(row[f'term_wl_{state}']) for state in
        ('position','speed','yaw','yaw_rate','swing_l','swing_rate_l','swing_r',
         'swing_rate_r','pitch','pitch_rate'))+float(row['u_wl_integral'])
         for row in selected])
    actual=np.asarray([float(row['u_wl_prelimit']) for row in selected])
    output['term_sum_vs_C_prelimit_max_error_Nm']=float(np.max(np.abs(reconstructed-actual)))
    return output


def gate_predicates(row):
    pitch=abs(float(row['pitch']))
    pitch_rate=abs(float(row['pitch_rate']))
    swing=max(abs(float(row['swing_l'])),abs(float(row['swing_r'])))
    swing_rate=max(abs(float(row['swing_rate_l'])),abs(float(row['swing_rate_r'])))
    return {'pitch_abs_lt_0.10':pitch<.10,
            'pitch_rate_abs_lt_0.50':pitch_rate<.50,
            'swing_abs_lt_0.15':swing<.15,
            'swing_rate_abs_lt_0.80':swing_rate<.80,
            'pitch_abs_rad':pitch,'pitch_rate_abs_rad_s':pitch_rate,
            'swing_abs_rad':swing,'swing_rate_abs_rad_s':swing_rate,
            'stable_ticks':int(float(row['attitude_stable_ticks']))}


def make_torque_figure(data):
    fig,axes=plt.subplots(2,1,figsize=(13,9),sharex=True,constrained_layout=True)
    colors={'speed':'#1f77b4','pitch':'#d62728','pitch_rate':'#9467bd',
            'leg_swing':'#2ca02c','position':'#ff7f0e','integral':'#8c564b'}
    for axis,mode in zip(axes,('firmware','latch_once')):
        rows=data[f'push20N_{mode}']['_rows']
        selected=[row for row in rows if 4.8<=float(row['t'])<=16.]
        t=np.asarray([float(row['t']) for row in selected])
        for label,column in (('position','term_wl_position'),('speed','term_wl_speed'),
                             ('pitch','term_wl_pitch'),('pitch_rate','term_wl_pitch_rate')):
            axis.plot(t,[float(row[column]) for row in selected],label=label,
                      color=colors[label],lw=.9)
        swing=[sum(float(row[f'term_wl_{state}']) for state in
              ('swing_l','swing_rate_l','swing_r','swing_rate_r')) for row in selected]
        integral=[float(row['u_wl_integral']) for row in selected]
        axis.plot(t,swing,label='leg swing sum',color=colors['leg_swing'],lw=.9)
        axis.plot(t,integral,label='integral',color=colors['integral'],lw=.8,alpha=.75)
        axis.plot(t,[float(row['u_wl_prelimit']) for row in selected],label='LQR before blend/cap',
                  color='black',lw=1.2,alpha=.75)
        axis.plot(t,[float(row['wheel_l']) for row in selected],label='final left wheel',
                  color='#17becf',lw=.9,alpha=.8)
        axis.axhline(0,color='gray',lw=.5)
        axis.axvline(5.343,color='gray',ls=':',lw=.8)
        axis.axvline(13.827,color='gray',ls=':',lw=.8)
        axis.set_ylabel(f'{mode}\nNm')
        axis.grid(alpha=.25)
    axes[0].legend(ncol=4,fontsize=8)
    axes[-1].set_xlabel('Time (s); dotted lines mark release and relatch in the firmware-gate run')
    path=ROOT/'push20N_wheel_contributions.png'
    fig.savefig(path,dpi=160)
    plt.close(fig)


def main():
    report=json.loads(REPORT.read_text())
    data={}
    for name in ('contact_firmware','contact_latch_once','push20N_firmware','push20N_latch_once'):
        rows=read(name); data[name]={'_rows':rows}
        item=report['cases'][name]
        item['window_metrics']={f'{a:g}-{b:g}s':window_stats(rows,a,b) for a,b in TIME_WINDOWS}
        item['tail_last_2s']=window_stats(rows,18.,20.)
        item['positive_speed_periodicity_8_20s']=dominant_period(rows,8.,20.)
    report['no_push_pair_max_numeric_differences']={}
    no_push_a,no_push_b=(data['contact_firmware']['_rows'],data['contact_latch_once']['_rows'])
    for name in ('speed','pitch','pitch_ref','position_ref','wheel_l','wheel_r','hip_l','hip_r'):
        a=np.asarray([float(row[name]) for row in no_push_a]); b=np.asarray([float(row[name]) for row in no_push_b])
        report['no_push_pair_max_numeric_differences'][name]=float(np.max(np.abs(a-b)))
    push_gate=data['push20N_firmware']['_rows']
    first_release=next(i for i,row in enumerate(push_gate)
                       if row['position_ref_valid']=='False' and float(row['t'])>5.)
    next_latch=next(i for i in range(first_release+1,len(push_gate))
                    if push_gate[i]['position_ref_valid']=='True')
    report['reference_release_event']={
        'previous_tick':{'t_s':float(push_gate[first_release-1]['t']),
                         **gate_predicates(push_gate[first_release-1])},
        'first_released_tick':{'t_s':float(push_gate[first_release]['t']),
                               **gate_predicates(push_gate[first_release])},
        'first_relatch_tick':{'t_s':float(push_gate[next_latch]['t']),
                              **gate_predicates(push_gate[next_latch])},
        'release_duration_s':float(push_gate[next_latch]['t'])-
                             float(push_gate[first_release]['t']),
        'release_trigger':'swing rate >= 0.80 rad/s; pitch and pitch-rate were within their release thresholds at the first released tick.'}
    report['gate_failure_fraction_while_released']={}
    released=[row for row in push_gate if row['position_ref_valid']=='False' and
              5.343<=float(row['t'])<13.827]
    predicate_names=('pitch_abs_lt_0.10','pitch_rate_abs_lt_0.50',
                     'swing_abs_lt_0.15','swing_rate_abs_lt_0.80')
    for name in predicate_names:
        report['gate_failure_fraction_while_released'][name]=float(np.mean([
            not gate_predicates(row)[name] for row in released]))
    report['push_pair_pre_release_max_numeric_differences']={}
    for name in ('speed','pitch','pitch_ref','position','position_ref','wheel_l','wheel_r',
                 'hip_l','hip_r','swing_l','swing_r','swing_rate_l','swing_rate_r'):
        selected_a=[row for row in data['push20N_firmware']['_rows']
                    if float(row['t'])<=5.342]
        selected_b=[row for row in data['push20N_latch_once']['_rows']
                    if float(row['t'])<=5.342]
        a=np.asarray([float(row[name]) for row in selected_a])
        b=np.asarray([float(row[name]) for row in selected_b])
        report['push_pair_pre_release_max_numeric_differences'][name]=float(np.max(np.abs(a-b)))
    report['push_wheel_contributions_5_3_to_14s']={
        mode:torque_audit(data[f'push20N_{mode}']['_rows'],5.3,14.)
        for mode in ('firmware','latch_once')}
    plot=str(ROOT.relative_to(Path.cwd())/'push20N_wheel_contributions.png')
    report['push_wheel_contributions_plot']=plot
    REPORT.write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    make_torque_figure(data)
    print(json.dumps({'tail_last_2s':{name:report['cases'][name]['tail_last_2s']
          for name in report['cases']},'push_periodicity':{name:report['cases'][name]['positive_speed_periodicity_8_20s']
          for name in ('push20N_firmware','push20N_latch_once')},
          'torque_audit':report['push_wheel_contributions_5_3_to_14s'],
          'no_push_pair_max_numeric_differences':report['no_push_pair_max_numeric_differences']},
          indent=2,ensure_ascii=False))


if __name__=='__main__': main()
