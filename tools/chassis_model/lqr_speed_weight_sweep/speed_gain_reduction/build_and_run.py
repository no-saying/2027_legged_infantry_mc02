#!/usr/bin/env python3
"""Whole-table DARE tests for the speed-gain reduction request.

No column scaling is applied. Each candidate is a complete discrete DARE table
from the freshly identified 1 ms A/B matrices, then tested by the C balance and
handover code plus the selected task blocks copied from current chassis.c.
This is diagnostic only because all 21 trim points failed the 50 ms stationarity
test in the current linearization model.
"""
import csv
import gzip
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.linalg import solve_discrete_are

ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[3]
OUT = ROOT
OUT.mkdir(parents=True, exist_ok=True)
MODEL_NPZ = OUT/'identified_model_1ms.npz'
MODEL_JSON = OUT/'identified_model_1ms.json'
sys.path.insert(0,str(ROOT.parent))
from run_compare import summarize
from sim_balance import (CONTROL_DT, PHYSICS_DT, PHYSICS_SUBSTEPS,
                         load_firmware_lqr_table, run_bench_standup)
WEIGHTS = {
    'Q_position': 50.0,
    'Q_speed': 40.0,
    'Q_other': [100.0,10.0,100.0,60.0,100.0,60.0,2000.0,200.0],
    'R_hip_pair': [3.0,3.0],
}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def candidate_table(rwheel):
    model=np.load(MODEL_NPZ)
    base=json.loads(MODEL_JSON.read_text())
    Q=np.diag([WEIGHTS['Q_position'],WEIGHTS['Q_speed'],*WEIGHTS['Q_other']])
    R=np.diag([rwheel,rwheel,*WEIGHTS['R_hip_pair']])
    gains=[]; radii=[]
    for A,B in zip(model['A'],model['B']):
        P=solve_discrete_are(A,B,Q,R)
        K=np.linalg.solve(R+B.T@P@B,B.T@P@A)
        gains.append(K)
        radii.append(float(np.max(np.abs(np.linalg.eigvals(A-B@K)))))
    candidate=base.copy()
    candidate.update({
        'status':'diagnostic_only',
        'Q_diagonal':np.diag(Q).tolist(),
        'R_diagonal':np.diag(R).tolist(),
        'speed_weight':WEIGHTS['Q_speed'],
        'wheel_r_weight':rwheel,
        'K':np.asarray(gains).tolist(),
        'closed_loop_radius_full':radii,
        'equilibrium_valid':[False]*len(gains),
        'gain_postprocessing':'none; complete raw discrete DARE solution, no row/column scaling',
        'candidate_note':'Generated only for host diagnostic; source A/B trim stationarity is invalid at every node.',
    })
    source=OUT/f'Q50_Qsd40_Rwheel{rwheel:g}.json'
    source.write_text(json.dumps(candidate,ensure_ascii=False,indent=2)+'\n')
    table_dir=OUT/f'table_Rwheel{rwheel:g}'
    subprocess.run(['python3',str(REPO/'tools/chassis_model/write_firmware_lqr.py'),
                    str(source),'--output-dir',str(table_dir)],check=True,
                   stdout=subprocess.DEVNULL)
    summary={
        'wheel_R_Nm_weight':rwheel,
        'source_sha256':sha(source),
        'table_source_sha256':sha(table_dir/'lqr_ident_table.c'),
        'phase2_table_nodes':[],
        'pole_radius_all_nodes_max':max(radii),
        'pole_radius_phase2_nodes_max':max(radii[i] for i,l in enumerate(model['grid'])
                                            if .176<=l<=.197),
        'trim_stationarity_valid_nodes':int(sum(candidate['equilibrium_valid'])),
    }
    for i,length in enumerate(model['grid']):
        if .176<=length<=.197:
            summary['phase2_table_nodes'].append({
                'length_m':float(length),
                'wheel_speed_K':np.asarray(gains[i])[:2,1].tolist(),
                'wheel_pitch_K':np.asarray(gains[i])[:2,8].tolist(),
                'hip_pitch_K':np.asarray(gains[i])[2:,8].tolist(),
                'rho':radii[i],
            })
    return candidate, (table_dir/'lqr_ident_table.c',table_dir/'lqr_ident_table.h'), summary


def run_case(name,K,ud,grid,trim,backend,table,pushes,duration=12.):
    rows=[]
    result=run_bench_standup(K,ud,grid,bench_height=.100,
        init_left=(.1797,np.radians(3.)),init_right=(.1798,np.radians(-3.)),
        dur=duration,verbose=False,trim_pitch_tab=trim,trajectory_out=rows,
        balance_backend=backend,candidate_gain_table=table,
        remove_bench_on_phase2=False,handover_pushes=pushes,
        task_logic='firmware')
    metrics=summarize(rows)
    push_times=[float(row['t']) for row in rows
                if abs(float(row.get('external_force_y',0.0)))>1e-9]
    event_start=min(push_times) if push_times else None
    post_event=[row for row in rows if event_start is not None and
                float(row['t'])>=event_start]
    metrics['settled_tail']=bool(metrics['settled_tail'])
    metrics['simulated_until_s']=float(rows[-1]['t'])
    metrics['all_samples_swing_recovery_boundary']=any(
        bool(row['swing_recover_required']) for row in rows)
    metrics['push_start_s']=event_start
    metrics['peak_pitch_after_push_deg']=(float(np.degrees(max(
        abs(float(row['pitch'])) for row in post_event))) if post_event else None)
    metrics['peak_speed_after_push_mps']=(max(
        abs(float(row['speed'])) for row in post_event) if post_event else None)
    metrics['first_position_lock_s']=next((float(row['t']) for row in rows
        if bool(row['position_ref_valid'])),None)
    metrics['speed_error_clamp_unique'] = sorted(set(float(row['speed_err_limit']) for row in rows))
    target=OUT/f'{name}.csv.gz'
    with gzip.open(target,'wt',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader(); writer.writerows(rows)
    metrics['trajectory']=str(target.relative_to(REPO))
    metrics['trajectory_sha256']=sha(target)
    return metrics


def main():
    if not MODEL_NPZ.is_file() or not MODEL_JSON.is_file():
        raise FileNotFoundError('run the identified 1 ms A/B prerequisite first')
    model=np.load(MODEL_NPZ)
    active_json=json.loads((REPO/'tools/chassis_model/lqr_gain_diagnostic.json').read_text())
    baseline_table=REPO/'application/chassis/model/lqr_ident_table.c'
    grid,active_K,ud,trim,_=load_firmware_lqr_table()
    report={
        'purpose':'No runtime K-column scaling; compare the current table with complete DARE tables re-solved using R_wheel.',
        'baseline_commit':'dbbe13eb20a0ac7b7b7d690e0a74048b897f5ac3',
        'baseline_gain_json_sha256':sha(REPO/'tools/chassis_model/lqr_gain_diagnostic.json'),
        'active_table_sha256':sha(baseline_table),
        'linearization_json_sha256':sha(MODEL_JSON),
        'linearization_npz_sha256':sha(MODEL_NPZ),
        'physics_timestep_s':PHYSICS_DT,'control_period_s':CONTROL_DT,
        'physics_substeps_per_control':PHYSICS_SUBSTEPS,
        'linearization_trim_valid_nodes':int(np.asarray(model['valid']).sum()),
        'linearization_warning':'All equilibrium trim points failed the 50 ms stationarity test. Poles and DARE gains are diagnostic only, not a valid firmware source.',
        'host_backend':'C balance_control.c and C handover; selected task blocks compiled from current chassis.c; Python stand-up/leg-length loops; planar MuJoCo, ideal state, no motor/CAN delay.',
        'cases':{},
    }
    for scenario,push in (('no_push',()),('push_minus20',((4.0,.1,-20.),)),
                          ('push_plus20',((4.0,.1,20.),))):
        report['cases'][f'HEAD_{scenario}']=run_case(
            f'HEAD_{scenario}',active_K,ud,grid,trim,'firmware_c',None,push)
    for rwheel in (4.0,256.0):
        candidate,table,summary=candidate_table(rwheel)
        report[f'Rwheel_{rwheel:g}']=summary
        K=np.asarray(candidate['K'],dtype=float)
        candidate_ud=np.asarray(candidate['ud_wheel_then_hip'],dtype=float)
        candidate_grid=np.asarray(candidate['leg_length_grid_m'],dtype=float)
        candidate_trim=np.asarray(candidate['trim_force_moment_wheel_theta_pitch_dz'],dtype=float)[:,8]
        for scenario,push in (('no_push',()),('push_minus20',((4.0,.1,-20.),)),
                              ('push_plus20',((4.0,.1,20.),))):
            report['cases'][f'Rwheel{rwheel:g}_{scenario}']=run_case(
                f'Rwheel{rwheel:g}_{scenario}',K,candidate_ud,candidate_grid,
                candidate_trim,'candidate_c',table,push)
            (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
            print(f"Rwheel={rwheel:g} {scenario}",json.dumps(
                report['cases'][f'Rwheel{rwheel:g}_{scenario}'],ensure_ascii=False),flush=True)
    (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__': main()
