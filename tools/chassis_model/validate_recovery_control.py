#!/usr/bin/env python3
"""Ground recovery audit through six-DOF CAD + the real C FSM/output map.

Ideal sensors/contact forces replace the estimator and electrical hardware.
No fixture holds the chassis upright; all collisions and joint limits remain.
Success requires takeover AND one full second of stable, loaded standing at the
end. Failed or mechanically out-of-domain starts are retained in the report.
"""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import json
from pathlib import Path

import numpy as np

from fsm_host import FirmwareFsm, MODES, load_fsm
from recovery_scene import RecoveryScene


SCENARIOS = [dict(name='crouched'), dict(name='standing', lengths=[.19,.19]),
    dict(name='minimum', lengths=[.100,.100]), dict(name='long',lengths=[.330,.330])]
for axis, angles in (('pitch',[-80,-60,-30,30,60,80]),
                     ('roll',[-180,-120,-90,-60,-30,30,60,90,120,180])):
    SCENARIOS += [dict(name=f'{axis}_{angle:+04d}', **{axis:float(np.radians(angle))})
                  for angle in angles]
SCENARIOS += [dict(name='mixed_left',pitch=.7,roll=.7,yaw=.8,lengths=[.15,.23],swings=[.4,-.3]),
              dict(name='mixed_right',pitch=-.7,roll=-.7,yaw=-.8,lengths=[.23,.15],swings=[-.3,.4]),
              dict(name='asymmetric',lengths=[.1,.25],swings=[-.7,.7])]
SCENARIOS += [dict(name='immediate_'+name, settle_ms=0, **pose) for name,pose in (
    ('crouched',{}), ('long',dict(lengths=[.33,.33])),
    ('pitch_+060',dict(pitch=float(np.radians(60)))),
    ('roll_+090',dict(roll=float(np.radians(90)))))]
SCENARIOS += [dict(name=f'clear_roll_{angle:+04d}', settle_ms=0,
                   roll=float(np.radians(angle)), lengths=[.25,.25])
              for angle in (-90,90,180)]


def fingerprints():
    root = Path(__file__).resolve().parents[2]
    paths = list((root/'application/chassis').rglob('*.c'))
    paths += list((root/'application/chassis').rglob('*.h'))
    paths += list((root/'tools/chassis_model/assets').rglob('*'))
    paths += [root/'modules/imu/ins_task.c', root/'modules/imu/ins_task.h']
    paths += [root/'tools/chassis_model'/n for n in
              ('recovery_scene.py','validate_recovery_control.py','fsm_host.c','fsm_host.py',
               'output_host.py','balance_host.py','sim_balance.py')]
    return {str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(paths) if p.is_file()}


def run_case(args):
    case, duration, trajectory_dir, gain_table = args
    scene = RecoveryScene(**{k:v for k,v in case.items() if k not in ('name','settle_ms')})
    fsm = FirmwareFsm('recovery', gain_table=gain_table, fall_seq=True)
    fsm.use_fault_detect()
    # A fallen mechanism is first allowed to settle under its own weight.
    # Keep those 200 ms in the report: the requested pose may be unstable.
    settle_ms = case.get('settle_ms', 200)
    try:
        for _ in range(settle_ms):
            scene.step()
        v = scene.sensors()
    except RuntimeError as exc:
        return dict(scenario=case, settled_start=None, passed=False,
                    failure='invalid feedback during settling: '+str(exc),
                    completed_time_s=None, simulated_time_s=0.,
                    final_pitch_rad=0., final_roll_rad=0., final_speed_mps=0.)
    start = dict(pitch=float(v[0]['th_b']),roll=float(v[3]),
                 length=[float(v[0][n]) for n in ('lL','lR')])
    rows, qposes = [], []
    tail = []
    takeover = None
    failure = None
    peak_speed = peak_wheel_rate = 0.
    for tick in range(round(duration/.001)):
        try:
            values, r = scene.step(fsm)
        except RuntimeError as exc:
            failure = 'invalid feedback: '+str(exc)
            break
        st,q,qd,roll,gyro,acc,wheel,ground,support = values
        peak_speed = max(peak_speed, abs(st['s_d']))
        peak_wheel_rate = max(peak_wheel_rate,float(max(abs(wheel))))
        if r.mode == MODES['mature'] and takeover is None:
            takeover = tick*.001
        stable = (r.mode == MODES['mature'] and r.handover_alpha > .999 and
                  abs(st['th_b']) < .12 and abs(roll) < .10 and abs(st['s_d']) < .10 and
                  abs(st['pr']) < .4 and all(ground) and
                  max(abs(st[n]-.19) for n in ('lL','lR')) < .015 and
                  max(abs(st[n]) for n in ('thL','thR')) < .15 and
                  max(abs(st[n]) for n in ('thLd','thRd')) < .5)
        if tick >= round((duration-1.)/.001):
            tail.append(stable)
        if tick%10 == 0:
            rows.append([tick*.001,st['th_b'],roll,st['s_d'],st['lL'],st['lR'],
                st['thL'],st['thR'],st['pr'],*gyro,*r.force,*r.output,
                *support,*ground,r.mode,r.recovery_phase,r.handover_alpha])
            qposes.append(scene.data.qpos.copy())
        if r.hard_stop or r.overtime:
            failure = 'firmware hard stop/timeout'
            break
        if not np.all(np.isfinite(scene.data.qpos)) or not np.all(np.isfinite(scene.data.qvel)):
            failure = 'nonfinite physics'
            break
    if trajectory_dir:
        np.savez_compressed(Path(trajectory_dir)/(case['name']+'.npz'),
                            rows=np.asarray(rows),qpos=np.asarray(qposes),
                            columns=np.array(['t','pitch','roll','speed','length_l','length_r',
                            'swing_l','swing_r','pitch_rate','gyro_roll','gyro_pitch','gyro_yaw',
                            'force_l','force_r','wheel_l','wheel_r','hip_l','hip_r','support_l',
                            'support_r','ground_l','ground_r','mode','phase','alpha']))
    passed = failure is None and len(tail) == 1000 and all(tail)
    return dict(scenario=case,settled_start=start,passed=passed,failure=failure,
        completed_time_s=takeover,simulated_time_s=(tick+1)*.001,
        final_pitch_rad=float(st['th_b']),final_roll_rad=float(roll),
        final_speed_mps=float(st['s_d']),final_lengths_m=[float(st[n]) for n in ('lL','lR')],
        peak_speed_mps=float(peak_speed),peak_wheel_rate_rad_s=peak_wheel_rate,
        stable_tail_fraction=float(np.mean(tail)) if tail else 0.)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--jobs',type=int,default=8)
    parser.add_argument('--duration',type=float,default=15.)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--case',action='append',help='scenario name; repeatable')
    parser.add_argument('--gain-table',type=Path,help='host-only candidate table directory')
    args = parser.parse_args()
    if args.duration < 5 or args.jobs < 1:
        parser.error('duration >= 5 and jobs >= 1 required')
    cases = [c for c in SCENARIOS if not args.case or c['name'] in args.case]
    if not cases:
        parser.error('no matching scenarios')
    args.output.parent.mkdir(parents=True,exist_ok=True)
    trajectory_dir = args.output.with_suffix('')
    trajectory_dir.mkdir(parents=True,exist_ok=True)
    hashes = fingerprints()
    if args.gain_table:
        args.gain_table = args.gain_table.resolve()
        for name in ('lqr_ident_table.c','lqr_ident_table.h'):
            path = args.gain_table/name
            hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
    tasks = [(c,args.duration,str(trajectory_dir),args.gain_table) for c in cases]
    with ProcessPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(run_case,tasks))
    if any(hashlib.sha256((Path(__file__).resolve().parents[2]/p).read_bytes()).hexdigest() != h
           for p,h in hashes.items()):
        raise RuntimeError('source changed during validation; rerun')
    passed = sum(r['passed'] for r in results)
    report = dict(scope=__doc__,control_dt_s=.001,physics_dt_s=.0001,default_settle_time_s=.2,
                  duration_s=args.duration,source_sha256=hashes,passed=passed,
                  gain_table=str(args.gain_table) if args.gain_table else 'firmware current',
                  total=len(results),results=results)
    args.output.write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    for r in results:
        print(f"{'PASS' if r['passed'] else 'FAIL'} {r['scenario']['name']}: "
              f"takeover={r['completed_time_s']}, "
              f"pitch={r['final_pitch_rad']:.3f}, roll={r['final_roll_rad']:.3f}, "
              f"v={r['final_speed_mps']:.3f} {r['failure'] or ''}")
    print(f'{passed}/{len(results)} passed; report: {args.output}')
    return 0 if passed == len(results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
