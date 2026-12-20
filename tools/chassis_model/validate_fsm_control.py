#!/usr/bin/env python3
"""MuJoCo regression with linked firmware FsmCore, child FSMs and output map.

Runs 1 kHz C control and ten 0.1 ms physics steps. Ideal state/contact/actuator
support replace hardware measurements; communication and detectors are excluded.
The rest fixture starts after handover. Entry fixtures reconstruct handover, not
the preceding physical bench/standup process. No Python balance law is executed.
"""
import argparse
import csv
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import mujoco
import numpy as np

import identify_lqr_table as ident
from fsm_host import FirmwareFsm, MODES
from output_host import active_state


SCENARIOS = [
    dict(name='rest'),
    dict(name='forward_ramp_stop', drive=.3),
    dict(name='backward_ramp_stop', drive=-.3),
    dict(name='forward_step_stop', drive=.6, step=True),
    dict(name='backward_step_stop', drive=-.6, step=True),
    dict(name='forward_1p0_stop', speed=1.),
    dict(name='backward_1p0_stop', speed=-1.),
    dict(name='forward_long_hold_stop', drive=.6, step=True, stop_at=8.),
    dict(name='backward_long_hold_stop', drive=-.6, step=True, stop_at=8.),
    dict(name='forward_reverse_stop', drive=.6, step=True, reverse_at=4.5, stop_at=8.),
    dict(name='backward_reverse_stop', drive=-.6, step=True, reverse_at=4.5, stop_at=8.),
    dict(name='forward_push_20N', push=20.),
    dict(name='backward_push_20N', push=-20.),
    # The default firmware target remains .190 m. These exercise scheduling
    # while the actual C height reference returns from each saved loaded pose.
    dict(name='loaded_0176_to_nominal', initial_trim='176', drive=.3),
    dict(name='loaded_0220_to_nominal', initial_trim='220', drive=-.3),
    dict(name='loaded_0250_to_nominal', initial_trim='250', drive=.3),
    dict(name='loaded_0280_to_nominal', initial_trim='280', drive=-.3),
    dict(name='loaded_0289_to_nominal', initial_trim='289', drive=.3),
    dict(name='handover_log_entry', length=.190, speed=-.1209502,
         pose=[.00485796,.00995111,-.01781775],
         rates=[-1.931745,-1.844596,-1.920279], startup=[3.,3.,-11.313776,-14.221554]),
    dict(name='handover_reverse_entry', length=.190, speed=.1209502,
         pose=[-.00485796,-.00995111,.01781775],
         rates=[1.931745,1.844596,1.920279], startup=[-3.,-3.,11.313776,14.221554]),
    dict(name='handover_0178_log_entry', length=.178, speed=-.1209502,
         pose=[.00485796,.00995111,-.01781775],
         rates=[-1.931745,-1.844596,-1.920279], startup=[3.,3.,-11.313776,-14.221554]),
    dict(name='handover_0178_reverse_entry', length=.178, speed=.1209502,
         pose=[-.00485796,-.00995111,.01781775],
         rates=[1.931745,1.844596,1.920279], startup=[-3.,-3.,11.313776,14.221554]),
]


def source_hashes(root):
    """Fingerprint linked C, headers, test boundary and physical model assets."""
    paths = set()
    for directory in ('application/chassis', 'tools/chassis_model/assets'):
        paths.update(p for p in (root/directory).rglob('*') if p.is_file() and
                     p.suffix in ('.c', '.h', '.xml', '.stl', '.STL'))
    paths.update(root/'tools/chassis_model'/name for name in
                 ('fsm_host.c', 'fsm_host.py', 'output_host.py', 'balance_host.py',
                  'sim_balance.py', 'identify_lqr_table.py', 'validate_fsm_control.py',
                  'retune_lqr_weights.py', 'test_fsm_host.py'))
    paths.update(root/'modules/algorithm'/name for name in ('controller.c', 'controller.h'))
    # sim_balance may resolve an external CAD root instead of packaged assets.
    paths.add(Path(ident.SRC))
    paths.update(Path(ident.MESH_DIR).glob('*'))
    return {str(p.relative_to(root)) if p.is_relative_to(root) else str(p):
            hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(paths) if p.is_file()}


def support_measurement(data, st):
    """Ideal actuator+gas-spring support input for the liftoff/support gate.

    Mirrors support_force.c: motor generalized force plus passive gas spring
    (applied in qfrc_applied), then N = F_l cos(th) - M_theta sin(th)/l.
    Actuator torque alone is negative while the gas spring carries most of
    the load, which previously tripped the simulation liftoff KNN at rest.
    """
    result = []
    for side, names in (('L', ('thigh_L','rocker_L1_joint ')),
                        ('R', ('thigh_R','rocker_R1_joint'))):
        dofs = ident.m.jnt_dofadr[[ident.jid(name) for name in names]]
        jac = np.array([[st['al'+side],st['at'+side]], [st['bl'+side],st['bt'+side]]])
        tau = data.qfrc_actuator[dofs] + data.qfrc_applied[dofs]
        axial, moment = np.linalg.solve(jac, tau)
        result.append(axial*np.cos(st['th'+side])-moment*np.sin(st['th'+side])/st['l'+side])
    return result


def command_at(case, t):
    stop = case.get('stop_at', 3.5)
    if case.get('step'):
        if 1. <= t < stop:
            return -case['drive'] if t >= case.get('reverse_at', float('inf')) else case['drive']
        return 0.
    return case.get('drive', 0.) * min(np.clip((t-1.)/.5, 0., 1.),
                                      np.clip((stop-t)/.5, 0., 1.))


def length_cases(design_path):
    """Hold every design node and interpolation midpoint at its own height.

    Node poses use their independently solved loaded trim. Midpoints use
    closed geometric poses, with cold leg integrals just like the node cases.
    Every command runs the linked C reference/leg/control/output chain.
    """
    design = json.loads(design_path.read_text())
    grid = np.asarray(design['leg_length_grid_m'])
    cases = []
    for i, length in enumerate(grid):
        common = dict(height_target=float(length),
                      trim_path=design['trim_sources'][i]['path'])
        label = f'hold_{length*1000:06.2f}'
        for name, changes in (
                ('rest', {}), ('forward_ramp', dict(drive=.3)),
                ('backward_ramp', dict(drive=-.3)),
                ('forward_step', dict(drive=.6, step=True)),
                ('backward_step', dict(drive=-.6, step=True)),
                ('forward_brake', dict(speed=.5)), ('backward_brake', dict(speed=-.5))):
            cases.append(dict(name=label+'_'+name, **common, **changes))
    for length in (grid[:-1]+grid[1:])*.5:
        common = dict(height_target=float(length), length=float(length),
                      pose=[0.,0.,0.])
        for name, changes in (('rest',{}), ('forward_step',dict(drive=.6,step=True)),
                              ('backward_step',dict(drive=-.6,step=True))):
            cases.append(dict(name=f'mid_{length*1000:06.2f}_'+name, **common, **changes))
    for start, target in ((grid[0],grid[-1]), (grid[-1],grid[0])):
        i = int(np.argmin(abs(grid-start)))
        cases.append(dict(name=f'height_{start*1000:.0f}_to_{target*1000:.0f}',
                          height_target=float(start), height_change=float(target),
                          trim_path=design['trim_sources'][i]['path']))
    return cases


def run_case(case, trim_qpos, duration, rows, gain_table=None, position_error_limit=None):
    fsm = FirmwareFsm(gain_table=gain_table, position_error_limit=position_error_limit)
    if 'trim_path' in case:
        with np.load(case['trim_path']) as source:
            trim_qpos = source['qpos'].copy()
    if 'height_target' in case:
        fsm.height(case['height_target'], initialize=True)
    if 'initial_trim' in case:
        path = Path(__file__).resolve().parent/'k_tuning_20261209'/(
            'firmware_trim_'+case['initial_trim']+'.npz')
        with np.load(path) as source:
            trim_qpos = source['qpos'].copy()
    qpos = trim_qpos.copy() if 'pose' not in case else ident.pose_at_free(
        case['length'], *case['pose'])
    data = mujoco.MjData(ident.m)
    data.qpos[:] = qpos
    data.qvel[:] = ident.loaded_state_lift(qpos) @ np.array([
        case.get('speed', 0.), 0., *case.get('rates', [0.,0.,0.])])
    mujoco.mj_forward(ident.m, data)
    base_body = mujoco.mj_name2id(ident.m, mujoco.mjtObj.mjOBJ_BODY, 'base_link')
    if 'startup' in case:
        q, qd = active_state(ident.m, data)
        fsm.observe(ident.state(data), q, qd)
        fsm.start_handover(case['startup'])
    peak_speed = peak_pitch = peak_swing = peak_hip = peak_motor = 0.
    tail_speeds, tail_rates, tail_swing_errors, driven_speeds, reversed_speeds = [], [], [], [], []
    tail_length_errors = []
    braking_reverse_peak = 0.
    previous_ref = None
    max_reference_rate_error = 0.
    contact_ticks, saturated_ticks = 0, 0
    motor_peak = np.zeros(6)
    motor_near_limit_ticks = np.zeros(6, dtype=int)
    failure = None
    for tick in range(round(duration/ident.DT)):
        t = tick*ident.DT
        st = ident.state(data)
        q, qd = active_state(ident.m, data)
        touching = {g for contact in data.contact for g in (contact.geom1, contact.geom2)}
        ground = [g in touching for g in reversed(ident.WHEEL_CONTACT_IDS)]
        fsm.events(ground=ground)
        fsm.observe(st, q, qd)
        fsm.support(support_measurement(data, st))
        if 'height_change' in case and t >= case.get('height_change_at', 1.):
            fsm.height(case['height_change'])
        cmd = command_at(case, t)
        r = fsm.step(speed=cmd)
        if not r.output_valid or r.hard_stop or r.overtime or r.mode != MODES['mature']:
            failure = dict(time=t, reason='controller stopped or left Mature')
            break
        if 'push' in case:
            data.xfrc_applied[base_body,1] = case['push'] if .5 <= t < .6 else 0.
        mapped = ident.apply_firmware_output(ident.m, data, np.array(r.force), np.array(r.output))
        # DM motor IDs 1..4, followed by left/right wheel commands.  The host
        # records mapped, clamped commands, not measured motor torque.
        motor_commands = np.r_[mapped['motor'], r.output[:2]]
        motor_peak = np.maximum(motor_peak, np.abs(motor_commands))
        motor_near_limit_ticks += np.abs(motor_commands) >= np.array([29.9]*4+[2.999]*2)
        ident.step_control_period(ident.m, data)
        peak_speed = max(peak_speed, abs(st['s_d']))
        peak_pitch = max(peak_pitch, abs(st['th_b']))
        peak_swing = max(peak_swing, abs(st['thL']), abs(st['thR']))
        peak_hip = max(peak_hip, max(abs(v) for v in r.output[2:]))
        peak_motor = max(peak_motor, float(max(abs(mapped['motor']))))
        contact_ticks += int(all(ground))
        saturated_ticks += int(max(abs(v) for v in r.output[:2]) >= 2.999)
        ref = r.reference
        if previous_ref is not None:
            rate_error = np.max(np.abs((np.array(ref.leg_swing)-previous_ref)/ident.DT-
                                       np.array(ref.leg_swing_dot)))
            max_reference_rate_error = max(max_reference_rate_error, float(rate_error))
        previous_ref = np.array(ref.leg_swing)
        if 2. <= t < 3.:
            driven_speeds.append(st['s_d'])
        if 'reverse_at' in case and case['reverse_at']+1.5 <= t < case['stop_at']-.5:
            reversed_speeds.append(st['s_d'])
        if case.get('drive') and t >= case.get('stop_at', 3.5):
            sign = np.sign(case['drive'])*(-1. if 'reverse_at' in case else 1.)
            braking_reverse_peak = max(braking_reverse_peak, -sign*st['s_d'])
        if t >= duration-1.:
            tail_length_errors.append(max(abs(st['lL']-ref.leg_len[0]),
                                          abs(st['lR']-ref.leg_len[1])))
            tail_speeds.append(abs(st['s_d']))
            tail_rates.append(max(abs(st[key]) for key in ('thLd','thRd','pr','phi_d')))
            tail_swing_errors.append(max(abs(st['thL']-ref.leg_swing[0]),
                                         abs(st['thR']-ref.leg_swing[1])))
        if tick % 10 == 0:
            rows.append(dict(scenario=case['name'], t=t, s=st['s'], v=st['s_d'],
                command=cmd, used_speed_ref=ref.speed_ref, position_ref=ref.position_ref,
                pitch=st['th_b'], pitch_ref=ref.pitch, swing_l=st['thL'], swing_r=st['thR'],
                swing_ref_l=ref.leg_swing[0], swing_ref_r=ref.leg_swing[1],
                swing_rate_ref_l=ref.leg_swing_dot[0], swing_rate_ref_r=ref.leg_swing_dot[1],
                wheel_l=r.output[0], wheel_r=r.output[1], hip_l=r.output[2], hip_r=r.output[3],
                force_l=r.force[0], force_r=r.force[1], length_l=st['lL'], length_r=st['lR'],
                length_ref_l=ref.leg_len[0], length_ref_r=ref.leg_len[1], alpha=r.handover_alpha))
        final = ident.state(data)
        if (not np.all(np.isfinite(ident.x10(data))) or abs(final['th_b']) > .8 or
                max(abs(final['thL']),abs(final['thR'])) > .6981317 or
                not (.090 <= final['lL'] <= .340 and .090 <= final['lR'] <= .340)):
            failure = dict(time=float(data.time), reason='physical state exceeded validation bounds')
            break
    final = ident.state(data)
    driven_mean = float(np.mean(driven_speeds)) if driven_speeds else None
    reversed_mean = float(np.mean(reversed_speeds)) if reversed_speeds else None
    direction_passed = (not case.get('drive') or
                        (driven_mean is not None and driven_mean*np.sign(case['drive']) > .1))
    if 'reverse_at' in case:
        direction_passed &= reversed_mean is not None and reversed_mean*np.sign(case['drive']) < -.1
    # Quantitative tracking criteria catch overshoot hidden by eventual stopping.
    drive = case.get('drive', 0.)
    tracking_passed = (not drive or (driven_mean is not None and peak_speed <= 1.12*abs(drive)+.005
        and abs(driven_mean-drive) <= .15*abs(drive)+.01
        and braking_reverse_peak <= .1*abs(drive)+.01))
    if 'reverse_at' in case:
        tracking_passed &= reversed_mean is not None and abs(reversed_mean+drive) <= .15*abs(drive)+.01
    terminal_speed = max(tail_speeds, default=None)
    terminal_rate = max(tail_rates, default=None)
    terminal_swing_error = max(tail_swing_errors, default=None)
    terminal_length_error = max(tail_length_errors, default=None)
    position_error = float(final['s']-r.reference.position_ref)
    target_height = case.get('height_change',case.get('height_target',.190))
    height_error = max(abs(final['lL']*np.cos(final['thL'])-target_height),
                       abs(final['lR']*np.cos(final['thR'])-target_height))
    target_error = max(abs(r.reference.leg_len[i]*np.cos(final[key])-target_height)
                       for i,key in enumerate(('thL','thR')))
    contact_fraction = contact_ticks/(tick+1)
    passed = (failure is None and terminal_speed is not None and terminal_speed < .03
              and terminal_rate < .05 and terminal_swing_error < .05
              and abs(position_error) < .1 and contact_fraction > .99 and direction_passed
              and tracking_passed
              and terminal_length_error < .010
              and ('height_target' not in case or (height_error < .010 and target_error < .002))
              and max_reference_rate_error < 1.e-4)
    return dict(scenario=case['name'], passed=bool(passed), failure=failure,
        peak_speed_m_s=peak_speed, peak_pitch_rad=peak_pitch, peak_swing_rad=peak_swing,
        peak_hip_torque_nm=peak_hip, peak_motor_torque_nm=peak_motor,
        motor_peak_abs_nm=motor_peak.tolist(),
        motor_near_limit_s=(motor_near_limit_ticks*ident.DT).tolist(),
        motor_order=['DM_ID1','DM_ID2','DM_ID3','DM_ID4','wheel_L','wheel_R'],
        final_speed_m_s=float(final['s_d']), final_position_error_m=position_error,
        terminal_abs_speed_max_m_s=terminal_speed, terminal_angular_rate_max_rad_s=terminal_rate,
        terminal_swing_error_max_rad=terminal_swing_error,
        terminal_length_error_max_m=terminal_length_error,
        height_target_m=target_height,
        final_height_error_m=float(height_error), final_height_reference_error_m=float(target_error),
        drive_interval_mean_speed_m_s=driven_mean, commanded_direction_passed=bool(direction_passed),
        reverse_interval_mean_speed_m_s=reversed_mean, tracking_passed=bool(tracking_passed),
        braking_reverse_peak_m_s=braking_reverse_peak,
        wheel_contact_fraction=contact_fraction, wheel_saturation_fraction=saturated_ticks/(tick+1),
        max_swing_reference_rate_error_rad_s=max_reference_rate_error)


def run_case_with_rows(args):
    case, trim_qpos, duration, gain_table, position_error_limit = args
    rows = []
    return run_case(case, trim_qpos, duration, rows, gain_table, position_error_limit), rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=15.)
    parser.add_argument('--scenarios', nargs='+')
    parser.add_argument('--length-design', type=Path,
                        help='Add steady-height cases at every node and midpoint of this design')
    parser.add_argument('--jobs', type=int, default=1,
                        help='Independent simulation worker processes (default 1)')
    parser.add_argument('--output', type=Path, default=Path('/tmp/chassis_fsm_validation'))
    parser.add_argument('--gain-table', type=Path,
                        help='Candidate directory; compile/link without changing firmware sources')
    parser.add_argument('--position-error-limit', type=float,
                        help='Host-only compile override for a candidate position envelope')
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error('--jobs must be positive')
    scenarios = SCENARIOS + (length_cases(args.length_design) if args.length_design else [])
    if args.scenarios and not set(args.scenarios).issubset({c['name'] for c in scenarios}):
        parser.error('unknown scenario name')
    if not np.isfinite(args.duration) or args.duration < 5.:
        parser.error('--duration must be finite and at least 5 s')
    if args.position_error_limit is not None and (
            not np.isfinite(args.position_error_limit) or args.position_error_limit <= 0.):
        parser.error('--position-error-limit must be finite and positive')
    root = Path(__file__).resolve().parents[2]
    trim = root/'tools/chassis_model/k_tuning_20261209/firmware_trim_019.npz'
    with np.load(trim) as source:
        trim_qpos = source['qpos'].copy()
    hashes = source_hashes(root)
    if args.gain_table:
        args.gain_table = args.gain_table.resolve()
        for name in ('lqr_ident_table.c', 'lqr_ident_table.h'):
            p = args.gain_table/name
            hashes[str(p)] = hashlib.sha256(p.read_bytes()).hexdigest()
    hashes[str(trim.relative_to(root))] = hashlib.sha256(trim.read_bytes()).hexdigest()
    if args.length_design:
        hashes[str(args.length_design)] = hashlib.sha256(args.length_design.read_bytes()).hexdigest()
    for case in scenarios:
        if 'trim_path' in case:
            path = Path(case['trim_path'])
            hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
        if 'initial_trim' in case:
            path = trim.with_name('firmware_trim_'+case['initial_trim']+'.npz')
            hashes[str(path.relative_to(root))] = hashlib.sha256(path.read_bytes()).hexdigest()
    results, rows = [], []
    tasks = [(case,trim_qpos,args.duration,args.gain_table,args.position_error_limit)
             for case in scenarios if not args.scenarios or case['name'] in args.scenarios]
    def collect(completed):
        for result, case_rows in completed:
            results.append(result)
            rows.extend(case_rows)
            print(json.dumps(result), flush=True)
    if args.jobs == 1:
        collect(map(run_case_with_rows, tasks))
    else:
        with ProcessPoolExecutor(max_workers=args.jobs) as pool:
            collect(pool.map(run_case_with_rows, tasks))
    if hashes != {p: hashlib.sha256((root/p).read_bytes()).hexdigest() for p in hashes}:
        raise RuntimeError('source/model changed during validation; rerun')
    report = dict(control_period_s=ident.DT, physics_period_s=float(ident.m.opt.timestep),
        duration_s=args.duration, scope=__doc__, source_sha256=hashes, results=results,
        criteria=dict(terminal_speed_max_m_s=.03, terminal_angular_rate_max_rad_s=.05,
                      terminal_swing_error_max_rad=.05, final_position_error_m=.1,
                      terminal_leg_length_error_m=.010, physical_leg_length_bounds_m=[.090,.340],
                      held_height_error_m=.010, held_height_reference_error_m=.002,
                      wheel_contact_fraction_min=.99,
                      drive_peak_speed='1.12*abs(command)+0.005 m/s',
                      drive_mean_error='0.15*abs(command)+0.01 m/s',
                      braking_reverse_peak='0.1*abs(command)+0.01 m/s',
                      swing_reference_rate_error_max_rad_s=1.e-4),
        gain_table=str(args.gain_table) if args.gain_table else 'firmware current',
        position_error_limit_override_m=args.position_error_limit,
        length_design=str(args.length_design) if args.length_design else None,
        passed=all(row['passed'] for row in results))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.with_suffix('.json').write_text(json.dumps(report, indent=2)+'\n')
    with args.output.with_suffix('.csv').open('w') as target:
        writer = csv.DictWriter(target, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
