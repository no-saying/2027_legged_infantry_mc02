#!/usr/bin/env python3
"""Read-only analysis of archived baseline logs; never modify a gain table."""
import csv
import gzip
import hashlib
import json
import os
import subprocess
from pathlib import Path

os.environ.setdefault('MPLCONFIGDIR', '/tmp/mplconfig_feedback_audit')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.signal import find_peaks

from sim_balance import state, m, jq


ROOT = Path(__file__).resolve().parent
REPO = ROOT.parents[2]
OUT = ROOT / 'baseline_feedback_audit'
OUT.mkdir(exist_ok=True)
BASELINE = 'dbbe13eb20a0ac7b7b7d690e0a74048b897f5ac3'
head = subprocess.check_output(['git', 'rev-parse', 'HEAD'], cwd=REPO).decode().strip()
source = subprocess.check_output(
    ['git', 'show', f'{BASELINE}:tools/chassis_model/lqr_gain_diagnostic.json'], cwd=REPO)
diagnostic = json.loads(source)
grid = np.asarray(diagnostic['leg_length_grid_m'])
table = np.asarray(diagnostic['K'])


def read_rows(path):
    with (gzip.open(path, 'rt') if path.suffix == '.gz' else path.open()) as stream:
        return list(csv.DictReader(stream))


def schedule(left, right):
    length = .5 * (np.clip(left, .176, .289) + np.clip(right, .176, .289))
    index = np.clip(np.searchsorted(grid, length) - 1, 0, len(grid) - 2)
    weight = np.clip((length-grid[index])/(grid[index+1]-grid[index]), 0., 1.)
    return table[index] + weight * (table[index+1]-table[index])


def analyze(name):
    folder = REPO / 'tools/chassis_model/firmware_sync_1ms'
    rows = read_rows(folder / f'{name}.csv.gz')
    poses = np.load(folder / f'{name}_poses.npz')
    qpos, qvel = poses['qpos'], poses['qvel']
    # The saved planar bench model has the same scalar joint layout. state()
    # reads qpos/qvel only; no new dynamics or integration are performed here.
    assert qpos.shape == (len(rows), m.nq)
    start = next(i for i, row in enumerate(rows) if row['phase'] == 'HANDOVER')
    sref = qpos[start, jq('base_y')]
    pitch_ref = None
    swing_ref = None
    reconstructed = []
    terms = []
    gate_valid = False
    gate_counter = 0
    gate_transitions = []
    gate_reference = []
    gate_sref = sref
    for i, row in enumerate(rows):
        m_data.qpos[:] = qpos[i]
        m_data.qvel[:] = qvel[i]
        st = state(m_data)
        gain = schedule(st['lL'], st['lR'])
        if i < start:
            terms.append(np.zeros((4, 10)))
            reconstructed.append(np.zeros(4))
            gate_reference.append(st['s'])
            continue
        att_ok = (abs(st['th_b'])<.10 and abs(st['pr'])<.50
                  and max(abs(st['thL']),abs(st['thR']))<.15
                  and max(abs(st['thLd']),abs(st['thRd']))<.80)
        gate_counter = min(gate_counter+1, 300) if att_ok else 0
        previous_gate = gate_valid
        if float(row['blend'])<1. or gate_counter<300:
            gate_sref = st['s']
            gate_valid = False
        elif not gate_valid:
            gate_sref = st['s']
            gate_valid = True
        gate_reference.append(gate_sref)
        if gate_valid != previous_gate:
            gate_transitions.append(dict(t_s=float(row['t']), locked=gate_valid))
        if pitch_ref is None:
            pitch_ref = np.clip(st['th_b'], -.5, .5)
            swing_ref = np.clip([st['thL'], st['thR']], -.5, .5)
        # Reconstruct the archived simulator's references, NOT chassis.c's
        # 300 ms attitude lock/release and 0.7 rad/s pitch-reference slew.
        pitch_ref += np.clip(-pitch_ref, -.003, .003)
        height = .5 * (st['lL']*np.cos(st['thL']) + st['lR']*np.cos(st['thR']))
        target = -.0085 - .0106 * height
        swing_ref += np.clip(target-swing_ref, -.00015, .00015)
        error = np.array([st['s']-sref, st['s_d'], st['phi'], st['phi_d'],
                          st['thL']-swing_ref[0], st['thLd'],
                          st['thR']-swing_ref[1], st['thRd'],
                          st['th_b']-pitch_ref, st['pr']])
        error[2] = (error[2]+np.pi) % (2*np.pi) - np.pi
        error = np.clip(error, [-.5,-1.,-.5,-1.,-.5,-2.,-.5,-2.,-.5,-2.],
                              [.5,1.,.5,1.,.5,2.,.5,2.,.5,2.])
        contribution = -gain * error[np.newaxis, :]
        feedback = contribution.sum(axis=1)
        # Archived firmware_sync reports use speed I gain=2, whereas current
        # HEAD C uses 3. Fit/check against observed output before interpreting.
        feedback[:2] -= 2. * float(row['integral_speed'])
        feedback[2:] -= 20. * float(row['integral_pitch'])
        feedback[:2] = np.clip(feedback[:2], -3., 3.)
        feedback[2:] = np.clip(feedback[2:], -12., 12.)
        terms.append(contribution)
        reconstructed.append(feedback)
    t = np.array([float(row['t']) for row in rows])
    v = np.array([float(row['speed']) for row in rows])
    pitch = np.degrees([float(row['pitch']) for row in rows])
    active = np.array([row['phase']=='LQR_BAL' for row in rows])
    terms = np.asarray(terms)
    measured = np.asarray([[float(row['wheel_l']), float(row['wheel_r'])] for row in rows])
    residual = measured - np.asarray(reconstructed)[:, :2]
    stable_mask = active & (t > 2.)
    disturbance_mask = (t >= 6.3) & (t <= 9.3) if 'push' in name else active
    groups = {'position': terms[:,0,0], 'speed': terms[:,0,1],
              'pitch': terms[:,0,8], 'pitch_rate': terms[:,0,9],
              'leg_swing': terms[:,0,4:8].sum(axis=1)}
    peaks, _ = find_peaks(v, prominence=.003, distance=300)
    peaks = peaks[(t[peaks]>6.4) & (t[peaks]<9.3)] if 'push' in name else peaks[t[peaks]>3.]
    result = dict(
        source_csv_sha256=hashlib.sha256((folder/f'{name}.csv.gz').read_bytes()).hexdigest(),
        source_poses_sha256=hashlib.sha256((folder/f'{name}_poses.npz').read_bytes()).hexdigest(),
        first_handover_s=float(t[start]),
        first_full_lqr_s=float(t[np.where(active)[0][0]]),
        pitch_max_lqr_deg=float(np.max(np.abs(pitch[active]))),
        speed_tail_max_mps=float(np.max(np.abs(v[t>=18.]))),
        reconstructed_wheel_rms_error_Nm=float(np.sqrt(np.mean(residual[stable_mask]**2))),
        reconstructed_wheel_max_error_Nm=float(np.max(np.abs(residual[stable_mask]))),
        reconstruction_comparison_window='Full LQR samples after t=2 s; excludes handover blending.',
        left_term_peak_abs_Nm={key: float(np.max(np.abs(values[disturbance_mask])))
                               for key, values in groups.items()},
        contribution_peak_window_s=[float(t[disturbance_mask][0]),float(t[disturbance_mask][-1])],
        speed_maxima=[dict(t_s=float(t[i]), speed_mps=float(v[i])) for i in peaks],
        periods_s=np.diff(t[peaks]).tolist(),
        firmware_gate_on_saved_trajectory=gate_transitions,
        gate_replay_limitation='Offline gate decisions on unchanged recorded poses only; does not integrate the altered controller or prove real firmware gate transitions.',
        reconstruction_scope='Archived simulator: fixed position reference at takeover, pitch slew 3 rad/s, speed integral gain 2. Compare measured torque residual before interpreting; this is not replay of current chassis.c reference logic.',
    )
    fig, axes = plt.subplots(4, 1, figsize=(12, 11), sharex=True, constrained_layout=True)
    axes[0].plot(t, v, label='Body speed (m/s)')
    axes[0].plot(t, np.radians(pitch), label='Pitch (rad)', alpha=.7)
    axes[0].legend()
    axes[1].plot(t, terms[:,0,1], label='Speed term')
    axes[1].plot(t, terms[:,0,8], label='Pitch term')
    axes[1].plot(t, terms[:,0,9], label='Pitch-rate term')
    axes[1].plot(t, terms[:,0,0], label='Position term')
    axes[1].plot(t, terms[:,0,4:8].sum(axis=1), label='Leg-swing terms')
    axes[1].plot(t, [-2.*float(row['integral_speed']) for row in rows], label='Speed integral')
    axes[1].set_ylabel('Left wheel terms (Nm)')
    axes[1].legend(ncol=3, fontsize=8)
    axes[2].plot(t, measured[:,0], label='Recorded left output')
    axes[2].plot(t, np.where(active, np.asarray(reconstructed)[:,0], np.nan),
                 '--', label='Reconstructed left output (full LQR only)')
    axes[2].set_ylabel('Wheel torque (Nm)')
    axes[2].legend()
    axes[3].plot(t, qpos[:,jq('base_y')]-sref, label='Recorded position minus takeover reference')
    axes[3].plot(t, np.asarray(gate_reference)-sref, '--', label='chassis.c reference gate on same poses')
    axes[3].set_ylabel('Position (m)')
    axes[3].set_xlabel('Time (s)')
    axes[3].legend(fontsize=8)
    for axis in axes:
        axis.grid(alpha=.25)
        axis.set_xlim(0., 20.)
        axis.axvspan(t[start], t[np.where(active)[0][0]], color='gray', alpha=.15)
    fig.suptitle(name+' — archived simulator trace, dbbe13e gain table')
    fig.savefig(OUT/f'{name}_contributions.png', dpi=150)
    plt.close(fig)
    with gzip.open(OUT/f'{name}_contributions.csv.gz', 'wt', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['t','speed','pitch','wheel_left_recorded','wheel_left_reconstructed',
                         'left_position','left_speed','left_pitch','left_pitch_rate','left_swing',
                         'left_yaw','left_speed_integral'])
        for i in range(start,len(rows)):
            writer.writerow([t[i],v[i],np.radians(pitch[i]),measured[i,0],reconstructed[i][0],
                             terms[i,0,0],terms[i,0,1],terms[i,0,8],terms[i,0,9],
                             terms[i,0,4:8].sum(),terms[i,0,2:4].sum(),
                             -2.*float(rows[i]['integral_speed'])])
    return result


def hardware_log_summary():
    path = REPO / 'tools/chassis_model/last_bench_log.csv'
    rows = read_rows(path)
    times = np.array([float(row['t_s']) for row in rows])
    return dict(
        source_csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
        samples=len(rows), start_s=float(times[0]), end_s=float(times[-1]),
        channels=list(rows[0]),
        speed_range_mps=[min(float(row['s_dot_mps']) for row in rows),
                         max(float(row['s_dot_mps']) for row in rows)],
        pitch_range_deg=[min(float(row['thb_deg']) for row in rows),
                         max(float(row['thb_deg']) for row in rows)],
        missing_for_causal_reconstruction=[
            'firmware/gain version', 'phase and handover alpha', 'position and position reference',
            'position reference valid and attitude stable counter', 'pitch and swing references',
            'integrator values and enable state', 'pre-limit and post-limit virtual outputs'],
        limitation='Short unversioned hardware log; cannot reconstruct full feedback or establish a sustained limit cycle.',
    )


def candidate_phase_summary():
    folder = ROOT / 'current_firmware_mjcf'
    provenance = json.loads((folder/'results.json').read_text())
    path = folder/'legs_touch_floor.csv.gz'
    rows = read_rows(path)
    phases = {}
    for phase in ('HANDOVER','LQR_BAL'):
        selected = [row for row in rows if row['phase']==phase]
        peak = max(selected, key=lambda row: abs(float(row['pitch'])))
        phases[phase] = dict(start_s=float(selected[0]['t']), end_s=float(selected[-1]['t']),
            peak_abs_pitch_deg=float(abs(np.degrees(float(peak['pitch'])))),
            peak_time_s=float(peak['t']))
    return dict(gain_source_sha256=provenance['gain_source_sha256'],
                source_csv_sha256=hashlib.sha256(path.read_bytes()).hexdigest(), phases=phases,
                limitation='Historical raw DARE simulation with the old host reference logic; not the restored active firmware table.')


if __name__ == '__main__':
    import mujoco
    m_data = mujoco.MjData(m)
    report = dict(head_commit=head, baseline_commit=BASELINE,
                  gain_source_sha256=hashlib.sha256(source).hexdigest(), cases={})
    for name in ('bench_kept_legs_touch_floor', 'withdrawn_push_20N'):
        report['cases'][name] = analyze(name)
        print(name, json.dumps(report['cases'][name], ensure_ascii=False), flush=True)
    report['hardware_log'] = hardware_log_summary()
    report['historical_candidate_pitch_phases'] = candidate_phase_summary()
    (OUT/'results.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
