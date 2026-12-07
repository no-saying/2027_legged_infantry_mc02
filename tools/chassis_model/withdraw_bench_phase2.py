#!/usr/bin/env python3
"""Compare fixed/withdrawn benches, and replay withdrawal at C phase2 entry.

Run from the repository root. Current firmware gains and diagnostic gains are
kept separate; this experiment does not export gains or modify firmware.
"""
import os
os.environ.setdefault('MUJOCO_GL', 'egl')
os.environ.setdefault('MPLCONFIGDIR', '/tmp/mplconfig_bench_phase2')

import argparse
import csv
import json
from pathlib import Path
import subprocess

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from sim_balance import FLOOR, build_xml, load_firmware_lqr_table, run_bench_standup
from plot_standup_handover import metrics

ROOT = Path(__file__).resolve().parent
PREFIX = ROOT / 'bench_phase2_withdrawal'


class Capture:
    def __init__(self):
        self.qpos = []
        self.qvel = []
        self.body_z = []

    def __call__(self, model, data, t):
        self.qpos.append(data.qpos.copy())
        self.qvel.append(data.qvel.copy())
        self.body_z.append(float(data.xpos[1, 2]))


def run_experiment():
    grid, gain, feedforward, trim, _ = load_firmware_lqr_table()
    diagnostic = json.loads((ROOT / 'lqr_gain_diagnostic.json').read_text())
    tables = [('current_C', grid, gain, feedforward, trim),
              ('diagnostic_1ms', np.array(diagnostic['leg_length_grid_m']),
               np.array(diagnostic['K']), np.array(diagnostic['ud_wheel_then_hip']), None)]
    report = dict(bench_height_mm=100, duration_s=10,
                  trigger='First C phase2 / HANDOVER tick',
                  diagnostic_status=diagnostic['status'],
                  diagnostic_valid_rows=sum(diagnostic['equilibrium_valid']),
                  limitations='Planar MuJoCo, ideal base state, C handover with other loops ported to Python; no motor/CAN delays.',
                  cases={})
    cases = {}
    for name, lengths, k, ud, pitch_trim in tables:
        for withdraw in (False, True):
            key = name + ('_withdrawn' if withdraw else '_fixed')
            rows, capture = [], Capture()
            passed = run_bench_standup(k, ud, lengths, bench_height=.100,
                init_left=(.147, np.radians(3.)), init_right=(.148, np.radians(-3.)),
                dur=10., verbose=False, trim_pitch_tab=pitch_trim,
                trajectory_out=rows, snapshot_callback=capture,
                remove_bench_on_phase2=withdraw)
            for row, body_z in zip(rows, capture.body_z):
                row['body_z'] = body_z
            result = metrics(rows, passed)
            start = next((i for i, r in enumerate(rows) if not r['bench_present']), None)
            if start is not None:
                event = rows[start]
                post = rows[start:]
                result['withdrawal'] = dict(t=event['t'], phase=event['firmware_phase'],
                    pitch_deg=float(np.degrees(event['pitch'])),
                    height_mm=500*(event['height_l']+event['height_r']),
                    wheel_loads_N=[event['normal_load_l'], event['normal_load_r']],
                    bench_force_before_N=rows[start-1]['bench_normal'],
                    post_bench_force_max_N=max(r['bench_normal'] for r in post),
                    post_pitch_max_deg=float(np.degrees(max(abs(r['pitch']) for r in post))),
                    post_speed_max_mps=max(abs(r['speed']) for r in post),
                    post_both_wheel_fraction=float(np.mean([r['wheel_ground_count']==2 for r in post])),
                    body_z_change_first_200ms_mm=1000*(
                        rows[min(start+200, len(rows)-1)]['body_z']-event['body_z']))
                # The withdrawal is the sole difference: every previous state
                # and control sample must match the retained-bench experiment.
                fixed_rows, fixed_capture = cases[name+'_fixed']
                assert rows[:start] == fixed_rows[:start]
                assert np.array_equal(capture.qpos[:start+1], fixed_capture.qpos[:start+1])
                assert np.array_equal(capture.qvel[:start+1], fixed_capture.qvel[:start+1])
                assert event['firmware_phase'] == 2
                assert all(r['bench_normal']==0. and not r['base_on_bench'] for r in post)
                result['identical_before_withdrawal'] = True
                result['robot_position_velocity_unchanged_at_withdrawal'] = True
            elif withdraw:
                raise RuntimeError('phase2 was never reached')
            cases[key] = rows, capture
            report['cases'][key] = result
            np.savez_compressed(ROOT / f'bench_phase2_{key}_poses.npz',
                                qpos=np.array(capture.qpos), qvel=np.array(capture.qvel))
            print(key, json.dumps(result, ensure_ascii=False), flush=True)
    with PREFIX.with_suffix('.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['case']+list(next(iter(cases.values()))[0][0]))
        writer.writeheader()
        for key, (rows, _) in cases.items():
            writer.writerows(dict(case=key, **r) for r in rows)
    PREFIX.with_suffix('.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    plot(cases)


def plot(cases):
    fig, axes = plt.subplots(3, 2, figsize=(14, 10), sharex=True)
    for key, (rows, _) in cases.items():
        color = '#1769aa' if key.startswith('current') else '#d1495b'
        style = '-' if key.endswith('withdrawn') else '--'
        t = [r['t'] for r in rows]
        values = [np.degrees([r['pitch'] for r in rows]),
                  [500*(r['height_l']+r['height_r']) for r in rows],
                  [r['speed'] for r in rows], [r['bench_normal'] for r in rows],
                  [1000*r['body_z'] for r in rows], [r['blend'] for r in rows]]
        for ax, y in zip(axes.flat, values):
            ax.plot(t, y, color=color, ls=style, label=key)
    trigger = next(r['t'] for r in cases['current_C_withdrawn'][0] if not r['bench_present'])
    for ax, title, unit in zip(axes.flat,
            ('Body pitch', 'Mean vertical leg height', 'Body speed', 'Body / bench force',
             'Body origin height', 'C handover progress'), ('deg', 'mm', 'm/s', 'N', 'mm', 'alpha')):
        ax.axvline(trigger, color='gray', ls=':', lw=1)
        ax.set_title(title)
        ax.set_ylabel(unit)
        ax.grid(alpha=.2)
    axes[0, 1].axhline(190., color='gray', ls=':', lw=1)
    axes[1, 0].axhspan(-.1, .1, color='green', alpha=.07)
    axes[0, 0].legend(fontsize=8)
    for ax in axes[-1, :]:
        ax.set_xlabel('Time (s)')
    fig.suptitle('Withdraw bench at phase2 entry: solid withdrawn / dashed fixed')
    fig.tight_layout()
    fig.savefig(PREFIX.with_suffix('.png'), dpi=150)
    plt.close(fig)


def render():
    rows_by_case = {}
    with PREFIX.with_suffix('.csv').open() as f:
        for r in csv.DictReader(f):
            rows_by_case.setdefault(r.pop('case'), []).append(r)
    width, height = 800, 600
    font = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 17)
    small = ImageFont.truetype('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf', 15)
    scene = '/tmp/bench_phase2_replay.xml'
    build_xml(FLOOR, bench_height=.100, xml_path=scene, with_joint_limits=True)
    model = mujoco.MjModel.from_xml_path(scene)
    model.vis.global_.offwidth, model.vis.global_.offheight = width, height
    bench = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, 'bench')
    bench_z = float(model.geom_pos[bench, 2])
    data = mujoco.MjData(model)
    renderer = mujoco.Renderer(model, height=height, width=width)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = [0., .015, -.135]
    camera.distance, camera.azimuth, camera.elevation = .90, 0., -7.
    keys = ['current_C_withdrawn', 'diagnostic_1ms_withdrawn']
    poses = {key: np.load(ROOT / f'bench_phase2_{key}_poses.npz')['qpos'] for key in keys}

    def frame(key, i):
        rows = rows_by_case[key]
        i = min(i, len(rows)-1)
        r = rows[i]
        present = r['bench_present']=='True'
        model.geom_pos[bench, 2] = bench_z if present else FLOOR-10.
        model.geom_rgba[bench] = [.20, .38, .54, .78 if present else 0.]
        data.qpos[:] = poses[key][i]
        mujoco.mj_kinematics(model, data)
        # Follow the body translation so drift remains visible in the readout.
        camera.lookat[1] = data.xpos[1, 1]
        renderer.update_scene(data, camera=camera)
        picture = Image.fromarray(renderer.render())
        draw = ImageDraw.Draw(picture, 'RGBA')
        draw.rectangle((0, 0, width, 112), fill=(255, 255, 255, 240))
        label = 'Current firmware C gains' if key.startswith('current') else '1 ms diagnostic gains (trim invalid)'
        draw.text((12, 7), label, font=font, fill='black')
        draw.text((12, 34), f"t = {float(r['t']):.3f} s    phase = {r['firmware_phase']}    blend = {float(r['blend']):.2f}", font=font, fill='black')
        draw.text((12, 60), f"Pitch = {np.degrees(float(r['pitch'])):+.2f} deg    speed = {float(r['speed']):+.3f} m/s", font=font, fill='black')
        label = 'BENCH PRESENT' if present else 'BENCH REMOVED at phase2 entry'
        draw.text((12, 86), label, font=font, fill='black' if present else '#b52117')
        draw.rectangle((0, height-44, width, height), fill=(255, 255, 255, 240))
        h = 500*(float(r['height_l'])+float(r['height_r']))
        draw.text((12, height-40), f"Mean leg height = {h:.1f} mm    bench force = {float(r['bench_normal']):.1f} N", font=small, fill='black')
        draw.text((12, height-21), 'Planar MuJoCo replay. Playback: 2x slower. Camera follows body.', font=small, fill='black')
        return picture

    output = PREFIX.with_suffix('.mp4')
    command = ['ffmpeg', '-hide_banner', '-loglevel', 'error', '-y', '-f', 'rawvideo',
               '-pix_fmt', 'rgb24', '-s', f'{width*2}x{height}', '-r', '20', '-i', '-',
               '-an', '-c:v', 'libx264', '-preset', 'fast', '-crf', '22', '-pix_fmt',
               'yuv420p', '-movflags', '+faststart', str(output)]
    process = subprocess.Popen(command, stdin=subprocess.PIPE)
    try:
        last = max(len(rows_by_case[key]) for key in keys)
        for i in range(0, last, 25):
            pair = Image.new('RGB', (width*2, height), 'white')
            for j, key in enumerate(keys):
                pair.paste(frame(key, i), (j*width, 0))
            process.stdin.write(pair.tobytes())
        collage = Image.new('RGB', (width*2, height*3), 'white')
        trigger = next(i for i, r in enumerate(rows_by_case[keys[0]]) if r['bench_present']=='False')
        for j, i in enumerate((trigger, trigger+300, last-1)):
            for k, key in enumerate(keys):
                collage.paste(frame(key, i), (k*width, j*height))
        collage.save(ROOT / 'bench_phase2_withdrawal_frames.png')
    finally:
        process.stdin.close()
        code = process.wait()
        renderer.close()
    if code:
        raise RuntimeError('ffmpeg failed')
    print(output, flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--render-only', action='store_true')
    parser.add_argument('--no-render', action='store_true')
    args = parser.parse_args()
    if not args.render_only:
        run_experiment()
    if not args.no_render:
        render()
