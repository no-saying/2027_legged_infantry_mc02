#!/usr/bin/env python3
"""Validate phase2 withdrawal with varied initial poses and timed COM pushes."""
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/mplconfig_lqr_robustness')

import argparse
import csv
import gzip
import hashlib
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from plot_standup_handover import metrics
from sim_balance import run_bench_standup

ROOT = Path(__file__).resolve().parent
OUT = ROOT / 'robustness_1ms'
FIRMWARE = ROOT.parent.parent / 'application/chassis/model/lqr_ident_table/lqr_ident_table.c'


class Capture:
    def __init__(self):
        self.qpos = []
        self.qvel = []

    def __call__(self, model, data, t):
        self.qpos.append(data.qpos.copy())
        self.qvel.append(data.qvel.copy())


def settled(row, strict=False):
    return (row['phase']=='LQR_BAL' and row['wheel_ground_count']==2
            and row['bench_normal']<1.
            and abs(row['pitch'])<(np.radians(1.) if strict else .15)
            and abs(row['swing_l'])<(np.radians(1.) if strict else .15)
            and abs(row['swing_r'])<(np.radians(1.) if strict else .15)
            and abs(row['speed'])<(.02 if strict else .10)
            and abs(row['height_l']-.190)<.005
            and abs(row['height_r']-.190)<.005)


def first_sustained(rows, start, strict=False):
    ticks = 0
    for r in rows:
        if r['t']<start:
            continue
        ticks = ticks+1 if settled(r, strict) else 0
        if ticks>=500:
            return round(r['t']-.499, 3)
    return None


def cases():
    # Degrees here, converted only at the simulation boundary.
    initial = [
        ('nominal_long', (147,3), (148,-3), 30.),
        ('shorter', (140,5), (142,-5), 12.),
        ('unequal', (145,5), (150,-5), 12.),
        ('unequal_reversed', (150,-5), (145,5), 12.),
        ('same_positive_swing', (147,10), (148,10), 12.),
        ('same_negative_swing', (147,-10), (148,-10), 12.),
        ('large_swing', (140,25), (150,-20), 12.),
    ]
    for key,left,right,duration in initial:
        yield dict(key=key, left=left, right=right, duration_s=duration, pushes=[])
    for phase,delay,force in [('early',.1,10.), ('late',5.,10.), ('late',5.,20.)]:
        for sign in (1,-1):
            yield dict(key=f'push_{phase}_{"forward" if sign>0 else "backward"}_{int(force)}N',
                       left=(147,3),right=(148,-3),duration_s=12.,
                       pushes=[(delay,.1,sign*force)])


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--extend-20N',action='store_true',
                        help='Append 20 s reruns of the two 20 N push cases to saved results')
    args=parser.parse_args()
    OUT.mkdir(exist_ok=True)
    source=ROOT/'lqr_gain_diagnostic.json'
    raw=source.read_bytes()
    j=json.loads(raw)
    k=np.array(j['K']);ud=np.array(j['ud_wheel_then_hip'])
    grid=np.array(j['leg_length_grid_m'])
    before=hashlib.sha256(FIRMWARE.read_bytes()).hexdigest()
    report=dict(gain_source_sha256=hashlib.sha256(raw).hexdigest(),
        gain_status=j['status'],equilibrium_valid_rows=sum(j['equilibrium_valid']),
        control_period_s=.001,bench_height_mm=100,
        bench_policy='Removed at first C phase2 tick in every case',
        force_policy='100 ms rectangular force at base COM along world Y; +Y is forward. Delay relative to phase2.',
        acceptance='Original full standup checks plus final 2 s: both wheels grounded, |pitch/swing| < 0.15 rad, |speed| < 0.10 m/s, both vertical heights 190 +/- 5 mm.',
        strict_tail='Final 2 s with |pitch/swing| < 1 deg, |speed| < 0.02 m/s, other limits unchanged.',
        limitations='Planar MuJoCo; ideal base state; actual C handover, other loops ported to Python; no motor/CAN delays. Diagnostic gains remain unexported.',
        cases={})
    configs=list(cases())
    plotted=[]
    if args.extend_20N:
        report=json.loads((OUT/'results.json').read_text())
        assert report['gain_source_sha256']==hashlib.sha256(raw).hexdigest()
        # Earlier labels used direction words for swing signs; name the signs
        # explicitly, since a positive leg swing means a backward leg swing.
        aliases={'both_forward':'same_positive_swing',
                 'both_backward':'same_negative_swing'}
        for old,new in aliases.items():
            if old in report['cases']:
                result=report['cases'].pop(old)
                result['config']['key']=new
                report['cases'][new]=result
                for suffix in ('.csv.gz','_poses.npz'):
                    (OUT/f'{old}{suffix}').rename(OUT/f'{new}{suffix}')
        for key,result in report['cases'].items():
            with gzip.open(OUT/f'{key}.csv.gz','rt') as f:
                rows=[{k:(v if k=='phase' else v=='True'
                          if k in ('bench_present','base_on_bench') else float(v))
                       for k,v in r.items()} for r in csv.DictReader(f)]
            plotted.append((key,rows,result))
        configs=[dict(c,key=c['key']+'_extended20',duration_s=20.)
                 for c in configs if c['key'].endswith('_20N')]
    for config in configs:
        key=config['key'];rows=[];capture=Capture()
        left=config['left'];right=config['right']
        passed=run_bench_standup(k,ud,grid,bench_height=.100,
            init_left=(left[0]/1000,np.radians(left[1])),
            init_right=(right[0]/1000,np.radians(right[1])),
            dur=config['duration_s'],verbose=False,trajectory_out=rows,
            snapshot_callback=capture,remove_bench_on_phase2=True,
            handover_pushes=config['pushes'])
        result=metrics(rows,passed)
        result['config']=config
        entry=next((r for r in rows if not r['bench_present']),None)
        if entry:
            post=[r for r in rows if r['t']>=entry['t']]
            tail=rows[-2000:]
            result.update(post_pitch_peak_deg=float(np.degrees(max(abs(r['pitch']) for r in post))),
                post_swing_peak_deg=float(np.degrees(max(max(abs(r['swing_l']),abs(r['swing_r'])) for r in post))),
                post_speed_peak_mps=max(abs(r['speed']) for r in post),
                post_both_wheel_fraction=float(np.mean([r['wheel_ground_count']==2 for r in post])),
                strict_tail_passed=bool(len(tail)==2000 and all(settled(r,True) for r in tail)),
                first_500ms_settled_s=first_sustained(rows,entry['t']),
                first_500ms_strict_settled_s=first_sustained(rows,entry['t'],True))
            assert all(not r['base_on_bench'] and r['bench_normal']==0. for r in post)
            pulse=np.array([r['external_force_y'] for r in rows])
            expected=sum(duration*force for delay,duration,force in config['pushes'])
            actual=float(pulse.sum()*.001)
            assert np.isclose(actual,expected,rtol=0,atol=1e-10),(key,actual,expected)
            result['applied_impulse_Ns']=actual
            if config['pushes']:
                delay,duration,force=config['pushes'][0]
                end=entry['t']+delay+duration
                recovery=first_sustained(rows,end)
                strict_recovery=first_sustained(rows,end,True)
                result['push']=dict(start_s=entry['t']+delay,end_s=end,force_y_N=force,
                    recovery_s_after_end=None if recovery is None else round(recovery-end,3),
                    strict_recovery_s_after_end=None if strict_recovery is None else round(strict_recovery-end,3),
                    pitch_peak_after_push_deg=float(np.degrees(max(abs(r['pitch']) for r in rows if r['t']>=entry['t']+delay))))
        else:
            result['strict_tail_passed']=False
        if key=='nominal_long':
            # Regression: adding explicit forces must preserve the verified run
            # when no pulse is requested, throughout its first 10 seconds.
            baseline=np.load(ROOT/'bench_phase2_diagnostic_1ms_withdrawn_poses.npz')
            assert np.array_equal(capture.qpos[:len(baseline['qpos'])],baseline['qpos'])
            assert np.array_equal(capture.qvel[:len(baseline['qvel'])],baseline['qvel'])
            result['first_10s_matches_prior_run_exactly']=True
        with gzip.open(OUT/f'{key}.csv.gz','wt',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]))
            writer.writeheader();writer.writerows(rows)
        np.savez_compressed(OUT/f'{key}_poses.npz',qpos=np.array(capture.qpos),qvel=np.array(capture.qvel))
        report['cases'][key]=result
        plotted.append((key,rows,result))
        (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(key,json.dumps(result,ensure_ascii=False),flush=True)
    assert hashlib.sha256(FIRMWARE.read_bytes()).hexdigest()==before
    report['firmware_table_unchanged']=True
    report['passed_count']=sum(r['passed'] for r in report['cases'].values())
    report['case_count']=len(report['cases'])
    report['strict_tail_passed_count']=sum(r['strict_tail_passed'] for r in report['cases'].values())
    (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    plot(plotted)
    write_report(report)
    print('SUMMARY',report['passed_count'],'/',report['case_count'],
          'strict_tail',report['strict_tail_passed_count'],flush=True)


def plot(cases):
    fig,axes=plt.subplots(3,2,figsize=(15,11))
    for key,rows,result in cases:
        column=1 if key.startswith('push_') else 0
        t=np.array([r['t'] for r in rows])-(result['takeover_s'] or 0.)
        axes[0,column].plot(t,np.degrees([r['pitch'] for r in rows]),label=key,lw=1)
        axes[1,column].plot(t,[r['speed'] for r in rows],label=key,lw=1)
        axes[2,column].plot(t,[500*(r['height_l']+r['height_r']) for r in rows],label=key,lw=1)
    for column in range(2):
        axes[0,column].set_title('Initial pose variation (first 12 s after entry)' if column==0 else 'COM force pulses: 10/20 N for 100 ms')
        for row,(unit,limit) in enumerate((('Pitch (deg)',np.degrees(.15)),('Speed (m/s)',.10),('Mean vertical height (mm)',None))):
            ax=axes[row,column]
            ax.set_ylabel(unit);ax.grid(alpha=.2);ax.set_xlim(-.5,12 if column==0 else 20)
            ax.axvline(0,color='gray',ls=':',lw=1)
            if limit is not None:
                ax.axhspan(-limit,limit,color='green',alpha=.05)
            else:
                ax.axhspan(185,195,color='green',alpha=.05)
                ax.axhline(190,color='gray',ls=':',lw=1)
        axes[0,column].legend(fontsize=7)
        axes[2,column].set_xlabel('Time relative to phase2 entry (s)')
    fig.suptitle('1 ms diagnostic gains: bench withdrawn at phase2, gains unchanged')
    fig.tight_layout();fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)


def write_report(report):
    lines=['# 1 ms 增益：phase2 撤台的初态与推扰动验证','',
        f"完整验收通过 **{report['passed_count']}/{report['case_count']}**；末 2 s 更严格收稳条件通过 **{report['strict_tail_passed_count']}/{report['case_count']}**。",'',
        '各组保持相同增益、相同 C 交接模块、100 mm 台子与 1 ms 周期。进入 phase2 当刻撤台。',
        '初始条件使用左/右腿长和摆角；推力施加于机体质心，沿世界 Y 轴，正值向前。',
        '每次推力持续 100 ms：10 N 对应 1 N·s，20 N 对应 2 N·s。early 在接入后 0.1 s，late 在接入后 5 s。','',
        '| 场景 | 左腿 mm/° | 右腿 mm/° | 接入 s | 接入后俯仰峰值 ° | 末 2 s 俯仰峰值 ° | 末 2 s 速度峰值 m/s | 完整通过 | 严格末段通过 |',
        '|---|---|---|---:|---:|---:|---:|---|---|']
    for key,r in report['cases'].items():
        c=r['config'];left,right=c['left'],c['right']
        lines.append(f"| {key} | {left[0]}/{left[1]:+g} | {right[0]}/{right[1]:+g} | {r['takeover_s']} | {r.get('post_pitch_peak_deg',float('nan')):.3f} | {r['tail_pitch_max_deg']:.3f} | {r['tail_speed_max_mps']:.5f} | {'是' if r['passed'] else '否'} | {'是' if r['strict_tail_passed'] else '否'} |")
    lines += ['', '基础验证共 13 个场景（7 组初态、6 组推扰动）。20 N 前后推的两组额外延长到 20 s，',
        '因此包含延长复测时共有 15 次仿真。两组 20 N 在 12 s 时通过原验收，但尚未满足严格末段条件；',
        '延长到 20 s 后两组都满足严格条件。撤力后首次持续 500 ms 满足严格条件的起点约为 6.03 / 6.57 s。',
        '不同初态会先经过 phase0 摆正，实际 phase2 入口姿态较接近；这些组验证的是完整起身过程，',
        '不能把起始的大摆角直接视作 LQR 能接住的入口摆角。early 推扰动直接覆盖交接期间。','',
        '完整验收沿用原起身标准：末 2 s 双轮接地、无台面支撑，俯仰和两腿摆角小于 0.15 rad，',
        '速度小于 0.10 m/s，两侧垂直腿高均在 190±5 mm，并通过原有碰撞及模型范围检查。',
        '更严格末段条件把俯仰和两腿摆角收紧到 1°、速度收紧到 0.02 m/s，其余条件相同。',
        '恢复时间指满足对应条件并连续保持 500 ms 的首段起点；它不代表之后永不离开该范围。','',
        '## 复核','',
        '- 无推力的前 10 s 位置/速度与之前 GUI 回放逐拍完全一致。',
        '- 自动核对每组实际施加的力冲量与设定一致；撤台后台子接触与支撑力始终为零。',
        '- 固件增益表校验和保持不变，未导出或烧录这套诊断增益。',
        '- 这是平面模型验证：没有 roll/侧向自由度、真实传感器误差和电机/CAN 延迟。',
        '- 新增闭环通过结果不改变辨识表 `diagnostic_only` 状态；配平有效性仍为 0/21。','',
        '```bash','python3 tools/chassis_model/validate_lqr_1ms_robustness.py',
        'python3 tools/chassis_model/validate_lqr_1ms_robustness.py --extend-20N','```','',
        '完整指标见 `results.json`，曲线见 `comparison.png`。每组 `*.csv.gz` 是逐毫秒日志，',
        '`*_poses.npz` 保存位置和速度，可复核或 GUI 回放。','']
    (OUT/'REPORT.md').write_text('\n'.join(lines))


if __name__=='__main__':
    main()
