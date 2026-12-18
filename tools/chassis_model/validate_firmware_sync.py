#!/usr/bin/env python3
"""Rerun exported gains through actual firmware balance and C handover code."""
import os
os.environ.setdefault('MPLCONFIGDIR','/tmp/mplconfig_firmware_sync')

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

from sim_balance import (CONTROL_DT,PHYSICS_DT,PHYSICS_SUBSTEPS,
                         load_firmware_lqr_table,run_bench_standup)
from plot_standup_handover import metrics

ROOT=Path(__file__).resolve().parent
OUT=ROOT/'firmware_sync_1ms'


def add_recovery_metrics(rows,result):
    """Permit bench hits; pass when a stable 2 s tail follows the episode."""
    clear=0;released=False;hit_ids=[]
    for i,r in enumerate(rows):
        f=float(r['bench_normal'])
        clear=clear+1 if f<1. and int(float(r['wheel_ground_count']))==2 else 0
        if clear>=20:released=True
        if released and f>5.:hit_ids.append(i)
    episodes=[]
    for i in hit_ids:
        if not episodes or i-episodes[-1][-1]>10:episodes.append([i])
        else:episodes[-1].append(i)
    def stable(r):
        return (r['phase']=='LQR_BAL' and int(float(r['wheel_ground_count']))==2
            and float(r['bench_normal'])<1.
            and abs(float(r['pitch']))<.15
            and abs(float(r['swing_l']))<.15 and abs(float(r['swing_r']))<.15
            and abs(float(r['speed']))<.10
            and abs(float(r['height_l'])-.190)<.005
            and abs(float(r['height_r'])-.190)<.005)
    last_end=episodes[-1][-1] if episodes else None
    recovery=None
    if last_end is not None:
        dwell=0
        for i in range(last_end+1,len(rows)):
            dwell=dwell+1 if stable(rows[i]) else 0
            if dwell>=500:
                recovery=i-499
                break
    result['collision_recovery_passed']=bool(result['settled_tail_passed'])
    result['collision_episodes']=[dict(start_s=float(rows[g[0]]['t']),
        end_s=float(rows[g[-1]]['t']),
        peak_N=max(float(rows[i]['bench_normal']) for i in g)) for g in episodes]
    result['last_collision_end_s']=None if last_end is None else float(rows[last_end]['t'])
    result['stable_recovery_onset_s']=None if recovery is None else float(rows[recovery]['t'])
    result['recovery_delay_after_last_collision_s']=(None if recovery is None or last_end is None
        else float(rows[recovery]['t'])-float(rows[last_end]['t']))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--summarize-existing',action='store_true',
                        help='Recompute collision-recovery metrics from saved 1 ms trajectories')
    args=parser.parse_args()
    if args.summarize_existing:
        report=json.loads((OUT/'results.json').read_text())
        if (not np.isclose(report.get('physics_timestep_s',np.nan),PHYSICS_DT) or
                report.get('physics_substeps_per_control')!=PHYSICS_SUBSTEPS):
            raise RuntimeError('Saved trajectories use a different physics timestep; rerun the simulations before summarizing')
        for name,result in report['cases'].items():
            with gzip.open(OUT/f'{name}.csv.gz','rt') as f:
                rows=list(csv.DictReader(f))
            add_recovery_metrics(rows,result)
        chassis=ROOT.parents[1]/'application/chassis'
        source_files=[chassis/'balance_task/balance_control/balance_control.c',
            chassis/'balance_task/standup_handover/standup_handover.c',chassis/'balance_task/standup_handover/standup_handover.h',
            chassis/'chassis/chassis.c',chassis/'model/lqr_ident_table/lqr_ident_table.c',chassis/'model/lqr_ident_table/lqr_ident_table.h',
            ROOT/'handover_host.py',ROOT/'sim_balance.py',ROOT/'identify_lqr_table.py']
        report['source_sha256']={str(p.relative_to(ROOT.parents[1])):
            hashlib.sha256(p.read_bytes()).hexdigest() for p in source_files}
        report['acceptance_goal']='Allow bench collisions; pass when both wheels remain grounded and pitch/swing/speed/height stay within balance limits for the final 2 s.'
        report['collision_recovery_passed_count']=sum(r['collision_recovery_passed'] for r in report['cases'].values())
        report['case_count']=len(report['cases'])
        (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        write_report(report)
        print('collision recovery',report['collision_recovery_passed_count'],'/',report['case_count'],flush=True)
        return
    OUT.mkdir(exist_ok=True)
    grid,k,ud,trim,_=load_firmware_lqr_table()
    configs=[
        dict(name='bench_kept',withdraw=False,left=(147,3),right=(148,-3)),
        dict(name='bench_kept_legs_touch_floor',withdraw=False,
             left=(179.7,3),right=(179.8,-3)),
        dict(name='bench_kept_unequal',withdraw=False,left=(145,5),right=(150,-5)),
        dict(name='withdrawn_control',withdraw=True,left=(147,3),right=(148,-3)),
        dict(name='withdrawn_push_20N',withdraw=True,left=(147,3),right=(148,-3),
             pushes=[(5.,.1,-20.)]),
        dict(name='bench_kept_bias_integral_on',withdraw=False,left=(147,3),right=(148,-3),
             bias=(.03,.03,.15,.15)),
        dict(name='bench_kept_bias_integral_off',withdraw=False,left=(147,3),right=(148,-3),
             bias=(.03,.03,.15,.15),integral=False),
    ]
    chassis=ROOT.parents[1]/'application/chassis'
    files=[chassis/'balance_task/balance_control/balance_control.c',
           chassis/'balance_task/standup_handover/standup_handover.c',
           chassis/'balance_task/standup_handover/standup_handover.h',chassis/'chassis/chassis.c',
           chassis/'model/lqr_ident_table/lqr_ident_table.c',chassis/'model/lqr_ident_table/lqr_ident_table.h',
           ROOT/'handover_host.py',ROOT/'sim_balance.py']
    report=dict(backend='Actual balance_control.c + lqr_gain.c + chassis_model.c + C handover; other loops ported to Python',
        control_period_s=CONTROL_DT,physics_timestep_s=PHYSICS_DT,
        physics_substeps_per_control=PHYSICS_SUBSTEPS,
        duration_s=20.,bench_height_mm=100,
        source_sha256={str(p.relative_to(ROOT.parents[1])):hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
        gain_source_sha256=hashlib.sha256((ROOT/'lqr_gain_diagnostic.json').read_bytes()).hexdigest(),
        limitations='Planar model, ideal state, no motor/CAN delays. Static trim remains invalid. Bench recontact is evaluated separately from settled tail.',
        cases={})
    plotted=[]
    for config in configs:
        rows=[];positions=[];velocities=[]
        def capture(m,d,t):
            positions.append(d.qpos.copy());velocities.append(d.qvel.copy())
        left,right=config['left'],config['right']
        passed=run_bench_standup(k,ud,grid,bench_height=.100,
            init_left=(left[0]/1000,np.radians(left[1])),
            init_right=(right[0]/1000,np.radians(right[1])),dur=20.,verbose=False,
            trajectory_out=rows,trim_pitch_tab=trim,snapshot_callback=capture,
            balance_backend='firmware_c',remove_bench_on_phase2=config['withdraw'],
            handover_pushes=config.get('pushes',()),
            lqr_actuator_bias=config.get('bias',(0.,0.,0.,0.)),
            balance_integral_enabled=config.get('integral',True))
        result=metrics(rows,passed)
        add_recovery_metrics(rows,result)
        tail=rows[-2000:]
        initial=rows[0]
        result.update(config=config,
            initial_state=dict(legs_mm=[1000*initial['leg_l'],1000*initial['leg_r']],
                vertical_heights_mm=[1000*initial['height_l'],1000*initial['height_r']],
                axial_leg_force_N=[initial['force_l'],initial['force_r']],
                wheel_ground_count=initial['wheel_ground_count'],
                bench_force_N=initial['bench_normal'],base_on_bench=initial['base_on_bench']),
            tail_mean_pitch_deg=float(np.degrees(np.mean([r['pitch'] for r in tail]))),
            tail_mean_speed_mps=float(np.mean([r['speed'] for r in tail])),
            tail_integral_wheel_correction_Nm=float(np.mean([-2.*r['integral_speed'] for r in tail])),
            tail_integral_hip_correction_Nm=float(np.mean([-20.*r['integral_pitch'] for r in tail])),
            first_integral_on_s=next((r['t'] for r in rows if r['integral_on']),None))
        for r in rows:
            if r['phase']=='HANDOVER':
                assert not r['integral_on'] and r['integral_speed']==r['integral_pitch']==0.
            assert abs(r['integral_speed'])<=.300001 and abs(r['integral_pitch'])<=.300001
        if not config.get('integral',True):
            assert all(not r['integral_on'] and r['integral_speed']==r['integral_pitch']==0. for r in rows)
        result['integral_gates_and_limits_passed']=True
        name=config['name']
        report['cases'][name]=result
        plotted.append((name,rows))
        with gzip.open(OUT/f'{name}.csv.gz','wt',newline='') as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        np.savez_compressed(OUT/f'{name}_poses.npz',qpos=np.array(positions),qvel=np.array(velocities))
        (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        print(name,json.dumps(result,ensure_ascii=False),flush=True)
    fig,axes=plt.subplots(3,2,figsize=(14,11),sharex=True)
    for name,rows in plotted:
        t=[r['t'] for r in rows]
        values=[np.degrees([r['pitch'] for r in rows]),[r['speed'] for r in rows],
            [500*(r['height_l']+r['height_r']) for r in rows],
            [r['bench_normal'] for r in rows],[-2.*r['integral_speed'] for r in rows],
            [-20.*r['integral_pitch'] for r in rows]]
        for ax,y in zip(axes.flat,values):
            ax.plot(t,y,label=name,lw=1.)
    for ax,title,unit in zip(axes.flat,('Body pitch','Speed','Vertical leg height',
             'Body / bench force','Wheel integral correction','Hip integral correction'),
             ('deg','m/s','mm','N','Nm','Nm')):
        ax.set_title(title);ax.set_ylabel(unit);ax.grid(alpha=.2)
    axes[0,0].legend(fontsize=7)
    for ax in axes[-1,:]:ax.set_xlabel('Time (s)')
    fig.suptitle('Exported 1 ms gains and actual C integral: firmware synchronization validation')
    fig.tight_layout();fig.savefig(OUT/'comparison.png',dpi=150);plt.close(fig)
    report['acceptance_goal']='Allow bench collisions; pass when both wheels remain grounded and pitch/swing/speed/height stay within balance limits for the final 2 s.'
    report['collision_recovery_passed_count']=sum(r.get('collision_recovery_passed',False) for r in report['cases'].values())
    report['case_count']=len(report['cases'])
    (OUT/'results.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    write_report(report)


def write_report(report):
    lines=['# 1 ms 增益同步固件与积分补偿验证','',
        '用户明确要求后，已把先前闭环仿真采用的 21 节点增益表导出至固件并编译。',
        '辨识源文件保持 `diagnostic_only`，静态配平仍为 0/21；未把闭环通过改写成配平通过。',
        '导出表头记录源 JSON SHA256、1 ms 周期、`EQUILIBRIUM_VALID=0` 和候选状态。','',
        '## 运行配置','',
        '- 约 178 mm 是准入下限，须满足双轮承重条件；本场景实际接入约 180.9 mm。',
        '- 使用 C 交接模块平滑接入，垂直腿高参考继续伸到 190 mm。',
        '- 保持运行时 K 行/列缩放为 1、俯仰目标 0；摆角参考仍使用 `theta_static`。',
        '- 新增平滑处理：缓交 300 ms，使用五次 smoothstep，起止斜率与曲率均为 0；腿高参考仍按受限加速度升到 190 mm。',
        '- 新增地面脚轮初态：左/右腿约 179.7/179.8 mm，轮子初始触地；初始腿轴向控制力为 0 N，车身仍由台子支撑。',
        f"- 仿真每次 1 ms 控制更新之间执行 {report['physics_substeps_per_control']} 个物理子步，每个子步 {report['physics_timestep_s']*1000:.1f} ms；控制输出在 10 个子步内保持不变。",
        '- 候选 `u_d` 只用于观测，不作为常值前馈叠加，与此前闭环验证一致。',
        '- 积分增益沿用速度 2、俯仰 20；速度积分作用于轮矩，俯仰积分作用于双腿虚拟摆矩。',
        '- 交接完成、接触检测判定双轮承重后才允许积分；失去承重、起身阶段、方向测试时清零。',
        '- 俯仰/摆角误差 <0.262 rad、俯仰角速度 <0.30 rad/s、摆角速度 <0.50 rad/s，连续 100 ms 接入。',
        '- 退出阈值分别为俯仰 0.45 rad、摆角 0.40 rad、俯仰角速度 0.60 rad/s、摆角速度 1.00 rad/s。',
        '- 每轮积分补偿限 ±0.6 N·m，每腿积分补偿限 ±6 N·m；总 LQR 输出仍限轮 ±3、腿摆矩 ±12 N·m。',
        '- 积分增量若继续把任一同组虚拟输出推向饱和则暂停该积分，反向卸载仍允许。',
        '- 未开启额外的 `theta_trim` 位置慢积分，避免叠加第三套积分。','',
        f"新验收目标下碰后恢复 **{sum(r.get('collision_recovery_passed',False) for r in report['cases'].values())}/{len(report['cases'])}** 组。只要允许台面接触，并在末 2 s 连续满足平衡和腿高条件，即判恢复通过。旧的 `passed` 字段仍表示零重接触的严格验收。",'',
        '## 直接执行固件 C 的 20 s 验证','',
        '主机编译实际 `balance_control.c`、`lqr_gain.c`、增益表和 `chassis_model.c`；',
        '交接也执行 C 模块。其余控制环仍为 Python 移植，模型不含 roll/侧向、实际电机和 CAN 延迟。',
        '保留台子的场景中，最后收稳不等于交接全程无接触，下面分别报告。','',
        '| 场景 | 初始轮接地数 | 初始腿轴向力 N | 碰后恢复 | 末 2 s 俯仰峰值 ° | 再次碰台峰值 N | 最后碰台后恢复时间 s |',
        '|---|---:|---:|---|---:|---:|---:|']
    for name,r in report['cases'].items():
        initial=r['initial_state']
        recovery=r.get('recovery_delay_after_last_collision_s')
        recovery_text='—' if recovery is None else f'{recovery:.3f}'
        lines.append(f"| {name} | {initial['wheel_ground_count']} | {initial['axial_leg_force_N'][0]:.2f}/{initial['axial_leg_force_N'][1]:.2f} | {'是' if r.get('collision_recovery_passed') else '否'} | {r['tail_pitch_max_deg']:.6f} | {r['recontact_peak_N']:.2f} | {recovery_text} |")
    lines += ['',
        '固定偏差对照给两个轮矩各加 +0.03 N·m，两个腿摆矩各加 +0.15 N·m，模拟执行器输出偏差，',
        '从 LQR 接入起保持不变。开启积分的一组最后回到接近水平，关闭积分的一组未收稳。',
        '这不能单独证明误差只来自额外偏差，因为未加偏差的模型本身也依赖积分。','',
        '**允许碰台，不再以零接触作为失败。** 旧 200 ms 三次缓动曲线峰值约 19.5 N；新 300 ms 五次曲线在普通初态下降至约 16.76–17.84 N，但仍会接触。末段双轮支撑、',
        '无台面反力、姿态/速度/腿高收稳通过。额外偏差组接触峰值约 20.85 N。',
        '没有声称本轮修复了台面余量不足的问题。','',
        '## 积分上限与重入条件的依据','',
        '之前验证已使用积分。本轮对照日志显示，保留台子并收稳后，每腿俯仰积分补偿约 −3.765 N·m；',
        '因此只给 ±2 N·m 会留下约 4° 俯仰偏差。最终上限为 ±6 N·m，保留 ±12 N·m 总输出限幅。',
        '该补偿量不属于可忽略的小偏差，不能据此认定静态配平已正确。','',
        '强推扰动会触发角速度退出条件并清零积分。若再接入门槛收紧为 0.15 rad，机器人可能',
        '停在约 12° 的偏斜姿态而始终无法重新配平。最终姿态接入门槛为 0.262 rad，保留',
        '角速度和 100 ms 稳定条件；20 N、100 ms 后推的 C 代码复测已恢复收稳。','',
        '## 检查与产物','',
        '- 6 项 C 控制器行为测试通过：导出/插值/输出一致、迟滞接入、禁止后清零、轮/腿抗饱和、积分限幅、扰动后重新接入。',
        '- 3 项 C 交接模块测试通过。',
        '- 仿真自动断言 HANDOVER 中不积分，积分状态始终不超过各自上限。',
        '- 默认导出仍拒绝无效配平；候选导出要求源文件哈希匹配的通过报告。错误哈希的报告被拒绝，表不变。',
        '- 固件构建通过，既有未使用 recovery 变量及 RWX 链接警告仍存在。',
        '- 编译 ELF 中的 K 和 grid 已与导出 C 的 float32 字节核对；与 JSON 源一致到 float 精度。',
        '- `build/Basic_Framework_MC02.elf/.hex/.bin` 已生成，未烧录。校验和及表校验见 `build.json`。','',
        '```bash',
        'python3 tools/chassis_model/write_firmware_lqr.py --simulation-candidate-report tools/chassis_model/robustness_1ms/results.json',
        'python3 tools/chassis_model/test_balance_integral.py',
        'python3 tools/chassis_model/test_standup_handover.py',
        'python3 tools/chassis_model/validate_firmware_sync.py --summarize-existing',
        'make -j8 GCC_PATH=/home/yeht/arm-gnu-toolchain-14.3.rel1-x86_64-arm-none-eabi/bin',
        '```','',
        '逐毫秒轨迹见 `*.csv.gz`，姿态和速度见 `*_poses.npz`，指标与源码哈希见 `results.json`，',
        '曲线见 `comparison.png`。这组固件 C 复测作为当前同步版本依据；早先 `current_C` 标签',
        '表示替换前固件表，早先 GUI 回放也属于替换前控制器的已保存轨迹。','']
    (OUT/'REPORT.md').write_text('\n'.join(lines))


if __name__=='__main__':main()
