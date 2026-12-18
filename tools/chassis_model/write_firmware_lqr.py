"""把辨识出的 LQR 表 (lqr_gain_diagnostic.json) 写成固件 C 表。

生成 application/chassis/model/lqr_ident_table/lqr_ident_table.c/.h:
默认要求配平有效。用户明确选择闭环仿真候选时，可用
--simulation-candidate-report 提供与源 JSON 哈希匹配的闭环报告。
此路径保留配平无效标记，不将仿真通过改写为配平通过。
"""
import argparse, hashlib, json, numpy as np
from pathlib import Path
from scipy.signal import place_poles

root=Path(__file__).resolve().parents[2]
parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('diagnostic',nargs='?',type=Path,
                    default=root/'tools/chassis_model/lqr_gain_diagnostic.json')
parser.add_argument('--simulation-candidate-report',type=Path)
parser.add_argument('--output-dir',type=Path,
                    help='Write an unvalidated host-test table outside the firmware tree; never exports to app/')
parser.add_argument('--leso-bandwidth',type=float,default=30.0,
                    help='LESO observer pole radius exp(-w*Ts), rad/s (default 30)')
args=parser.parse_args()
diag_path=args.diagnostic
source=diag_path.read_bytes()
source_sha=hashlib.sha256(source).hexdigest()
diag=json.loads(source)
equilibrium_valid=bool(diag.get('equilibrium_valid')) and all(diag['equilibrium_valid'])
candidate_report_sha=None
host_diagnostic_only=False
if not equilibrium_valid:
    if args.simulation_candidate_report is None:
        if args.output_dir is None:
            raise ValueError('Diagnostic gains contain invalid equilibria; refusing firmware export')
        host_diagnostic_only=True
    else:
        report_bytes=args.simulation_candidate_report.read_bytes()
        report=json.loads(report_bytes)
        if report.get('gain_source_sha256')!=source_sha:
            raise ValueError('Closed-loop report does not match this exact gain source')
        cases=report.get('cases',{})
        if not cases or not all(row.get('passed') for row in cases.values()):
            raise ValueError('Closed-loop candidate report must contain passing cases')
        candidate_report_sha=hashlib.sha256(report_bytes).hexdigest()
period=float(diag.get('control_period_s', 0.0))
if not np.isfinite(period) or abs(period-0.001)>1e-12:
    raise ValueError('Gain provenance must specify the firmware control period of 1 ms')
grid=np.asarray(diag['leg_length_grid_m'],float)
K=np.asarray(diag['K'],float)
ud=np.asarray(diag['ud_wheel_then_hip'],float).copy()
# 原样保存 K，配平前馈和参考的启用方式由源诊断记录。
trim=np.asarray(diag['trim_force_moment_wheel_theta_pitch_dz'],float)
support_trim=np.asarray(diag.get('support_force_trim_n',trim[:,:2]),float)
n=len(grid)
use_loaded_trim=bool(diag.get('use_loaded_trim_reference',False))
use_feedforward=bool(diag.get('use_trim_feedforward',False))
use_aux_integral=bool(diag.get('use_aux_integral',True))
simulation_candidate=not equilibrium_valid or diag.get('status')=='loaded_equilibrium_design'
swing_lr=trim[:,6:8].copy() if use_loaded_trim else np.zeros((n,2))
if (grid.ndim!=1 or n<2 or K.shape!=(n,4,10) or ud.shape!=(n,4) or trim.shape!=(n,10)
        or support_trim.shape!=(n,2) or not np.all(np.isfinite(support_trim))
        or not np.all(np.diff(grid)>0)
        or not all(np.all(np.isfinite(a)) for a in (grid,K,ud,trim))):
    raise ValueError('Invalid/nonfinite gain table or grid')
# LESO 数组: 与 K 同一腿长节点、同一内部状态基底和输入顺序。
# A: x(k+1)=A x(k)+B u(k); 扩张状态 [x; d] 的观测器增益 L=[Lx; Ld]。
leso_available=False
leso_A=leso_B=Lx_arr=Ld_arr=None
if 'A' in diag and 'B' in diag:
    leso_A=np.asarray(diag['A'],float)
    leso_B=np.asarray(diag['B'],float)
    if leso_A.shape!=(n,10,10) or leso_B.shape!=(n,10,4):
        raise ValueError('LESO A/B must match grid (n,10,10) and (n,10,4)')
    if not (np.all(np.isfinite(leso_A)) and np.all(np.isfinite(leso_B))):
        raise ValueError('LESO A/B contain nonfinite entries')
    if not (np.isfinite(args.leso_bandwidth) and args.leso_bandwidth>0):
        raise ValueError('--leso-bandwidth must be finite and positive')
    Ts=period
    poles=np.exp(-args.leso_bandwidth*Ts)*np.linspace(0.40,1.00,14)
    C_e=np.zeros((10,14)); C_e[:,:10]=np.eye(10)
    Lx_arr=np.empty((n,10,10)); Ld_arr=np.empty((n,4,10))
    for i in range(n):
        Ae=np.zeros((14,14))
        Ae[:10,:10]=leso_A[i]; Ae[:10,10:]=leso_B[i]; Ae[10:,10:]=np.eye(4)
        res=place_poles(Ae.T,C_e.T,poles)
        L=res.gain_matrix.T
        eigmax=float(np.max(np.abs(np.linalg.eigvals(Ae-L@C_e))))
        if not (np.all(np.isfinite(L)) and eigmax<1.0-1e-9):
            raise ValueError(f'LESO placement failed at node {i}: eigmax={eigmax}')
        Lx_arr[i]=L[:10]; Ld_arr[i]=L[10:]
    leso_available=True

qdiag=diag.get('Q_diagonal')
rdiag=diag.get('R_diagonal')
if qdiag is not None and (len(qdiag)!=10 or not np.all(np.isfinite(qdiag))):
    raise ValueError('Q_diagonal must contain 10 finite weights')
if rdiag is not None and (len(rdiag)!=4 or not np.all(np.isfinite(rdiag))):
    raise ValueError('R_diagonal must contain 4 finite weights')

metadata=[]
if qdiag is not None:
    metadata.append(' * Q base diagonal: '+json.dumps(qdiag,separators=(',',':')))
if 'swing_difference_weight' in diag:
    metadata.append(' * Additional Q cost: %s * (thetaL-thetaR)^2.' % diag['swing_difference_weight'])
if diag.get('short_leg_weights'):
    metadata.append(' * Short-leg cost schedule: '+json.dumps(diag['short_leg_weights'],separators=(',',':')))
if diag.get('long_leg_weights'):
    metadata.append(' * Long-leg cost schedule: '+json.dumps(diag['long_leg_weights'],separators=(',',':')))
if rdiag is not None:
    metadata.append(' * R diagonal: '+json.dumps(rdiag,separators=(',',':')))
if 'gain_postprocessing' in diag:
    metadata.append(' * Gain postprocessing: '+str(diag['gain_postprocessing']))
if 'input_difference' in diag:
    metadata.append(' * Input difference: '+str(diag['input_difference']))
if 'physics_timestep_s' in diag and 'physics_substeps_per_control' in diag:
    metadata.append(' * Physics step: %s s x %s substeps per control period.' %
                    (diag['physics_timestep_s'],diag['physics_substeps_per_control']))
if leso_available:
    metadata.append(' * LESO: discrete augmented [x;d], poles exp(-%.3f*Ts)*linspace(0.4,1.0,14).' % args.leso_bandwidth)
metadata_text='\n'.join(metadata)

def fmt(v):
    t='%.9g'%float(v)
    if ('.' not in t) and ('e' not in t):
        t+='.0'
    return t+'f'

def carr(a):
    if a.ndim==0:
        return fmt(a)
    separator=',\n    ' if a.ndim>=2 else ', '
    return '{'+separator.join(carr(x) for x in a)+'}'

hdr='''/* Generated by tools/chassis_model/write_firmware_lqr.py. Do not edit.
%s
 */
#ifndef LQR_IDENT_TABLE_H
#define LQR_IDENT_TABLE_H

#define LQR_IDENT_GRID_N %d
#define LQR_IDENT_CONTROL_PERIOD_S 0.001f
#define LQR_IDENT_EQUILIBRIUM_VALID %d
#define LQR_IDENT_SIMULATION_CANDIDATE %d
#define LQR_IDENT_USE_TRIM_FEEDFORWARD %d
#define LQR_IDENT_USE_LOADED_TRIM %d
#define LQR_IDENT_USE_AUX_INTEGRAL %d
#define LQR_IDENT_HAS_LEG_TRIMS 1
#define LQR_IDENT_HAS_SUPPORT_TRIM 1
#define LQR_IDENT_HAS_LESO %d
#define LQR_IDENT_LESO_BANDWIDTH_RAD_S %.6gf
#define LQR_IDENT_SOURCE_SHA256 "%s"

extern const float lqr_ident_grid[LQR_IDENT_GRID_N];
extern const float lqr_ident_K[LQR_IDENT_GRID_N][4][10];
extern const float lqr_ident_ud[LQR_IDENT_GRID_N][4];
extern const float lqr_ident_trim_pitch[LQR_IDENT_GRID_N];
extern const float lqr_ident_trim_swing[LQR_IDENT_GRID_N];
extern const float lqr_ident_trim_swing_lr[LQR_IDENT_GRID_N][2];
extern const float lqr_ident_support_force[LQR_IDENT_GRID_N][2];
#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
extern const float lqr_ident_leso_A[LQR_IDENT_GRID_N][10][10];
extern const float lqr_ident_leso_B[LQR_IDENT_GRID_N][10][4];
extern const float lqr_ident_leso_Lx[LQR_IDENT_GRID_N][10][10];
extern const float lqr_ident_leso_Ld[LQR_IDENT_GRID_N][4][10];
#endif

#endif /* LQR_IDENT_TABLE_H */
''' % (metadata_text,n,int(equilibrium_valid),int(simulation_candidate),
       int(use_feedforward),int(use_loaded_trim),int(use_aux_integral),
       int(leso_available),args.leso_bandwidth,source_sha)

src='''/* Generated by tools/chassis_model/write_firmware_lqr.py. Do not edit.
 * Source SHA256: %s
 * Equilibrium valid: %d. Simulation candidate: %d.
 * Closed-loop report SHA256: %s
 * Candidate export does not certify a stationary equilibrium.
 */
#include "lqr_ident_table.h"

const float lqr_ident_grid[LQR_IDENT_GRID_N] = %s;
const float lqr_ident_K[LQR_IDENT_GRID_N][4][10] = %s;
const float lqr_ident_ud[LQR_IDENT_GRID_N][4] = %s;
const float lqr_ident_trim_pitch[LQR_IDENT_GRID_N] = %s;
const float lqr_ident_trim_swing[LQR_IDENT_GRID_N] = %s;
const float lqr_ident_trim_swing_lr[LQR_IDENT_GRID_N][2] = %s;
const float lqr_ident_support_force[LQR_IDENT_GRID_N][2] = %s;
''' % (source_sha,int(equilibrium_valid),int(simulation_candidate),
       candidate_report_sha or ('host diagnostic only; no validation' if host_diagnostic_only else 'not required'),
       carr(grid),carr(K),carr(ud),carr(trim[:,8]),carr(swing_lr.mean(axis=1)),carr(swing_lr),carr(support_trim))
if leso_available:
    src += '''#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
const float lqr_ident_leso_A[LQR_IDENT_GRID_N][10][10] = %s;
const float lqr_ident_leso_B[LQR_IDENT_GRID_N][10][4] = %s;
const float lqr_ident_leso_Lx[LQR_IDENT_GRID_N][10][10] = %s;
const float lqr_ident_leso_Ld[LQR_IDENT_GRID_N][4][10] = %s;
#endif
''' % (carr(leso_A),carr(leso_B),carr(Lx_arr),carr(Ld_arr))

if args.output_dir is None:
    out_h=root/'application/chassis/model/lqr_ident_table/lqr_ident_table.h'
    out_c=root/'application/chassis/model/lqr_ident_table/lqr_ident_table.c'
else:
    out_dir=args.output_dir.resolve()
    firmware_dir=(root/'application/chassis/model').resolve()
    if out_dir==firmware_dir or firmware_dir in out_dir.parents:
        raise ValueError('--output-dir must not be inside the firmware source tree')
    out_dir.mkdir(parents=True,exist_ok=True)
    out_h=out_dir/'lqr_ident_table.h'
    out_c=out_dir/'lqr_ident_table.c'
out_h.write_text(hdr,encoding='utf-8')
out_c.write_text(src,encoding='utf-8')
print("wrote",out_h)
print("wrote",out_c)
print("grid:",grid.tolist())
print("trim pitch(deg):",np.round(np.degrees(trim[:,8]),1).tolist())
print("trim swing L/R(deg):",np.round(np.degrees(swing_lr),3).tolist())
print('equilibrium_valid:',equilibrium_valid,'simulation_candidate:',simulation_candidate,
      'host_diagnostic_only:',host_diagnostic_only)
