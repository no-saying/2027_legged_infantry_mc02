"""从 MuJoCo 辨识 10 态离散 A/B，逐腿长求平衡点与 LQR K。

用法: python3 tools/chassis_model/identify_lqr_table.py
依赖: 先运行 generate_model.py 生成腿长/质量参数与 poly2d 系数。

方法（2026-12-05 重写）:
  - 平衡点：在站立姿态附近，用"一次 mj_step 之后 10 维状态的漂移"作为残差，
    解 [FL,FR,ML,MR,TwL,TwR,θL,θR,pitch,dz]。漂移里包含垂直速度和轮子接触，
    不会再出现"腿悬空/单轮着地"的假解。
- 线性化：对每个状态/执行器做一次 1 ms 控制周期有限差分；每个周期内
  MuJoCo 用 10 个 0.1 ms 物理步长积分，输入在子步间保持不变。A/B 是
  **1 ms 离散矩阵**（与固件 1 kHz 一致）。
  - LQR：直接用离散 DARE；记录含位置反馈的完整闭环半径，另保留禁用位置列的诊断半径。
  - 静态检查：用恒定配平输入检查 50 ms 内的轮速、腿速和机体漂移，拒绝瞬时假平衡。
  - --loaded-trims 使用真实 C 腿长环的加载稳态及内部状态，逐节点回放后辨识。
  - --design-without-stiction 仅在辨识时去除库仑摩擦，随后恢复原模型。
  - 输出为候选数据，使用 validate_lqr_k_candidates.py 验证固件 C 闭环。
"""
import argparse
import numpy as np, mujoco, json
from pathlib import Path
from scipy.optimize import least_squares
from scipy.linalg import solve_discrete_are
from sim_balance import *
from output_host import FirmwareLegLength, STATE_SIGNS, STATE_BASIS
import weakref

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--speed-weight',type=float,default=40.0,
                    help='Q weight for longitudinal speed error (state 1)')
parser.add_argument('--position-weight',type=float,default=50.0,
                    help='Q weight for longitudinal position error (state 0)')
parser.add_argument('--wheel-r-weight',type=float,default=4.0,
                    help='R weight for each wheel torque; lower gives wheels more authority')
parser.add_argument('--yaw-rate-weight',type=float,default=10.0)
parser.add_argument('--yaw-weight',type=float,default=100.0)
parser.add_argument('--hip-r-weight',type=float,default=3.0)
parser.add_argument('--swing-weight',type=float,default=100.0)
parser.add_argument('--loaded-trims',type=Path,nargs='+',
                    help='stationary firmware_trim NPZ files, sorted by their measured leg length')
parser.add_argument('--design-without-stiction',action='store_true',
                    help='omit Coulomb friction during identification, restore it for validation')
parser.add_argument('--output-json',type=Path,
                    default=Path(__file__).resolve().with_name('lqr_gain_diagnostic.json'))
parser.add_argument('--output-npz',type=Path,default=Path('/tmp/id_table_diagnostic.npz'))
parser.add_argument('--com-align',action='store_true',
                    help='synthetic diagnostic only: shift base_link COM over the wheel axle '
                         '(real robot balances at rest with ~0 wheel torque); without it the MJCF '
                         'COM is ~16 mm behind the axle and the static trim needs most of the '
                         '3 N·m wheel limit, failing the 50 ms stationarity check')
args=parser.parse_args() if __name__=='__main__' else parser.parse_args([])
if not np.isfinite(args.speed_weight) or args.speed_weight <= 0:
    parser.error('--speed-weight must be finite and positive')
if not np.isfinite(args.position_weight) or args.position_weight <= 0:
    parser.error('--position-weight must be finite and positive')
if not np.isfinite(args.wheel_r_weight) or args.wheel_r_weight <= 0:
    parser.error('--wheel-r-weight must be finite and positive')
for weight in (args.yaw_weight, args.yaw_rate_weight, args.hip_r_weight, args.swing_weight):
    if not np.isfinite(weight) or weight <= 0:
        parser.error('all design weights must be finite and positive')

def align_com_diagnostic():
    """Optional synthetic COM experiment; never evidence of hardware alignment."""
    dd=mujoco.MjData(m); dd.qpos[:]=Q_STAND; mujoco.mj_forward(m,dd)
    total=float(m.body_mass.sum())
    com=np.sum(m.body_mass[:,None]*dd.xipos,axis=0)/total
    axle=np.mean([dd.xanchor[jid(n)] for n in ('wheel_L','wheel_R')],axis=0)
    dy=float(axle[1]-com[1])*total/float(m.body_mass[1])
    m.body_ipos[1] += dd.xmat[1].reshape(3,3).T @ np.array([0.,dy,0.])
    print(f'[synthetic COM diagnostic] base COM shifted by {dy:+.6f} m in world Y')


COM_FWD_BIAS=0.0
WHEEL_TORQUE_MAX=3.0      # 与当前固件 BalanceControl_Update 的轮矩限幅一致
JOINT_TORQUE_MAX=40.0     # OutputMap_Apply 的关节限幅
EQUILIBRIUM_HORIZON_STEPS=50   # 配平求解的开环时长 (ms), 1 ms 会找到假平衡
DT=CONTROL_DT
if not np.isclose(m.opt.timestep, PHYSICS_DT, rtol=0.0, atol=1e-12):
    raise ValueError(f'MuJoCo physics timestep {m.opt.timestep} does not match {PHYSICS_DT}')
if not np.isclose(PHYSICS_SUBSTEPS*m.opt.timestep,DT,rtol=0.0,atol=1e-12):
    raise ValueError('Physics substeps must sum to exactly one 1 ms control period')

def apply_ctrl(dd, FL, FR, ML, MR, TwL, TwR):
    return apply_firmware_output(m,dd,[FL,FR],
        [np.clip(TwL,-WHEEL_TORQUE_MAX,WHEEL_TORQUE_MAX),
         np.clip(TwR,-WHEEL_TORQUE_MAX,WHEEL_TORQUE_MAX),ML,MR])


_leg_hosts=weakref.WeakKeyDictionary()

def apply_ctrl_servo(dd,L,ML,MR,TwL,TwR):
    # Firmware leg loop runs at 500 Hz, holding output between updates.
    if dd not in _leg_hosts:
        _leg_hosts[dd]=[FirmwareLegLength(),float('-inf'),None]
    host,last_time,force=_leg_hosts[dd]
    if dd.time-last_time >= .002-1e-10:
        force=host.command(m,dd,[L,L],state(dd)['th_b'],dt=.002)
        _leg_hosts[dd]=[host,dd.time,force]
    apply_ctrl(dd,*force,ML,MR,TwL,TwR)
    return force


def x10(dd):
    st=state(dd)
    return np.array([st['s'],st['s_d'],st['phi'],st['phi_d'],st['thL'],st['thLd'],
                     st['thR'],st['thRd'],st['th_b'],st['pr']])

def rotb(d,ang,ax):
    # 平面基座: pitch 用 base_pitch 铰, yaw 用 base_yaw 铰 (roll/横向不建模)
    d.qpos[jq('base_pitch' if ax=='x' else 'base_yaw')]+=ang

def pose_at_free(L, theta_l, theta_r, pitch):
    q=Q_STAND.copy()
    for nm,cl,ct,theta in (
        (('thigh_R','rocker_R1_joint'),KLR,KTR,theta_r),
        (('thigh_L','rocker_L1_joint '),KLL,KTL,theta_l)):
        seed=[q[jq(nm[0])],q[jq(nm[1])]]
        g=lambda v: np.array([p2(cl,v[0],v[1])[0]-L, p2(ct,v[0],v[1])[0]-theta])
        q[jq(nm[0])],q[jq(nm[1])]=least_squares(
            g,seed,xtol=1e-9,ftol=1e-9,gtol=1e-9,max_nfev=30).x
    d=mujoco.MjData(m); d.qpos[:]=q; rotb(d,pitch,'x')
    q=close(d.qpos.copy())
    d.qpos[:]=q; mujoco.mj_kinematics(m,d)
    bottom=min(d.geom_xpos[i][2]-r for i,r in zip(WHEEL_CONTACT_IDS,WHEEL_RADII))
    q[jq('base_z')]+=(FLOOR-0.001)-bottom
    return q

def leg_pose(L,side,theta):
    q=QS_L[L].copy()
    nm,cl,ct=(('thigh_L','rocker_L1_joint '),KLL,KTL) if side=='L' else (('thigh_R','rocker_R1_joint'),KLR,KTR)
    g=lambda v: np.array([p2(cl,v[0],v[1])[0]-L, p2(ct,v[0],v[1])[0]-theta])
    q[jq(nm[0])],q[jq(nm[1])]=least_squares(
        g,[q[jq(nm[0])],q[jq(nm[1])]],xtol=1e-9,ftol=1e-9,gtol=1e-9,max_nfev=30).x
    return close(q)

def body_pose(QS,axis,angle):
    dtmp=mujoco.MjData(m); dtmp.qpos[:]=QS; rotb(dtmp,angle,axis)
    return dtmp.qpos.copy()

grid=np.linspace(0.125,0.330,21)   # 加密到 21 段 (约 10mm 一段)
LQR_EFFECTIVE_MIN=0.176           # 与 balance_control.c 的 LQR_SCHED_MIN 一致
DIAGNOSTIC_OUT=args.output_npz
DIAGNOSTIC_JSON=args.output_json


Ks=[]; UDs=[]; trims=[]; rads=[]; full_rads=[]; valids=[]; trims_res=[]; As=[]; Bs=[]
stationary_checks=[]

def solve_trim(L,guess=None):
    """Find a static trim with independent leg angles and body pitch.

    2026-12-09: 原来把腿长力 F 当自由变量恒定, MuJoCo 里腿长可自由伸缩,
    等于一根软弹簧把俯仰撑稳 (A[9,8] 一直为负). 用伺服锁住腿长后接近
    10 态模型的假设 (腿长是参数, 不是自由度), 俯仰应恢复不稳定。
    配平仍用 EQUILIBRIUM_HORIZON_STEPS (50 ms) 的开环漂移, 先 10 步粗解再精修。
    """
    W=np.array([10.,5.,1.,1.,10.,10.,1.,1.])
    def drift_h(x,steps):
        ML,MR,TwL,TwR,thl,thr,pitch,dz=x
        q=pose_at_free(L,thl,thr,pitch); q[jq('base_z')]+=dz
        d=mujoco.MjData(m); d.qpos[:]=q; d.qvel[:]=0.
        for _ in range(int(steps)):
            apply_ctrl_servo(d,L,ML,MR,TwL,TwR)
            step_control_period(m,d)
        st=state(d); horizon=DT*float(steps)
        return np.array([st['s_d'],st['phi_d'],st['thLd'],st['thRd'],st['pr'],
                         d.qvel[m.jnt_dofadr[jid('base_z')]],
                         (st['lL']-L)/horizon,(st['lR']-L)/horizon])
    def resid_h(x,steps): return W*drift_h(x,steps)
    lo=np.array([-25.,-25.,-WHEEL_TORQUE_MAX,-WHEEL_TORQUE_MAX,
                 -0.15,-0.15,-0.15,-0.005])
    hi=np.array([25.,25.,WHEEL_TORQUE_MAX,WHEEL_TORQUE_MAX,
                 0.15,0.15,0.15,0.005])
    xs=np.array([5.,5.,3.,3.,.05,.05,.05,.005])
    seeds=[np.array([0.5,0.5,2.,2.,0.,0.,0.,0.]),
           np.array([0.,0.,1.,1.,0.,0.,0.,0.]),
           np.array([0.5,0.5,0.,0.,0.05,0.05,-0.05,0.])]
    if guess is not None:
        gx=np.asarray(guess,float)
        if len(gx)>=10:
            gx=np.array([gx[2],gx[3],gx[4],gx[5],gx[6],gx[7],gx[8],gx[9]])
        seeds=[np.asarray(gx[:8],float)]+seeds[:1]
    coarse=int(min(10,EQUILIBRIUM_HORIZON_STEPS))
    best=None
    for seed in seeds:
        s=least_squares(lambda x: resid_h(x,coarse),np.asarray(seed,float),
                        bounds=(lo,hi),xtol=1e-10,ftol=1e-10,gtol=1e-10,
                        max_nfev=200,diff_step=1e-4,x_scale=xs)
        v=float(np.linalg.norm(resid_h(s.x,coarse)))
        if best is None or v<best[0]: best=(v,s.x)
    s=least_squares(lambda x: resid_h(x,EQUILIBRIUM_HORIZON_STEPS),best[1],
                    bounds=(lo,hi),xtol=1e-12,ftol=1e-12,gtol=1e-12,
                    max_nfev=80,diff_step=1e-4,x_scale=xs)
    v=float(np.linalg.norm(resid_h(s.x,EQUILIBRIUM_HORIZON_STEPS)))
    ML,MR,TwL,TwR,thl,thr,pitch,dz=s.x
    q=pose_at_free(L,thl,thr,pitch); q[jq('base_z')]+=dz
    d=mujoco.MjData(m); d.qpos[:]=q; d.qvel[:]=0.; mujoco.mj_forward(m,d)
    FL,FR=FirmwareLegLength().command(m,d,[L,L],state(d)['th_b'],dt=.002)
    x=np.array([FL,FR,ML,MR,TwL,TwR,thl,thr,pitch,dz])
    return v,x,drift_h(s.x,EQUILIBRIUM_HORIZON_STEPS)

def loaded_state_lift(qpos):
    """Lift five measured coordinates onto loaded linkage/contact tangents.

    Preserve the current soft-constraint deflection. Wheel velocities follow
    rolling contact, including motion caused by pitch and leg swing.
    """
    data=mujoco.MjData(m)
    data.qpos[:]=qpos
    mujoco.mj_forward(m,data)
    st=state(data)
    measured=np.zeros((7,m.nv))
    for row,name in ((0,'base_y'),(1,'base_yaw'),(4,'base_pitch')):
        measured[row,m.jnt_dofadr[jid(name)]]=1.
    for side,row,length_row in (('L',2,5),('R',3,6)):
        names=('thigh_'+side,'rocker_'+side+'1_joint'+(' ' if side=='L' else ''))
        dofs=m.jnt_dofadr[[jid(name) for name in names]]
        measured[row,dofs]=[st['at'+side],st['bt'+side]]
        measured[length_row,dofs]=[st['al'+side],st['bl'+side]]
    constraints=[measured,data.efc_J.reshape(data.nefc,m.nv)[:data.ne]]
    for side in ('L','R'):
        wheel=jid('wheel_'+side)
        point=data.xanchor[wheel].copy()
        point[2]-=Rw
        position_jacobian=np.zeros((3,m.nv))
        rotation_jacobian=np.zeros((3,m.nv))
        mujoco.mj_jac(m,data,position_jacobian,rotation_jacobian,point,
                      m.jnt_bodyid[wheel])
        constraints.append(position_jacobian[[2,1]])
    system=np.vstack(constraints)
    target=np.zeros((len(system),5))
    target[:5]=np.eye(5)
    lift=np.linalg.lstsq(system,target,rcond=1e-8)[0]
    error=float(np.max(np.abs(system@lift-target)))
    if error>1e-3:
        raise ValueError(f'Loaded state lift violates contact/linkage constraints: {error}')
    return lift


def linearize(L,x,qpos=None,leg_state=None,design_without_stiction=False):
    """Identify one 1 ms transition, optionally excluding Coulomb stiction.

    Static friction can lock a differential leg mode during tiny perturbations.
    Excluding it during design avoids relying on that lock for stability. The
    caller must validate gains on the original nonlinear, frictional plant.
    """
    friction=m.dof_frictionloss.copy()
    try:
        if design_without_stiction:
            m.dof_frictionloss[:]=0.
        return _linearize(L,x,qpos,leg_state)
    finally:
        m.dof_frictionloss[:]=friction


def _linearize(L,x,qpos=None,leg_state=None):
    global QS_L
    FL,FR,ML,MR,TwL,TwR,thl,thr,pitch,dz=x
    if qpos is None:
        QS=pose_at_free(L,thl,thr,pitch)
        QS[jq('base_z')]+=dz
    else:
        QS=np.asarray(qpos,float).copy()
    lift=loaded_state_lift(QS)
    QS_L[L]=QS
    hp=1e-4; hv=1e-3
    def step(qp=None,vp=None,du=(0,0,0,0)):
        d=mujoco.MjData(m); d.qpos[:]=QS; d.qvel[:]=0.
        if leg_state is not None:
            host=FirmwareLegLength()
            host.restore(leg_state)
            _leg_hosts[d]=[host,float('-inf'),None]
        if qp: qp(d)
        if vp: vp(d)
        apply_ctrl_servo(d,L,ML+du[2],MR+du[3],TwL+du[0],TwR+du[1])
        step_control_period(m,d)
        return x10(d)
    base=step()
    A=np.zeros((10,10)); B=np.zeros((10,4))
    for coordinate in range(5):
        tangent=lift[:,coordinate]
        def position(sign):
            return lambda d: mujoco.mj_integratePos(m,d.qpos,tangent,sign*hp)
        def velocity(sign):
            return lambda d: d.qvel.__setitem__(slice(None),sign*hv*tangent)
        A[:,2*coordinate]=(step(qp=position(1.))-step(qp=position(-1.)))/(2*hp)
        A[:,2*coordinate+1]=(step(vp=velocity(1.))-step(vp=velocity(-1.)))/(2*hv)
    # 速度列已经按 hv 归一；位置列按 hp
    input_trim=np.asarray([TwL,TwR,ML,MR],float)
    input_limits=np.asarray([WHEEL_TORQUE_MAX,WHEEL_TORQUE_MAX,
                             JOINT_TORQUE_MAX,JOINT_TORQUE_MAX],float)
    for k in range(4):
        h=1e-3
        plus=np.zeros(4); minus=np.zeros(4)
        if input_trim[k] >= input_limits[k]-h:
            # At an upper actuator limit, a positive perturbation is clipped
            # and falsely produces a zero B column. Differentiate inward.
            minus[k]=-h
            B[:,k]=(base-step(du=minus))/h
        elif input_trim[k] <= -input_limits[k]+h:
            plus[k]=h
            B[:,k]=(step(du=plus)-base)/h
        else:
            plus[k]=h; minus[k]=-h
            B[:,k]=(step(du=plus)-step(du=minus))/(2*h)
    # Whole-basis change BEFORE DARE. Do not patch individual K columns.
    S=np.diag(STATE_SIGNS)
    return S@A@S, S@B, S@base

def check_stationary_trim(L, x, qpos=None, leg_state=None):
    """Reject instantaneous trims that accelerate hidden wheel/leg states.

    This 50 ms validity rollout uses 50 control holds, each with ten 0.1 ms
    physical integrations. A/B still span exactly one 1 ms control period.
    """
    FL,FR,ML,MR,TwL,TwR,thl,thr,pitch,dz=x
    if qpos is None:
        q=pose_at_free(L,thl,thr,pitch); q[jq('base_z')]+=dz
    else:
        q=np.asarray(qpos,float).copy()
    d=mujoco.MjData(m); d.qpos[:]=q; d.qvel[:]=0.
    if leg_state is not None:
        leg=FirmwareLegLength()
        leg.restore(leg_state)
        _leg_hosts[d]=[leg,float('-inf'),None]
    metrics=dict(wheel_rim_speed_max=0., body_speed_max=0.,
                 angular_rate_max=0., leg_rate_max=0.)
    contact_ok=True
    for _ in range(50):
        apply_ctrl_servo(d,L,ML,MR,TwL,TwR)
        step_control_period(m,d)
        touching={geom for contact in d.contact for geom in (contact.geom1,contact.geom2)}
        contact_ok &= set(WHEEL_CONTACT_IDS).issubset(touching)
        st=state(d)
        metrics['wheel_rim_speed_max']=max(metrics['wheel_rim_speed_max'],
            *(abs(d.qvel[m.jnt_dofadr[jid(n)]]*Rw) for n in ('wheel_L','wheel_R')))
        metrics['body_speed_max']=max(metrics['body_speed_max'],abs(st['s_d']))
        metrics['angular_rate_max']=max(metrics['angular_rate_max'],
            abs(st['thLd']),abs(st['thRd']),abs(st['pr']),abs(st['phi_d']))
        metrics['leg_rate_max']=max(metrics['leg_rate_max'],abs(st['lLd']),abs(st['lRd']))
    metrics['wheel_contact_throughout']=bool(contact_ok)
    metrics['valid']=bool(contact_ok and metrics['wheel_rim_speed_max']<.01 and
                          metrics['body_speed_max']<.01 and
                          metrics['angular_rate_max']<.05 and
                          metrics['leg_rate_max']<.01)
    return metrics

QS_L={}

def design_loaded_table():
    """Design every scheduling node around the saved C leg-loop operating point."""
    import hashlib

    qdiag=[args.position_weight,args.speed_weight,args.yaw_weight,args.yaw_rate_weight,
           args.swing_weight,60.,args.swing_weight,60.,2000.,200.]
    rdiag=[args.wheel_r_weight,args.wheel_r_weight,args.hip_r_weight,args.hip_r_weight]
    rows=[]
    for path in args.loaded_trims:
        metadata=json.loads(path.with_suffix('.json').read_text())
        length=float(metadata['length_ref_m'])
        with np.load(path) as saved:
            qpos=saved['qpos'].copy()
            trim=saved['trim'].copy()
            leg_state=saved['leg_state'].tobytes()
        if not .100 <= length <= .330:
            raise ValueError(f'{path}: length outside the scheduling interval')
        data=mujoco.MjData(m)
        data.qpos[:]=qpos
        mujoco.mj_forward(m,data)
        measured=state(data)
        if max(abs(measured[key]-length) for key in ('lL','lR')) > .0005:
            raise ValueError(f'{path}: saved pose disagrees with the target length')
        stationary=check_stationary_trim(length,trim,qpos,leg_state)
        if not stationary['valid']:
            raise ValueError(f'{path}: saved C leg-loop equilibrium failed replay')
        A,B,_=linearize(length,trim,qpos,leg_state,args.design_without_stiction)
        Q,R=np.diag(qdiag),np.diag(rdiag)
        P=solve_discrete_are(A,B,Q,R)
        K=np.linalg.solve(R+B.T@P@B,B.T@P@A)
        radius=float(np.max(np.abs(np.linalg.eigvals(A-B@K))))
        if not np.all(np.isfinite(K)) or radius >= 1.:
            raise ValueError(f'{path}: unstable or nonfinite local DARE solution')
        rows.append(dict(length=length,trim=trim,K=K,A=A,B=B,radius=radius,
                         support_trim=metadata.get('support_trim_n', trim[:2].tolist()),
                         stationary=stationary,source=str(path),
                         sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
        print(f'loaded L={length:.3f}, radius={radius:.9f}, stationary=True',flush=True)
    rows.sort(key=lambda row:row['length'])
    lengths=[row['length'] for row in rows]
    if len(rows)<2 or not np.all(np.diff(lengths)>0):
        raise ValueError('loaded table requires at least two distinct leg lengths')
    report=dict(
        status='loaded_equilibrium_design',control_period_s=DT,
        physics_timestep_s=PHYSICS_DT,physics_substeps_per_control=PHYSICS_SUBSTEPS,
        method='loaded closed-chain tangent finite differences, one 1ms period, raw discrete DARE',
        gain_postprocessing='none',state_basis=STATE_BASIS,
        design_without_stiction=args.design_without_stiction,
        use_trim_feedforward=True,use_loaded_trim_reference=True,use_aux_integral=False,
        Q_diagonal=qdiag,R_diagonal=rdiag,leg_length_grid_m=lengths,
        K=[row['K'].tolist() for row in rows],
        A=[row['A'].tolist() for row in rows],B=[row['B'].tolist() for row in rows],
        ud_wheel_then_hip=[row['trim'][[4,5,2,3]].tolist() for row in rows],
        trim_force_moment_wheel_theta_pitch_dz=[row['trim'].tolist() for row in rows],
        support_force_trim_n=[row['support_trim'] for row in rows],
        closed_loop_radius_full=[row['radius'] for row in rows],
        stationary_trim_check_50ms=[row['stationary'] for row in rows],
        equilibrium_valid=[True]*len(rows),
        trim_sources=[dict(path=row['source'],sha256=row['sha256']) for row in rows],
        limitations=['local initialized equilibria; nonlinear scheduled validation required',
                     'leg integral initialization is an identification operating point only'])
    DIAGNOSTIC_JSON.parent.mkdir(parents=True,exist_ok=True)
    DIAGNOSTIC_JSON.write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
    np.savez(DIAGNOSTIC_OUT,grid=lengths,K=[row['K'] for row in rows],
             A=[row['A'] for row in rows],B=[row['B'] for row in rows])

def main():
    if args.loaded_trims:
        if args.com_align:
            parser.error('--loaded-trims uses the original plant COM')
        design_loaded_table()
        return
    if args.com_align:
        align_com_diagnostic()
    DIAGNOSTIC_OUT.unlink(missing_ok=True)
    trim_cache={}; prev_x=None
    for L0 in grid:
        L=max(float(L0),LQR_EFFECTIVE_MIN)
        if L in trim_cache:
            v,x=trim_cache[L]
        else:
            v,x,dr=solve_trim(L,guess=prev_x)
            trim_cache[L]=(v,x); prev_x=x
        A,B,base=linearize(L,x,design_without_stiction=args.design_without_stiction)
        Qd=np.diag([args.position_weight,args.speed_weight,args.yaw_weight,args.yaw_rate_weight,100.,60.,100.,60.,2000.,200.])
        Rd=np.diag([args.wheel_r_weight,args.wheel_r_weight,args.hip_r_weight,args.hip_r_weight])
        try:
            P=solve_discrete_are(A,B,Qd,Rd); K=np.linalg.solve(Rd+B.T@P@B,B.T@P@A)
        except (np.linalg.LinAlgError,ValueError):
            K=np.full((4,10),np.nan)
        # Keep the discrete DARE gain unchanged. Reflection averaging and manual
        # position/speed column scaling previously moved several scheduled poles
        # outside the unit circle under the current 0.1 ms physical model.
        Ks.append(K)
        FL,FR,ML,MR,TwL,TwR,thl,thr,pitch,dz=x
        ud=np.array([TwL,TwR,ML,MR])
        UDs.append(ud); trims.append(x.copy())
        Kc=K.copy(); Kc[:,0]=0.0
        try:
            ev=np.linalg.eigvals(A-B@Kc)
            mag=np.abs(ev); mag=mag[np.abs(mag-1.0)>1e-6]
            rad=float(np.max(mag)) if len(mag) else float('nan')
        except np.linalg.LinAlgError:
            rad=float('nan')
        rads.append(rad)
        full_rad=float(np.max(np.abs(np.linalg.eigvals(A-B@K)))) if np.all(np.isfinite(K)) else float('nan')
        full_rads.append(full_rad)
        stationary=check_stationary_trim(L,x)
        stationary_checks.append(stationary)
        trims_res.append(v)
        # 轮子接触
        d=mujoco.MjData(m); q=pose_at_free(L,thl,thr,pitch); q[jq('base_z')]+=dz
        d.qpos[:]=q; d.qvel[:]=0.; mujoco.mj_forward(m,d)
        touching=set()
        for ci in range(d.ncon):
            touching.update((d.contact[ci].geom1,d.contact[ci].geom2))
        contact_ok=set(WHEEL_CONTACT_IDS).issubset(touching)
        valid=bool(np.isfinite(full_rad) and full_rad<1.0 and v<0.15 and contact_ok
                   and stationary['valid']
                   and max(abs(TwL),abs(TwR))<=WHEEL_TORQUE_MAX+1e-6
                   and np.all(np.isfinite(K)))
        valids.append(valid)
        As.append(A.copy()); Bs.append(B.copy())
        print(f" L={L0:.3f} (solve {L:.3f}): F=({FL:5.1f},{FR:5.1f}) M=({ML:+.2f},{MR:+.2f}) "
              f"Tw=({TwL:+.2f},{TwR:+.2f}) θ=({np.degrees(thl):+.1f},{np.degrees(thr):+.1f})° "
              f"pitch={np.degrees(pitch):+.1f}° trim_res={v:.3f} 半径={rad:.4f} "
              f"wheel_rim_50ms={stationary['wheel_rim_speed_max']:.3f}m/s "
              f"k_max={np.nanmax(np.abs(K)):.1f} {'VALID' if valid else 'DIAGNOSTIC ONLY'}")

    np.savez(DIAGNOSTIC_OUT,grid=grid,K=np.array(Ks),ud=np.array(UDs),trim=np.array(trims),
             rad=np.array(rads),full_rad=np.array(full_rads),valid=np.array(valids),trim_res=np.array(trims_res),
             A=np.array(As),B=np.array(Bs))
    DIAGNOSTIC_JSON.write_text(json.dumps({
        'status':'identified' if all(valids) else 'partially_valid' if any(valids) else 'diagnostic_only',
        'method':'one 1ms control-period finite difference using ten 0.1ms held-input physics substeps; discrete A/B; DARE; trim by one-control-step drift',
        'input_difference':'central difference; inward one-sided difference at actuator limits',
        'gain_postprocessing':'none; raw discrete DARE gain in firmware internal state basis',
        'state_basis':STATE_BASIS,
        'synthetic_com_shift':bool(args.com_align),
        'output_backend':'actual output_map.c with motor calibration, protection and saturation',
        'leg_length_backend':'actual leg_length_ctrl.c and controller.c; 500Hz',
        'control_period_s':DT,
        'physics_timestep_s':PHYSICS_DT,
        'physics_substeps_per_control':PHYSICS_SUBSTEPS,
        'physics_substeps_per_linearization':PHYSICS_SUBSTEPS,
        'linearization_steps':1,
        'com_fwd_bias_m':COM_FWD_BIAS,
        'wheel_torque_max':WHEEL_TORQUE_MAX,
        'design_without_stiction':args.design_without_stiction,
        'Q_diagonal':np.diag(Qd).tolist(),
        'position_weight':args.position_weight,
        'R_diagonal':np.diag(Rd).tolist(),
        'speed_weight':args.speed_weight,
        'wheel_r_weight':args.wheel_r_weight,
        'leg_length_grid_m':grid.tolist(),
        'solve_leg_length_m':[max(float(l),float(LQR_EFFECTIVE_MIN)) for l in grid],
        'K':np.asarray(Ks).tolist(),
        'ud_wheel_then_hip':np.asarray(UDs).tolist(),
        'trim_force_moment_wheel_theta_pitch_dz':np.asarray(trims).tolist(),
        'trim_residual':np.asarray(trims_res).tolist(),
        'closed_loop_radius':np.asarray(rads).tolist(),
        'closed_loop_radius_full':np.asarray(full_rads).tolist(),
        'stationary_trim_check_50ms':stationary_checks,
        'equilibrium_valid':np.asarray(valids).tolist(),
    },ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    print(f"\n诊断表写入 {DIAGNOSTIC_OUT} 和 {DIAGNOSTIC_JSON}; "
          f"Q_speed={args.speed_weight:g}, R_wheel={args.wheel_r_weight:g}; "
          f"valid rows={sum(valids)}/{len(valids)}")


if __name__=='__main__':
    main()
