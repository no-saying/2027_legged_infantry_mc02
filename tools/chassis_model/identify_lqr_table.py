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
  - 输出仍是诊断数据，接入固件前必须在 sim_balance.py 里做闭环验证。
"""
import numpy as np, mujoco, json
from pathlib import Path
from scipy.optimize import least_squares
from scipy.linalg import solve_discrete_are
exec(open('tools/chassis_model/sim_balance.py').read().split("def run(")[0])

COM_FWD_BIAS=0.0
WHEEL_TORQUE_MAX=3.0      # 与当前固件 BalanceControl_Update 的轮矩限幅一致
JOINT_TORQUE_MAX=40.0     # OutputMap_Apply 的关节限幅
DT=CONTROL_DT
if not np.isclose(m.opt.timestep, PHYSICS_DT, rtol=0.0, atol=1e-12):
    raise ValueError(f'MuJoCo physics timestep {m.opt.timestep} does not match {PHYSICS_DT}')
if not np.isclose(PHYSICS_SUBSTEPS*m.opt.timestep,DT,rtol=0.0,atol=1e-12):
    raise ValueError('Physics substeps must sum to exactly one 1 ms control period')

def couple_k(l):
    # 与固件 output_map.c 一致: 腿长力 F 会被同时施加 M_comp=k(l)*F 抵消其对摆角的动态耦合
    return 9.7898608*l*l*l - 10.2224737*l*l + 2.9211255*l - 0.3193604

def apply_ctrl(dd, FL, FR, ML, MR, TwL, TwR):
    st=state(dd)
    # 固件实际输出: M_total = u_leg - couple_k(l)*F (与 OutputMap_Apply 相同, 2026-12-06 翻号)
    MR=MR-couple_k(st['lR'])*FR
    ML=ML-couple_k(st['lL'])*FL
    tR=np.array([st['alR'],st['blR']])*FR+np.array([st['atR'],st['btR']])*MR
    tL=np.array([st['alL'],st['blL']])*FL+np.array([st['atL'],st['btL']])*ML
    dd.ctrl[:]=0
    dd.ctrl[aid('thigh_R_motor')]=np.clip(tR[0],-JOINT_TORQUE_MAX,JOINT_TORQUE_MAX)
    dd.ctrl[aid('rocker_R1_joint_motor')]=np.clip(tR[1],-JOINT_TORQUE_MAX,JOINT_TORQUE_MAX)
    dd.ctrl[aid('thigh_L_motor')]=np.clip(tL[0],-JOINT_TORQUE_MAX,JOINT_TORQUE_MAX)
    dd.ctrl[aid('rocker_L1_joint _motor')]=np.clip(tL[1],-JOINT_TORQUE_MAX,JOINT_TORQUE_MAX)
    dd.ctrl[aid('wheel_L_motor')]=np.clip(TwL,-WHEEL_TORQUE_MAX,WHEEL_TORQUE_MAX)
    dd.ctrl[aid('wheel_R_motor')]=np.clip(TwR,-WHEEL_TORQUE_MAX,WHEEL_TORQUE_MAX)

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
DIAGNOSTIC_OUT=Path('/tmp/id_table_diagnostic.npz')
DIAGNOSTIC_JSON=Path(__file__).resolve().with_name('lqr_gain_diagnostic.json')
DIAGNOSTIC_OUT.unlink(missing_ok=True)

Ks=[]; UDs=[]; trims=[]; rads=[]; full_rads=[]; valids=[]; trims_res=[]; As=[]; Bs=[]
stationary_checks=[]

def solve_trim(L,guess=None):
    """最小化一步后的状态漂移；对称约束 θL=θR、FL=FR。

    **车体水平是硬性要求**: pitch 固定为 0, 只解 [F, ML, MR, TwL, TwR, θ, dz]。
    """
    W=np.array([10.,5.,1.,1.,10.,10.,1.,1.])   # sd,phid,thLd,thRd,pr,vz,ldd,rdd
    def drift(x):
        F,ML,MR,TwL,TwR,th,dz=x
        pitch=0.0
        q=pose_at_free(L,th,th,pitch); q[jq('base_z')]+=dz
        d=mujoco.MjData(m); d.qpos[:]=q; d.qvel[:]=0.
        apply_ctrl(d,F,F,ML,MR,TwL,TwR)
        step_control_period(m,d)
        st=state(d)
        return np.array([st['s_d'],st['phi_d'],st['thLd'],st['thRd'],st['pr'],d.qvel[m.jnt_dofadr[jid('base_z')]],
                         (st['lL']-L)/DT,(st['lR']-L)/DT])
    def resid(x):
        return W*drift(x)
    lo=np.array([20.,-25,-25,-WHEEL_TORQUE_MAX,-WHEEL_TORQUE_MAX,-0.15,-0.005])
    hi=np.array([160.,25,25,WHEEL_TORQUE_MAX,WHEEL_TORQUE_MAX,0.15,0.005])
    seeds=([78,0.5,0.5,3,3,0.0,0.0],
           [70,0.0,0.0,2,2,0.0,0.0],
           [65,0.5,0.5,0,0,0.05,0.0])
    all_seeds=list(seeds)
    if guess is not None:
        gx=np.asarray(guess,float)
        if len(gx)==10:  # 兼容旧格式 [FL,FR,ML,MR,TwL,TwR,thL,thR,pitch,dz]
            gx=np.array([0.5*(gx[0]+gx[1]),gx[2],gx[3],gx[4],gx[5],
                         0.5*(gx[6]+gx[7]),gx[9]])
        all_seeds=[gx]+all_seeds[:1]
    best=None
    for seed in all_seeds:
        s=least_squares(resid,np.asarray(seed,float),bounds=(lo,hi),
                        xtol=1e-9,ftol=1e-9,gtol=1e-9,max_nfev=250,diff_step=1e-4,
                        x_scale=np.array([80.,5.,5.,3.,3.,.05,.005]))
        v=float(np.linalg.norm(resid(s.x)))
        if best is None or v<best[0]: best=(v,s)
    v,sol=best
    F,ML,MR,TwL,TwR,th,dz=sol.x
    x=np.array([F,F,ML,MR,TwL,TwR,th,th,0.0,dz])
    return v,x,drift(sol.x)

def linearize(L,x):
    global QS_L
    FL,FR,ML,MR,TwL,TwR,thl,thr,pitch,dz=x
    QS=pose_at_free(L,thl,thr,pitch); QS[jq('base_z')]+=dz
    QS_L[L]=QS
    hp=1e-4; hv=1e-3
    def step(qp=None,vp=None,du=(0,0,0,0)):
        d=mujoco.MjData(m); d.qpos[:]=QS; d.qvel[:]=0.
        if qp: qp(d)
        if vp: vp(d)
        apply_ctrl(d,FL,FR,ML+du[2],MR+du[3],TwL+du[0],TwR+du[1])
        step_control_period(m,d)
        return x10(d)
    def swing_rate(side,rate,th0):
        def f_(d):
            qp=leg_pose(L,side,th0+hp); qm=leg_pose(L,side,th0-hp)
            for ji in range(m.njnt):
                qadr=m.jnt_qposadr[ji]; dadr=m.jnt_dofadr[ji]
                if m.jnt_type[ji]==mujoco.mjtJoint.mjJNT_HINGE:
                    d.qvel[dadr]=(qp[qadr]-qm[qadr])/(2*hp)*rate
        return f_
    def body_rate(axis,rate):
        def f_(d):
            d.qvel[m.jnt_dofadr[jid('base_z')]]=0.0
            d.qvel[m.jnt_dofadr[jid('base_pitch' if axis=='x' else 'base_yaw')]]=rate
        return f_
    base=step()
    A=np.zeros((10,10)); B=np.zeros((10,4))
    def colp(j,xp): A[:,j]=(step(qp=xp)-base)/hp
    def colv(j,vp): A[:,j]=(step(vp=vp)-base)/hv
    colp(0, lambda d: d.qpos.__setitem__(jq('base_y'),d.qpos[jq('base_y')]+hp))
    colv(1, lambda d: d.qvel.__setitem__(m.jnt_dofadr[jid('base_y')],+hv))
    colp(2, lambda d: d.qpos.__setitem__(slice(None),body_pose(QS,'z',+hp)))
    colv(3, body_rate('z',hv))
    colp(4, lambda d: d.qpos.__setitem__(slice(None),leg_pose(L,'L',thl+hp)))
    colv(5, swing_rate('L',hv,thl))
    colp(6, lambda d: d.qpos.__setitem__(slice(None),leg_pose(L,'R',thr+hp)))
    colv(7, swing_rate('R',hv,thr))
    colp(8, lambda d: d.qpos.__setitem__(slice(None),body_pose(QS,'x',+hp)))
    colv(9, body_rate('x',hv))
    # 速度列已经按 hv 归一；位置列按 hp
    for k in range(4):
        e=[0,0,0,0]; e[k]=1e-3
        B[:,k]=(step(du=e)-base)/1e-3
    return A,B,base

def check_stationary_trim(L, x):
    """Reject instantaneous trims that accelerate hidden wheel/leg states.

    This 50 ms validity rollout uses 50 control holds, each with ten 0.1 ms
    physical integrations. A/B still span exactly one 1 ms control period.
    """
    FL,FR,ML,MR,TwL,TwR,thl,thr,pitch,dz=x
    q=pose_at_free(L,thl,thr,pitch); q[jq('base_z')]+=dz
    d=mujoco.MjData(m); d.qpos[:]=q; d.qvel[:]=0.
    metrics=dict(wheel_rim_speed_max=0., body_speed_max=0.,
                 angular_rate_max=0., leg_rate_max=0.)
    for _ in range(50):
        apply_ctrl(d,FL,FR,ML,MR,TwL,TwR)
        step_control_period(m,d)
        st=state(d)
        metrics['wheel_rim_speed_max']=max(metrics['wheel_rim_speed_max'],
            *(abs(d.qvel[m.jnt_dofadr[jid(n)]]*Rw) for n in ('wheel_L','wheel_R')))
        metrics['body_speed_max']=max(metrics['body_speed_max'],abs(st['s_d']))
        metrics['angular_rate_max']=max(metrics['angular_rate_max'],
            abs(st['thLd']),abs(st['thRd']),abs(st['pr']),abs(st['phi_d']))
        metrics['leg_rate_max']=max(metrics['leg_rate_max'],abs(st['lLd']),abs(st['lRd']))
    metrics['valid']=bool(metrics['wheel_rim_speed_max']<.01 and
                          metrics['body_speed_max']<.01 and
                          metrics['angular_rate_max']<.05 and
                          metrics['leg_rate_max']<.01)
    return metrics

QS_L={}
trim_cache={}; prev_x=None
for L0 in grid:
    L=max(float(L0),LQR_EFFECTIVE_MIN)
    if L in trim_cache:
        v,x=trim_cache[L]
    else:
        v,x,dr=solve_trim(L,guess=prev_x)
        trim_cache[L]=(v,x); prev_x=x
    A,B,base=linearize(L,x)
    Qd=np.diag([100.,40.,100.,10.,100.,60.,100.,60.,2000.,200.])
    Rd=np.diag([2.,2.,3.,3.])
    try:
        P=solve_discrete_are(A,B,Qd,Rd); K=np.linalg.solve(Rd+B.T@P@B,B.T@P@A)
    except (np.linalg.LinAlgError,ValueError):
        K=np.full((4,10),np.nan)
    Ksym=K.copy()
    # 左右反射对称化
    S=np.zeros((10,10))
    for r,c,sgn in ((0,0,1),(1,1,1),(2,2,-1),(3,3,-1),(4,6,1),(5,7,1),(6,4,1),(7,5,1),(8,8,1),(9,9,1)):
        S[r,c]=sgn
    for i,j in ((0,1),(2,3)):
        row=0.5*(K[i]+K[j]@S); Ksym[i]=row; Ksym[j]=row@S
    # 注意: 原来这里手工叠加 SWING_COMMON_GAIN=10/DAMP=2, 想把共模摆角刚度补大,
    # 但实测它把闭环谱半径从 0.99 推到 2.25 失稳(valid 全假)。原始 DARE 的
    # 摆角增益已有 K[2,4]≈+7.5~10.4, 足够, 不再手工叠加。
    # 位置/速度刚度不足: DARE 给的 s/s_dot 增益只有 ~1.5, 平衡时车会慢慢漂;
    # 进入 LQR 后位置参考锁存, 这里把 s/s_dot 两列放大 2 倍压住漂移。
    Ksym[:,0]*=2.0; Ksym[:,1]*=2.0
    Ks.append(Ksym)
    FL,FR,ML,MR,TwL,TwR,thl,thr,pitch,dz=x
    ud=np.array([TwL,TwR,ML,MR])
    UDs.append(ud); trims.append(x.copy())
    Kc=Ksym.copy(); Kc[:,0]=0.0
    try:
        ev=np.linalg.eigvals(A-B@Kc)
        mag=np.abs(ev); mag=mag[np.abs(mag-1.0)>1e-6]
        rad=float(np.max(mag)) if len(mag) else float('nan')
    except np.linalg.LinAlgError:
        rad=float('nan')
    rads.append(rad)
    full_rad=float(np.max(np.abs(np.linalg.eigvals(A-B@Ksym)))) if np.all(np.isfinite(Ksym)) else float('nan')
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
               and np.all(np.isfinite(Ksym)))
    valids.append(valid)
    As.append(A.copy()); Bs.append(B.copy())
    print(f" L={L0:.3f} (solve {L:.3f}): F=({FL:5.1f},{FR:5.1f}) M=({ML:+.2f},{MR:+.2f}) "
          f"Tw=({TwL:+.2f},{TwR:+.2f}) θ=({np.degrees(thl):+.1f},{np.degrees(thr):+.1f})° "
          f"pitch={np.degrees(pitch):+.1f}° trim_res={v:.3f} 半径={rad:.4f} "
          f"wheel_rim_50ms={stationary['wheel_rim_speed_max']:.3f}m/s "
          f"k_max={np.nanmax(np.abs(Ksym)):.1f} {'VALID' if valid else 'DIAGNOSTIC ONLY'}")

np.savez(DIAGNOSTIC_OUT,grid=grid,K=np.array(Ks),ud=np.array(UDs),trim=np.array(trims),
         rad=np.array(rads),full_rad=np.array(full_rads),valid=np.array(valids),trim_res=np.array(trims_res),
         A=np.array(As),B=np.array(Bs))
DIAGNOSTIC_JSON.write_text(json.dumps({
    'status':'identified' if all(valids) else 'partially_valid' if any(valids) else 'diagnostic_only',
    'method':'one 1ms control-period finite difference using ten 0.1ms held-input physics substeps; discrete A/B; DARE; trim by one-control-step drift',
    'control_period_s':DT,
    'physics_timestep_s':PHYSICS_DT,
    'physics_substeps_per_control':PHYSICS_SUBSTEPS,
    'physics_substeps_per_linearization':PHYSICS_SUBSTEPS,
    'linearization_steps':1,
    'com_fwd_bias_m':COM_FWD_BIAS,
    'wheel_torque_max':WHEEL_TORQUE_MAX,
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
print(f"\n诊断表写入 {DIAGNOSTIC_OUT} 和 {DIAGNOSTIC_JSON}; valid rows={sum(valids)}/{len(valids)}")
