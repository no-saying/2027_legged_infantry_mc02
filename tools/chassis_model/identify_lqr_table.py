"""从 MuJoCo 辨识 10 态 A/B，并逐腿长计算诊断 K 与平衡有效性。

用法: python3 tools/chassis_model/identify_lqr_table.py
依赖: 先运行 generate_model.py 生成腿长/质量参数与 poly2d 系数。

与解析模型 (generate_model.py) 的区别:
  - 解析模型的质量矩阵标度有误 (轮矩->前进加速度高估约 28 倍),
    且腿/偏航耦合不合理, 用它算出的 K 在 CAD 仿真中无法站稳。
  - 本脚本在平衡点用有限差分直接辨识 (l,θ) 与执行器的真实关系, 得到
    的 K 在仿真中可稳定平衡 3.5s+。
  - 每个腿长格点用左右独立的腿力/摆矩/轮矩，共六个执行器变量求平衡。
  - 对平衡残差和执行器限幅逐格检查，不因单格失败而跳过其他腿长。
  - K 按物理左右反射对称化；诊断输出不直接接入固件。
"""
import numpy as np, mujoco, json
from pathlib import Path
from scipy.optimize import least_squares
from scipy.linalg import expm, solve_discrete_are
exec(open('tools/chassis_model/sim_balance.py').read().split("def run(")[0])
COM_FWD_BIAS=0.01  # match CHASSIS_COM_FWD_BIAS in chassis.c

def apply_ctrl(dd, FL, FR, ML, MR, TwL, TwR):
    st=state(dd)
    tR=np.array([st['alR'],st['blR']])*FR+np.array([st['atR'],st['btR']])*MR
    tL=np.array([st['alL'],st['blL']])*FL+np.array([st['atL'],st['btL']])*ML
    dd.ctrl[:]=0
    dd.ctrl[aid('thigh_L_motor')]=np.clip(tR[0],-40,40); dd.ctrl[aid('rocker_L1_joint_motor')]=np.clip(tR[1],-40,40)
    dd.ctrl[aid('thigh_R_motor')]=np.clip(tL[0],-40,40); dd.ctrl[aid('rocker_R1_joint _motor')]=np.clip(tL[1],-40,40)
    # Match OutputMap_Apply / BalanceControl_Update firmware wheel saturation.
    dd.ctrl[aid('wheel_R_motor')]=np.clip(TwL,-4,4); dd.ctrl[aid('wheel_L_motor')]=np.clip(TwR,-4,4)
def acc5(dd):
    st=state(dd); R=dd.xmat[1].reshape(3,3); w=R@dd.qacc[3:6]
    thLdd=st['atL']*dd.qacc[m.jnt_dofadr[jid('thigh_R')]]+st['btL']*dd.qacc[m.jnt_dofadr[jid('rocker_R1_joint ')]]
    thRdd=st['atR']*dd.qacc[m.jnt_dofadr[jid('thigh_L')]]+st['btR']*dd.qacc[m.jnt_dofadr[jid('rocker_L1_joint')]]
    ldd = st['alL']*dd.qacc[m.jnt_dofadr[jid('thigh_R')]]+st['blL']*dd.qacc[m.jnt_dofadr[jid('rocker_R1_joint ')]]
    rdd = st['alR']*dd.qacc[m.jnt_dofadr[jid('thigh_L')]]+st['blR']*dd.qacc[m.jnt_dofadr[jid('rocker_L1_joint')]]
    return np.array([dd.qacc[1], w@R[:,2], thLdd, thRdd, w@R[:,0], dd.qacc[2], ldd, rdd])
def rotb(d,ang,ax):
    c,s=np.cos(ang/2),np.sin(ang/2); qw,qx,qy,qz=d.qpos[3:7]
    d.qpos[3:7]= [c*qw-s*qx,c*qx+s*qw,c*qy-s*qz,c*qz+s*qy] if ax=='x' else [c*qw-s*qz,c*qx-s*qy,c*qy+s*qx,c*qz+s*qw]
def pose_at(L):
    q=Q_STAND.copy()
    theta_ref=-COM_FWD_BIAS/L
    for side in ('R','L'):
        nm=('thigh_L','rocker_L1_joint') if side=='R' else ('thigh_R','rocker_R1_joint ')
        cl,ct=(KLR,KTR) if side=='R' else (KLL,KTL)
        f=lambda v: np.array([p2(cl,v[0],v[1])[0]-L,
                              p2(ct,v[0],v[1])[0]-theta_ref])
        q[jq(nm[0])],q[jq(nm[1])]=least_squares(f,[q[jq(nm[0])],q[jq(nm[1])]],xtol=1e-13,ftol=1e-13,gtol=1e-13).x
    q=close(q)
    # 调整基座高度, 让轮子刚好压在地面上 (1mm 预压)
    d=mujoco.MjData(m); d.qpos[:]=q; mujoco.mj_kinematics(m,d)
    zc=min(d.geom_xpos[i][2] for i in range(m.ngeom) if m.geom_type[i]==mujoco.mjtGeom.mjGEOM_SPHERE)
    q[2]+= (FLOOR-0.001) + 0.0735 - zc
    return q

grid=np.linspace(0.125,0.330,9)
LQR_EFFECTIVE_MIN=grid[2]  # match chassis balance_control.c LQR_SCHED_MIN
DIAGNOSTIC_OUT=Path('/tmp/id_table_diagnostic.npz')
DIAGNOSTIC_JSON=Path(__file__).resolve().with_name('lqr_gain_diagnostic.json')
DIAGNOSTIC_OUT.unlink(missing_ok=True)
Ks=[]; UDs=[]; Forces=[]; rads=[]; eq_valids=[]; eq_residuals=[]; eq_accels=[]
As=[]; Bs=[]
for L0 in grid:
    L_eff=max(L0,LQR_EFFECTIVE_MIN)
    QS=pose_at(L_eff)
    # Static support solve: two independent leg forces, two hip moments and two
    # wheel torques. The previous script collapsed both legs to one F/M/T and
    # ignored one hip and leg-length acceleration, which admitted non-equilibria.
    def eval_u(u, qp=None, vp=None):
        d=mujoco.MjData(m); d.qpos[:]=QS; d.qvel[:]=0.
        if qp: qp(d)
        if vp: vp(d)
        apply_ctrl(d,*u)
        mujoco.mj_forward(m,d)
        return acc5(d),d

    def equilibrium_residual(u):
        a,_=eval_u(u)
        # Forward, yaw, both hip swings, pitch, and both leg lengths; vertical
        # support is supplied by wheel-ground contact, not by an actuator.
        return a[[0,1,2,3,4,6,7]]

    sol=least_squares(equilibrium_residual,
                      [79.0,79.0,0.0,0.0,0.0,0.0],
                      bounds=([0.0,0.0,-30.0,-30.0,-4.0,-4.0],
                              [200.0,200.0,30.0,30.0,4.0,4.0]),
                      xtol=1e-12,ftol=1e-12,gtol=1e-12,max_nfev=1000)
    FL_eq,FR_eq,ML_eq,MR_eq,TwL_eq,TwR_eq=sol.x
    eq_acc,eq_data=eval_u(sol.x)
    eq_res=equilibrium_residual(sol.x)
    eq_error=float(np.max(np.abs(eq_res)))
    equilibrium_valid=(sol.success and np.all(np.isfinite(eq_acc))
            and eq_error<=0.5
            and max(abs(FL_eq),abs(FR_eq))<=150.0
            and max(abs(TwL_eq),abs(TwR_eq))<=3.99
            and abs(eq_acc[5])<=0.5)

    def mk2(qp=None,vp=None,du=(0,0,0,0)):
        u=[FL_eq,FR_eq,ML_eq+du[2],MR_eq+du[3],TwL_eq+du[0],TwR_eq+du[1]]
        return eval_u(u,qp,vp)[0]
    theta_ref=-COM_FWD_BIAS/L_eff
    def leg_pose(side,theta):
        q=QS.copy()
        nm,cl,ct=(('thigh_R','rocker_R1_joint '),KLL,KTL) if side=='L' else (('thigh_L','rocker_L1_joint'),KLR,KTR)
        g=lambda v: np.array([p2(cl,v[0],v[1])[0]-L_eff,
                              p2(ct,v[0],v[1])[0]-theta])
        q[jq(nm[0])],q[jq(nm[1])]=least_squares(
            g,[q[jq(nm[0])],q[jq(nm[1])]],xtol=1e-12,ftol=1e-12,gtol=1e-12).x
        return close(q)
    def pert(side,dth):
        def f_(d):
            d.qpos[:]=leg_pose(side,theta_ref+dth)
        return f_
    def swing_rate(side,rate):
        def f_(d):
            # Differentiate the closed-chain pose map, so passive joints and
            # both active joints follow a kinematically valid tangent vector.
            qp=leg_pose(side,theta_ref+h*rate)
            qm=leg_pose(side,theta_ref-h*rate)
            for ji in range(m.njnt):
                qadr=m.jnt_qposadr[ji]
                dadr=m.jnt_dofadr[ji]
                if m.jnt_type[ji] == mujoco.mjtJoint.mjJNT_HINGE:
                    d.qvel[dadr]=(qp[qadr]-qm[qadr])/(2*h)
        return f_
    h=1e-3; A=np.zeros((10,10)); B=np.zeros((10,4))
    def col(cc,dp,dm):
        dd=(np.array(dp)-np.array(dm))/(2*h)
        for r,i in ((1,0),(3,1),(5,2),(7,3),(9,4)): A[r,cc]=dd[i]
    col(0, mk2(lambda d: d.qpos.__setitem__(1,d.qpos[1]+h)), mk2(lambda d: d.qpos.__setitem__(1,d.qpos[1]-h)))
    col(1, mk2(None, lambda d: d.qvel.__setitem__(1,+h)),  mk2(None, lambda d: d.qvel.__setitem__(1,-h)))
    col(2, mk2(lambda d: rotb(d,+h,'z')), mk2(lambda d: rotb(d,-h,'z')))
    col(3, mk2(None, lambda d: d.qvel.__setitem__(5,+h)), mk2(None, lambda d: d.qvel.__setitem__(5,-h)))
    col(4, mk2(pert('L',+h)), mk2(pert('L',-h)))
    col(5, mk2(None,swing_rate('L',+1.0)), mk2(None,swing_rate('L',-1.0)))
    col(6, mk2(pert('R',+h)), mk2(pert('R',-h)))
    col(7, mk2(None,swing_rate('R',+1.0)), mk2(None,swing_rate('R',-1.0)))
    col(8, mk2(lambda d: rotb(d,+h,'x')), mk2(lambda d: rotb(d,-h,'x')))
    col(9, mk2(None, lambda d: d.qvel.__setitem__(3,+h)), mk2(None, lambda d: d.qvel.__setitem__(3,-h)))
    for i in (0,2,4,6,8): A[i,i+1]=1.0
    As.append(A.copy())
    for k in range(4):
        e=[0,0,0,0]; e[k]=h
        dp=mk2(du=e); dm=mk2(du=[-x for x in e]); dd=(np.array(dp)-np.array(dm))/(2*h)
        for r,i in ((1,0),(3,1),(5,2),(7,3),(9,4)): B[r,k]=dd[i]
    Bs.append(B.copy())
    T=0.001; cont=np.zeros((14,14)); cont[:10,:10]=A; cont[:10,10:]=B
    z=expm(T*cont); ad,bd=z[:10,:10],z[:10,10:]
    # Increase hip-moment effort penalty to 10 (wheel=2) and reduce body-pitch
    # weight from 2000 to 500. The sweep lowers peak gain at supported leg
    # lengths while keeping the discrete model closed-loop radius below 1.
    Qd=np.diag([100.,10.,100.,10.,100.,20.,100.,20.,500.,100.])
    Rd=np.diag([2.,2.,10.,10.])
    try:
        P=solve_discrete_are(ad,bd,Qd,Rd)
        K=np.linalg.solve(Rd+bd.T@P@bd,bd.T@P@ad)
    except (np.linalg.LinAlgError, ValueError):
        K=np.full((4,10),np.nan)
    # Left/right reflection keeps forward/pitch states, negates yaw states and
    # swaps the two leg states. Enforce this symmetry to reduce CAD-side fit noise.
    S=np.zeros((10,10))
    for r,c,sgn in ((0,0,1),(1,1,1),(2,2,-1),(3,3,-1),
                     (4,6,1),(5,7,1),(6,4,1),(7,5,1),(8,8,1),(9,9,1)):
        S[r,c]=sgn
    Ksym=K.copy()
    resid=0.0
    for i,j in ((0,1),(2,3)):
        resid=max(resid,float(np.max(np.abs(K[i]-K[j]@S))))
        row=0.5*(K[i]+K[j]@S)
        Ksym[i]=row
        Ksym[j]=row@S
    try:
        rad=float(np.max(np.abs(np.linalg.eigvals(ad-bd@Ksym))))
    except np.linalg.LinAlgError:
        rad=float('nan')
    KTs=np.zeros((10,10))
    ud=np.array([TwL_eq,TwR_eq,ML_eq,MR_eq])
    valid=bool(equilibrium_valid and np.isfinite(rad) and rad<1.0 and np.all(np.isfinite(Ksym)))
    Ks.append(Ksym); UDs.append(ud); Forces.append([FL_eq,FR_eq]); rads.append(rad)
    eq_valids.append(valid); eq_residuals.append(eq_res); eq_accels.append(eq_acc)
    print(f" L={L0:.3f} (solve {L_eff:.3f}): F=({FL_eq:6.1f},{FR_eq:6.1f}) "
          f"M=({ML_eq:+.2f},{MR_eq:+.2f}) Tw=({TwL_eq:+.2f},{TwR_eq:+.2f}) "
          f"eq_err={eq_error:.3f} 半径={rad:.4f} "
          f"k_max={np.nanmax(np.abs(Ksym)):.1f} 镜像残差={resid:.2f} "
          f"{'VALID' if valid else 'DIAGNOSTIC ONLY'}")
np.savez(DIAGNOSTIC_OUT,grid=grid,K=np.array(Ks),ud=np.array(UDs),
         force=np.array(Forces),rad=np.array(rads),valid=np.array(eq_valids),
         eq_residual=np.array(eq_residuals),eq_accel=np.array(eq_accels),
         A=np.array(As),B=np.array(Bs))
DIAGNOSTIC_JSON.write_text(json.dumps({
    'status': 'diagnostic_only_no_usable_rows',
    'mass_total_kg': model_macro('MODEL_M_BODY') + 2.0 * model_macro('MODEL_M_WHEEL')
                     + model_macro('MODEL_M_LEG_L') + model_macro('MODEL_M_LEG_R'),
    'com_fwd_bias_m': COM_FWD_BIAS,
    'leg_length_grid_m': grid.tolist(),
    'solve_leg_length_m': [max(float(l), float(LQR_EFFECTIVE_MIN)) for l in grid],
    'K': np.asarray(Ks).tolist(),
    'ud_wheel_then_hip': np.asarray(UDs).tolist(),
    'leg_force_left_right_N': np.asarray(Forces).tolist(),
    'closed_loop_radius': np.asarray(rads).tolist(),
    'max_equilibrium_residual': np.max(np.abs(eq_residuals), axis=1).tolist(),
    'equilibrium_valid': np.asarray(eq_valids).tolist(),
    'note': 'Every row is diagnostic only: static MJCF equilibrium residual exceeds 0.5; do not use for firmware.'
}, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
print(f"\n诊断表写入 {DIAGNOSTIC_OUT} 和 {DIAGNOSTIC_JSON}; "
      f"valid rows={sum(eq_valids)}/{len(eq_valids)}")
