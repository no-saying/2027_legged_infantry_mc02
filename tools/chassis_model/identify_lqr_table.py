"""从 mujoco 辨识 10 态 A/B 并生成临时 LQR 表 (默认保存到 /tmp/id_table.npz).

用法: python3 tools/chassis_model/identify_lqr_table.py
依赖: 先运行 generate_model.py 生成腿长/质量参数与 poly2d 系数。

与解析模型 (generate_model.py) 的区别:
  - 解析模型的质量矩阵标度有误 (轮矩->前进加速度高估约 28 倍),
    且腿/偏航耦合不合理, 用它算出的 K 在 CAD 仿真中无法站稳。
  - 本脚本在平衡点用有限差分直接辨识 (l,θ) 与执行器的真实关系, 得到
    的 K 在仿真中可稳定平衡 3.5s+。
  - 每个腿长格点单独求平衡 (F, M, Tw) 作为重力前馈 u_d。
  - 当前结果尚未接入固件；若平衡解的腿推力远低于机体重力，不得作为运行表。
"""
import numpy as np, mujoco, json
from pathlib import Path
from scipy.optimize import least_squares
from scipy.linalg import expm, solve_discrete_are
exec(open('tools/chassis_model/sim_balance.py').read().split("def run(")[0])

def apply_ctrl(dd, FL, FR, ML, MR, TwL, TwR):
    st=state(dd)
    tR=np.array([st['alR'],st['blR']])*FR+np.array([st['atR'],st['btR']])*MR
    tL=np.array([st['alL'],st['blL']])*FL+np.array([st['atL'],st['btL']])*ML
    dd.ctrl[:]=0
    dd.ctrl[aid('thigh_L_motor')]=np.clip(tR[0],-40,40); dd.ctrl[aid('rocker_L1_joint_motor')]=np.clip(tR[1],-40,40)
    dd.ctrl[aid('thigh_R_motor')]=np.clip(tL[0],-40,40); dd.ctrl[aid('rocker_R1_joint _motor')]=np.clip(tL[1],-40,40)
    dd.ctrl[aid('wheel_R_motor')]=np.clip(TwL,-6,6); dd.ctrl[aid('wheel_L_motor')]=np.clip(TwR,-6,6)
def acc5(dd):
    st=state(dd); R=dd.xmat[1].reshape(3,3); w=R@dd.qacc[3:6]
    thLdd=st['atL']*dd.qacc[m.jnt_dofadr[jid('thigh_R')]]+st['btL']*dd.qacc[m.jnt_dofadr[jid('rocker_R1_joint ')]]
    thRdd=st['atR']*dd.qacc[m.jnt_dofadr[jid('thigh_L')]]+st['btR']*dd.qacc[m.jnt_dofadr[jid('rocker_L1_joint')]]
    ldd = st['alL']*dd.qacc[m.jnt_dofadr[jid('thigh_R')]]+st['blL']*dd.qacc[m.jnt_dofadr[jid('rocker_R1_joint ')]]
    return np.array([dd.qacc[1], w@R[:,2], thLdd, thRdd, w@R[:,0], dd.qacc[2], ldd])
def rotb(d,ang,ax):
    c,s=np.cos(ang/2),np.sin(ang/2); qw,qx,qy,qz=d.qpos[3:7]
    d.qpos[3:7]= [c*qw-s*qx,c*qx+s*qw,c*qy-s*qz,c*qz+s*qy] if ax=='x' else [c*qw-s*qz,c*qx-s*qy,c*qy+s*qx,c*qz+s*qw]
def pose_at(L):
    q=Q_STAND.copy()
    theta_ref=-0.03/0.20  # chassis COM-forward compensation used by sim_balance.run()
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
ID_TABLE_OUT=Path('/tmp/id_table.npz')
ID_TABLE_OUT.unlink(missing_ok=True)
Ks=[]; UDs=[]; rads=[]
for L0 in grid:
    QS=pose_at(L0)
    def mk(qp=None, vp=None, du=(0,0,0,0), F=80., M=0., Tw=0.):
        d=mujoco.MjData(m); d.qpos[:]=QS; d.qvel[:]=0.
        if qp: qp(d)
        if vp: vp(d)
        apply_ctrl(d,F+du[2]-du[3],F-du[2]+du[3] if False else F, M+du[2],M+du[3],Tw+du[0],Tw+du[1])
        mujoco.mj_forward(m,d); return acc5(d)
    # 平衡
    def feq(p):
        F,M,Tw=p
        d=mujoco.MjData(m); d.qpos[:]=QS; d.qvel[:]=0.
        apply_ctrl(d,F,F,M,M,Tw,Tw); mujoco.mj_forward(m,d); a=acc5(d)
        return np.array([a[0],a[4],a[6]])
    sol=least_squares(feq,[80.,0.,0.],xtol=1e-13,ftol=1e-13,gtol=1e-13,max_nfev=400)
    F_eq,M_eq,Tw_eq=sol.x
    def mk2(qp=None,vp=None,du=(0,0,0,0)):
        d=mujoco.MjData(m); d.qpos[:]=QS; d.qvel[:]=0.
        if qp: qp(d)
        if vp: vp(d)
        apply_ctrl(d,F_eq,F_eq,M_eq+du[2],M_eq+du[3],Tw_eq+du[0],Tw_eq+du[1])
        mujoco.mj_forward(m,d); return acc5(d)
    # Reject an equilibrium that only zeros forward/pitch/one-leg-length while
    # leaving the two hip coordinates or vertical support accelerating. The old
    # three-residual solve accepted such states and wrote unusable K/u_d rows.
    eq_acc=np.asarray(mk2(),dtype=float)
    if (not sol.success or not np.all(np.isfinite(eq_acc))
            or abs(F_eq) > 200.0 or abs(Tw_eq) > 6.0
            or max(abs(eq_acc[0]),abs(eq_acc[2]),abs(eq_acc[3]),
                   abs(eq_acc[4]),abs(eq_acc[5]),abs(eq_acc[6])) > 5.0):
        raise RuntimeError(
            f'invalid MJCF equilibrium at l={L0:.3f}: '
            f'F={F_eq:.2f} N, Tw={Tw_eq:.2f} N*m, '
            f'acc={np.round(eq_acc,3).tolist()}')
    def pert(side,dth):
        def f_(d):
            q=d.qpos.copy()
            nm,cl,ct=(('thigh_R','rocker_R1_joint '),KLL,KTL) if side=='L' else (('thigh_L','rocker_L1_joint'),KLR,KTR)
            g=lambda v: np.array([p2(ct,v[0],v[1])[0]-dth, p2(cl,v[0],v[1])[0]-L0])
            q[jq(nm[0])],q[jq(nm[1])]=least_squares(g,[q[jq(nm[0])],q[jq(nm[1])]],xtol=1e-12,ftol=1e-12,gtol=1e-12).x
            d.qpos[:]=close(q)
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
    col(5, mk2(None, lambda d: d.qvel.__setitem__(m.jnt_dofadr[jid('thigh_R')],+h)),
            mk2(None, lambda d: d.qvel.__setitem__(m.jnt_dofadr[jid('thigh_R')],-h)))
    col(6, mk2(pert('R',+h)), mk2(pert('R',-h)))
    col(7, mk2(None, lambda d: d.qvel.__setitem__(m.jnt_dofadr[jid('thigh_L')],+h)),
            mk2(None, lambda d: d.qvel.__setitem__(m.jnt_dofadr[jid('thigh_L')],-h)))
    col(8, mk2(lambda d: rotb(d,+h,'x')), mk2(lambda d: rotb(d,-h,'x')))
    col(9, mk2(None, lambda d: d.qvel.__setitem__(3,+h)), mk2(None, lambda d: d.qvel.__setitem__(3,-h)))
    for i in (0,2,4,6,8): A[i,i+1]=1.0
    for k in range(4):
        e=[0,0,0,0]; e[k]=h
        dp=mk2(du=e); dm=mk2(du=[-x for x in e]); dd=(np.array(dp)-np.array(dm))/(2*h)
        for r,i in ((1,0),(3,1),(5,2),(7,3),(9,4)): B[r,k]=dd[i]
    T=0.001; cont=np.zeros((14,14)); cont[:10,:10]=A; cont[:10,10:]=B
    z=expm(T*cont); ad,bd=z[:10,:10],z[:10,10:]
    Qd=np.diag([100.,10.,100.,10.,100.,20.,100.,20.,2000.,100.]); Rd=np.diag([2.,2.,1.,1.])
    def riccati(Aq,Bq,Qq,Rq,it=20000,tol=1e-10):
        P=Qq.copy()
        for _ in range(it):
            S=Rq+Bq.T@P@Bq
            Kq=np.linalg.solve(S,Bq.T@P@Aq)
            Pn=Qq+Kq.T@Rq@Kq+(Aq-Bq@Kq).T@P@(Aq-Bq@Kq)
            Pn=0.5*(Pn+Pn.T)
            if np.max(np.abs(Pn-P))<tol: P=Pn; break
            P=Pn
        Kq=np.linalg.solve(Rq+Bq.T@P@Bq,Bq.T@P@Aq)
        return Kq
    K=riccati(ad,bd,Qd,Rd)
    rad=float(np.max(np.abs(np.linalg.eigvals(ad-bd@K))))
    mirror=[1,0,3,2,7,6,5,4,9,8]
    resid=max(np.abs(K[0,:]-K[1,mirror]).max(), np.abs(K[2,:]-K[3,mirror]).max())
    Ksym=K.copy()
    KTs=np.zeros((10,10))
    Ks.append(Ksym); UDs.append([Tw_eq,Tw_eq,M_eq,M_eq]); rads.append(rad)
    print(f" L={L0:.3f}: F={F_eq:6.1f} M={M_eq:+.2f} Tw={Tw_eq:+.2f}  半径={rad:.4f}  k_max={np.abs(Ksym).max():.1f}  镜像残差={resid:.2f}")
np.savez(ID_TABLE_OUT,grid=grid,K=np.array(Ks),ud=np.array(UDs),rad=np.array(rads))
print("\n最大闭环谱半径:",max(rads))
