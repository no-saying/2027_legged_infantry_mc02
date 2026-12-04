"""平衡仿真场景 (从 CAD MJCF 构建, 与实物/PDF 方向约定对齐).

用法: python3 tools/chassis_model/sim_balance.py

构建过程:
  1. 在 model/mjcf/urdf总装_mujoco.xml 上添加 freejoint + 重力 + 地面 + 轮子碰撞球
  2. 用 poly2d 逆解出站立姿态 (l=0.20m, θ=0)
  3. 按地面高度重新构建, 运行 腿长PID + 10态LQR

已核对的符号约定 (与实物一致):
  θ_b > 0  : 后仰/抬头    (mujoco: 绕世界X轴正向; 实物: theta_b = -INS.Pitch)
  θ_l > 0  : 腿后摆       (车体系 atan2(-ΔY,-ΔZ), 与编码器+poly2d 一致)
  u[0,1]>0 : 轮子向前     (wheel_L/wheel_R 正力矩 → v_y>0)
  u[2,3]>0 : 腿后摆方向   (虚拟力矩 M>0 → θ 增大)

运动学雅可比已与 CAD 几何核对 (l=0.20 站立姿态):
  ∂l/∂thigh=0.000  ∂l/∂rocker=0.217   ∂θ/∂thigh=1.000  ∂θ/∂rocker=0.780
"""
import numpy as np, mujoco, re
from scipy.optimize import least_squares
from scipy.linalg import expm, solve_discrete_are

SRC='/home/yeht/ZZU_LEG_CODE/model/mjcf/urdf总装_mujoco.xml'
def model_macro(name):
    header=open('application/chassis/model/model_generated.h',encoding='utf-8').read()
    match=re.search(rf'#define {name} ([0-9.eE+-]+)f',header)
    if not match: raise RuntimeError(f'cannot find generated model parameter: {name}')
    return float(match.group(1))

MASS_SCALE=model_macro('MODEL_MASS_SCALE')

def build_xml(floor_z):
    t=open(SRC).read()
    def scale_inertial(match):
        mass=float(match.group(1))*MASS_SCALE
        inertia=[float(v)*MASS_SCALE for v in match.group(2).split()]
        return '<inertial mass="%.12g" fullinertia="%s"' % (
            mass, ' '.join('%.12g' % v for v in inertia))
    t=re.sub(r'<inertial mass="([^"]+)" fullinertia="([^"]+)"',
             scale_inertial,t)
    t=t.replace('<option timestep="0.002" gravity="0 0 0" integrator="implicitfast" />',
                '<option timestep="0.001" gravity="0 0 -9.81" integrator="implicitfast" />')
    t=t.replace('meshdir="../meshes"','meshdir="/home/yeht/ZZU_LEG_CODE/model/meshes"')
    t=t.replace('<body name="base_link">','<body name="base_link">\n      <freejoint name="base_free" />',1)
    t=t.replace('<geom contype="1" conaffinity="1" group="0" density="0" />',
                '<geom contype="0" conaffinity="0" group="0" density="0" />')
    t=re.sub(r'(<body name="wheel_L"[^>]*>)', r'\1\n            <geom type="sphere" size="0.0735" pos="0 0 0" contype="1" conaffinity="1" friction="1 0.01 0.001" solref="0.003 1" solimp="0.95 0.99 0.001" />', t, count=1)
    t=re.sub(r'(<body name="wheel_R"[^>]*>)', r'\1\n            <geom type="sphere" size="0.0735" pos="0 0 0" contype="1" conaffinity="1" friction="1 0.01 0.001" solref="0.003 1" solimp="0.95 0.99 0.001" />', t, count=1)
    t=t.replace('<worldbody>','<worldbody>\n    <geom name="floor" type="plane" size="10 10 0.1" pos="0 0 %.6f" friction="1 0.01 0.001" contype="1" conaffinity="1" solref="0.003 1" solimp="0.95 0.99 0.001" />'%floor_z,1)
    open('/tmp/bal_scene.xml','w').write(t)

def load_poly(name):
    source = open('application/chassis/model/model_generated.c', encoding='utf-8').read()
    match = re.search(rf'const float {name}\[21\] = \{{([^}}]+)\}};', source)
    if not match:
        raise RuntimeError(f'cannot find generated coefficients: {name}')
    return np.fromstring(match.group(1), sep=',')

KLR=load_poly('model_kin_l_right'); KTR=load_poly('model_kin_theta_right')
KLL=load_poly('model_kin_l_left'); KTL=load_poly('model_kin_theta_left')
def p2(c,a,b):
    a2=a*a; a3=a2*a; a4=a3*a; a5=a4*a; b2=b*b; b3=b2*b; b4=b3*b; b5=b4*b
    v=(c[0]+c[1]*a+c[2]*b+c[3]*a2+c[4]*a*b+c[5]*b2+c[6]*a3+c[7]*a2*b
       +c[8]*a*b2+c[9]*b3+c[10]*a4+c[11]*a3*b+c[12]*a2*b2+c[13]*a*b3
       +c[14]*b4+c[15]*a5+c[16]*a4*b+c[17]*a3*b2+c[18]*a2*b3+c[19]*a*b4+c[20]*b5)
    da=(c[1]+2*c[3]*a+c[4]*b+3*c[6]*a2+2*c[7]*a*b+c[8]*b2+4*c[10]*a3
        +3*c[11]*a2*b+2*c[12]*a*b2+c[13]*b3+5*c[15]*a4+4*c[16]*a3*b
        +3*c[17]*a2*b2+2*c[18]*a*b3+c[19]*b4)
    db=(c[2]+c[4]*a+2*c[5]*b+c[7]*a2+2*c[8]*a*b+3*c[9]*b2+c[11]*a3
        +2*c[12]*a2*b+3*c[13]*a*b2+4*c[14]*b3+c[16]*a4+2*c[17]*a3*b
        +3*c[18]*a2*b2+4*c[19]*a*b3+5*c[20]*b4)
    return v,da,db

# 阶段1: floor=-999 求站立姿态
build_xml(-999.0)
m=mujoco.MjModel.from_xml_path('/tmp/bal_scene.xml'); d=mujoco.MjData(m)
jid=lambda n: mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)
jq=lambda n: m.jnt_qposadr[jid(n)]
PAS=('knee_L','coupler_L1_join','rocker_L2_joint','coupler_L2_joint','knee_R','coupler_R1_joint','rocker_R2_joint','coupler_R2_joint')
bodies=np.stack([m.eq_obj1id,m.eq_obj2id],axis=1).ravel(); anchors=m.eq_data[:,:6].reshape(8,3)
pasq=m.jnt_qposadr[[jid(n) for n in PAS]]
def close(q):
    def res(v):
        q[pasq]=v; d.qpos[:]=q; mujoco.mj_kinematics(m,d)
        pts=d.xpos[bodies]+np.einsum('nij,nj->ni',d.xmat[bodies].reshape(-1,3,3),anchors)
        return (pts[::2]-pts[1::2]).ravel()
    q[pasq]=least_squares(res,q[pasq],xtol=1e-13,ftol=1e-13,gtol=1e-13,max_nfev=400).x
    return q
q=np.zeros(m.nq); q[jq('base_free'):jq('base_free')+7]=[0,0,0,1,0,0,0]   # 基座单位四元数
def ik(side,l_t,th_t,seed):
    nm=('thigh_L','rocker_L1_joint') if side=='R' else ('thigh_R','rocker_R1_joint ')
    cl,ct=(KLR,KTR) if side=='R' else (KLL,KTL)
    f=lambda v: np.array([p2(cl,v[0],v[1])[0]-l_t, p2(ct,v[0],v[1])[0]-th_t])
    return least_squares(f,np.array(seed),xtol=1e-13,ftol=1e-13,gtol=1e-13,max_nfev=300).x
qr=ik('R',0.20,0.0,(5.86,1.86)); ql=ik('L',0.20,0.0,(-0.43,1.81))
q[jq('thigh_L')],q[jq('rocker_L1_joint')]=qr; q[jq('thigh_R')],q[jq('rocker_R1_joint ')]=ql
q=close(q)
d.qpos[:]=q; mujoco.mj_kinematics(m,d)
sz=[d.geom_xpos[i][2] for i in range(m.ngeom) if m.geom_type[i]==mujoco.mjtGeom.mjGEOM_SPHERE]
FLOOR=min(sz)-0.0735+0.001   # 1mm 预压
Q_STAND=q.copy()
print(f"站立 l={p2(KLR,q[jq('thigh_L')],q[jq('rocker_L1_joint')])[0]:.4f}/{p2(KLL,q[jq('thigh_R')],q[jq('rocker_R1_joint ')])[0]:.4f}"
      f" θ={np.degrees(p2(KTR,q[jq('thigh_L')],q[jq('rocker_L1_joint')])[0]):+.2f}/{np.degrees(p2(KTL,q[jq('thigh_R')],q[jq('rocker_R1_joint ')])[0]):+.2f}°  地面z={FLOOR:.4f}")

def pose_at_length(length, com_fwd_bias=0.02):
    """Closed-chain static pose using the firmware's theta_ref=-bias/l."""
    theta=-com_fwd_bias/max(length,0.15)
    q=Q_STAND.copy()
    qr=ik('R',length,theta,(q[jq('thigh_L')],q[jq('rocker_L1_joint')]))
    ql=ik('L',length,theta,(q[jq('thigh_R')],q[jq('rocker_R1_joint ')]))
    q[jq('thigh_L')],q[jq('rocker_L1_joint')]=qr
    q[jq('thigh_R')],q[jq('rocker_R1_joint ')]=ql
    q=close(q)
    dd=mujoco.MjData(m); dd.qpos[:]=q; mujoco.mj_kinematics(m,dd)
    wheel_z=min(dd.geom_xpos[i][2] for i in range(m.ngeom)
                if m.geom_type[i]==mujoco.mjtGeom.mjGEOM_SPHERE)
    q[2]+=(FLOOR-0.001)+0.0735-wheel_z
    return q

# 阶段2: 真地面, 重新加载
build_xml(FLOOR)
m=mujoco.MjModel.from_xml_path('/tmp/bal_scene.xml'); d=mujoco.MjData(m)
jid=lambda n: mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)
aid=lambda n: mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_ACTUATOR,n)
jq=lambda n: m.jnt_qposadr[jid(n)]
pasq=m.jnt_qposadr[[jid(n) for n in PAS]]
bodies=np.stack([m.eq_obj1id,m.eq_obj2id],axis=1).ravel(); anchors=m.eq_data[:,:6].reshape(8,3)
d.qpos[:]=Q_STAND; d.qvel[:]=0.; mujoco.mj_forward(m,d)
print("初态 ncon=",d.ncon," 接触dist=",[round(d.contact[i].dist,5) for i in range(d.ncon)])

def state(dd):
    R=dd.xmat[1].reshape(3,3); fwd=R[:,1]; lat=R[:,0]; up=R[:,2]
    th_b=np.arcsin(np.clip(fwd[2],-1,1))
    w=R@dd.qvel[3:6]
    lR,dlR,dtR=p2(KLR,dd.qpos[jq('thigh_L')],dd.qpos[jq('rocker_L1_joint')])
    tR,atR,btR=p2(KTR,dd.qpos[jq('thigh_L')],dd.qpos[jq('rocker_L1_joint')])
    lL,dlL,dtL=p2(KLL,dd.qpos[jq('thigh_R')],dd.qpos[jq('rocker_R1_joint ')])
    tL,atL,btL=p2(KTL,dd.qpos[jq('thigh_R')],dd.qpos[jq('rocker_R1_joint ')])
    vR=m.jnt_dofadr[jid('thigh_L')]; vR2=m.jnt_dofadr[jid('rocker_L1_joint')]
    vL=m.jnt_dofadr[jid('thigh_R')]; vL2=m.jnt_dofadr[jid('rocker_R1_joint ')]
    tRd=atR*dd.qvel[vR]+btR*dd.qvel[vR2]; tLd=atL*dd.qvel[vL]+btL*dd.qvel[vL2]
    return dict(lL=lL,lR=lR,thL=tL,thR=tR,thLd=tLd,thRd=tRd,th_b=th_b,w=w,
                pr=w@lat,phi=np.arctan2(lat[1],lat[0]),phi_d=w@up,s=dd.qpos[1],s_d=dd.qvel[1],
                atR=atR,btR=btR,atL=atL,btL=btL,alR=dlR,blR=dtR,alL=dlL,blL=dtL)

class PID:
    def __init__(s,kp,ki,kd,il,omx,omn): s.kp,s.ki,s.kd,s.il,s.omx,s.omn=kp,ki,kd,il,omx,omn; s.i=0.; s.p=0.
    def step(s,meas,ref,dt):
        e=ref-meas; s.i=min(max(s.i+e*dt,-s.il),s.il); dv=(meas-s.p)/dt; s.p=meas
        return min(max(s.kp*e+s.ki*s.i-s.kd*dv,s.omn),s.omx)

def load_poly3(name):
    source=open('application/chassis/model/model_generated.c',encoding='utf-8').read()
    match=re.search(rf'const float {name}\[4\] = \{{([^}}]+)\}};',source)
    if not match: raise RuntimeError(f'cannot find generated geometry fit: {name}')
    return np.fromstring(match.group(1),sep=',')

g=9.81; mb=model_macro('MODEL_M_BODY'); ib=model_macro('MODEL_I_BODY_PITCH')
izz=model_macro('MODEL_I_BODY_YAW'); mw=model_macro('MODEL_M_WHEEL')
iw=model_macro('MODEL_I_WHEEL_AXIS'); mll=model_macro('MODEL_M_LEG_L'); mlr=model_macro('MODEL_M_LEG_R')
lc=model_macro('MODEL_L_C'); phic=model_macro('MODEL_PHI_C')
Rl=model_macro('MODEL_R_HALF_TRACK'); Rw=model_macro('MODEL_R_WHEEL')
poly_lb=load_poly3('model_poly3_lb'); poly_lw=load_poly3('model_poly3_lw')
poly_ileg=load_poly3('model_poly3_ileg')
def p3(c,x): return c[0]+c[1]*x+c[2]*x*x+c[3]*x*x*x
def build_K(ll,Q,R):
    lr=ll; lb=p3(poly_lb,ll); lw=p3(poly_lw,ll); Il=max(p3(poly_ileg,ll),1e-5)
    sl=np.sqrt(max(0,1-((lb*lb+ll*ll-lw*lw)**2)/(4*lb*lb*ll*ll))); cp=np.cos(phic); sp=np.sin(phic)
    A=np.zeros((5,5))
    A[0,0]=Rw**2*mb/4+Rw**2*mll+Rw**2*mw+iw+Rw**2*izz/(4*Rl**2); A[0,1]=Rw**2*(Rl**2*mb-izz)/(4*Rl**2)
    A[0,2]=Rw*(Rl**2*(ll**2*mb+2*mll*(-lb**2+ll**2+lw**2))+izz*ll**2)/(4*Rl**2*ll)
    A[0,3]=Rw*lr*(Rl**2*mb-izz)/(4*Rl**2); A[0,4]=Rw*lc*mb*cp/2
    A[1,1]=Rw**2*mb/4+Rw**2*mlr+Rw**2*mw+iw+Rw**2*izz/(4*Rl**2); A[1,2]=A[0,3]*0+Rw*ll*(Rl**2*mb-izz)/(4*Rl**2)
    A[1,3]=Rw*(Rl**2*(lr**2*mb+2*mlr*(-lb**2+lr**2+lw**2))+izz*lr**2)/(4*Rl**2*lr); A[1,4]=Rw*lc*mb*cp/2
    A[2,2]=Il+lb**2*mll*sl**2+ll**2*mb/4+mll*(-lb**2+ll**2+lw**2)**2/(4*ll**2)+izz*ll**2/(4*Rl**2)
    A[2,3]=ll*lr*(Rl**2*mb-izz)/(4*Rl**2); A[2,4]=lc*ll*mb*cp/2
    A[3,3]=Il+lb**2*mlr*sl**2+lr**2*mb/4+mlr*(-lb**2+lr**2+lw**2)**2/(4*lr**2)+izz*lr**2/(4*Rl**2); A[3,4]=lc*lr*mb*cp/2
    A[4,4]=ib+lc**2*mb
    for i in range(5):
        for j in range(i+1,5): A[j,i]=A[i,j]
    Bx=np.zeros((5,3)); Bx[2,0]=g*(ll**2*(mb+mlr)+mll*(-lb**2+lw**2))/(2*ll)
    Bx[3,1]=g*(lr**2*(mb+mll)+mlr*(-lb**2+lw**2))/(2*lr); Bx[4,2]=g*lc*mb*cp
    Bo=np.zeros(5); Bo[2]=-g*lb*mll*sl; Bo[3]=-g*lb*mlr*sl; Bo[4]=g*lc*mb*sp
    Bu=np.array([[1,0,0,0],[0,1,0,0],[-1,0,1,0],[0,-1,0,1],[0,0,-1,-1]],float)
    Ta=np.zeros((5,5)); Ta[0,0]=Rw/2; Ta[0,1]=Rw/2; Ta[1,0]=-Rw/(2*Rl); Ta[1,1]=Rw/(2*Rl)
    Ta[1,2]=-ll/(2*Rl); Ta[1,3]=lr/(2*Rl); Ta[2,2]=1; Ta[3,3]=1; Ta[4,4]=1
    M=Ta@np.linalg.inv(A); ba=M@Bu; ast=M@Bx
    A10=np.zeros((10,10)); B10=np.zeros((10,4))
    for r in (0,2,4,6,8): A10[r,r+1]=1
    for r,ar in ((1,0),(3,1),(5,2),(7,3),(9,4)): A10[r,[4,6,8]]=ast[ar]; B10[r,:]=ba[ar]
    c=np.zeros((14,14)); c[:10,:10]=A10; c[:10,10:]=B10
    z=expm(0.001*c); ad,bd=z[:10,:10],z[:10,10:]
    P=solve_discrete_are(ad,bd,Q,R); K=np.linalg.solve(R+bd.T@P@bd,bd.T@P@ad)
    return K,np.linalg.lstsq(Bu,-Bo,rcond=None)[0]
Q0=np.diag([100.,10.,100.,10.,100.,20.,100.,20.,2000.,100.])

def run(K,ud,sc,name,dur=5.0,pitch0=0.02,verbose=True,
        leg_len_ref=0.22,com_fwd_bias=0.02,gravity_ff_scale=0.0,
        leg_force_bias=None):
    # Match LegLengthCtrl_Init and the chassis defaults (simulated PID update: 500 Hz).
    pl=PID(2000,120,30,40,400,-100); pr=PID(2000,120,30,40,400,-100)
    dd=mujoco.MjData(m); dd.qpos[:]=pose_at_length(leg_len_ref,com_fwd_bias); dd.qvel[:]=0.
    a=pitch0/2; c_,s_=np.cos(a),np.sin(a); qw,qx,qy,qz=dd.qpos[3:7]
    dd.qpos[3:7]=[c_*qw-s_*qx, c_*qx+s_*qw, c_*qy-s_*qz, c_*qz+s_*qy]
    mujoco.mj_forward(m,dd)
    Ks=K*sc[:,None]; ude=ud.copy(); FL=FR=0.; gff_l=gff_r=0.; log=[]; fell=False
    for k in range(int(dur*1000)):
        st=state(dd)
        if k%2==0:
            FL=pl.step(st['lL'],leg_len_ref,0.002); FR=pr.step(st['lR'],leg_len_ref,0.002)
            if leg_force_bias is None:
                gff_l=gravity_ff_scale*(0.5*mb+mll+mw)*9.81/max(np.cos(st['thL']),0.5)
                gff_r=gravity_ff_scale*(0.5*mb+mlr+mw)*9.81/max(np.cos(st['thR']),0.5)
            else:
                gff_l=float(leg_force_bias[0]); gff_r=float(leg_force_bias[1])
        x=np.array([0.0,st['s_d'],st['phi'],st['phi_d'],st['thL'],st['thLd'],st['thR'],st['thRd'],st['th_b'],st['pr']])
        ref=np.zeros(10); ref[0]=st['s']
        ref[4]=-com_fwd_bias/max(st['lL'],0.15); ref[6]=-com_fwd_bias/max(st['lR'],0.15)
        err=x-ref; err[2]=(err[2]+np.pi)%(2*np.pi)-np.pi
        err=np.clip(err,[-.5,-1,-.5,-1,-.5,-2,-.5,-2,-.5,-2],[.5,1,.5,1,.5,2,.5,2,.5,2])
        u=-Ks@err+ude; u[0:2]=np.clip(u[0:2],-4,4); u[2:4]=np.clip(u[2:4],-12,12)
        tR=np.array([st['alR'],st['blR']])*(FR+gff_r)+np.array([st['atR'],st['btR']])*u[3]
        tL=np.array([st['alL'],st['blL']])*(FL+gff_l)+np.array([st['atL'],st['btL']])*u[2]
        dd.ctrl[:]=0
        dd.ctrl[aid('thigh_L_motor')]=np.clip(tR[0],-40,40); dd.ctrl[aid('rocker_L1_joint_motor')]=np.clip(tR[1],-40,40)
        dd.ctrl[aid('thigh_R_motor')]=np.clip(tL[0],-40,40); dd.ctrl[aid('rocker_R1_joint _motor')]=np.clip(tL[1],-40,40)
        dd.ctrl[aid('wheel_R_motor')]=u[0]; dd.ctrl[aid('wheel_L_motor')]=u[1]
        mujoco.mj_step(m,dd)
        if k%250==0: log.append((dd.time,np.degrees(st['th_b']),np.degrees(st['thL']),np.degrees(st['thR']),st['s_d'],st['lL'],u[0],u[2]))
        if abs(st['th_b'])>1.0 or st['lL']<0.10 or st['lL']>0.34:
            log.append((dd.time,np.degrees(st['th_b']),np.degrees(st['thL']),np.degrees(st['thR']),st['s_d'],st['lL'],u[0],u[2])); fell=True; break
    print(f"\n=== {name} ===  {'倒下' if fell else '保持平衡'}  (末态 t={log[-1][0]:.2f}s)")
    print("   t(s)   θb(°)   θL(°)   θR(°)   v(m/s)  L(m)  Twl   Tbl")
    for r in log: print(f"  {r[0]:5.2f} {r[1]:+7.2f} {r[2]:+7.2f} {r[3]:+7.2f} {r[4]:+7.3f} {r[5]:.3f} {r[6]:+6.2f} {r[7]:+6.2f}")

if __name__ == '__main__':
    # Legacy analytical-model comparisons only. This is not the finite-
    # difference K table produced by identify_lqr_table.py.
    Ko,uo=build_K(0.20,Q0,np.diag([2.,2.,10.,10.]))
    Kn,un=build_K(0.20,Q0,np.diag([2.,2.,1.,1.]))
    run(Ko,uo,np.array([.3,.3,.15,.15]),"解析 K (R腿=10, feedback scale=0.15)")
    run(Kn,un,np.array([.3,.3,1.,1.]),"解析 K (R腿=1, feedback scale=1.0)")
