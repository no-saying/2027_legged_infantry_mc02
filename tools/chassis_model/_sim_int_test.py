"""平衡仿真场景 (从 CAD MJCF 构建, 与实物/PDF 方向约定对齐).

用法: python3 tools/chassis_model/sim_balance.py

构建过程:
  1. 在 model/mjcf/urdf总装_mujoco.xml 上添加平面基座关节 (Y/Z平移+俯仰+偏航, 不含roll/横向) + 重力 + 地面 + 轮子碰撞球
  2. 用 poly2d 逆解出站立姿态 (l=0.20m, θ=0)
  3. 按地面高度重新构建, 运行 腿长PID + 10态LQR

已核对的符号约定 (与实物一致):
  θ_b > 0  : 后仰/抬头    (mujoco: 绕世界X轴正向; 实物: theta_b = -INS.Pitch)
  θ_l > 0  : 腿后摆       (车体系 atan2(-ΔY,-ΔZ), 与编码器+poly2d 一致)
  u[0,1]>0 : 轮子向前     (wheel_R/wheel_L 正力矩 → v_y>0)
  u[2,3]>0 : 腿后摆方向   (虚拟力矩 M>0 → θ 增大)

运动学雅可比已与 CAD 几何核对 (l=0.20 站立姿态):
  ∂l/∂thigh=0.000  ∂l/∂rocker=0.217   ∂θ/∂thigh=1.000  ∂θ/∂rocker=0.780
"""
import numpy as np, mujoco, re, time
from scipy.optimize import least_squares
from scipy.linalg import expm, solve_discrete_are

SRC='/home/yeht/ZZU_LEG_CODE/model/mjcf/urdf总装_mujoco.xml'
def model_macro(name):
    header=open('application/chassis/model/model_generated/model_generated.h',encoding='utf-8').read()
    match=re.search(rf'#define {name} ([0-9.eE+-]+)f',header)
    if not match: raise RuntimeError(f'cannot find generated model parameter: {name}')
    return float(match.group(1))

MASS_SCALE=model_macro('MODEL_MASS_SCALE')
# 腿长环重力前馈缩放: 与 leg_length_ctrl.c 的 LEG_GRAVITY_FF_SCALE 一致
GFF_SCALE=0.9
ES_K=6.0    # 能量整形增益
ES_D=0.30   # 能量整形阻尼
WHEEL_CLIP=3.0
INT_GAIN_SD=2.0   # 积分增益, 与 balance_control.c 对应
INT_GAIN_THB=20.0
INT_LIMIT=2.0
INT_HOLD=100   # 接入前需保持稳定的拍数 (1kHz)

# 关节摩擦 (2026-11-30 辨识): (库仑 N·m, 粘性 N·m·s/rad)
# 旧版独立仿真快照; 以下键是 MJCF joint 名, 不是 STL 文件名或电机 ID。
# 当前主仿真的侧别约定见 sim_balance.py / output_host.py。
JOINT_FRICTION={
    'thigh_L':         (1.454, 0.000),   # 左侧大腿主动坐标
    'rocker_L1_joint ': (1.623, 0.848),  # 左侧摇臂主动坐标 (名字带尾空格)
    'thigh_R':         (0.677, 1.406),   # 右侧大腿主动坐标
    'rocker_R1_joint': (0.000, 2.431),   # 右侧摇臂主动坐标
}

JOINT_LIMITS={
    'thigh_R': (4.0, 7.6),
    'thigh_L': (-2.3, 1.3),
    'rocker_R1_joint': (1.15, 2.55),
    'rocker_L1_joint ': (1.10, 2.50),
    'knee_R': (0.02, 1.50),
    'knee_L': (0.02, 1.50),
    'rocker_R2_joint': (0.02, 1.50),
    'rocker_L2_joint': (0.02, 1.50),
}

def build_xml(floor_z, bench_height=None, xml_path='/tmp/bal_scene.xml',
              with_joint_limits=True):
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
    # 基座式平面模型 (与实车 10 状态模型一致): 只保留 Y 平移、Z 平移、俯仰、偏航,
    # 显式去掉 roll 和横向平移 (不在建模范围内)。
    base_joints=('\n      <joint name="base_y" type="slide" axis="0 1 0" limited="false" />'
                 '\n      <joint name="base_z" type="slide" axis="0 0 1" limited="false" />'
                 '\n      <joint name="base_pitch" type="hinge" axis="1 0 0" limited="false" />'
                 '\n      <joint name="base_yaw" type="hinge" axis="0 0 1" limited="false" />')
    t=t.replace('<body name="base_link">','<body name="base_link">'+base_joints,1)
    for jn,(cf,bf) in JOINT_FRICTION.items():
        pat=rf'(<joint name="{re.escape(jn)}"[^>]*?)(\s*/>)'
        rep=rf'\1 frictionloss="{cf:.6f}" damping="{bf:.6f}"\2'
        t,nmatch=re.subn(pat,rep,t,count=1)
        if nmatch != 1:
            raise RuntimeError(f'failed to set joint friction: {jn}')
    if with_joint_limits:
        for jn,(lo,hi) in JOINT_LIMITS.items():
            pat=rf'(<joint name="{re.escape(jn)}"[^>]*?)limited="false"'
            rep=rf'\1limited="true" range="{lo:.2f} {hi:.2f}"'
            t=re.sub(pat,rep,t)
    # Preserve collision on every CAD mesh. MuJoCo uses convex hulls for mesh
    # contacts, preventing floor penetration and retaining the wheel dimensions
    # and leg envelope when the chassis falls.
    # Wheel STL convex hulls have an off-axis contact edge (one CAD wheel
    # touches ~39 mm away from the axle). Keep the visual mesh, but use a
    # cylinder fitted to CAD radius=73.5 mm with half-height=14.25 mm (width halved),
    # centered on each wheel mesh's actual lateral envelope. Its local z follows
    # the wheel hinge local z axis, which is world X.
    # Wheel STL meshes are offset slightly outboard of the wheel hinge origin
    # (R center +5.45 mm along wheel local +z, L center -10.45 mm). Keep the
    # collision cylinder centered on the actual tire envelope; otherwise it
    # extends 5-10 mm too far inward toward the chassis.
    wheel_colliders=(('wheel_R','mesh_3',0.00545),('wheel_L','mesh_10',-0.01045))
    for body_name,mesh_name,zoffset in wheel_colliders:
        pattern=rf'(<body name="{re.escape(body_name)}"[^>]*>)(.*?)(<geom type="mesh" mesh="{mesh_name}"[^>]*?)(\s*/>)'
        replacement=(rf'\1\n            <geom type="cylinder" size="0.0735 0.01425" '
                     rf'contype="1" conaffinity="1" friction="0.7 0.01 0.001" '
                     rf'solref="0.003 1" solimp="0.95 0.99 0.001" '
                     rf'pos="0 0 {zoffset:.5f}" />\2'
                     rf'\3 contype="0" conaffinity="0"\4')
        t,nmatch=re.subn(pattern,replacement,t,count=1,flags=re.S)
        if nmatch != 1:
            raise RuntimeError(f'failed to configure CAD wheel collision: {body_name}/{mesh_name}')
    bench_xml=''
    if bench_height is not None:
        if bench_height < 0.040:
            raise ValueError(f'bench_height too low: {bench_height}')
        bench_z=floor_z+0.5*bench_height
        # Narrower in X (0.110 m < leg inner clearance 0.1677 m) than leg tracks,
        # wider than base_link bottom (0.096 m); no interference with leg sweep.
        bench_xml=(f'\n    <geom name="bench" type="box" size="0.110 0.140 {0.5*bench_height:.6f}" '
                   f'pos="0 0 {bench_z:.6f}" friction="0.7 0.01 0.001" contype="1" conaffinity="1" '
                   f'solref="0.003 1" solimp="0.95 0.99 0.001" rgba="0.4 0.5 0.6 0.6" />')
    t=t.replace('<worldbody>',f'<worldbody>{bench_xml}\n    <geom name="floor" type="plane" size="10 10 0.1" pos="0 0 {floor_z:.6f}" friction="0.7 0.01 0.001" contype="1" conaffinity="1" solref="0.003 1" solimp="0.95 0.99 0.001" />',1)
    # CAD link meshes overlap at joints by design. Exclude base/link and
    # same-leg self pairs while retaining collisions of every link with the
    # floor and collisions between the left/right mechanisms.
    side_bodies={
        'L':('thigh_R','shin_R','wheel_R','rocker_R1','coupler_R1  ',
             'rocker_R2','coupler_R2 '),
        'R':('thigh_L','shin_L','wheel_L','rocker_L1','coupler_L1',
             'rocker_L2','coupler_L2'),
    }
    excludes=[]
    all_bodies=side_bodies['L']+side_bodies['R']
    excludes.extend(f'<exclude body1="base_link" body2="{body}" />' for body in all_bodies)
    for bodies in side_bodies.values():
        for i,body1 in enumerate(bodies):
            for body2 in bodies[i+1:]:
                excludes.append(f'<exclude body1="{body1}" body2="{body2}" />')
    t=t.replace('</contact>','\n    '+'\n    '.join(excludes)+'\n  </contact>',1)
    open(xml_path,'w').write(t)

def load_poly(name):
    source = open('application/chassis/model/model_generated/model_generated.c', encoding='utf-8').read()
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

SIMPLE_KP=80.0; SIMPLE_KD=6.0; SIMPLE_KV=40.0; SIMPLE_KPP=5.0; SIMPLE_KPS=60.0; SIMPLE_KDS=2.0

def couple_k(l):
    # 与固件 output_map.c 一致: 腿长力 F 同时施加 M_comp=k(l)*F 抵消动态耦合
    return 9.7898608*l*l*l - 10.2224737*l*l + 2.9211255*l - 0.3193604


# 阶段1: floor=-999 求站立姿态
build_xml(-999.0)
m=mujoco.MjModel.from_xml_path('/tmp/bal_scene.xml'); d=mujoco.MjData(m)
jid=lambda n: mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_JOINT,n)
jq=lambda n: m.jnt_qposadr[jid(n)]
PAS=('knee_R','coupler_R1_join','rocker_R2_joint','coupler_R2_joint','knee_L','coupler_L1_joint','rocker_L2_joint','coupler_L2_joint')
bodies=np.stack([m.eq_obj1id,m.eq_obj2id],axis=1).ravel(); anchors=m.eq_data[:,:6].reshape(8,3)
pasq=m.jnt_qposadr[[jid(n) for n in PAS]]
def close(q):
    def res(v):
        q[pasq]=v; d.qpos[:]=q; mujoco.mj_kinematics(m,d)
        pts=d.xpos[bodies]+np.einsum('nij,nj->ni',d.xmat[bodies].reshape(-1,3,3),anchors)
        return (pts[::2]-pts[1::2]).ravel()
    q[pasq]=least_squares(res,q[pasq],xtol=1e-9,ftol=1e-9,gtol=1e-9,max_nfev=80).x
    return q
q=np.zeros(m.nq)   # 基座关节 (base_y/z/pitch/yaw) 初始为 0
def ik(side,l_t,th_t,seed):
    nm=('thigh_R','rocker_R1_joint') if side=='R' else ('thigh_L','rocker_L1_joint ')
    cl,ct=(KLR,KTR) if side=='R' else (KLL,KTL)
    f=lambda v: np.array([p2(cl,v[0],v[1])[0]-l_t, p2(ct,v[0],v[1])[0]-th_t])
    return least_squares(f,np.array(seed),xtol=1e-13,ftol=1e-13,gtol=1e-13,max_nfev=300).x
qr=ik('R',0.20,0.0,(5.86,1.86)); ql=ik('L',0.20,0.0,(-0.43,1.81))
q[jq('thigh_R')],q[jq('rocker_R1_joint')]=qr; q[jq('thigh_L')],q[jq('rocker_L1_joint ')]=ql
q=close(q)
d.qpos[:]=q; mujoco.mj_kinematics(m,d)
# The source wheel mesh geoms are named by mesh asset, not geom. Resolve the
# contact geoms through the owning wheel body after model load.
wheel_body_ids=[mujoco.mj_name2id(m,mujoco.mjtObj.mjOBJ_BODY,n)
                for n in ('wheel_R','wheel_L')]
WHEEL_CONTACT_IDS=[next(i for i in range(m.ngeom) if m.geom_bodyid[i]==bid and m.geom_contype[i])
                   for bid in wheel_body_ids]
WHEEL_RADII=[float(m.geom_size[i][0]) for i in WHEEL_CONTACT_IDS]
d.qpos[:]=q; mujoco.mj_kinematics(m,d)
FLOOR=min(d.geom_xpos[i][2]-r for i,r in zip(WHEEL_CONTACT_IDS,WHEEL_RADII))+0.001
Q_STAND=q.copy()
print(f"站立 l={p2(KLR,q[jq('thigh_R')],q[jq('rocker_R1_joint')])[0]:.4f}/{p2(KLL,q[jq('thigh_L')],q[jq('rocker_L1_joint ')])[0]:.4f}"
      f" θ={np.degrees(p2(KTR,q[jq('thigh_R')],q[jq('rocker_R1_joint')])[0]):+.2f}/{np.degrees(p2(KTL,q[jq('thigh_L')],q[jq('rocker_L1_joint ')])[0]):+.2f}°  地面z={FLOOR:.4f}")

def pose_at_length(length, com_fwd_bias=0.0):
    """Closed-chain CAD pose; no real-robot COM correction is applied by default."""
    theta=-com_fwd_bias/max(length,0.15)
    q=Q_STAND.copy()
    qr=ik('R',length,theta,(q[jq('thigh_R')],q[jq('rocker_R1_joint')]))
    ql=ik('L',length,theta,(q[jq('thigh_L')],q[jq('rocker_L1_joint ')]))
    q[jq('thigh_R')],q[jq('rocker_R1_joint')]=qr
    q[jq('thigh_L')],q[jq('rocker_L1_joint ')]=ql
    q=close(q)
    dd=mujoco.MjData(m); dd.qpos[:]=q; mujoco.mj_kinematics(m,dd)
    wheel_bottom=min(dd.geom_xpos[i][2]-r for i,r in zip(WHEEL_CONTACT_IDS,WHEEL_RADII))
    q[jq('base_z')]+=(FLOOR-0.001)-wheel_bottom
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
    jd=lambda n: m.jnt_dofadr[jid(n)]
    th_b=dd.qpos[jq('base_pitch')]
    pr=dd.qvel[jd('base_pitch')]
    phi=dd.qpos[jq('base_yaw')]
    phi_d=dd.qvel[jd('base_yaw')]
    s=dd.qpos[jq('base_y')]
    s_d=dd.qvel[jd('base_y')]
    w=np.array([pr,0.0,phi_d])
    lR,dlR,dtR=p2(KLR,dd.qpos[jq('thigh_R')],dd.qpos[jq('rocker_R1_joint')])
    tR,atR,btR=p2(KTR,dd.qpos[jq('thigh_R')],dd.qpos[jq('rocker_R1_joint')])
    lL,dlL,dtL=p2(KLL,dd.qpos[jq('thigh_L')],dd.qpos[jq('rocker_L1_joint ')])
    tL,atL,btL=p2(KTL,dd.qpos[jq('thigh_L')],dd.qpos[jq('rocker_L1_joint ')])
    vR=m.jnt_dofadr[jid('thigh_R')]; vR2=m.jnt_dofadr[jid('rocker_R1_joint')]
    vL=m.jnt_dofadr[jid('thigh_L')]; vL2=m.jnt_dofadr[jid('rocker_L1_joint ')]
    tRd=atR*dd.qvel[vR]+btR*dd.qvel[vR2]; tLd=atL*dd.qvel[vL]+btL*dd.qvel[vL2]
    return dict(lL=lL,lR=lR,thL=tL,thR=tR,thLd=tLd,thRd=tRd,th_b=th_b,w=w,
                pr=pr,phi=phi,phi_d=phi_d,s=s,s_d=s_d,
                atR=atR,btR=btR,atL=atL,btL=btL,alR=dlR,blR=dtR,alL=dlL,blL=dtL)

class PID:
    def __init__(s,kp,ki,kd,il,omx,omn):
        s.kp,s.ki,s.kd,s.il,s.omx,s.omn=kp,ki,kd,il,omx,omn
        s.i=0.; s.p=None; s.first=True
    def step(s,meas,ref,dt):
        e=ref-meas; s.i=min(max(s.i+e*dt,-s.il),s.il)
        if s.first:          # 首拍不计算微分, 与固件 Last_Measure 初始化一致
            s.first=False; s.p=meas
            return min(max(s.kp*e+s.ki*s.i,s.omn),s.omx)
        dv=(meas-s.p)/dt; s.p=meas
        return min(max(s.kp*e+s.ki*s.i-s.kd*dv,s.omn),s.omx)

def load_poly3(name):
    source=open('application/chassis/model/model_generated/model_generated.c',encoding='utf-8').read()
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
        leg_len_ref=0.22,com_fwd_bias=0.0,gravity_ff_scale=1.0,
        leg_force_bias=None,pitch_ref=0.0,leg_swing_ref=None,leg_force_hold=None):
    # Match LegLengthCtrl_Init and the chassis defaults (simulated PID update: 500 Hz).
    pl=PID(2000,120,30,40,400,-100); pr=PID(2000,120,30,40,400,-100)
    dd=mujoco.MjData(m); dd.qpos[:]=pose_at_length(leg_len_ref,com_fwd_bias); dd.qvel[:]=0.
    dd.qpos[jq('base_pitch')]=pitch0
    mujoco.mj_forward(m,dd)
    Ks=K*sc[:,None]; ude=ud.copy(); FL=FR=0.; gff_l=gff_r=0.; log=[]; fell=False; fail_reason=''
    # 稳态积分 (与 balance_control.c 一致): 误差小且持续 0.3 s 才接入
    i_sd=0.0; i_thb=0.0; int_hold=0; int_on=False
    for k in range(int(dur*1000)):
        st=state(dd)
        if k%2==0:
            FL=pl.step(st['lL'],leg_len_ref,0.002); FR=pr.step(st['lR'],leg_len_ref,0.002)
            if leg_force_hold is not None:
                FL=FR=float(leg_force_hold)
            if st['lL']>0.320 and FL>0.0: FL=0.0
            if st['lR']>0.320 and FR>0.0: FR=0.0
            if leg_force_bias is None:
                ff=gravity_ff_scale
                if ff>0.0:
                    for lv in (st['lL'],st['lR']):
                        over=lv-leg_len_ref
                        if over>0.0:
                            ff=min(ff,max(0.0,1.0-over/0.030))
                gff_l=GFF_SCALE*ff*(0.5*mb+mll+mw)*9.81/max(np.cos(st['thL']),0.5)
                gff_r=GFF_SCALE*ff*(0.5*mb+mlr+mw)*9.81/max(np.cos(st['thR']),0.5)
            else:
                gff_l=float(leg_force_bias[0]); gff_r=float(leg_force_bias[1])
        x=np.array([0.0,st['s_d'],st['phi'],st['phi_d'],st['thL'],st['thLd'],st['thR'],st['thRd'],st['th_b'],st['pr']])
        ref=np.zeros(10); ref[0]=st['s']
        if leg_swing_ref is None:
            ref[4]=-com_fwd_bias/max(st['lL'],0.15); ref[6]=-com_fwd_bias/max(st['lR'],0.15)
        else:
            ref[4]=float(leg_swing_ref[0]); ref[6]=float(leg_swing_ref[1])
        ref[8]=float(pitch_ref)
        err=x-ref; err[2]=(err[2]+np.pi)%(2*np.pi)-np.pi
        err=np.clip(err,[-.5,-1,-.5,-1,-.5,-2,-.5,-2,-.5,-2],[.5,1,.5,1,.5,2,.5,2,.5,2])
        # 稳态积分: 迟滞 + 0.3 s 保持
        esd=float(err[1]); eth=float(err[8])
        thbd=abs(float(err[9])); swd=max(abs(float(err[5])),abs(float(err[7])))
        sw=max(abs(float(err[4])),abs(float(err[6])))
        if int_on:
            if thbd>0.60 or swd>1.00 or sw>0.70:
                int_on=False; int_hold=0; i_sd=0.0; i_thb=0.0
        else:
            if thbd<0.30 and swd<0.50 and sw<0.40:
                int_hold+=1
                if int_hold>=INT_HOLD: int_on=True
            else:
                int_hold=0
        if int_on:
            i_sd=float(np.clip(i_sd+esd*0.001,-INT_LIMIT,INT_LIMIT))
            i_thb=float(np.clip(i_thb+eth*0.001,-INT_LIMIT,INT_LIMIT))
        u=-Ks@err+ude
        u[0:2]-=INT_GAIN_SD*i_sd
        u[2:4]-=INT_GAIN_THB*i_thb
        u[0:2]=np.clip(u[0:2],-WHEEL_CLIP,WHEEL_CLIP); u[2:4]=np.clip(u[2:4],-12,12)
        _MR=u[3]+couple_k(st['lR'])*(FR+gff_r)
        _ML=u[2]+couple_k(st['lL'])*(FL+gff_l)
        tR=np.array([st['alR'],st['blR']])*(FR+gff_r)+np.array([st['atR'],st['btR']])*_MR
        tL=np.array([st['alL'],st['blL']])*(FL+gff_l)+np.array([st['atL'],st['btL']])*_ML
        dd.ctrl[:]=0
        dd.ctrl[aid('thigh_R_motor')]=np.clip(tR[0],-40,40); dd.ctrl[aid('rocker_R1_joint_motor')]=np.clip(tR[1],-40,40)
        dd.ctrl[aid('thigh_L_motor')]=np.clip(tL[0],-40,40); dd.ctrl[aid('rocker_L1_joint _motor')]=np.clip(tL[1],-40,40)
        dd.ctrl[aid('wheel_L_motor')]=u[0]; dd.ctrl[aid('wheel_R_motor')]=u[1]
        mujoco.mj_step(m,dd)
        if k%250==0: log.append((dd.time,np.degrees(st['th_b']),np.degrees(st['thL']),np.degrees(st['thR']),st['s_d'],st['lL'],u[0],u[2]))
        if abs(st['th_b'])>0.8:
            fail_reason='pitch_out_of_range'
        elif st['lL']<0.120 or st['lL']>0.335 or st['lR']<0.120 or st['lR']>0.335:
            fail_reason='leg_len_out_of_poly2d_domain'
        elif abs(st['thL'])>1.2 or abs(st['thR'])>1.2:
            fail_reason='leg_swing_out_of_domain'
        if fail_reason:
            log.append((dd.time,np.degrees(st['th_b']),np.degrees(st['thL']),np.degrees(st['thR']),st['s_d'],st['lL'],u[0],u[2])); fell=True; break
    if verbose:
        status_str=f'倒下({fail_reason})' if fell else '保持平衡'
        print(f"\n=== {name} ===  {status_str}  (末态 t={log[-1][0]:.2f}s)")
        print("   t(s)   θb(°)   θL(°)   θR(°)   v(m/s)  L(m)  Twl   Tbl")
        for r in log: print(f"  {r[0]:5.2f} {r[1]:+7.2f} {r[2]:+7.2f} {r[3]:+7.2f} {r[4]:+7.3f} {r[5]:.3f} {r[6]:+6.2f} {r[7]:+6.2f}")
    return not fell, log[-1]


def interp_lqr(grid, K_tab, ud_tab, length):
    l=float(np.clip(length,grid[0],grid[-1]))
    idx=int(np.clip(np.searchsorted(grid,l)-1,0,len(grid)-2))
    t=float(np.clip((l-grid[idx])/(grid[idx+1]-grid[idx]),0.0,1.0))
    return K_tab[idx]+t*(K_tab[idx+1]-K_tab[idx]), ud_tab[idx]+t*(ud_tab[idx+1]-ud_tab[idx])


def run_bench_standup(K_tab, ud_tab, grid, bench_height=0.160,
                      init_left=(0.140, np.radians(35.0)),
                      init_right=(0.150, np.radians(-25.0)),
                      swing_demo_targets=(np.radians(-20.0), np.radians(25.0), 0.135),
                      stand_leg_len=0.185, dur=6.0, verbose=True, gui=False):
    """台架(>130mm且不干扰腿)->任意摆腿/收腿->归中伸到160mm->起身->LQR平衡全流程."""
    bench_xml='/tmp/bench_scene.xml'
    build_xml(FLOOR, bench_height=bench_height, xml_path=bench_xml, with_joint_limits=True)
    bm=mujoco.MjModel.from_xml_path(bench_xml)
    bd=mujoco.MjData(bm)
    jid_b=lambda n: mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_JOINT,n)
    aid_b=lambda n: mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_ACTUATOR,n)
    jq_b=lambda n: bm.jnt_qposadr[jid_b(n)]
    gid_bench=mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_GEOM,'bench')
    gid_floor=mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_GEOM,'floor')
    w_bids=[mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_BODY,n) for n in ('wheel_R','wheel_L')]
    w_gids={i for i in range(bm.ngeom) if bm.geom_bodyid[i] in w_bids and bm.geom_contype[i]}
    leg_gids={i for i in range(bm.ngeom) if bm.geom_bodyid[i]>1 and bm.geom_contype[i]}

    q=Q_STAND.copy()
    qr=ik('R',init_right[0],init_right[1],(q[jq_b('thigh_R')],q[jq_b('rocker_R1_joint')]))
    ql=ik('L',init_left[0],init_left[1],(q[jq_b('thigh_L')],q[jq_b('rocker_L1_joint ')]))
    q[jq_b('thigh_R')],q[jq_b('rocker_R1_joint')]=qr
    q[jq_b('thigh_L')],q[jq_b('rocker_L1_joint ')]=ql
    pas_b=bm.jnt_qposadr[[jid_b(n) for n in PAS]]
    bds_b=np.stack([bm.eq_obj1id,bm.eq_obj2id],axis=1).ravel()
    anc_b=bm.eq_data[:,:6].reshape(8,3)
    def res_c(v):
        q[pas_b]=v; bd.qpos[:]=q; mujoco.mj_kinematics(bm,bd)
        pts=bd.xpos[bds_b]+np.einsum('nij,nj->ni',bd.xmat[bds_b].reshape(-1,3,3),anc_b)
        return (pts[::2]-pts[1::2]).ravel()
    q[pas_b]=least_squares(res_c,q[pas_b],xtol=1e-13,ftol=1e-13).x
    # base_link bottom is -0.1530 m below hip axis
    q[jq_b('base_z')]=FLOOR+bench_height+0.1530-0.0002
    bd.qpos[:]=q; bd.qvel[:]=0.0
    mujoco.mj_forward(bm,bd)
    viewer=None
    if gui:
        from mujoco import viewer as _mjv
        viewer=_mjv.launch_passive(bm,bd)
    st0=state(bd)

    pl=PID(400,20,0,50,400,-100); pr=PID(400,20,0,50,400,-100)
    l_ref_L=st0['lL']; l_ref_R=st0['lR']
    grounded=False; FL=FR=0.0; gff_l=gff_r=0.0
    i_sd=0.0; i_thb=0.0; int_hold=0; int_on=False
    extend_ok=False; stable_cnt=0; t_stable=None; s_ref0=None
    dt=0.001
    h0_L=st0['lL']*np.cos(st0['thL']); h0_R=st0['lR']*np.cos(st0['thR'])
    h_ref_L=h0_L; h_ref_R=h0_R
    centered=False; handover=False; l_frozen_L=None; l_frozen_R=None
    len_rate_L=0.0; len_rate_R=0.0; l_prev_L=st0['lL']; l_prev_R=st0['lR']
    vel_int_L=0.0; vel_int_R=0.0
    KV_P=600.0   # 速度环 P (N per m/s)
    KV_I=2000.0  # 速度环 I (N per m)
    leg_bench_hits=0; leg_leg_hits=0; min_dist=1.0
    center_160_ok=False; fail_reason=''
    log=[]

    for k in range(int(dur*1000)):
        t=k*0.001
        st=state(bd)
        wheel_floor=sum(1 for i in range(bd.ncon)
                        if ({bd.contact[i].geom1,bd.contact[i].geom2}&w_gids)
                        and (gid_floor in (bd.contact[i].geom1,bd.contact[i].geom2)))
        base_bench=any((gid_bench in (bd.contact[i].geom1,bd.contact[i].geom2))
                       and (bm.geom_bodyid[bd.contact[i].geom1 if bd.contact[i].geom2==gid_bench else bd.contact[i].geom2]==1)
                       for i in range(bd.ncon))
        for i in range(bd.ncon):
            c=bd.contact[i]
            min_dist=min(min_dist,float(c.dist))
            gpair={c.geom1,c.geom2}
            if gid_bench in gpair and (gpair&leg_gids):
                leg_bench_hits+=1
            if len(gpair&leg_gids)==2:
                leg_leg_hits+=1
        if not grounded and wheel_floor>=2:
            grounded=True
            if verbose:
                print(f"  [t={t:.3f}s] 双轮触地: l={st['lL']:.4f}/{st['lR']:.4f} base_bench={base_bench}")

        # ---- 与固件一致的起身状态机 ----
        if not centered:
            # PHASE0: 温和摆角 PD 摆正, 轮子 0, 腿长保持入口竖直高度
            stbl=(abs(st['thL'])<0.10 and abs(st['thR'])<0.10
                  and abs(st['thLd'])<3.0 and abs(st['thRd'])<3.0
                  and abs(st['th_b'])<0.20 and abs(st['pr'])<1.0)
            stable_cnt=stable_cnt+1 if stbl else 0
            if stable_cnt>=400:
                centered=True; t_stable=t
                center_160_ok=True
            phase='PHASE0'; th_ref_L=0.0; th_ref_R=0.0
            h_tgt_L=h0_L; h_tgt_R=h0_R
        elif not handover:
            # PHASE1 伸腿(30mm/s) -> PHASE2 保持, 满足条件交给 LQR
            h_ref_L=min(h_ref_L+0.03*dt,0.190); h_ref_R=min(h_ref_R+0.03*dt,0.190)
            phase='PHASE1' if (h_ref_L<0.1895 or h_ref_R<0.1895) else 'PHASE2'
            th_ref_L=0.0; th_ref_R=0.0
            h_tgt_L=h_ref_L; h_tgt_R=h_ref_R
            if h_ref_L>=0.1899 and h_ref_R>=0.1899 and (abs(st['th_b'])>0.05 or abs(st['s_d'])>0.10):
                handover=True; s_ref0=st['s']; phase='LQR_BAL'
        else:
            phase='LQR_BAL'; th_ref_L=0.0; th_ref_R=0.0
            h_tgt_L=h_ref_L; h_tgt_R=h_ref_R
        # 竖直高度投影 -> 腿长参考
        if phase in ('PHASE2','LQR_BAL'):
            # 保持/交接阶段: 冻结腿长参考 (不能再按 h/cosθ 实时折算,
            # 否则摆角变大 -> 参考腿长被放大 -> 腿力水平分量又推大摆角,
            # 形成慢速正反馈漂移, 最后 pitch 一路涨到 40°+)
            if l_frozen_L is None:
                l_frozen_L=h_tgt_L/max(np.cos(st['thL']),0.5)
                l_frozen_R=h_tgt_R/max(np.cos(st['thR']),0.5)
            l_tgt_L=l_frozen_L; l_tgt_R=l_frozen_R
        else:
            l_tgt_L=h_tgt_L/max(np.cos(st['thL']),0.5)
            l_tgt_R=h_tgt_R/max(np.cos(st['thR']),0.5)



        slew=0.10*0.001
        l_ref_L=float(np.clip(l_tgt_L,l_ref_L-slew,l_ref_L+slew))
        l_ref_R=float(np.clip(l_tgt_R,l_ref_R-slew,l_ref_R+slew))

        if k%2==0:
            alpha=0.002/0.022
            len_rate_L += (((st['lL']-l_prev_L)/0.002)-len_rate_L)*alpha
            len_rate_R += (((st['lR']-l_prev_R)/0.002)-len_rate_R)*alpha
            l_prev_L=st['lL']; l_prev_R=st['lR']
            # 重力前馈 (后面统一算 gff), 先把基础力设为 0
            FL=0.0; FR=0.0
            if phase=='PHASE0':
                # 摆正阶段: 位置轻持, 限 ±8N
                FL=float(np.clip(pl.step(st['lL'],l_ref_L,0.002),-8,8))
                FR=float(np.clip(pr.step(st['lR'],l_ref_R,0.002),-8,8))
            elif phase=='PHASE1':
                # 伸腿阶段: 速度环 (优雅方法), 直接控伸展速率, 积分破静摩擦/楔死
                VREF=0.030
                vel_int_L=float(np.clip(vel_int_L+(VREF-len_rate_L)*0.002,-80,80))
                vel_int_R=float(np.clip(vel_int_R+(VREF-len_rate_R)*0.002,-80,80))
                FL=KV_P*(VREF-len_rate_L)+KV_I*vel_int_L
                FR=KV_P*(VREF-len_rate_R)+KV_I*vel_int_R
            else:
                # PHASE2 保持 / LQR: 位置 PID + 伸展助力 (与固件一致)
                FL=pl.step(st['lL'],l_ref_L,0.002); FR=pr.step(st['lR'],l_ref_R,0.002)
                def _assist(e):
                    return 22.0*min(max((e-0.003)/0.007,0.0),1.0) if e>0.003 else 0.0
                FL += _assist(l_ref_L-st['lL']) - 120.0*len_rate_L
                FR += _assist(l_ref_R-st['lR']) - 120.0*len_rate_R
            # 与固件一致的保护: 超参考 12mm / 速率>0.5m/s 切断向外推力
            if st['lL']>0.320 and FL>0.0: FL=0.0
            if st['lR']>0.320 and FR>0.0: FR=0.0
            if FL>0.0 and (st['lL']-l_ref_L>0.012 or len_rate_L>0.5):
                FL=0.0; vel_int_L=0.0
            if FR>0.0 and (st['lR']-l_ref_R>0.012 or len_rate_R>0.5):
                FR=0.0; vel_int_R=0.0
            ff=1.0 if (grounded and not base_bench) else (0.5 if grounded else 0.0)
            for lv,lr in ((st['lL'],l_ref_L),(st['lR'],l_ref_R)):
                over=lv-lr
                if over>0.0: ff=min(ff,max(0.0,1.0-over/0.030))
            gff_l=GFF_SCALE*ff*(0.5*mb+mll+mw)*9.81/max(np.cos(st['thL']),0.5)
            gff_r=GFF_SCALE*ff*(0.5*mb+mlr+mw)*9.81/max(np.cos(st['thR']),0.5)

        if phase!='LQR_BAL':
            # 能量整形摆腿: E = 0.5*J*θ̇² + mgl*cosθ, 直立能量 E*=mgl。
            # τ = -kE*(E-E*)·θ̇ - kd·θ̇, 把腿泵到直立能量; 近直立后交给 LQR。
            def es_torque(th, thd, l_now, ref_th):
                J_sw = (mll*0.6 + mw)*max(l_now,0.12)**2
                mgl_sw = (mll*0.5 + mw)*9.81*max(l_now,0.12)
                E = 0.5*J_sw*thd*thd + mgl_sw*np.cos(th)
                Estar = mgl_sw
                tau = -ES_K*(E-Estar)*thd - ES_D*thd
                # 近直立时加一点回到 ref 的弱 PD, 保证平滑交接
                if abs(th)<0.80:
                    tau += 60.0*(ref_th-th) - 4.0*thd
                return float(np.clip(tau,-20.0,20.0))
            thwL=st['thL']-st['th_b']; thwR=st['thR']-st['th_b']
            thwdL=st['thLd']-st['pr']; thwdR=st['thRd']-st['pr']
            if phase=='PHASE0':
                ML=float(np.clip(120.0*(0-thwL)-6.0*thwdL,-10,10))
                MR=float(np.clip(120.0*(0-thwR)-6.0*thwdR,-10,10))
            elif phase=='PHASE2':
                # 与平衡分支相同的简单律, 交接连续
                ML=float(np.clip(-(SIMPLE_KPS*thwL+SIMPLE_KDS*thwdL),-20,20))
                MR=float(np.clip(-(SIMPLE_KPS*thwR+SIMPLE_KDS*thwdR),-20,20))
            else:
                ML=es_torque(st['thL'],st['thLd'],st['lL'],th_ref_L)
                MR=es_torque(st['thR'],st['thRd'],st['lR'],th_ref_R)
            TwL=-0.05*bd.qvel[bm.jnt_dofadr[jid_b('wheel_L')]]
            TwR=-0.05*bd.qvel[bm.jnt_dofadr[jid_b('wheel_R')]]
            # 摆正/伸腿阶段轮子已接地: 用 LQR 轮子通道压俯仰, 防止伸腿时车体下沉碰架
            K_now,ud_now=interp_lqr(grid,K_tab,ud_tab,0.5*(st['lL']+st['lR']))
            x=np.array([0.0,st['s_d'],st['phi'],st['phi_d'],st['thL'],st['thLd'],st['thR'],st['thRd'],st['th_b'],st['pr']])
            ref=np.zeros(10); ref[0]=st['s']; ref[4]=th_ref_L; ref[6]=th_ref_R
            err=x-ref; err[2]=(err[2]+np.pi)%(2*np.pi)-np.pi
            err=np.clip(err,[-.5,-1,-.5,-1,-.5,-2,-.5,-2,-.5,-2],[.5,1,.5,1,.5,2,.5,2,.5,2])
            # 简单显式律 (与固件 CHASSIS_SIMPLE_BALANCE 一致): 轮矩
            _ep=st['s']-(s_ref0 if s_ref0 is not None else st['s'])
            _tw=-(SIMPLE_KP*st['th_b']+SIMPLE_KD*st['pr']+SIMPLE_KV*st['s_d']+SIMPLE_KPP*_ep)
            uw=np.array([float(np.clip(_tw,-3,3)),float(np.clip(_tw,-3,3))])
            _h_avg=0.5*(st['lL']*np.cos(st['thL'])+st['lR']*np.cos(st['thR']))
            if phase=='PHASE2':
                wc=float(np.clip(5.0*st['th_b'],-2,2))
                u=np.array([float(np.clip(uw[0],-3,3))+wc,float(np.clip(uw[1],-3,3))+wc,ML,MR])
            elif phase=='PHASE1' and _h_avg>0.172:
                # 轮子已触地: 提前放开平衡轮通道刹住后滑
                u=np.array([float(np.clip(uw[0],-3,3)),float(np.clip(uw[1],-3,3)),ML,MR])
            else:
                u=np.array([0.0,0.0,ML,MR])
        else:
            K_now,ud_now=interp_lqr(grid,K_tab,ud_tab,0.5*(st['lL']+st['lR']))
            # 参考: 车体水平 (pitch=0), 腿摆用辨识配平值 (质心不在中间)
            import json as _json
            from pathlib import Path as _P
            if '_trim_tab' not in globals():
                _d=_json.loads(open('tools/chassis_model/lqr_gain_diagnostic.json',encoding='utf-8').read())
                globals()['_trim_tab']=np.asarray(_d['trim_force_moment_wheel_theta_pitch_dz'],float)
            _tr=_trim_tab
            _i=int(np.clip(np.searchsorted(grid,0.5*(st['lL']+st['lR']))-1,0,len(grid)-2))
            _l0,_l1=grid[_i],grid[_i+1]
            _tt=float(np.clip((0.5*(st['lL']+st['lR'])-_l0)/(_l1-_l0),0,1))
            _sw=_tr[_i,6]+_tt*(_tr[_i+1,6]-_tr[_i,6])
            if s_ref0 is None: s_ref0=st['s']   # 进入 LQR 时锁存位置参考
            # 辨识 K 表 + 配平摆角参考 (与固件一致)
            import json as _json
            if '_trim_tab' not in globals():
                _d=_json.loads(open('tools/chassis_model/lqr_gain_diagnostic.json',encoding='utf-8').read())
                globals()['_trim_tab']=np.asarray(_d['trim_force_moment_wheel_theta_pitch_dz'],float)
            _tr=_trim_tab
            _i=int(np.clip(np.searchsorted(grid,0.5*(st['lL']+st['lR']))-1,0,len(grid)-2))
            _tt=float(np.clip((0.5*(st['lL']+st['lR'])-grid[_i])/(grid[_i+1]-grid[_i]),0,1))
            _sw=_tr[_i,6]+_tt*(_tr[_i+1,6]-_tr[_i,6])
            global sw_ref_latch
            if SWING_REF_LATCH and sw_ref_latch is None:
                sw_ref_latch=(float(st['thL']),float(st['thR']))
            x=np.array([0.0,st['s_d'],st['phi'],st['phi_d'],st['thL'],st['thLd'],st['thR'],st['thRd'],st['th_b'],st['pr']])
            _swr=(0.0 if SWING_REF_ZERO else (float(os.environ['SWING_REF_DEG'])*np.pi/180.0 if 'SWING_REF_DEG' in os.environ else (sw_ref_latch if SWING_REF_LATCH else _sw)))
            if TRIM_ON:
                global theta_trim_sim
                if 'theta_trim_sim' not in globals():
                    theta_trim_sim=0.0
                _serr=(s_ref0 if s_ref0 is not None else st['s'])-st['s']
                if abs(st['s_d'])<0.30 and abs(float(st['pr']))<0.5:
                    theta_trim_sim=float(np.clip(theta_trim_sim+0.07*_serr*0.001,-0.0873,0.0873))
                _swr=_swr+theta_trim_sim
            ref=np.zeros(10); ref[0]=(s_ref0 if POS_LATCH else st['s'])
            if isinstance(_swr,tuple): ref[4],ref[6]=_swr
            else: ref[4]=_swr; ref[6]=_swr
            err=x-ref; err[2]=(err[2]+np.pi)%(2*np.pi)-np.pi
            err=np.clip(err,[-.5,-1,-.5,-1,-.5,-2,-.5,-2,-.5,-2],[.5,1,.5,1,.5,2,.5,2,.5,2])
            if INT_ENABLE:
                esd=float(err[1]); eth=float(err[8])
                thbd=abs(float(err[9])); swd=max(abs(float(err[5])),abs(float(err[7])))
                sw=max(abs(float(err[4])),abs(float(err[6])))
                if int_on:
                    if thbd>0.60 or swd>1.00 or sw>0.70:
                        int_on=False; int_hold=0; i_sd=0.0; i_thb=0.0
                else:
                    if thbd<INT_ENG_THBD and swd<INT_ENG_SWD and sw<INT_ENG_SW:
                        int_hold+=1
                        if int_hold>=INT_HOLD: int_on=True
                    else:
                        int_hold=0
                if int_on:
                    i_sd=float(np.clip(i_sd+esd*0.001,-INT_LIMIT,INT_LIMIT))
                    i_thb=float(np.clip(i_thb+eth*0.001,-INT_LIMIT,INT_LIMIT))
            u=-K_now@err+(ud_now if UD_ON else 0.0)
            if EXPLICIT_SWING:
                # 固件 LQR 分支用显式摆角律覆盖 K 表的腿矩通道 (±20 N·m)
                thwL=st['thL']-st['th_b']; thwdL=st['thLd']-st['pr']
                thwR=st['thR']-st['th_b']; thwdR=st['thRd']-st['pr']
                _swL=_swr[0] if isinstance(_swr,tuple) else _swr
                _swR=_swr[1] if isinstance(_swr,tuple) else _swr
                u[2]=float(np.clip(-(60.0*(thwL-_swL)+2.0*thwdL),-20,20))
                u[3]=float(np.clip(-(60.0*(thwR-_swR)+2.0*thwdR),-20,20))
            if INT_ENABLE:
                u[0:2]-=INT_GAIN_SD*i_sd
                u[2:4]-=INT_GAIN_THB*i_thb
            u[0:2]=np.clip(u[0:2],-6.0,6.0); u[2:4]=np.clip(u[2:4],-12.0,12.0)

        _MR=u[3]+couple_k(st['lR'])*(FR+gff_r)
        _ML=u[2]+couple_k(st['lL'])*(FL+gff_l)
        tR=np.array([st['alR'],st['blR']])*(FR+gff_r)+np.array([st['atR'],st['btR']])*_MR
        tL=np.array([st['alL'],st['blL']])*(FL+gff_l)+np.array([st['atL'],st['btL']])*_ML
        bd.ctrl[:]=0
        bd.ctrl[aid_b('thigh_R_motor')]=np.clip(tR[0],-40,40)
        bd.ctrl[aid_b('rocker_R1_joint_motor')]=np.clip(tR[1],-40,40)
        bd.ctrl[aid_b('thigh_L_motor')]=np.clip(tL[0],-40,40)
        bd.ctrl[aid_b('rocker_L1_joint _motor')]=np.clip(tL[1],-40,40)
        bd.ctrl[aid_b('wheel_L_motor')]=u[0]; bd.ctrl[aid_b('wheel_R_motor')]=u[1]
        mujoco.mj_step(bm,bd)
        if viewer is not None:
            viewer.sync(); time.sleep(0.0005)

        if k in (0,499,1199,1650,2299,3500,5999,9999,14999,19999):
            log.append((t,phase,st['lL'],st['lR'],np.degrees(st['thL']),np.degrees(st['thR']),
                        np.degrees(st['th_b']),st['s_d'],int(base_bench),wheel_floor,
                        st['s']-(s_ref0 if s_ref0 is not None else st['s']), u[0]))
        if abs(st['th_b'])>0.8 or st['lL']<0.120 or st['lL']>0.335 or st['lR']<0.120 or st['lR']>0.335:
            fail_reason=f'out_of_domain_at_t={t:.3f}s'
            log.append((t,phase,st['lL'],st['lR'],np.degrees(st['thL']),np.degrees(st['thR']),
                        np.degrees(st['th_b']),st['s_d'],int(base_bench),wheel_floor,
                        st['s']-(s_ref0 if s_ref0 is not None else st['s']), u[0]))
            break

    if viewer is not None:
        time.sleep(1.0); viewer.close()
    final_ok=(not fail_reason and grounded and not base_bench and wheel_floor>=2
              and abs(st['th_b'])<0.15 and leg_bench_hits==0 and leg_leg_hits==0
              and min_dist>-0.003 and center_160_ok)
    if verbose:
        print(f"\n=== 台架起身 LQR 平衡仿真 (H={bench_height*1000:.0f}mm, "
              f"init=({init_left[0]:.3f}/{np.degrees(init_left[1]):+.0f}°, "
              f"{init_right[0]:.3f}/{np.degrees(init_right[1]):+.0f}°)) ===  "
              f"{'PASS' if final_ok else 'FAIL'}")
        print("   t(s)   阶段         lL/lR(m)       θL/θR(°)       θb(°)   v(m/s) bench wf")
        for r in log:
            se=r[10] if len(r)>10 else 0.0
            uw=r[11] if len(r)>11 else 0.0
            print(f"  {r[0]:5.2f}  {r[1]:10s}  {r[2]:.3f}/{r[3]:.3f}  {r[4]:+6.2f}/{r[5]:+6.2f}  {r[6]:+6.2f}  {r[7]:+6.3f}   {r[8]}    {r[9]}  s_err={se:+6.2f}  Twl={uw:+5.2f}")
        print(f"  检查: center_160_ok={center_160_ok}, leg_bench_hits={leg_bench_hits}, "
              f"leg_leg_hits={leg_leg_hits}, min_dist={min_dist:.5f} m, "
              f"final_bench={int(base_bench)}, final_wf={wheel_floor}")
    return final_ok


import os
INT_ENABLE=os.environ.get('INT_ENABLE','1')=='1'
INT_ENG_THBD=float(os.environ.get('INT_ENG_THBD','0.30'))
INT_ENG_SWD=float(os.environ.get('INT_ENG_SWD','0.50'))
INT_ENG_SW=float(os.environ.get('INT_ENG_SW','0.40'))
INT_LIMIT=float(os.environ.get('INT_LIMIT','2.0'))
INT_GAIN_SD=float(os.environ.get('INT_GAIN_SD','2.0'))
INT_GAIN_THB=float(os.environ.get('INT_GAIN_THB','20.0'))
INT_HOLD=int(os.environ.get('INT_HOLD','100'))
POS_LATCH=os.environ.get('POS_LATCH','1')=='1'
SWING_REF_ZERO=os.environ.get('SWING_REF_ZERO','0')=='1'
SWING_REF_LATCH=os.environ.get('SWING_REF_LATCH','0')=='1'
sw_ref_latch=None
BAKED=os.environ.get('BAKED','1')=='1'
EXPLICIT_SWING=os.environ.get('EXPLICIT_SWING','0')=='1'
UD_ON=os.environ.get('UD_ON','0')=='1'
TRIM_ON=os.environ.get('TRIM_ON','0')=='1'
import json
_jp=os.environ.get('SIM_JSON','tools/chassis_model/lqr_gain_diagnostic.json')
print('SIM_JSON',_jp)
d=json.loads(open(_jp,encoding='utf-8').read())
grid=np.asarray(d['leg_length_grid_m'],float); K_tab=np.asarray(d['K'],float); ud_tab=np.asarray(d['ud_wheel_then_hip'],float)
K_tab=K_tab.copy()
if BAKED:
    K_tab[:,0:2,0]*=0.5; K_tab[:,0:2,1]*=0.3; K_tab[:,0:2,4:8]*=0.55
print('POS_LATCH',POS_LATCH,'BAKED',BAKED,'SWING_REF_ZERO',SWING_REF_ZERO,'EXPLICIT_SWING',EXPLICIT_SWING,'UD_ON',UD_ON,'TRIM_ON',TRIM_ON)
print("INT_ENABLE",INT_ENABLE,"eng",INT_ENG_THBD,INT_ENG_SWD,INT_ENG_SW,"limit",INT_LIMIT,"gain",INT_GAIN_SD,"hold",INT_HOLD)
run_bench_standup(K_tab,ud_tab,grid,bench_height=0.100,init_left=(0.147,np.radians(3.0)),init_right=(0.148,np.radians(-3.0)),dur=float(os.environ.get('DUR','12')))
