"""平衡仿真场景 (从 CAD MJCF 构建, 与实物/PDF 方向约定对齐).

控制周期保持 1 ms；MuJoCo 每个控制周期积分十个 0.1 ms 物理步，期间控制输入保持不变。

用法: python3 tools/chassis_model/sim_balance.py

构建过程:
  1. 在 model/mjcf/urdf总装_mujoco.xml 上添加平面基座关节 (Y/Z平移+俯仰+偏航, 不含roll/横向) + 重力 + 地面 + 轮子碰撞球
  2. 用 poly2d 逆解出站立姿态 (l=0.20m, θ=0)
  3. 按地面高度重新构建, 运行 腿长PID + 10态LQR

坐标接口约定（几何/虚功测试见 test_physics_alignment.py，不能代替实车动态验证）:
  θ_b > 0  : 后仰/抬头    (mujoco: 绕世界X轴正向; 实物: theta_b = -INS.Pitch)
  θ_l > 0  : 腿后摆       (车体系 atan2(-ΔY,-ΔZ), 与编码器+poly2d 一致)
  u[0,1]>0 : 轮子向前     (wheel_R/wheel_L 正力矩 → v_y>0)
  u[2,3]>0 : 腿后摆方向   (虚拟力矩 M>0 → θ 增大)

运动学雅可比已与 CAD 几何核对 (l=0.20 站立姿态):
  ∂l/∂thigh=0.000  ∂l/∂rocker=0.217   ∂θ/∂thigh=1.000  ∂θ/∂rocker=0.780
"""
import os
from functools import lru_cache
from pathlib import Path
import ctypes as ct
import numpy as np, mujoco, re, time
from scipy.optimize import least_squares
from scipy.linalg import expm, solve_discrete_are
from output_host import FirmwareOutput, STATE_SIGNS

CONTROL_DT=0.001
PHYSICS_DT=0.0001
PHYSICS_SUBSTEPS=10


def step_control_period(model,data):
    """Advance 1 ms of physics while holding the current control for 10 substeps."""
    apply_gas_spring(model,data)
    for _ in range(PHYSICS_SUBSTEPS):
        mujoco.mj_step(model,data)

REPO_ROOT=Path(__file__).resolve().parents[2]
PACKAGED_MODEL_ROOT=Path(__file__).resolve().parent/'assets'/'model'
MODEL_ROOT=Path(os.environ.get('ZZU_MODEL_ROOT',
    str(PACKAGED_MODEL_ROOT if PACKAGED_MODEL_ROOT.is_dir() else
        Path('/home/yeht/ZZU_LEG_CODE/model')))).expanduser().resolve()
SRC=str(MODEL_ROOT/'mjcf'/'urdf总装_mujoco.xml')
MESH_DIR=(MODEL_ROOT/'meshes').as_posix()


def _repo_file(*parts):
    return REPO_ROOT.joinpath(*parts)


def model_macro(name):
    header=_repo_file('application','chassis','model','model_generated','model_generated.h').read_text(encoding='utf-8')
    match=re.search(rf'#define {name} ([0-9.eE+-]+)f',header)
    if not match: raise RuntimeError(f'cannot find generated model parameter: {name}')
    return float(match.group(1))

MASS_SCALE=model_macro('MODEL_MASS_SCALE')
# 腿长环重力前馈缩放: 与 leg_length_ctrl.c 的 LEG_GRAVITY_FF_SCALE 一致
GFF_SCALE=0.9
ES_K=6.0    # 能量整形增益
ES_D=0.30   # 能量整形阻尼
WHEEL_CLIP=3.0
INT_GAIN_SD=2.0   # legacy run() 简化控制器的积分增益
INT_GAIN_THB=20.0
INT_LIMIT=2.0     # legacy run() 简化控制器的积分限幅
INT_LIMIT_SD=0.80
INT_LIMIT_THB=0.30
FIRMWARE_INT_GAIN_SD=3.0
INT_HOLD=100   # 接入前需保持稳定的拍数 (1kHz)

# 关节摩擦 (2026-11-30 辨识): (库仑 N·m, 粘性 N·m·s/rad)
# 当前生成器约定把 MJCF *_L/*_R 标作左/右侧组; STL 文件后缀相反。
# 这只是模型分组约定, 实体物理左右对应尚未独立验证。
# 以下为沿用的关节摩擦参数, 不是各 DM 电机摩擦经标定矩阵变换后的辨识结果。
JOINT_FRICTION={
    'thigh_L':         (1.454, 0.000),   # 左侧大腿主动坐标
    'rocker_L1_joint ': (1.623, 0.848),  # 左侧摇臂主动坐标 (名字带尾空格)
    'thigh_R':         (0.677, 1.406),   # 右侧大腿主动坐标
    'rocker_R1_joint': (0.000, 2.431),   # 右侧摇臂主动坐标
}

JOINT_LIMITS={
    'thigh_R': (4.0, 7.6),
    'thigh_L': (-2.3, 1.3),
    # The 100 mm closed-linkage pose has rocker angles 1.126/1.066 rad
    # and passive angles about -0.025 rad in these CAD joint coordinates.
    # The previous positive passive lower bounds excluded that valid branch.
    # These are simulation envelopes, not measured physical joint stops.
    'rocker_R1_joint': (1.05, 2.55),
    'rocker_L1_joint ': (1.00, 2.50),
    'knee_R': (-0.08, 1.50),
    'knee_L': (-0.08, 1.50),
    'rocker_R2_joint': (-0.08, 1.50),
    'rocker_L2_joint': (-0.08, 1.50),
}

def build_xml(floor_z, bench_height=None, xml_path='/tmp/bal_scene.xml',
              with_joint_limits=True, free_base=False, rotary_front=False):
    t=open(SRC).read()
    def scale_inertial(match):
        mass=float(match.group(1))*MASS_SCALE
        inertia=[float(v)*MASS_SCALE for v in match.group(2).split()]
        return '<inertial mass="%.12g" fullinertia="%s"' % (
            mass, ' '.join('%.12g' % v for v in inertia))
    t=re.sub(r'<inertial mass="([^"]+)" fullinertia="([^"]+)"',
             scale_inertial,t)
    t=t.replace('<option timestep="0.002" gravity="0 0 0" integrator="implicitfast" />',
                f'<option timestep="{PHYSICS_DT:.4f}" gravity="0 0 -9.81" integrator="implicitfast" />')
    t=t.replace('meshdir="../meshes"',f'meshdir="{MESH_DIR}"')
    # 基座式平面模型 (与实车 10 状态模型一致): 只保留 Y 平移、Z 平移、俯仰、偏航,
    # 显式去掉 roll 和横向平移 (不在建模范围内)。
    base_joints=('\n      <joint name="base_y" type="slide" axis="0 1 0" limited="false" />'
                 '\n      <joint name="base_z" type="slide" axis="0 0 1" limited="false" />'
                 '\n      <joint name="base_pitch" type="hinge" axis="1 0 0" limited="false" />'
                 '\n      <joint name="base_yaw" type="hinge" axis="0 0 1" limited="false" />')
    if free_base:
        base_joints='\n      <freejoint name="base_free" />'
    t=t.replace('<body name="base_link">','<body name="base_link">'+base_joints,1)
    for jn,(cf,bf) in JOINT_FRICTION.items():
        pat=rf'(<joint name="{re.escape(jn)}"[^>]*?)(\s*/>)'
        rep=rf'\1 frictionloss="{cf:.6f}" damping="{bf:.6f}"\2'
        t,nmatch=re.subn(pat,rep,t,count=1)
        if nmatch != 1:
            raise RuntimeError(f'failed to set joint friction: {jn}')
    if with_joint_limits:
        for jn,(lo,hi) in JOINT_LIMITS.items():
            if rotary_front and jn in ('thigh_R', 'thigh_L'):
                continue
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
    # (R center +5.45 mm along wheel local +z, L center -10.45 mm). Center the
    # collision cylinder on the actual tire envelope; otherwise it extends
    # 5-10 mm too far inward toward the chassis.
    wheel_colliders=(('wheel_R','mesh_3',0.00545),('wheel_L','mesh_10',-0.01045))
    for body_name,mesh_name,zoffset in wheel_colliders:
        pattern=rf'(<body name="{re.escape(body_name)}"[^>]*>)(.*?)(<geom type="mesh" mesh="{mesh_name}"[^>]*?)(\s*/>)'
        replacement=(rf'\1\n            <geom type="cylinder" size="0.0735 0.01425" '
                     rf'contype="1" conaffinity="1" friction="0.7 0.01 0.001" priority="1" '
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
                   f'pos="0 0 {bench_z:.6f}" friction="1 0.01 0.001" contype="1" conaffinity="1" '
                   f'solref="0.003 1" solimp="0.95 0.99 0.001" rgba="0.4 0.5 0.6 0.6" />')
    t=t.replace('<worldbody>',f'<worldbody>{bench_xml}\n    <geom name="floor" type="plane" size="10 10 0.1" pos="0 0 {floor_z:.6f}" friction="1 0.01 0.001" contype="1" conaffinity="1" solref="0.003 1" solimp="0.95 0.99 0.001" />',1)
    if free_base:
        from collision_geometry import refine_base_wheel_collision
        t = refine_base_wheel_collision(t)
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
    if free_base:
        # The source CAD file already excludes these pairs; removing only our
        # added excludes would leave wheel/chassis collision disabled.
        t = re.sub(r'<exclude\s+body1="base_link"\s+body2="wheel_[LR]"\s*/>', '', t)
    all_bodies=side_bodies['L']+side_bodies['R']
    excludes.extend(f'<exclude body1="base_link" body2="{body}" />' for body in all_bodies
                    if not (free_base and body in ('wheel_L', 'wheel_R')))
    for bodies in side_bodies.values():
        for i,body1 in enumerate(bodies):
            for body2 in bodies[i+1:]:
                excludes.append(f'<exclude body1="{body1}" body2="{body2}" />')
    t=t.replace('</contact>','\n    '+'\n    '.join(excludes)+'\n  </contact>',1)
    Path(xml_path).write_text(t,encoding='utf-8')

def load_poly(name):
    source = _repo_file('application','chassis','model','model_generated','model_generated.c').read_text(encoding='utf-8')
    match = re.search(rf'const float {name}\[21\] = \{{([^}}]+)\}};', source)
    if not match:
        raise RuntimeError(f'cannot find generated coefficients: {name}')
    return np.fromstring(match.group(1), sep=',')


def load_firmware_lqr_table():
    """Load the exact gain/trim tables compiled by lqr_gain.c."""
    header=_repo_file('application','chassis','model','lqr_ident_table','lqr_ident_table.h').read_text(encoding='utf-8')
    source=_repo_file('application','chassis','model','lqr_ident_table','lqr_ident_table.c').read_text(encoding='utf-8')
    n=int(re.search(r'#define LQR_IDENT_GRID_N\s+(\d+)',header).group(1))
    def array(name):
        match=re.search(rf'const float {name}\[.*?=\s*(.*?);',source,re.S)
        if not match:
            raise RuntimeError(f'missing firmware LQR table: {name}')
        body=re.sub(r'[{{}}f]','',match.group(1))
        return np.fromstring(body,sep=',')
    grid=array('lqr_ident_grid').reshape(n)
    K=array('lqr_ident_K').reshape(n,4,10)
    ud=array('lqr_ident_ud').reshape(n,4)
    trim_pitch=array('lqr_ident_trim_pitch').reshape(n)
    trim_swing=array('lqr_ident_trim_swing').reshape(n)
    return grid,K,ud,trim_pitch,trim_swing


@lru_cache(maxsize=1)
def firmware_lqr_integral_enabled():
    """Read the compile-time integral switch from the active firmware table."""
    header=_repo_file('application','chassis','model','lqr_ident_table','lqr_ident_table.h').read_text(encoding='utf-8')
    match=re.search(r'^#define LQR_IDENT_USE_AUX_INTEGRAL\s+(\d+)',header,re.M)
    if not match:
        raise RuntimeError('missing LQR_IDENT_USE_AUX_INTEGRAL in firmware table header')
    return bool(int(match.group(1)))


@lru_cache(maxsize=1)
def firmware_position_error_limit():
    """Keep the Python comparison path aligned with the firmware envelope."""
    source=_repo_file('application','chassis','common','chassis_def.h').read_text(encoding='utf-8')
    match=re.search(r'^#define LQR_POSITION_ERROR_LIMIT\s+([0-9.eE+-]+)f',source,re.M)
    if not match:
        raise RuntimeError('missing numeric LQR_POSITION_ERROR_LIMIT in common/chassis_def.h')
    return float(match.group(1))


class FirmwareLegPID:
    """Leg-length PID matching LegLengthCtrl_Init and PIDCalculateWithDt."""
    def __init__(self):
        self.iout=0.0
        self.last_err=0.0

    def reset(self):
        self.iout=0.0
        self.last_err=0.0

    def step(self,measure,ref,dt):
        err=ref-measure
        if abs(err)>0.0005:
            pout=400.0*err
            iterm=20.0*(err+self.last_err)*0.5*dt
            if abs(pout+self.iout)>400.0 and err*self.iout>0.0:
                iterm=0.0
            if self.iout+iterm>50.0:
                self.iout=50.0
                iterm=0.0
            elif self.iout+iterm< -50.0:
                self.iout=-50.0
                iterm=0.0
            self.iout+=iterm
            out=float(np.clip(pout+self.iout,-100.0,400.0))
        else:
            iterm=0.0
            out=0.0
        self.last_err=err
        return out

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

# All simulation paths use the actual output_map.c, including compensation,
# calibration, joint protection, active AND motor torque saturation.
firmware_output = FirmwareOutput()


def apply_firmware_output(model, data, force, u):
    return firmware_output.apply(model, data, force, u,
                                 gas_force=gas_spring_forces(model, data))


# ---- 气弹簧物理模型 (与 gas_spring.c 静态表同步) --------------------------
# MJCF XML 无法直接表达按虚拟腿长查表的非线性被动弹簧，所以在每个控制周期
# 用固件同一张表 (解析自 gas_spring.c) 计算 F_l(L) 并作为主动关节广义力施加。
# 控制器侧补偿仍由 GAS_SPRING_ENABLE 决定 (本机默认 0)；若启用, 两边自动同步。
GAS_SPRING_SIM_ENABLE = os.environ.get('CHASSIS_GAS_SPRING_SIM', '1') != '0'
class _GasLegVirtual(ct.Structure):
    _fields_=[('length',ct.c_float),('swing',ct.c_float),
              ('jacobian',(ct.c_float*2)*2)]
_gas_lib_ready=False


@lru_cache(maxsize=1)
def gas_spring_table():
    source=_repo_file('application','chassis','balance_task','gas_spring','gas_spring.c').read_text(encoding='utf-8')
    def arr(name):
        match=re.search(rf'{name}\[\]\s*=\s*\{{([^}}]+)\}};', source, re.S)
        if not match:
            raise RuntimeError(f'missing gas spring table array: {name}')
        return np.array([float(t.strip().rstrip('f'))
                         for t in match.group(1).split(',') if t.strip()])
    lens=arr('gs_len_m')
    forces=arr('gs_force_l_n')
    if len(lens)!=len(forces) or len(lens)<2:
        raise RuntimeError('invalid gas spring table')
    order=np.argsort(lens)
    return lens[order], forces[order]


def gas_spring_force_l(length):
    lens,forces=gas_spring_table()
    return float(np.interp(length,lens,forces))


def gas_spring_forces(model, data):
    """Controller-equivalent gas spring force pair [left, right] for this state.

    The firmware leg controller subtracts these forces from its leg-length
    command; OutputMap needs them too so its couple_k decoupling moment uses
    the net (actuator + spring) leg force. Must match GasSpring_Eval.
    """
    if not GAS_SPRING_SIM_ENABLE:
        return None
    global _gas_lib_ready
    names=('thigh_R','rocker_R1_joint','thigh_L','rocker_L1_joint ')
    jids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n) for n in names]
    if any(j<0 for j in jids):
        return None
    lib=firmware_output.lib
    # 其他测试模块可能改写同一个 CDLL 的 argtypes, 每次调用都重新声明.
    lib.LegKinematics_ForwardRotary.argtypes=[
        ct.c_int,ct.c_float,ct.c_float,ct.POINTER(_GasLegVirtual)]
    _gas_lib_ready=True
    forces=[0.0,0.0]
    for side,f,r in ((1,0,1),(0,2,3)):
        qf=float(data.qpos[model.jnt_qposadr[jids[f]]])
        qr=float(data.qpos[model.jnt_qposadr[jids[r]]])
        leg=_GasLegVirtual()
        lib.LegKinematics_ForwardRotary(side,qf,qr,ct.byref(leg))
        if np.isfinite(leg.length):
            forces[side]=gas_spring_force_l(float(leg.length))
    return (float(forces[0]),float(forces[1]))


def apply_gas_spring(model, data):
    """Apply physical gas spring force F_l(L) on both legs as joint torques."""
    if not GAS_SPRING_SIM_ENABLE:
        return
    global _gas_lib_ready
    names=('thigh_R','rocker_R1_joint','thigh_L','rocker_L1_joint ')
    jids=[mujoco.mj_name2id(model,mujoco.mjtObj.mjOBJ_JOINT,n) for n in names]
    if any(j<0 for j in jids):
        return
    lib=firmware_output.lib
    # 其他测试模块可能改写同一个 CDLL 的 argtypes, 每次调用都重新声明.
    lib.LegKinematics_ForwardRotary.argtypes=[
        ct.c_int,ct.c_float,ct.c_float,ct.POINTER(_GasLegVirtual)]
    _gas_lib_ready=True
    for side,f,r in ((1,0,1),(0,2,3)):
        qf=float(data.qpos[model.jnt_qposadr[jids[f]]])
        qr=float(data.qpos[model.jnt_qposadr[jids[r]]])
        leg=_GasLegVirtual()
        lib.LegKinematics_ForwardRotary(side,qf,qr,ct.byref(leg))
        if not np.isfinite(leg.length):
            continue
        F=gas_spring_force_l(float(leg.length))
        data.qfrc_applied[model.jnt_dofadr[jids[f]]]=leg.jacobian[0][0]*F
        data.qfrc_applied[model.jnt_dofadr[jids[r]]]=leg.jacobian[0][1]*F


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
    q[pasq]=least_squares(res,q[pasq],xtol=1e-13,ftol=1e-13,gtol=1e-13,max_nfev=150).x
    if np.max(np.abs(res(q[pasq]))) >= 1e-7:
        raise RuntimeError('five-bar closure did not converge')
    return q
q=np.zeros(m.nq)   # 基座关节 (base_y/z/pitch/yaw) 初始为 0
def ik(side,l_t,th_t,seed):
    # side is physical and matches the current MJCF body/joint suffix.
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
print(f"站立 lL/lR={p2(KLL,q[jq('thigh_L')],q[jq('rocker_L1_joint ')])[0]:.4f}/{p2(KLR,q[jq('thigh_R')],q[jq('rocker_R1_joint')])[0]:.4f}"
      f" θL/θR={np.degrees(p2(KTL,q[jq('thigh_L')],q[jq('rocker_L1_joint ')])[0]):+.2f}/{np.degrees(p2(KTR,q[jq('thigh_R')],q[jq('rocker_R1_joint')])[0]):+.2f}°  地面z={FLOOR:.4f}")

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
if not np.isclose(m.opt.timestep,PHYSICS_DT,rtol=0.0,atol=1e-12):
    raise RuntimeError(f'MuJoCo physics timestep {m.opt.timestep} != {PHYSICS_DT}')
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
    lRd=dlR*dd.qvel[vR]+dtR*dd.qvel[vR2]
    lLd=dlL*dd.qvel[vL]+dtL*dd.qvel[vL2]
    return dict(lL=lL,lR=lR,lLd=lLd,lRd=lRd,thL=tL,thR=tR,thLd=tLd,thRd=tRd,th_b=th_b,w=w,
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
    source=_repo_file('application','chassis','model','model_generated','model_generated.c').read_text(encoding='utf-8')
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
        leg_force_bias=None,pitch_ref=0.0,leg_swing_ref=None,leg_force_hold=None,
        speed_err_limit=1.0):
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
        sl=1.0
        if speed_err_limit>0.0 and speed_err_limit<sl: sl=speed_err_limit
        err=np.clip(err,[-.5,-sl,-.5,-1,-.5,-2,-.5,-2,-.5,-2],[.5,sl,.5,1,.5,2,.5,2,.5,2])
        # 积分用未钳位的速度误差 (与固件 state->s_dot-speed_ref, 限 ±0.6 一致)
        esd_i=float(np.clip(x[1]-ref[1],-0.6,0.6))
        # 稳态积分: 迟滞 + 0.3 s 保持
        esd=esd_i; eth=float(err[8])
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
        apply_firmware_output(m,dd,[FL+gff_l,FR+gff_r],u)
        step_control_period(m,dd)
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


def bench_lqr_command(K_tab, ud_tab, grid, st, s_ref0,
                      pitch_ref, swing_ref, int_state, apply_soft_limit=True,
                      integral_enabled=False, speed_err_limit=1.0,
                      speed_ref=0.0, return_prelimit=False):
    """Current firmware LQR output, including its delayed integral and limits."""
    l0=float(np.clip(st['lL'],grid[0],grid[-1]))
    l1=float(np.clip(st['lR'],grid[0],grid[-1]))
    K_now,ud_now=interp_lqr(grid,K_tab,ud_tab,0.5*(l0+l1))
    if s_ref0 is None:
        s_ref0 = st['s']
    # The table was identified in the firmware internal basis.  Construct
    # physical state/reference first, then apply the same diagonal basis
    # transform used by BalanceControl_Update.  Keeping this transform in the
    # Python path prevents the legacy host controller from silently using the
    # opposite wheel-position and speed signs.
    x_phys = np.array([st['s'],st['s_d'],st['phi'],st['phi_d'],st['thL'],
                       st['thLd'],st['thR'],st['thRd'],st['th_b'],st['pr']])
    ref_phys = np.zeros(10)
    ref_phys[0] = s_ref0
    ref_phys[1] = speed_ref
    ref_phys[4] = swing_ref[0]
    ref_phys[6] = swing_ref[1]
    ref_phys[8] = pitch_ref
    x = STATE_SIGNS * x_phys
    ref = STATE_SIGNS * ref_phys
    err = x-ref
    err[2] = (err[2]+np.pi)%(2*np.pi)-np.pi
    error_limit=np.array([firmware_position_error_limit(),1.0,.50,1.0,.50,2.0,.50,2.0,.50,2.0])
    if 0.0<speed_err_limit<error_limit[1]:
        error_limit[1]=speed_err_limit
    err=np.clip(err,-error_limit,error_limit)
    thbd=abs(float(err[9]))
    swd=max(abs(float(err[5])),abs(float(err[7])))
    sw=max(abs(float(err[4])),abs(float(err[6])))
    if not integral_enabled:
        int_state.update(on=False,hold=0,isd=0.0,ithb=0.0)
    elif int_state['on']:
        if (abs(float(err[8]))>0.45 or thbd>0.60 or
                swd>1.00 or sw>0.40):
            int_state.update(on=False,hold=0,isd=0.0,ithb=0.0)
    else:
        if abs(float(err[8]))<0.262 and thbd<0.50 and swd<0.80 and sw<0.262:
            int_state['hold']=min(INT_HOLD,int_state['hold']+1)
            if int_state['hold']>=INT_HOLD:
                int_state['on']=True
        else:
            int_state['hold']=0
    feedback=ud_now-K_now@err
    if int_state['on']:
        # Firmware integrates the physical velocity error before the state
        # basis sign change.  This makes a forward speed excess accumulate a
        # positive brake integral and keeps the sign independent of K's basis.
        speed_error=float(np.clip(st['s_d']-speed_ref,-0.6,0.6))
        next_isd=float(np.clip(int_state['isd']+speed_error*0.001,
                               -INT_LIMIT_SD,INT_LIMIT_SD))
        next_ithb=float(np.clip(int_state['ithb']+float(err[8])*0.001,
                                -INT_LIMIT_THB,INT_LIMIT_THB))
        for index in range(2):
            delta=-FIRMWARE_INT_GAIN_SD*(next_isd-int_state['isd'])
            candidate=feedback[index]-FIRMWARE_INT_GAIN_SD*next_isd
            if ((delta>0.0 and candidate>3.0) or
                    (delta<0.0 and candidate< -3.0)):
                next_isd=int_state['isd']
        for index in range(2,4):
            delta=-INT_GAIN_THB*(next_ithb-int_state['ithb'])
            candidate=feedback[index]-INT_GAIN_THB*next_ithb
            if ((delta>0.0 and candidate>20.0) or
                    (delta<0.0 and candidate< -20.0)):
                next_ithb=int_state['ithb']
        int_state['isd']=next_isd
        int_state['ithb']=next_ithb
    u=feedback.copy()
    u[0:2] -= FIRMWARE_INT_GAIN_SD*int_state['isd']
    u[2:4] -= 20.0*int_state['ithb']
    if not return_prelimit:
        u[0:2]=np.clip(u[0:2],-3.0,3.0)
        # 与固件 LQR_LEG_TORQUE_MAX=12 一致 (关节 30 N·m 并为腿长环留余量).
        u[2:4]=np.clip(u[2:4],-12.0,12.0)
    soft_limited_sides=((st['thL'],st['thR'])
                        if apply_soft_limit and not return_prelimit else ())
    for i,th in enumerate(soft_limited_sides):
        a=abs(th)
        scale=1.0 if a<=0.436332 else max(0.0,(0.523599-a)/(0.523599-0.436332))
        if ((th>0 and u[i+2]>0) or (th<0 and u[i+2]<0)):
            u[i+2]*=scale
    return u


def _firmware_scalar_interp(grid, values, length):
    i=int(np.clip(np.searchsorted(grid,length)-1,0,len(grid)-2))
    f=float(np.clip((length-grid[i])/(grid[i+1]-grid[i]),0,1))
    return float(values[i]+f*(values[i+1]-values[i]))


def run_bench_standup(K_tab, ud_tab, grid, bench_height=0.160,
                      init_left=(0.140, np.radians(35.0)),
                      init_right=(0.150, np.radians(-25.0)),
                      swing_demo_targets=(np.radians(-20.0), np.radians(25.0), 0.135),
                      stand_leg_len=0.185, dur=10.0, verbose=True, gui=False,
                      handover_blend_s=0.0, trim_pitch_tab=None,
                      trajectory_out=None, handover_mode='firmware', snapshot_callback=None,
                      remove_bench_on_phase2=False, handover_pushes=(),
                      balance_backend='python', lqr_actuator_bias=(0.,0.,0.,0.),
                      balance_integral_enabled=True, handover_duration_override=None,
                      handover_rise_override=None,candidate_gain_table=None,
                      task_logic=None):
    """Firmware handover, or explicit legacy mode for before/after comparisons.

    The handover itself executes the C implementation. Other controllers remain a
    Python port; base state is ideal and the model omits roll and motor delays.
    Optional bench withdrawal occurs at phase2 entry (the first C handover tick),
    without resetting robot position, velocity, references, or controller state.
    handover_pushes contains (delay_s, duration_s, force_y_N) pulses relative to
    phase2 entry, applied at the base COM along world Y (positive is forward).
    C balance + C handover defaults to executing chassis/chassis.c reference and output
    restriction blocks on host. task_logic='latch_once' changes only position
    reference release; 'legacy_host' preserves the old simplified task port.
    The host stops at the firmware swing-recovery boundary because its recovery
    output path and remaining scheduler/estimator are not reproduced here.
    """
    if handover_mode not in ('firmware', 'legacy'):
        raise ValueError(handover_mode)
    if balance_backend not in ('python','firmware_c','candidate_c'):
        raise ValueError(balance_backend)
    if task_logic is None:
        task_logic=('firmware' if handover_mode=='firmware' and
                    balance_backend in ('firmware_c','candidate_c') else 'legacy_host')
    if task_logic not in ('firmware','latch_once','legacy_host'):
        raise ValueError(task_logic)
    if task_logic!='legacy_host' and (handover_mode!='firmware' or balance_backend=='python'):
        raise ValueError('task blocks require both C balance and C handover')
    native_task=None
    if balance_backend in ('firmware_c','candidate_c'):
        from balance_host import FirmwareBalance
        if balance_backend=='candidate_c':
            if not candidate_gain_table:
                raise ValueError('candidate_c backend needs (table_c, table_h)')
            native_balance=FirmwareBalance(*candidate_gain_table,include_task=task_logic!='legacy_host')
        else:
            native_balance=FirmwareBalance(include_task=task_logic!='legacy_host')
            actual_grid,actual_k,_,_,_=load_firmware_lqr_table()
            if not (np.array_equal(grid,actual_grid) and np.array_equal(K_tab,actual_k)):
                raise ValueError('firmware_c backend requires the exported firmware gain table')
        if task_logic!='legacy_host':
            from task_host import FirmwareTask
            native_task=FirmwareTask(native_balance,latch_once=task_logic=='latch_once')
    actuator_bias=np.asarray(lqr_actuator_bias,float)
    if actuator_bias.shape!=(4,) or not np.all(np.isfinite(actuator_bias)):
        raise ValueError('lqr_actuator_bias must be four finite torques')
    push_pulses=[]
    for delay,duration,force_y in handover_pushes:
        if not np.all(np.isfinite([delay,duration,force_y])) or delay<0 or duration<=0:
            raise ValueError('push delay/duration must be finite, delay >= 0, duration > 0')
        ticks=max(1,int(round(duration/.001)))
        push_pulses.append((int(round(delay/.001)),ticks,float(force_y)))
    firmware_handover = handover_mode == 'firmware'
    if firmware_handover:
        from handover_host import load_handover, Handover, Observation, Pair, Quad
        import ctypes as ct
        handover_lib = load_handover(handover_duration_override,handover_rise_override)
        handover = Handover()
        observation = Observation()
    bench_xml='/tmp/bench_scene.xml'
    build_xml(FLOOR, bench_height=bench_height, xml_path=bench_xml,
              with_joint_limits=True)
    bm=mujoco.MjModel.from_xml_path(bench_xml)
    bd=mujoco.MjData(bm)
    jid_b=lambda n: mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_JOINT,n)
    aid_b=lambda n: mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_ACTUATOR,n)
    jq_b=lambda n: bm.jnt_qposadr[jid_b(n)]
    gid_bench=mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_GEOM,'bench')
    gid_floor=mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_GEOM,'floor')
    base_body=mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_BODY,'base_link')
    wheel_bodies=[mujoco.mj_name2id(bm,mujoco.mjtObj.mjOBJ_BODY,n)
                  for n in ('wheel_R','wheel_L')]
    wheel_geoms={i for i in range(bm.ngeom)
                 if bm.geom_bodyid[i] in wheel_bodies and bm.geom_contype[i]}
    leg_geoms={i for i in range(bm.ngeom)
               if bm.geom_bodyid[i]>1 and bm.geom_contype[i]}

    q=Q_STAND.copy()
    qr=ik('R',init_right[0],init_right[1],
          (q[jq_b('thigh_R')],q[jq_b('rocker_R1_joint')]))
    ql=ik('L',init_left[0],init_left[1],
          (q[jq_b('thigh_L')],q[jq_b('rocker_L1_joint ')]))
    q[jq_b('thigh_R')],q[jq_b('rocker_R1_joint')]=qr
    q[jq_b('thigh_L')],q[jq_b('rocker_L1_joint ')]=ql
    pas_b=bm.jnt_qposadr[[jid_b(n) for n in PAS]]
    bds_b=np.stack([bm.eq_obj1id,bm.eq_obj2id],axis=1).ravel()
    anc_b=bm.eq_data[:,:6].reshape(8,3)
    def close_bench(v):
        q[pas_b]=v
        bd.qpos[:]=q
        mujoco.mj_kinematics(bm,bd)
        pts=bd.xpos[bds_b]+np.einsum(
            'nij,nj->ni',bd.xmat[bds_b].reshape(-1,3,3),anc_b)
        return (pts[::2]-pts[1::2]).ravel()
    q[pas_b]=least_squares(close_bench,q[pas_b],xtol=1e-13,ftol=1e-13).x
    q[jq_b('base_z')]=FLOOR+bench_height+0.1530-0.0002
    bd.qpos[:]=q
    bd.qvel[:]=0.0
    mujoco.mj_forward(bm,bd)
    viewer=None
    if gui:
        from mujoco import viewer as _mjv
        viewer=_mjv.launch_passive(bm,bd)

    st0=state(bd)
    dt=CONTROL_DT
    if not np.isclose(bm.opt.timestep,PHYSICS_DT,rtol=0.0,atol=1e-12):
        raise RuntimeError(f'MuJoCo physics timestep {bm.opt.timestep} != {PHYSICS_DT}')
    if int(round(dt/bm.opt.timestep)) != PHYSICS_SUBSTEPS:
        raise RuntimeError('Control/physics timestep ratio does not match configured substeps')
    slew=0.03*(dt if firmware_handover else 0.002)
    leg_pid=[FirmwareLegPID(),FirmwareLegPID()]
    leg_ref=[st0['lL'],st0['lR']]
    h0=[st0['lL']*np.cos(st0['thL']),st0['lR']*np.cos(st0['thR'])]
    h_ref=list(h0)
    phase=0
    standup_active=True
    stable_cnt=0
    swing_ok=True
    break_scale=0.0
    break_moving=False
    break_rate=[0.0,0.0]
    leg_rate_f=[0.0,0.0]
    len_prev=[st0['lL'],st0['lR']]
    force=[0.0,0.0]
    wheel_u=[0.0,0.0]
    hip_u=[0.0,0.0]
    center_160_ok=False
    grounded=False
    min_dist=1.0
    leg_bench_hits=0
    leg_leg_hits=0
    fail_reason=''
    logs=[]
    s_ref0=None
    lqr_leg_ref=None
    lqr_pitch_ref=0.0
    lqr_swing_ref=[0.0,0.0]
    lqr_pitch_init=False
    lqr_swing_init=False
    trim_pitch_tab=np.zeros(len(grid)) if trim_pitch_tab is None else trim_pitch_tab
    int_state={'on':False,'hold':0,'isd':0.0,'ithb':0.0}
    handover_start=None
    handover_h_ref=None
    transfer_after_tick=False
    contact_on=[True,True]
    contact_off_time=[0.0,0.0]
    contact_on_time=[0.0,0.0]
    contact_peak=[0.0,0.0]
    from collections import deque
    settling=deque(maxlen=2000)
    bench_clear_ticks=0
    bench_released=False
    bench_recontact_peak=0.0
    bench_present=True
    phase2_start_tick=None

    for k in range(int(dur*1000)):
        t=k*dt
        phase2_entered=(bool(handover.started) if firmware_handover
                        else phase>=2)
        if phase2_entered and phase2_start_tick is None:
            phase2_start_tick=k
        push_force_y=0.
        if phase2_start_tick is not None:
            since_entry=k-phase2_start_tick
            push_force_y=sum(f for start,ticks,f in push_pulses
                             if start<=since_entry<start+ticks)
        if remove_bench_on_phase2 and bench_present and phase2_entered:
            # Remove both physics and rendering. Moving the static geom below
            # the floor also handles any precomputed collision broad phase.
            bm.geom_contype[gid_bench]=0
            bm.geom_conaffinity[gid_bench]=0
            bm.geom_pos[gid_bench,2]=FLOOR-10.0
            bm.geom_rgba[gid_bench,3]=0.0
            qpos_before,qvel_before=bd.qpos.copy(),bd.qvel.copy()
            mujoco.mj_forward(bm,bd)  # Rebuild contacts, without integrating time.
            assert np.array_equal(bd.qpos,qpos_before)
            assert np.array_equal(bd.qvel,qvel_before)
            bench_present=False
            if verbose:
                print(f"  [t={t:.3f}s] phase2: 台子撤除 (机器人状态不重置)")
        transfer_after_tick=False
        st=state(bd)
        if native_task is not None:
            native_task.observe(st,[bd.qpos[jq_b(name)] for name in
                ('thigh_R','rocker_R1_joint','thigh_L','rocker_L1_joint ')],standup_active)
        if snapshot_callback is not None:
            # Read-only instrumentation; do not forward/step or mutate this live data.
            snapshot_callback(bm, bd, t)
        wheel_floor=sum(1 for i in range(bd.ncon)
                        if ({bd.contact[i].geom1,bd.contact[i].geom2}&wheel_geoms)
                        and gid_floor in (bd.contact[i].geom1,bd.contact[i].geom2))
        wheel_ground_bodies=set()
        normal_load=[0.0,0.0]  # Validation only; the controller uses torque-derived support below.
        bench_normal=0.0
        for ci in range(bd.ncon):
            c=bd.contact[ci]
            if gid_bench in (c.geom1,c.geom2):
                other=c.geom1 if c.geom2==gid_bench else c.geom2
                if bm.geom_bodyid[other]==1:
                    wrench=np.zeros(6)
                    mujoco.mj_contactForce(bm,bd,ci,wrench)
                    bench_normal+=max(0.,wrench[0])
            if gid_floor not in (c.geom1,c.geom2):
                continue
            wg=c.geom1 if c.geom2==gid_floor else c.geom2
            if wg in wheel_geoms:
                body=int(bm.geom_bodyid[wg])
                wheel_ground_bodies.add(body)
                wrench=np.zeros(6)
                mujoco.mj_contactForce(bm,bd,ci,wrench)
                normal_load[0 if body==wheel_bodies[1] else 1]+=wrench[0]
        wheel_ground_count=len(wheel_ground_bodies)
        if firmware_handover:
            support=[]
            for side,joints in enumerate((('thigh_L','rocker_L1_joint '),
                                         ('thigh_R','rocker_R1_joint'))):
                suffix='L' if side==0 else 'R'
                jac=np.array([[st['al'+suffix],st['at'+suffix]],
                              [st['bl'+suffix],st['bt'+suffix]]])
                torques=bd.qfrc_actuator[[bm.jnt_dofadr[jid_b(j)] for j in joints]]
                f,moment=np.linalg.solve(jac,torques)
                support.append(f*np.cos(st['th'+suffix])+
                               moment*np.sin(st['th'+suffix])/st['l'+suffix])
                # Same 200 Hz contact detector and load thresholds as contact_detect.c.
                if k%5==0:
                    load=(.5*mb+mll+mw)*9.81
                    ld=st['l'+suffix+'d']
                    if contact_on[side]:
                        contact_off_time[side]=(contact_off_time[side]+.005
                                                if support[-1]<.2*load else 0.)
                        if contact_off_time[side]>=.020:
                            contact_on[side]=False
                            contact_off_time[side]=contact_on_time[side]=0.
                            contact_peak[side]=max(0.,ld)
                    else:
                        judge=(ld<-.05 or (st['l'+suffix]<.300 and contact_peak[side]>.1
                                           and contact_peak[side]-ld>.15)
                               or support[-1]>.5*load)
                        contact_peak[side]=max(contact_peak[side],ld)
                        contact_on_time[side]=contact_on_time[side]+.005 if judge else 0.
                        if contact_on_time[side]>=.010:
                            contact_on[side]=True
                            contact_on_time[side]=0.
            observation.length=Pair(st['lL'],st['lR'])
            observation.swing=Pair(st['thL'],st['thR'])
            observation.swing_rate=Pair(st['thLd'],st['thRd'])
            observation.support=Pair(*support)
            observation.pitch,observation.pitch_rate=st['th_b'],st['pr']
            observation.roll,observation.speed=0.,st['s_d']
            observation.support_valid=all(np.isfinite(support))
            observation.on_ground[:]=contact_on
            handover_lib.StandupHandover_Observe(ct.byref(handover),ct.byref(observation),
                                                 (.5*mb+mll+mw)*9.81,dt)
        base_bench=any(gid_bench in (bd.contact[i].geom1,bd.contact[i].geom2)
                       and bm.geom_bodyid[bd.contact[i].geom1 if
                           bd.contact[i].geom2==gid_bench else bd.contact[i].geom2]==1
                       for i in range(bd.ncon))
        bench_clear_ticks=(bench_clear_ticks+1
                           if bench_normal<1. and wheel_ground_count==2 else 0)
        if bench_clear_ticks>=20:
            bench_released=True
        if bench_released:
            bench_recontact_peak=max(bench_recontact_peak,bench_normal)
        for ci in range(bd.ncon):
            c=bd.contact[ci]
            min_dist=min(min_dist,float(c.dist))
            pair={c.geom1,c.geom2}
            if gid_bench in pair and pair&leg_geoms:
                leg_bench_hits+=1
            if len(pair&leg_geoms)==2:
                leg_leg_hits+=1
        if not grounded and wheel_ground_count==2:
            grounded=True
            if verbose:
                print(f"  [t={t:.3f}s] 双轮触地: l={st['lL']:.4f}/{st['lR']:.4f}, "
                      f"base_bench={base_bench}")

        transition_gate=False
        handover_gate=False
        if standup_active:
            if phase==0:
                stbl=(abs(st['thL'])<0.10 and abs(st['thR'])<0.10
                      and abs(st['thLd'])<3.0 and abs(st['thRd'])<3.0
                      and abs(st['th_b'])<0.20 and abs(st['pr'])<1.0)
                stable_cnt=stable_cnt+1 if stbl else 0
                if stable_cnt>=200:
                    phase=1
                    center_160_ok=True
            swing_ok=(abs(st['thL'])<=np.radians(12.0)
                      and abs(st['thR'])<=np.radians(12.0))
            lavg=0.5*(st['lL']+st['lR'])
            transition_gate=(np.isfinite(lavg) and lavg>=0.178
                             and abs(st['lL']-st['lR'])<0.040
                             and abs(st['thL'])<0.262
                             and abs(st['thR'])<0.262
                             and abs(st['th_b'])<0.45)
            handover_gate=transition_gate
            if handover_blend_s>0.0:
                h_avg=0.5*(st['lL']*np.cos(st['thL'])+
                           st['lR']*np.cos(st['thR']))
                # Candidate: finish the requested vertical height and verify both
                # wheels carry contact with the bench released before starting blend.
                handover_gate=(transition_gate and h_avg>=0.190-0.005
                               and wheel_ground_count==2 and not base_bench)
            if firmware_handover:
                transition_gate=bool(handover_lib.StandupHandover_Ready(
                    ct.byref(handover),ct.byref(observation)))
                handover_gate=transition_gate
                transfer_after_tick=phase==1 and transition_gate
            if not firmware_handover and phase==1 and transition_gate:
                phase=2
                stable_cnt=0
                break_scale=0.0
                if verbose:
                    print(f"  [t={t:.3f}s] firmware phase1->2: "
                          f"l={st['lL']:.4f}/{st['lR']:.4f}, "
                          f"pitch={np.degrees(st['th_b']):+.2f}°")
            # Firmware evaluates the same gate again below in the same task tick.
            if not firmware_handover and phase==2 and handover_gate:
                if handover_blend_s<=0.0:
                    transfer_after_tick=True
                    if lqr_leg_ref is None:
                        lqr_leg_ref=0.5*(st['lL']+st['lR'])
                elif handover_start is None:
                    handover_start=t
                    s_ref0=st['s']
                    lqr_leg_ref=0.5*(st['lL']+st['lR'])
                    if verbose:
                        print(f"  [t={t:.3f}s] blend start: "
                              f"l={st['lL']:.4f}/{st['lR']:.4f}, "
                              f"pitch={np.degrees(st['th_b']):+.2f}°, "
                              f"v={st['s_d']:+.3f}m/s, "
                              f"duration={handover_blend_s:.3f}s")
            if not firmware_handover and phase==2 and handover_start is not None:
                transfer_after_tick=(t-handover_start)>=handover_blend_s

        if phase in (1,2) and standup_active:
            swing_ok=(abs(st['thL'])<=np.radians(12.0)
                      and abs(st['thR'])<=np.radians(12.0))
        phase_name=('PHASE0' if phase==0 else 'PHASE1' if phase==1 else
                    'PHASE2' if phase==2 else 'LQR_BAL')
        blend_alpha=0.0
        if handover_start is not None:
            blend_alpha=float(np.clip((t-handover_start)/handover_blend_s,0,1))
            phase_name='HANDOVER' if blend_alpha<1.0 else 'LQR_BAL'
        if firmware_handover and handover.started:
            if native_task is not None:
                # chassis/chassis.c computes references BEFORE advancing handover alpha.
                task_ref=native_task.references(handover,dt)
                s_ref0=float(task_ref.position_ref)
                lqr_pitch_ref=float(task_ref.pitch)
                lqr_swing_ref=list(task_ref.leg_swing)
            handover_lib.StandupHandover_Update(ct.byref(handover),ct.byref(observation),dt)
            blend_alpha=float(handover.alpha)
            phase_name='HANDOVER' if blend_alpha<1.0 else 'LQR_BAL'

        # Firmware's 1 kHz vertical-height reference and 0.06 m/s effective slew.
        if standup_active:
            for side,(length,swing,h_start) in enumerate(((st['lL'],st['thL'],h0[0]),
                                                          (st['lR'],st['thR'],h0[1]))):
                if phase==0:
                    h_target=h_start
                elif phase==2 and handover_start is not None and t>handover_start:
                    h_target=handover_h_ref[side]
                elif phase==1 and not swing_ok:
                    h_target=h_ref[side]
                else:
                    h_ref[side]=min(h_ref[side]+slew,0.190)
                    h_target=h_ref[side]
                desired=h_target/max(np.cos(swing),0.5)
                leg_ref[side]=float(np.clip(desired,leg_ref[side]-slew,
                                            leg_ref[side]+slew))
                leg_ref[side]=float(np.clip(leg_ref[side],0.125,0.330))
            if handover_start is not None and handover_h_ref is None:
                handover_h_ref=tuple(h_ref)
        else:
            if firmware_handover and handover.started:
                for side,swing in enumerate((st['thL'],st['thR'])):
                    target=handover.height_ref[side]/max(np.cos(swing),.5)
                    leg_ref[side]+=float(np.clip(target-leg_ref[side],-slew,slew))
            elif lqr_leg_ref is None:
                lqr_leg_ref=0.5*(st['lL']+st['lR'])
            if not firmware_handover:
                leg_ref=[lqr_leg_ref,lqr_leg_ref]

        # Breakaway/filter update uses the same 500 Hz block as the C task.
        if not firmware_handover or k%2==0:
            for side,ld in enumerate((st['lLd'],st['lRd'])):
                if np.isfinite(ld):
                    break_rate[side]+=(ld-break_rate[side])*(0.002/0.022)
            rate_max=max(abs(break_rate[0]),abs(break_rate[1]))
            if rate_max>0.030:
                break_moving=True
            elif rate_max<0.008:
                break_moving=False
            lavg=0.5*(st['lL']+st['lR'])
            err_avg=0.5*((leg_ref[0]-st['lL'])+(leg_ref[1]-st['lR']))
            need=(standup_active and phase==1 and np.isfinite(lavg)
                  and np.isfinite(err_avg) and lavg<0.165 and err_avg>0.005
                  and not break_moving)
            if need:
                break_scale+=0.003
            elif break_moving and standup_active:
                break_scale-=0.050
            elif standup_active:
                break_scale-=0.004
            else:
                break_scale-=0.010
            break_scale=float(np.clip(break_scale,0.0,1.0))
        breakaway=95.0*break_scale if standup_active else 0.0
        if not standup_active:
            lmin=min(st['lL'],st['lR'])
            if np.isfinite(lmin) and lmin<0.148:
                breakaway=float(np.clip(90.0*(0.148-lmin)/0.020,0,90))

        # LegLengthCtrl_Update: call at 500 Hz; full firmware position + gravity path.
        if (k%2)==0:
            phase_ff=0.0 if (standup_active and phase==0) else 1.0
            ff=phase_ff
            over_range=0.010 if standup_active and phase==1 else 0.030
            if ff>0.0:
                for length,ref in ((st['lL'],leg_ref[0]),(st['lR'],leg_ref[1])):
                    over=length-ref
                    if over>0:
                        ff=min(ff,max(0.0,1.0-over/over_range))
            damp=(40.0+80.0*blend_alpha if firmware_handover and handover.started
                  else 40.0 if standup_active else 120.0)
            assist_on=(not standup_active) or phase in (1,2)
            for side,(length,swing,ld,ref,m_leg) in enumerate((
                    (st['lL'],st['thL'],st['lLd'],leg_ref[0],mll),
                    (st['lR'],st['thR'],st['lRd'],leg_ref[1],mlr))):
                if np.isfinite(ld):
                    leg_rate_f[side]+=(ld-leg_rate_f[side])*(0.002/(0.040+0.002))
                pid_out=leg_pid[side].step(length,ref,0.002)
                gravity=(0.5*mb+m_leg+mw)*9.81/max(np.cos(swing-st['th_b']),0.5)
                e=ref-length
                assist=(22.0*np.clip((e-0.003)/0.007,0,1)
                        if assist_on and e>0.003 else 0.0)
                f=float(np.clip(pid_out+ff*gravity+breakaway+assist
                                -damp*leg_rate_f[side],-100,400))
                if length>0.320 and f>0:
                    f=0.0
                if f>0:
                    if ld>0.50:
                        f=0.0
                        if ld>0.60:
                            leg_pid[side].reset()
                    elif length-ref>(0.012 if assist_on else 0.020):
                        f=0.0
                        leg_pid[side].reset()
                force[side]=f

            # Firmware's extra standup interlocks after the leg-length controller.
            dl=st['lL']-st['lR']
            if (standup_active or not firmware_handover) and dl>0.025 and force[0]>0:
                force[0]=0.0; leg_pid[0].reset()
            if (standup_active or not firmware_handover) and dl< -0.025 and force[1]>0:
                force[1]=0.0; leg_pid[1].reset()
            if standup_active and phase==1 and not swing_ok:
                for side in range(2):
                    if force[side]>0:
                        force[side]=0.0
            if standup_active and (phase==0 or (phase==2 and not swing_ok)):
                limit=50.0 if phase==0 else 8.0
                force=[float(np.clip(f,-limit,limit)) for f in force]

        # Historical Python reference port, retained only for explicit comparison.
        if native_task is None and (not standup_active or handover_start is not None):
            if s_ref0 is None:
                s_ref0=st['s']
            if not lqr_pitch_init:
                lqr_pitch_ref=float(np.clip(st['th_b'],-0.5,0.5))
                lqr_pitch_init=True
            pitch_trim=_firmware_scalar_interp(grid,trim_pitch_tab,lavg)
            dp=pitch_trim-lqr_pitch_ref
            lqr_pitch_ref+=float(np.clip(dp,-3.0*dt,3.0*dt))
            if not lqr_swing_init:
                lqr_swing_ref=[float(np.clip(st['thL'],-0.5,0.5)),
                               float(np.clip(st['thR'],-0.5,0.5))]
                lqr_swing_init=True
            h_avg=0.5*(st['lL']*np.cos(st['thL'])+
                       st['lR']*np.cos(st['thR']))
            if not np.isfinite(h_avg) or h_avg<0.10 or h_avg>0.34:
                h_avg=0.19
            swing_target=-0.0085-0.0106*h_avg  # firmware theta_trim is currently disabled
            for side in range(2):
                lqr_swing_ref[side]+=float(np.clip(swing_target-lqr_swing_ref[side],
                                                    -0.15*dt,0.15*dt))

        # 500 Hz hip controller, with the firmware's world-frame energy shaping.
        if (k%2)==0 and standup_active:
            for side,(length,th,thd,m_leg) in enumerate((
                    (st['lL'],st['thL'],st['thLd'],mll),
                    (st['lR'],st['thR'],st['thRd'],mlr))):
                thw=th-st['th_b']
                thdw=thd-st['pr']
                iw=0.5*mw*0.0735**2
                jleg=(m_leg*0.6+mw)*length*length+iw
                mgl=(m_leg*0.5+mw)*9.81*length
                if phase==0:
                    m=120.0*(-thw)-6.0*thdw
                elif phase==2:
                    m=-(60.0*thw+2.0*thdw)
                else:
                    energy=0.5*jleg*thdw*thdw+mgl*np.cos(thw)
                    m=-60.0*(energy-mgl)*thdw-4.0*thdw
                    if abs(thw)<0.80:
                        m+=-400.0*thw-6.0*thdw
                if thw>0.01:
                    m-=2.5
                elif thw< -0.01:
                    m+=2.5
                hip_u[side]=float(np.clip(m,-6.0 if phase==0 else -20.0,
                                          6.0 if phase==0 else 20.0))

        # Wheel control follows the same phase-0 wheel kinematics and phase-1/2 pitch PD.
        if standup_active:
            if phase==0:
                for side,(length,th,thd,ld,jname,sign) in enumerate((
                        (st['lL'],st['thL'],st['thLd'],st['lLd'],'wheel_L',-1.0),
                        (st['lR'],st['thR'],st['thRd'],st['lRd'],'wheel_R',1.0))):
                    vtarget=-ld*np.sin(th)-length*thd*np.cos(th)
                    omega=bd.qvel[bm.jnt_dofadr[jid_b(jname)]]
                    vmeas=-omega*Rw
                    wheel_u[side]=float(np.clip(40.0*(vtarget-vmeas),-1.0,1.0))
            else:
                att=-(14.0*st['th_b']+1.5*st['pr'])
                for side,(length,th) in enumerate(((st['lL'],st['thL']),
                                                    (st['lR'],st['thR']))):
                    h=length*np.cos(th)
                    limit=3.0 if h>0.178 else 2.0
                    wheel_u[side]=float(np.clip(att-Rw*force[side]*np.sin(th),
                                                -limit,limit))
            yaw=float(np.clip(0.8*st['phi_d'],-0.5,0.5))
            wheel_u[0]=float(np.clip(wheel_u[0]+yaw,-3.0,3.0))
            wheel_u[1]=float(np.clip(wheel_u[1]-yaw,-3.0,3.0))
            u_stand=np.array([wheel_u[0],wheel_u[1],hip_u[0],hip_u[1]])
        else:
            u_stand=None

        use_lqr=(not standup_active) or handover_start is not None
        if use_lqr:
            if firmware_handover and blend_alpha<1.:
                int_state={'on':False,'hold':0,'isd':0.,'ithb':0.}
            if balance_backend in ('firmware_c','candidate_c'):
                speed_err_limit=(native_task.speed_err_limit(handover) if native_task is not None
                    else 0.12 if firmware_handover and handover.started and
                    (blend_alpha<1. or handover.still_time<1.000) else 1.0)
                u_lqr=np.array(native_balance.command(st,s_ref0,lqr_pitch_ref,lqr_swing_ref,
                    integral_enabled=balance_integral_enabled and blend_alpha>=1. and all(contact_on),
                    speed_err_limit=speed_err_limit))
                bc=native_balance.controller
                int_state=dict(on=bool(bc.int_on),hold=int(bc.int_hold),
                               isd=float(bc.i_sd),ithb=float(bc.i_thb))
            else:
                speed_err_limit=(0.12 if firmware_handover and handover.started and
                    (blend_alpha<1. or handover.still_time<1.000) else 1.0)
                u_lqr=bench_lqr_command(K_tab,ud_tab,grid,st,s_ref0,
                                        lqr_pitch_ref,lqr_swing_ref,int_state,
                                        apply_soft_limit=not firmware_handover,
                                        integral_enabled=(balance_integral_enabled and
                                            firmware_lqr_integral_enabled() and
                                            blend_alpha>=1. and all(contact_on)),
                                        speed_err_limit=speed_err_limit,
                                        return_prelimit=(
                                            (firmware_handover and handover.started) or
                                            (standup_active and handover_start is not None)))
            if standup_active and handover_start is not None:
                u=(1.0-blend_alpha)*u_stand+blend_alpha*u_lqr
            else:
                u=u_lqr
            if firmware_handover:
                # The production task blends unsaturated LQR feedback.
                blended=Quad(*(native_balance.controller.u if balance_backend in
                               ('firmware_c','candidate_c') else u))
                handover_lib.StandupHandover_Blend(ct.byref(handover),blended)
                u=np.array(blended)
                u[:2]=np.clip(u[:2],-3,3)
                u[2:]=np.clip(u[2:],-20,20)
                if native_task is not None:
                    u=np.asarray(native_task.limit(u,handover,dt))
                else:
                    for side,th in enumerate((st['thL'],st['thR'])):
                        scale=float(np.clip((.523599-abs(th))/(.523599-.436332),0,1))
                        if th*u[side+2]>0:
                            u[side+2]*=scale
        else:
            u=u_stand

        if trajectory_out is not None:
            task_debug=(native_task.debug() if native_task is not None else
                dict(position_ref_valid=s_ref0 is not None,attitude_stable_ticks=0,
                     soft_ticks=0,swing_recover_required=False))
            detail={}
            channels=('wl','wr','hl','hr')
            states=('position','speed','yaw','yaw_rate','swing_l','swing_rate_l',
                    'swing_r','swing_rate_r','pitch','pitch_rate')
            for channel in channels:
                for name in states:
                    detail[f'term_{channel}_{name}']=0.
                for name in ('prelimit','lqr_clipped','integral'):
                    detail[f'u_{channel}_{name}']=0.
            for name in states:
                detail[f'error_{name}']=0.
            if use_lqr and balance_backend in ('firmware_c','candidate_c'):
                errors=np.asarray(bc.x_err,dtype=float)
                contributions=-np.asarray(bc.K,dtype=float)*errors[np.newaxis,:]
                for column,name in enumerate(states):
                    detail[f'error_{name}']=float(errors[column])
                for index,channel in enumerate(channels):
                    for column,name in enumerate(states):
                        detail[f'term_{channel}_{name}']=float(contributions[index,column])
                    detail[f'u_{channel}_prelimit']=float(bc.u[index])
                    detail[f'u_{channel}_lqr_clipped']=float(u_lqr[index])
                    # Residual includes float summation rounding (<1e-6 Nm).
                    detail[f'u_{channel}_integral']=float(bc.u[index]-contributions[index].sum())
            trajectory_out.append({
                't':t, 'phase':phase_name,
                'task_logic':task_logic,
                'firmware_phase':(2 if blend_alpha<1. else 3)
                    if firmware_handover and handover.started else phase,
                'bench_present':bench_present,
                'external_force_y':push_force_y,
                'integral_on':bool(int_state['on']),
                'integral_speed':float(int_state['isd']),
                'integral_pitch':float(int_state['ithb']),
                'integral_hold_ticks':int(int_state['hold']),
                'position':st['s'], 'position_ref':float(s_ref0 if s_ref0 is not None else st['s']),
                'pitch_ref':lqr_pitch_ref,
                'swing_ref_l':lqr_swing_ref[0], 'swing_ref_r':lqr_swing_ref[1],
                'pitch_rate':st['pr'], 'swing_rate_l':st['thLd'], 'swing_rate_r':st['thRd'],
                'contact_detect_l':bool(contact_on[0]), 'contact_detect_r':bool(contact_on[1]),
                'handover_still_time':float(handover.still_time) if firmware_handover else 0.,
                **task_debug,
                'speed_err_limit':(float(native_balance.controller.speed_err_limit)
                    if balance_backend in ('firmware_c','candidate_c') else
                    .12 if firmware_handover and handover.started and
                        (blend_alpha<1. or handover.still_time<1.000) else 1.0),
                'leg_l':st['lL'], 'leg_r':st['lR'],
                'swing_l':st['thL'], 'swing_r':st['thR'],
                'pitch':st['th_b'], 'speed':st['s_d'],
                'height_l':st['lL']*np.cos(st['thL']),
                'height_r':st['lR']*np.cos(st['thR']),
                'leg_ref_l':leg_ref[0], 'leg_ref_r':leg_ref[1],
                'force_l':force[0], 'force_r':force[1],
                'wheel_l':float(u[0]), 'wheel_r':float(u[1]),
                'hip_l':float(u[2]), 'hip_r':float(u[3]),
                'wheel_floor_contacts':wheel_floor,
                'wheel_ground_count':wheel_ground_count,
                'normal_load_l':normal_load[0], 'normal_load_r':normal_load[1],
                'bench_normal':bench_normal,
                'estimated_support_l':support[0] if firmware_handover else float('nan'),
                'estimated_support_r':support[1] if firmware_handover else float('nan'),
                'base_on_bench':bool(base_bench),
                'blend':blend_alpha,
                'height_ref_l':float(handover.height_ref[0]) if firmware_handover and handover.started else h_ref[0],
                'height_ref_r':float(handover.height_ref[1]) if firmware_handover and handover.started else h_ref[1],
                **detail,
            })

        if native_task is not None and not standup_active and native_task.debug()['swing_recover_required']:
            fail_reason=f'firmware_swing_recovery_boundary_at_t={t:.3f}s'
            break

        settling.append(bool(use_lqr and wheel_ground_count==2 and bench_normal<1.
            and abs(st['th_b'])<.15 and abs(st['thL'])<.15 and abs(st['thR'])<.15
            and abs(st['s_d'])<.10
            and abs(st['lL']*np.cos(st['thL'])-.190)<.005
            and abs(st['lR']*np.cos(st['thR'])-.190)<.005))

        # Execute OutputMap_Apply itself; no simulation-specific compensation.
        actual_u=(u+actuator_bias if use_lqr else u).copy()
        actual_u[:2]=np.clip(actual_u[:2],-3.,3.)
        actual_u[2:]=np.clip(actual_u[2:],-20.,20.)
        apply_firmware_output(bm,bd,force,actual_u)
        bd.xfrc_applied[base_body,1]=push_force_y
        step_control_period(bm,bd)
        if viewer is not None:
            viewer.sync()
            time.sleep(0.0005)

        if transfer_after_tick:
            if firmware_handover:
                handover_lib.StandupHandover_Start(ct.byref(handover),ct.byref(observation),Quad(*u))
                leg_ref=[st['lL'],st['lR']]
            standup_active=False
            phase=3
            if verbose and handover_start is None:
                print(f"  [t={t:.3f}s] firmware LQR takeover: "
                      f"l={st['lL']:.4f}/{st['lR']:.4f}, "
                      f"pitch={np.degrees(st['th_b']):+.2f}°, "
                      f"v={st['s_d']:+.3f}m/s")
        if k in (0,199,399,599,799,999,1199,1499,1999,2499,3499,4999,5999,9999):
            logs.append((t,phase_name,st['lL'],st['lR'],np.degrees(st['thL']),
                         np.degrees(st['thR']),np.degrees(st['th_b']),st['s_d'],
                         int(base_bench),wheel_floor,u[0]))
        if abs(st['th_b'])>0.8 or not 0.120<=st['lL']<=0.335 or not 0.120<=st['lR']<=0.335:
            fail_reason=f'out_of_domain_at_t={t:.3f}s'
            logs.append((t,phase_name,st['lL'],st['lR'],np.degrees(st['thL']),
                         np.degrees(st['thR']),np.degrees(st['th_b']),st['s_d'],
                         int(base_bench),wheel_floor,u[0]))
            break

    if viewer is not None:
        viewer.close()
    settled_ok=len(settling)==2000 and all(settling)
    final_ok=(not fail_reason and grounded and bench_normal<1. and wheel_ground_count==2
              and abs(st['th_b'])<0.15 and leg_bench_hits==0 and leg_leg_hits==0
              and min_dist>-0.003 and center_160_ok and settled_ok
              and bench_recontact_peak<=5.0)
    if verbose:
        print(f"\n=== 起身仿真 ({handover_mode}, H={bench_height*1000:.0f}mm) "
              f"=== {'PASS' if final_ok else 'FAIL'}")
        print("   t(s)   阶段        lL/lR(m)       θL/θR(°)       θb(°)    v(m/s) bench wf TwL")
        for r in logs:
            print(f"  {r[0]:5.2f}  {r[1]:10s}  {r[2]:.3f}/{r[3]:.3f}  "
                  f"{r[4]:+6.2f}/{r[5]:+6.2f}  {r[6]:+6.2f}  {r[7]:+6.3f}  "
                  f"{r[8]}    {r[9]}  {r[10]:+5.2f}")
        print(f"  检查: final_bench={int(base_bench)}, final_wf={wheel_floor}, "
              f"min_dist={min_dist:.5f}m, leg_bench_hits={leg_bench_hits}, "
              f"settled_2s={settled_ok}, bench_recontact_peak={bench_recontact_peak:.2f}N, "
              f"center_160_ok={center_160_ok}, fail={fail_reason or 'none'}")
    return final_ok


if __name__ == '__main__':
    grid,K_tab,ud_tab,trim_pitch_tab,_=load_firmware_lqr_table()
    args=dict(bench_height=0.100,
              init_left=(0.147,np.radians(3.0)),
              init_right=(0.148,np.radians(-3.0)),
              dur=10.0,trim_pitch_tab=trim_pitch_tab)
    for mode in ('legacy','firmware'):
        run_bench_standup(K_tab,ud_tab,grid,handover_mode=mode,**args)
