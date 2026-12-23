"""Run the actual firmware output map and leg-length controller on the host.

Only the motor drivers and platform clock are stubbed. Joint calibration,
kinematics, coupling compensation, protection and both torque clamps execute C.
CAD joints are active coordinates, not the four DM motor encoder coordinates.
"""
import ctypes as ct
from functools import lru_cache
from pathlib import Path
import subprocess
import tempfile
import weakref
import re

import numpy as np

# Firmware numeric q_active order: physical RIGHT pair then LEFT pair.
# Current MJCF body/joint names use R then L; STL filenames use the opposite suffix.
# This adapter convention still requires physical-side and closed-loop validation.
ACTIVE_JOINTS = ('thigh_R', 'rocker_R1_joint', 'thigh_L', 'rocker_L1_joint ')
ACTIVE_MOTORS = tuple(name + '_motor' for name in ACTIVE_JOINTS)
WHEEL_MOTORS = ('wheel_L_motor', 'wheel_R_motor')
# BalanceControl_Update's current internal basis, applied to BOTH A and B.
STATE_SIGNS = np.array([-1., -1., -1., 1., 1., 1., 1., 1., 1., 1.])
STATE_BASIS = '-s,-s_dot,-phi,+phi_dot,theta_l,theta_l_dot,theta_r,theta_r_dot,pitch,pitch_rate'
Pair = ct.c_float * 2
Quad = ct.c_float * 4


def firmware_state_vector(st):
    return STATE_SIGNS * np.array([st[k] for k in
        ('s', 's_d', 'phi', 'phi_d', 'thL', 'thLd', 'thR', 'thRd', 'th_b', 'pr')])


@lru_cache(maxsize=1)
def load_output():
    root = Path(__file__).resolve().parents[2]
    chassis = root / 'application/chassis'
    directory = Path(tempfile.mkdtemp(prefix='output_host_'))
    (directory / 'main.h').write_text('#include <stdint.h>\n')
    (directory / 'arm_math.h').write_text('')
    (directory / 'bsp_dwt.h').write_text(
        '#include <stdint.h>\nstatic inline float DWT_GetDeltaT(uint32_t *n) '
        '{ (void)n; return 0.001f; }\n')
    (directory / 'dji_motor.h').write_text('''
#ifndef HOST_DJI_H
#define HOST_DJI_H
typedef struct { float torque; struct { float speed_aps; } measure; } DJIMotorInstance;
void DJIMotorSetTorque(DJIMotorInstance *m, float torque);
float DJIMotorOutputReductionRatio(const DJIMotorInstance *m);
#endif
''')
    (directory / 'dmmotor.h').write_text('''
#ifndef HOST_DM_H
#define HOST_DM_H
#define OPEN_LOOP 0
typedef struct {
    struct { int outer_loop_type, close_loop_type; } motor_settings;
    float torque;
} DMMotorInstance;
void DMMotorSetRef(DMMotorInstance *m, float torque);
void DMMotorEnable(DMMotorInstance *m);
#endif
''')
    adapter = directory / 'adapter.c'
    # Replay the completed-handover support settings from the normal task entry.
    # Roll is constrained by this model, so its differential length offset is zero.
    source = (chassis / 'chassis/chassis.c').read_text()
    mature = (chassis / 'state_machine/fsm_mature/fsm_mature.c').read_text()
    # 2026-12-10: 控制参数宏已移到 common/chassis_def.h.
    params = (chassis / 'common/chassis_def.h').read_text()
    support_start = '    leg_ctrl->gravity_scale = STANDUP_GRAVITY_FF_SCALE;'
    support_end = '    if ((tick % 2U) == 0U)'
    if mature.count(support_start) != 1:
        raise ValueError('task leg support marker changed; review the host adapter')
    support = mature.split(support_start, 1)[1].split(support_end, 1)[0]
    gravity_scale = re.search(r'#define\s+STANDUP_GRAVITY_FF_SCALE\s+(\S+)', params).group(1)
    support = (support_start + support).replace('STANDUP_GRAVITY_FF_SCALE', gravity_scale)
    support = support.replace('leg_ctrl->', 'p->')
    support = support.replace('estimator->joints.leg', 'j.leg')
    support = support.replace('ctx->ref.leg_len', 'ref')
    adapter.write_text(r'''
#include "output_map.h"
#include "leg_kinematics.h"
#include "joint_calibration.h"
#include "wheel_odometry.h"
#include <stdlib.h>
#include <string.h>

void DJIMotorSetTorque(DJIMotorInstance *m, float t) { m->torque=t; }
float DJIMotorOutputReductionRatio(const DJIMotorInstance *m) { (void)m; return 20.3175f; }
void DMMotorSetRef(DMMotorInstance *m, float t) { m->torque=t; }
void DMMotorEnable(DMMotorInstance *m) { (void)m; }

static void joints_at_mode(const float q[4], const float qd[4], JointState_t *j, int rotary) {
    memset(j, 0, sizeof(*j));
    memcpy(j->q_active, q, sizeof(j->q_active));
    memcpy(j->q_rate_active, qd, sizeof(j->q_rate_active));
    for (int s=0; s<2; ++s) {
        int f=(s==LEG_SIDE_RIGHT) ? 0 : 2;
        LegVirtual_t v;
        if (rotary) LegKinematics_ForwardRotary((LegSide_e)s,q[f],q[f+1],&v);
        else LegKinematics_Forward((LegSide_e)s,q[f],q[f+1],&v);
        j->leg[s].length=v.length;
        j->leg[s].swing=v.swing;
        j->leg[s].valid=1;
        j->leg[s].length_dot=v.jacobian[0][0]*qd[f]+v.jacobian[0][1]*qd[f+1];
        j->leg[s].swing_dot=v.jacobian[1][0]*qd[f]+v.jacobian[1][1]*qd[f+1];
    }
}
static void joints_at(const float q[4], const float qd[4], JointState_t *j) {
    joints_at_mode(q, qd, j, 0);
}
static int host_output_ex(const float q[4], const float qd[4], const float f[2],
               const float gas_force[2], const float gas_moment[2],
               const float u[4], unsigned char enable, float active[4],
               float motor[4], float wheel[2], int rotary) {
    JointState_t j;
    LegLengthCtrl_t l={0};
    ChassisVirtualInput_t v={{u[0],u[1]},{u[2],u[3]}};
    DJIMotorInstance w[2]={0}, *wp[2]={&w[0],&w[1]};
    DMMotorInstance d[4]={0}, *dp[4]={&d[0],&d[1],&d[2],&d[3]};
    joints_at_mode(q,qd,&j,rotary);
    l.force[0]=f[0]; l.force[1]=f[1];
    if (gas_force) {
        l.gas_force[0]=gas_force[0]; l.gas_force[1]=gas_force[1];
    }
    if (gas_moment) {
        l.gas_moment[0]=gas_moment[0]; l.gas_moment[1]=gas_moment[1];
    }
    int ret=rotary ? OutputMap_ApplyRotary(&j,&l,&v,wp,dp,enable) :
                     OutputMap_Apply(&j,&l,&v,wp,dp,enable);
    for (int i=0; i<4; ++i) motor[i]=d[i].torque;
    JointCalibration_MotorToActiveForce(motor,active);
    /* Hardware encoder/torque signs -> forward CAD wheel command. */
    wheel[0]=w[0].torque*WHEEL_DIR_SIGN_LEFT;
    wheel[1]=w[1].torque*WHEEL_DIR_SIGN_RIGHT;
    return ret;
}
int HostOutput(const float q[4], const float qd[4], const float f[2],
               const float u[4], unsigned char enable, float active[4],
               float motor[4], float wheel[2]) {
    return host_output_ex(q,qd,f,0,0,u,enable,active,motor,wheel,0);
}
int HostRotaryOutput(const float q[4], const float qd[4], const float f[2],
               const float u[4], unsigned char enable, float active[4],
               float motor[4], float wheel[2]) {
    return host_output_ex(q,qd,f,0,0,u,enable,active,motor,wheel,1);
}
int HostOutputGas(const float q[4], const float qd[4], const float f[2],
               const float gas_force[2], const float gas_moment[2],
               const float u[4], unsigned char enable, float active[4],
               float motor[4], float wheel[2]) {
    return host_output_ex(q,qd,f,gas_force,gas_moment,u,enable,active,motor,wheel,0);
}
int HostRotaryOutputGas(const float q[4], const float qd[4], const float f[2],
               const float gas_force[2], const float gas_moment[2],
               const float u[4], unsigned char enable, float active[4],
               float motor[4], float wheel[2]) {
    return host_output_ex(q,qd,f,gas_force,gas_moment,u,enable,active,motor,wheel,1);
}
int HostJointOutputWheel(const float q[4], const float qd[4], const float tau[4],
                         const float wheel_in[2],
                         float active[4], float motor[4], float wheel[2]) {
    JointState_t j;
    DJIMotorInstance w[2]={0}, *wp[2]={&w[0],&w[1]};
    DMMotorInstance d[4]={0}, *dp[4]={&d[0],&d[1],&d[2],&d[3]};
    joints_at_mode(q,qd,&j,1);
    int ret=OutputMap_ApplyJointTorque(&j,tau,wheel_in,wp,dp,1);
    for (int i=0; i<4; ++i) motor[i]=d[i].torque;
    JointCalibration_MotorToActiveForce(motor,active);
    wheel[0]=w[0].torque*WHEEL_DIR_SIGN_LEFT;
    wheel[1]=w[1].torque*WHEEL_DIR_SIGN_RIGHT;
    return ret;
}
int HostJointOutput(const float q[4], const float qd[4], const float tau[4],
                    float active[4], float motor[4], float wheel[2]) {
    const float zero[2]={0.f,0.f};
    return HostJointOutputWheel(q,qd,tau,zero,active,motor,wheel);
}
void *HostRotaryCreate(void) { return calloc(1,sizeof(JointRotationTracker)); }
void HostRotaryReset(void *tracker) { JointRotationTracker_Reset(tracker); }
int HostRotaryObserve(void *tracker, const float q[4], const float qd[4],
                      float result[8], float continuous[4]) {
    float e[4], er[4], zero[4]={0}, offset[4], tau[4]={0};
    JointState_t j;
    JointCalibration_ActiveToMotor(q,e);
    JointCalibration_ActiveToMotor(qd,er);
    JointCalibration_ActiveToMotor(zero,offset);
    for (int i=0; i<4; ++i) er[i]-=offset[i];
    if (JointState_UpdateRotary(e,er,tau,1U,tracker,&j) != 0) return -1;
    memcpy(continuous,j.q_active,sizeof(j.q_active));
    for (int i=0; i<2; ++i) {
        result[4*i]=j.leg[i].length; result[4*i+1]=j.leg[i].swing;
        result[4*i+2]=j.leg[i].length_dot; result[4*i+3]=j.leg[i].swing_dot;
    }
    return 0;
}
void *HostLegCreate(void) {
    LegLengthCtrl_t *p=calloc(1,sizeof(*p));
    if (p) LegLengthCtrl_Init(p);
    return p;
}
void HostLegDestroy(void *p) { free(p); }
size_t HostLegStateSize(void) { return sizeof(LegLengthCtrl_t); }
void HostLegSave(const void *p, void *state) {
    memcpy(state,p,sizeof(LegLengthCtrl_t));
}
void HostLegRestore(void *p, const void *state) {
    memcpy(p,state,sizeof(LegLengthCtrl_t));
}
void HostLegSetIntegral(LegLengthCtrl_t *p, const float integral[2]) {
    for (int s=0; s<2; ++s) p->pid[s].Iout=integral[s];
}
void HostLegSetSupportTrim(LegLengthCtrl_t *p, const float force[2]) {
    for (int s=0; s<2; ++s) p->support_trim[s]=force[s];
}
void HostLegSetFFScale(LegLengthCtrl_t *p, float scale) {
    p->gravity_ff_scale = scale;
}
void HostLegForce(LegLengthCtrl_t *p, const float q[4], const float qd[4],
                  const float ref[2], float pitch, float scale, float dt,
                  float force[2]) {
    JointState_t j;
    joints_at(q,qd,&j);
    p->body_pitch=pitch; p->gravity_scale=scale;
    for (int s=0; s<2; ++s)
        force[s]=LegLengthCtrl_Update(p,s,&j.leg[s],ref[s],dt);
}
void HostLegTaskForce(LegLengthCtrl_t *p, const float q[4], const float qd[4],
                      const float ref[2], float pitch, float dt, float alpha, float force[2]) {
    JointState_t j;
    int i;
    joints_at(q,qd,&j);
    p->body_pitch=pitch;
    /*TASK_SUPPORT*/
    p->damp=40.0f + 80.0f * alpha;
    for (i=0; i<2; ++i)
        force[i]=LegLengthCtrl_Update(p,i,&j.leg[i],ref[i],dt);
}
'''.replace('/*TASK_SUPPORT*/', support))
    sources = [adapter, chassis / 'balance_task/output_map/output_map.c',
        chassis / 'balance_task/leg_length_ctrl/leg_length_ctrl.c',
        chassis / 'balance_task/leg_gravity_ff/leg_gravity_ff.c',
        chassis / 'balance_task/gas_spring/gas_spring.c',
        chassis / 'model/leg_kinematics/leg_kinematics.c', chassis / 'model/model_generated/model_generated.c',
        chassis / 'model/leg_geometry/leg_geometry.c',
        chassis / 'sense_algorithm/joint_calibration/joint_calibration.c', chassis / 'sense_algorithm/joint_state/joint_state.c',
        root / 'modules/algorithm/controller.c']
    command = ['cc', '-std=c99', '-Wall', '-Wextra', '-Werror',
               '-Wno-unused-function', '-shared', '-fPIC']
    inc_dirs = sorted({p.parent for p in chassis.rglob('*.h') if 'rk3568' not in p.parts})
    for path in [directory, root / 'modules/algorithm'] + inc_dirs:
        command += ['-I', str(path)]
    library = directory / 'output.so'
    subprocess.run(command + [str(p) for p in sources] + ['-o', str(library), '-lm'], check=True)
    lib = ct.CDLL(str(library))
    lib.HostOutput.argtypes = [Quad, Quad, Pair, Quad, ct.c_uint8, Quad, Quad, Pair]
    lib.HostOutput.restype = ct.c_int
    lib.HostRotaryOutput.argtypes = lib.HostOutput.argtypes
    lib.HostRotaryOutput.restype = ct.c_int
    lib.HostOutputGas.argtypes = [Quad, Quad, Pair, Pair, Pair, Quad, ct.c_uint8,
                                  Quad, Quad, Pair]
    lib.HostOutputGas.restype = ct.c_int
    lib.HostRotaryOutputGas.argtypes = lib.HostOutputGas.argtypes
    lib.HostRotaryOutputGas.restype = ct.c_int
    lib.HostJointOutput.argtypes = [Quad, Quad, Quad, Quad, Quad, Pair]
    lib.HostJointOutput.restype = ct.c_int
    lib.HostJointOutputWheel.argtypes = [Quad, Quad, Quad, Pair, Quad, Quad, Pair]
    lib.HostJointOutputWheel.restype = ct.c_int
    lib.HostRotaryCreate.restype = ct.c_void_p
    lib.HostRotaryReset.argtypes = [ct.c_void_p]
    lib.HostRotaryObserve.argtypes = [ct.c_void_p, Quad, Quad, ct.POINTER(ct.c_float), Quad]
    lib.HostRotaryObserve.restype = ct.c_int
    for name in ('JointCalibration_ActiveToMotor', 'JointCalibration_MotorToActive',
                 'JointCalibration_ActiveToMotorForce', 'JointCalibration_MotorToActiveForce',
                 'JointCalibration_MotorToActiveRate'):
        getattr(lib, name).argtypes = [Quad, Quad]
    lib.HostLegCreate.restype = ct.c_void_p
    lib.HostLegDestroy.argtypes = [ct.c_void_p]
    lib.HostLegStateSize.restype = ct.c_size_t
    lib.HostLegSave.argtypes = [ct.c_void_p, ct.c_void_p]
    lib.HostLegRestore.argtypes = [ct.c_void_p, ct.c_void_p]
    lib.HostLegSetIntegral.argtypes = [ct.c_void_p, Pair]
    lib.HostLegSetSupportTrim.argtypes = [ct.c_void_p, Pair]
    lib.HostLegForce.argtypes = [ct.c_void_p, Quad, Quad, Pair,
                                ct.c_float, ct.c_float, ct.c_float, Pair]
    lib.HostLegTaskForce.argtypes = [ct.c_void_p, Quad, Quad, Pair,
                                    ct.c_float, ct.c_float, ct.c_float, Pair]
    lib.HostLegSetFFScale.argtypes = [ct.c_void_p, ct.c_float]
    return lib


def active_state(model, data):
    import mujoco
    joints = [mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) for n in ACTIVE_JOINTS]
    return data.qpos[model.jnt_qposadr[joints]], data.qvel[model.jnt_dofadr[joints]]


class FirmwareOutput:
    def __init__(self):
        self.lib = load_output()

    def command(self, q, qd, force, u, enable=True, rotary=False,
                gas_force=None, gas_moment=None):
        active, motor, wheel = Quad(), Quad(), Pair()
        if gas_force is None and gas_moment is None:
            call = self.lib.HostRotaryOutput if rotary else self.lib.HostOutput
            ret = call(Quad(*q), Quad(*qd), Pair(*force), Quad(*u),
                       enable, active, motor, wheel)
        else:
            call = (self.lib.HostRotaryOutputGas if rotary
                    else self.lib.HostOutputGas)
            gm = (0., 0.) if gas_moment is None else gas_moment
            gf = (0., 0.) if gas_force is None else gas_force
            ret = call(Quad(*q), Quad(*qd), Pair(*force), Pair(*gf), Pair(*gm),
                       Quad(*u), enable, active, motor, wheel)
        if ret and enable:
            raise RuntimeError(f'OutputMap_Apply returned {ret}')
        return dict(active=np.array(active), motor=np.array(motor), wheel=np.array(wheel))

    def apply(self, model, data, force, u, rotary=False, q=None, qd=None,
              joint_tau=None, joint_wheel=None, gas_force=None, gas_moment=None):
        import mujoco
        if q is None or qd is None:
            q, qd = active_state(model, data)
        if joint_tau is None:
            result = self.command(q, qd, force, u, rotary=rotary,
                                  gas_force=gas_force, gas_moment=gas_moment)
        else:
            active, motor, wheel = Quad(), Quad(), Pair()
            if joint_wheel is None:
                ret = self.lib.HostJointOutput(Quad(*q), Quad(*qd), Quad(*joint_tau),
                                               active, motor, wheel)
            else:
                ret = self.lib.HostJointOutputWheel(Quad(*q), Quad(*qd),
                                                    Quad(*joint_tau), Pair(*joint_wheel),
                                                    active, motor, wheel)
            if ret:
                raise RuntimeError(f'OutputMap_ApplyJointTorque returned {ret}')
            result = dict(active=np.array(active), motor=np.array(motor), wheel=np.array(wheel))
        data.ctrl[:] = 0.
        for name, torque in zip(ACTIVE_MOTORS + WHEEL_MOTORS,
                                np.r_[result['active'], result['wheel']]):
            idx = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, name)
            if idx < 0:
                raise ValueError(f'missing CAD actuator: {name}')
            data.ctrl[idx] = torque
        return result


class FirmwareLegLength:
    def __init__(self):
        self.lib = load_output()
        self.pointer = self.lib.HostLegCreate()
        if not self.pointer:
            raise MemoryError('HostLegCreate')
        self._cleanup = weakref.finalize(self, self.lib.HostLegDestroy, self.pointer)

    def snapshot(self):
        buffer = ct.create_string_buffer(self.lib.HostLegStateSize())
        self.lib.HostLegSave(self.pointer, buffer)
        return buffer.raw

    def restore(self, state):
        if len(state) != self.lib.HostLegStateSize():
            raise ValueError('leg controller state has a different C layout')
        self.lib.HostLegRestore(self.pointer, ct.create_string_buffer(state))

    def set_integral(self, integral):
        """Initialize the host operating point's learned support compensation."""
        self.lib.HostLegSetIntegral(self.pointer, Pair(*integral))

    def set_support_trim(self, force):
        """Use the same loaded axial feedforward as the full Mature FSM."""
        self.lib.HostLegSetSupportTrim(self.pointer, Pair(*force))

    def set_ff_scale(self, scale):
        self.lib.HostLegSetFFScale(self.pointer, float(scale))

    def command(self, model, data, refs, pitch, gravity_scale=1., dt=.002,
                task_support=False, handover_alpha=1.):
        q, qd = active_state(model, data)
        force = Pair()
        if task_support:
            self.lib.HostLegTaskForce(self.pointer, Quad(*q), Quad(*qd), Pair(*refs),
                                     pitch, dt, handover_alpha, force)
        else:
            self.lib.HostLegForce(self.pointer, Quad(*q), Quad(*qd), Pair(*refs),
                                  pitch, gravity_scale, dt, force)
        return np.array(force)
