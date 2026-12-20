"""Execute selected chassis.c task blocks on host, without editing firmware.

References and output restrictions are copied verbatim at compile time. The only
reference experiment restores an already latched position after the original
gate runs. This is a partial task adapter, not the full scheduler or estimator.
"""
import ctypes as ct
import hashlib
import re
from pathlib import Path
import weakref


def _between(source, start, end):
    if source.count(start) != 1 or source.count(end) != 1:
        raise ValueError('chassis.c task block markers changed; review the adapter')
    begin = source.index(start)
    finish = source.index(end, begin)
    return source[begin:finish]


def _hostify(block):
    """Map firmware state-machine fields back to flat HostTask fields/macros."""
    for field, flat in (
            ('c->fsm.recovery.active', 'standup_active'),
            ('c->swing_recover', 'swing_recover'),
            ('c->', 'chassis.'),
            ('m->theta_ffd_dot', 'theta_ffd_dot'),
            ('m->theta_ffd', 'theta_ffd'),
            ('m->s_ref_valid', 'bal_s_ref_valid'),
            ('m->s_ref', 'bal_s_ref'),
            ('m->swing_slew_init', 'lqr_swing_slew_init'),
            ('m->swing_slew', 'lqr_swing_slew'),
            ('m->pitch_slew_init', 'lqr_pitch_slew_init'),
            ('m->pitch_slew', 'lqr_pitch_slew'),
            ('m->theta_trim', 'theta_trim'),
            ('m->handover_soft_cnt', 'handover_soft_cnt'),
            ('estimator->com', 'chassis.estimator.com'),
            ('estimator->joints', 'chassis.estimator.joints'),
            ('estimator->support', 'chassis.estimator.support'),
            ('raw->', 'chassis.raw.'),
            ('ctx->', 'chassis.ctx.'),
            ('leg_ctrl->', 'chassis.leg_ctrl.'),
            ('balance->', 'chassis.balance.'),
            ('virtual_input->', 'chassis.virtual_input.'),
            ('m->io.handover', 'handover'),
            ('&handover', '&standup_handover'),
            ('handover->', 'standup_handover.'),
            ('observation->', 'handover_observation.'),
            ('bal.s_ref_valid', 'bal_s_ref_valid'),
            ('bal.s_ref', 'bal_s_ref'),
            ('lqr_ref.pitch_slew_init', 'lqr_pitch_slew_init'),
            ('lqr_ref.pitch_slew', 'lqr_pitch_slew'),
            ('lqr_ref.swing_slew_init', 'lqr_swing_slew_init'),
            ('lqr_ref.swing_slew', 'lqr_swing_slew'),
            ('chassis.fsm.recovery.active', 'standup_active'),
            ('chassis.ctx.mode != CHASSIS_MODE_RECOVERY', '!standup_active'),
            ('chassis.ctx.mode == CHASSIS_MODE_RECOVERY', 'standup_active'),
            ('standup.active', 'standup_active')):
        block = block.replace(field, flat)
    return block


def write_task_adapter(directory, chassis_dir):
    source = (chassis_dir / 'chassis/chassis.c').read_text()
    # 2026-12-10: 控制参数宏已移到 common/chassis_def.h, 宏从这里读取.
    params = (chassis_dir / 'common/chassis_def.h').read_text()
    match = re.search(r'#define\s+LQR_STATIC_SWING_BIAS\s+([^\s/]+)', params)
    swing_bias = match.group(1) if match else '0.0f'
    m2 = re.search(r'#define\s+LQR_TRIM_KI\s+([^\s/]+)', params)
    trim_ki = m2.group(1) if m2 else '0.07f'
    m3 = re.search(r'#define\s+LQR_STATIC_PITCH_BIAS\s+([^\s/]+)', params)
    pitch_bias = m3.group(1) if m3 else '0.0f'
    m4 = re.search(r'#define\s+LQR_SPEED_LEAN_GAIN\s+([^\s/]+)', params)
    lean_gain = m4.group(1) if m4 else '0.08f'
    m5 = re.search(r'#define\s+LQR_SPEED_LEAN_MAX\s+([^\s/]+)', params)
    lean_max = m5.group(1) if m5 else '0.10f'
    # LQR 平衡步在 state_machine/fsm_mature/fsm_mature.c (2026-12-10 从 chassis.c 移入)
    mature = (chassis_dir / 'state_machine/fsm_mature/fsm_mature.c').read_text()
    guard = (chassis_dir / 'chassis_guard/chassis_guard.c').read_text()
    references = _between(mature, '    /* Init 已按来路设置新原点及 Return 的位置差。',
                          '    /* 参考生成结束 */')
    gate_end = '    ctx->ref.position_ref = m->s_ref;'
    gate, posture = references.split(gate_end)
    gate += gate_end
    gate = _hostify(gate)
    posture = _hostify(posture)
    limits = _hostify(_between(mature, '        /* 交接输出约束:',
                               '        m->output_valid = 1U;'))
    length_refs = _hostify(_between(
        mature, '        const float max_step = LEG_RAISE_RATE * dt;',
        '        /* 缓交阶段 (alpha<1) 与完整 LQR 的高度参考相同, 无需切换 */'))
    raise_rate = re.search(r'#define\s+LEG_RAISE_RATE\s+(\S+)', params).group(1)
    pitch_ref_rate = re.search(r'#define\s+MATURE_PITCH_REF_RATE\s+(\S+)', mature).group(1)
    handover_pitch_ref_rate = re.search(
        r'#define\s+MATURE_HANDOVER_PITCH_REF_RATE\s+(\S+)', mature)
    handover_pitch_ref_rate = (handover_pitch_ref_rate.group(1) if handover_pitch_ref_rate
                               else pitch_ref_rate)
    swing_ref_rate = re.search(r'#define\s+MATURE_SWING_REF_RATE\s+(\S+)', mature).group(1)
    cb = re.search(r'#define\s+CROSS_BANK_PITCH_BIAS_RAD\s+([^\r\n]+)',
                   (chassis_dir/'sense_algorithm/cross_bank/cross_bank.h').read_text())
    cross_bank_bias = cb.group(1).strip() if cb else '0.0f'
    cb_rate = re.search(r'#define\s+CROSS_BANK_PITCH_BIAS_RATE_RAD_S\s+([^\r\n]+)',
                   (chassis_dir/'sense_algorithm/cross_bank/cross_bank.h').read_text())
    cross_bank_rate = cb_rate.group(1).strip() if cb_rate else '2.094f'
    recovery = _hostify(_between(guard, '    {\n        int bad = 0;',
                                 '    /* 判据结束 */'))
    speed_marker = '    balance->speed_err_limit ='
    if mature.count(speed_marker) != 1:
        raise ValueError('fsm_mature.c speed limit marker changed; review the adapter')
    after = mature.split(speed_marker, 1)[1]
    if after.lstrip().startswith('#if'):
        # 条件编译块: 取到匹配的 #endif, 否则会把 #if 带进函数体却不闭合
        idx = after.find('#endif')
        if idx < 0:
            raise ValueError('fsm_mature.c speed limit #if without #endif')
        speed_expression = _hostify(after[:idx + len('#endif')])
    else:
        speed_expression = _hostify(after.split(';', 1)[0])
    adapter = r'''
#include "balance_control.h"
#include "standup_handover.h"
#include "lqr_gain.h"
#include "leg_kinematics.h"
#include <math.h>
#include <stdlib.h>

/* Only fields read by the selected task blocks; never passed to firmware APIs. */
typedef struct { float length, swing, swing_dot; } LegState_t;
typedef struct {
    float mass_scale, pitch_trim, swing_trim, leg_force_diff, confidence;
    unsigned char valid;
} HostCom;
typedef struct {
    ChassisCtx_t ctx;
    struct { struct { LegState_t leg[2]; float q_active[4]; } joints; HostCom com; } estimator;
    ChassisVirtualInput_t virtual_input;
} HostChassis;
typedef struct {
    HostChassis chassis;
    float bal_s_ref, lqr_pitch_slew, lqr_swing_slew[2], theta_trim;
    float theta_ffd, theta_ffd_dot;
    uint16_t att_stable_cnt, handover_soft_cnt;
    uint8_t bal_s_ref_valid, lqr_pitch_slew_init, lqr_swing_slew_init;
    uint8_t swing_recover;
} HostTask;

/*SPEEDLIMIT*/
void *HostTask_Create(void) { return calloc(1, sizeof(HostTask)); }
void HostTask_Destroy(void *task) { free(task); }

#define chassis (task->chassis)
#define bal_s_ref (task->bal_s_ref)
#define bal_s_ref_valid (task->bal_s_ref_valid)
#define att_stable_cnt (task->att_stable_cnt)
#define lqr_pitch_slew (task->lqr_pitch_slew)
#define lqr_pitch_slew_init (task->lqr_pitch_slew_init)
#define lqr_swing_slew (task->lqr_swing_slew)
#define lqr_swing_slew_init (task->lqr_swing_slew_init)
#define theta_trim (task->theta_trim)
#define theta_ffd (task->theta_ffd)
#define theta_ffd_dot (task->theta_ffd_dot)
#define handover_soft_cnt (task->handover_soft_cnt)
#define swing_recover (task->swing_recover)
#define standup_handover (*handover)
#define LQR_STATIC_SWING_BIAS %s
#define LQR_SPEED_LEAN_GAIN %s
#define LQR_SPEED_LEAN_MAX %s
#ifndef GROUND_HANDOVER_SPEED_ERROR_MAX
#define GROUND_HANDOVER_SPEED_ERROR_MAX 0.6f
#endif
/*PITCHRATE*/
/*SWINGRATE*/
/*CROSSBANK*/
/*TRIMKI*/
/*PITCHBIAS*/

void HostTask_Observe(HostTask *task, const ChassisState_t *state,
                      const float lengths[2], const float joints[4],
                      uint8_t standup_active) {
    chassis.ctx.state = *state;
    for (int i=0; i<2; ++i) {
        chassis.estimator.joints.leg[i].length = lengths[i];
        chassis.estimator.joints.leg[i].swing = state->theta_l[i];
        chassis.estimator.joints.leg[i].swing_dot = state->theta_l_dot[i];
    }
    for (int i=0; i<4; ++i) chassis.estimator.joints.q_active[i] = joints[i];
    /*RECOVERY*/
    /* The standup branch suppresses recovery output in the firmware. */
    if (standup_active) swing_recover = 0;
}

void HostTask_References(HostTask *task, const StandupHandover *handover,
                         float dt, uint8_t latch_once, float speed_ref, ChassisRef_t *out) {
    int i;
    (void)handover;   /* 交接参数已并入共享状态，保留形参以维持 ABI */
    chassis.ctx.ref.speed_ref = speed_ref;
    float leg_len[2] = {chassis.estimator.joints.leg[0].length,
                        chassis.estimator.joints.leg[1].length};
    float held_reference = bal_s_ref;
    uint8_t held_valid = bal_s_ref_valid;
    /*GATE*/
    /* Host-only single-factor experiment: preserve the first valid latch. */
    if (latch_once && held_valid) {
        bal_s_ref = held_reference;
        bal_s_ref_valid = 1U;
        chassis.ctx.ref.position_ref = held_reference;
    }
    /*POSTURE*/
    *out = chassis.ctx.ref;
}

float HostTask_SpeedLimit(HostTask *task, const StandupHandover *handover) {
    return
/*SPEED_EXPRESSION*/
    ;
}

void HostTask_Limit(HostTask *task, const StandupHandover *handover,
                    float dt, float input[4]) {
    int i;
    (void)dt;
    for (i=0; i<2; ++i) {
        chassis.virtual_input.wheel_torque[i] = input[i];
        chassis.virtual_input.leg_torque[i] = input[i+2];
    }
    /*LIMITS*/
    for (i=0; i<2; ++i) {
        input[i] = chassis.virtual_input.wheel_torque[i];
        input[i+2] = chassis.virtual_input.leg_torque[i];
    }
}

void HostTask_LengthReferences(HostTask *task, const StandupHandover *handover,
                               float dt, float refs[2]) {
    int i;
    StandupHandoverObservation handover_observation = {0};
    for (i=0; i<2; ++i) {
        chassis.ctx.ref.leg_len[i] = refs[i];
        handover_observation.swing[i] = chassis.estimator.joints.leg[i].swing;
    }
    /*LENGTH_REFS*/
    for (i=0; i<2; ++i) refs[i] = chassis.ctx.ref.leg_len[i];
}

void HostTask_Debug(HostTask *task, float out[4]) {
    out[0] = bal_s_ref_valid;
    out[1] = att_stable_cnt;
    out[2] = handover_soft_cnt;
    out[3] = swing_recover;
}
''' % (swing_bias, lean_gain, lean_max)
    adapter = adapter.replace('/*TRIMKI*/', '#define LQR_TRIM_KI ' + trim_ki)
    adapter = adapter.replace('/*PITCHBIAS*/', '#define LQR_STATIC_PITCH_BIAS ' + pitch_bias)
    adapter = adapter.replace('/*LENGTH_REFS*/', length_refs.replace('LEG_RAISE_RATE', raise_rate))
    adapter = adapter.replace('/*PITCHRATE*/',
        '#define MATURE_PITCH_REF_RATE ' + pitch_ref_rate + '\n'
        '#define MATURE_HANDOVER_PITCH_REF_RATE ' + handover_pitch_ref_rate)
    adapter = adapter.replace('/*SWINGRATE*/', '#define MATURE_SWING_REF_RATE ' + swing_ref_rate)
    adapter = adapter.replace('/*CROSSBANK*/', '#define CROSS_BANK_PITCH_BIAS_RAD ' + cross_bank_bias + '\n#define CROSS_BANK_PITCH_BIAS_RATE_RAD_S ' + cross_bank_rate)
    adapter = adapter.replace('/*SPEED_EXPRESSION*/', speed_expression)
    # 2026-12-09: 固件已去掉 BalancePitchTorqueLimit (它把刹车方向限到 0.5
    # N·m, 车减不了速). 适配器不再注入这个函数, 否则 -Werror=unused-function.
    adapter = adapter.replace('/*SPEEDLIMIT*/', '')
    for name, block in [('RECOVERY', recovery), ('GATE', gate),
                        ('POSTURE', posture), ('LIMITS', limits)]:
        adapter = adapter.replace('/*'+name+'*/', block)
    adapter = adapter.replace('/*BIAS*/',
                              '#define LQR_STATIC_SWING_BIAS ' + swing_bias)
    target = directory / 'task_adapter.c'
    target.write_text(adapter)
    (directory / 'chassis_source.sha256').write_text(
        hashlib.sha256((chassis_dir / 'chassis/chassis.c').read_bytes()).hexdigest()+' '+
        hashlib.sha256((chassis_dir / 'state_machine/fsm_mature/fsm_mature.c').read_bytes())
        .hexdigest()+' '+
        hashlib.sha256((chassis_dir / 'chassis_guard/chassis_guard.c').read_bytes())
        .hexdigest()+'\n')
    return target


class FirmwareTask:
    def __init__(self, balance, latch_once=False):
        from balance_host import State, Reference, Pair, Quad
        from handover_host import Handover
        self.lib = balance.lib
        self.State, self.Reference = State, Reference
        self.Pair, self.Quad = Pair, Quad
        self.latch_once = latch_once
        self.lib.HostTask_Create.restype = ct.c_void_p
        self.lib.HostTask_Destroy.argtypes = [ct.c_void_p]
        self.lib.HostTask_Observe.argtypes = [ct.c_void_p, ct.POINTER(State), Pair, Quad, ct.c_uint8]
        self.lib.HostTask_References.argtypes = [ct.c_void_p, ct.POINTER(Handover),
                                                ct.c_float, ct.c_uint8, ct.c_float,
                                                ct.POINTER(Reference)]
        self.lib.HostTask_SpeedLimit.argtypes = [ct.c_void_p, ct.POINTER(Handover)]
        self.lib.HostTask_SpeedLimit.restype = ct.c_float
        self.lib.HostTask_Limit.argtypes = [ct.c_void_p, ct.POINTER(Handover), ct.c_float, Quad]
        self.lib.HostTask_LengthReferences.argtypes = [ct.c_void_p, ct.POINTER(Handover),
                                                       ct.c_float, Pair]
        self.lib.HostTask_Debug.argtypes = [ct.c_void_p, Quad]
        self.pointer = self.lib.HostTask_Create()
        if not self.pointer:
            raise MemoryError('cannot allocate host task context')
        self._finalizer = weakref.finalize(self, self.lib.HostTask_Destroy, self.pointer)

    def observe(self, st, joint_angles, standup_active):
        state = self.State(st['s'],st['s_d'],st['phi'],st['phi_d'],
            self.Pair(st['thL'],st['thR']),self.Pair(st['thLd'],st['thRd']),st['th_b'],st['pr'])
        self.lib.HostTask_Observe(self.pointer, ct.byref(state),
            self.Pair(st['lL'],st['lR']), self.Quad(*joint_angles), standup_active)

    def references(self, handover, dt, speed_ref=0.):
        ref = self.Reference()
        self.lib.HostTask_References(self.pointer,ct.byref(handover),dt,self.latch_once,
                                     speed_ref,ct.byref(ref))
        return ref

    def speed_err_limit(self, handover):
        return float(self.lib.HostTask_SpeedLimit(self.pointer, ct.byref(handover)))

    def limit(self, command, handover, dt):
        output = self.Quad(*command)
        self.lib.HostTask_Limit(self.pointer,ct.byref(handover),dt,output)
        return list(output)

    def length_references(self, refs, handover, dt):
        output = self.Pair(*refs)
        self.lib.HostTask_LengthReferences(self.pointer, ct.byref(handover), dt, output)
        return list(output)

    def debug(self):
        output = self.Quad()
        self.lib.HostTask_Debug(self.pointer,output)
        return dict(position_ref_valid=bool(output[0]), attitude_stable_ticks=int(output[1]),
                    soft_ticks=int(output[2]), swing_recover_required=bool(output[3]))
