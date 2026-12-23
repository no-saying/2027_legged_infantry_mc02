/* Host boundary only: all state transitions and control laws link firmware C.
 * Sensors/clock are supplied by the test. Hardware output uses output_host.py.
 */
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include "fsm_core.h"
#include "work_mode.h"
#include "leg_kinematics.h"
#include "model_generated.h"
#include "fault_detect.h"
#include "liftoff_knn.h"
#include "step_detect.h"
#include "cross_bank.h"

float HostFsmRecoveryHandoverLength(void)
{
    return RECOVERY_HANDOVER_LENGTH_M;
}

typedef struct {
    ChassisCtx_t ctx;
    SensorRaw_t raw;
    ChassisEstimator_t estimator;
    ChassisDetect_t detect;
    LegLengthCtrl_t leg;
    BalanceControl_t balance;
    ChassisVirtualInput_t output;
    StandupHandover handover;
    StandupHandoverObservation observation;
    FsmCore_t fsm;
    ChassisWorkMode_t work;
    volatile float v_ground, v_body;
    uint32_t tick, now_ms;
    uint8_t hard_stop;
    FaultDetect_t fault;
    uint8_t fault_detection;
    uint8_t auto_step;
    StepDetect_t step_detect;
    CrossBank_t cross_bank;
    uint8_t cross_bank_detect;
    float position_origin; /* Ideal-sensor origin follows the real Return reset. */
    float liftoff_conf;
    uint8_t liftoff_streak;
    uint8_t slip_inputs_ready;
    uint8_t slip_override;
    uint8_t body_support; /* non-wheel robot/body contact with world */
    uint16_t leg_target_mm; /* remote LS manual leg length target, 0=off */
    float offset_angle; /* gimbal yaw relative chassis, rad; 0 = calibrated forward */
} HostFsm;

typedef struct {
    ChassisRef_t reference;
    ChassisVirtualInput_t output;
    float force[2], gas_force[2], raw_output[4], command[2];
    float recovery_start_length[2], recovery_time, feedback_authority;
    float handover_alpha;
    float liftoff_conf;
    uint32_t liftoff;
    uint32_t mode, recovery_phase, recovery_t0, armed_mask;
    uint32_t output_valid, hard_stop, overtime;
    float joint_tau[4]; /* TURN_OVER 关节位置环 (active 顺序) */
    int joint_tau_valid;
    uint32_t exit_bits; /* DrawBack 交接门位图 */
    float slip_trust;
    float slip_track_scale;
    uint32_t slip_active;
    float com_mass, com_x, com_y, com_pitch_trim, com_swing_trim, com_force_diff, com_confidence;
    uint32_t com_valid;
} HostFsmResult;

size_t HostFsmResultSize(void) { return sizeof(HostFsmResult); }

int HostFsmStepPhase(void *ptr)
{
    HostFsm *p = (HostFsm *)ptr;
    return p ? (int)p->fsm.step.phase : -1;
}

float HostFsmStepTime(void *ptr)
{
    HostFsm *p = (HostFsm *)ptr;
    return p ? p->fsm.step.time : -1.0f;
}

int HostFsmJumpPhase(void *ptr)
{
    HostFsm *p = (HostFsm *)ptr;
    return p ? (int)p->fsm.jump.phase : -1;
}

float HostFsmJumpTime(void *ptr)
{
    HostFsm *p = (HostFsm *)ptr;
    return p ? p->fsm.jump.time : -1.0f;
}

int HostFsmFallStopReason(void *ptr)
{
    HostFsm *p = (HostFsm *)ptr;
    return p ? (int)p->fsm.recovery.fall_stop_reason : -1;
}

void HostFsmBalanceDebug(HostFsm *p, float K[40], float err[10], float ud[4], float u[4])
{
    memcpy(K, p->balance.K, sizeof(p->balance.K));
    memcpy(err, p->balance.x_err, sizeof(p->balance.x_err));
    memcpy(ud, p->balance.u_d, sizeof(p->balance.u_d));
    memcpy(u, p->balance.u, sizeof(p->balance.u));
}

void HostFsmLesoDebug(HostFsm *p, float d[4], float com[4], int flags[2],
                      float xhat[10])
{
    memcpy(d, p->balance.leso_d, sizeof(p->balance.leso_d));
    memcpy(com, p->balance.leso_com, sizeof(p->balance.leso_com));
    flags[0] = p->balance.leso_enabled;
    flags[1] = p->balance.leso_init;
    memcpy(xhat, p->balance.leso_x, sizeof(p->balance.leso_x));
}

void HostFsmMotionDebug(HostFsm *p, float values[20])
{
    float v[20] = {p->ctx.state.s,p->ctx.state.s_dot,p->estimator.position,
        p->estimator.kf.v,p->estimator.kf.bias,p->estimator.kf.p00,
        p->estimator.kf.p01,p->estimator.kf.p11,p->estimator.still_time,
        p->estimator.odom.left,p->estimator.odom.right,p->estimator.odom.forward,
        p->handover.height_target,p->work.mode,p->work.last_mode,p->work.request,
        p->fsm.recovery.completed,p->fsm.recovery.time,p->fsm.recovery.phase_timer,
        p->fsm.mode_time};
    memcpy(values,v,sizeof(v));
}

void HostFsmRecoveryReturnSeed(HostFsm *p, float wheel_speed, float state_speed,
                               float values[4])
{
    if (p == 0 || values == 0) return;
    p->estimator.odom.valid = 1U;
    p->estimator.odom.forward = wheel_speed;
    p->ctx.state.s = 0.42f;
    p->ctx.state.s_dot = state_speed;
    ChassisEstimator_RecoveryReturn(&p->estimator, &p->ctx);
    /* rec_return() and same-tick mature_init() both reset this estimator. */
    ChassisEstimator_RecoveryReturn(&p->estimator, &p->ctx);
    values[0] = p->ctx.state.s;
    values[1] = p->ctx.state.s_dot;
    values[2] = p->estimator.kf.v;
    values[3] = p->ctx.sensor.wheel_speed[0];
}

void HostFsmSeedMotionHistory(HostFsm *p)
{
    /* Regression fixture only: dirty history must not survive Return. */
    p->estimator.kf = (SpeedKF_t){.v=1.7f,.bias=.4f,.p00=.03f,
        .p01=.02f,.p11=.04f,.initialized=1U};
    p->estimator.still_time = .7f;
    p->estimator.odom.left = p->estimator.odom.right = p->estimator.odom.forward = 1.7f;
}

void HostFsmMatureDebug(HostFsm *p, float values[12])
{
    float v[12] = {p->fsm.mature.land_tick,p->fsm.mature.is_landing,
        p->fsm.mature.roll_integral,p->leg.pid[0].Iout,p->leg.pid[1].Iout,
        p->leg.vel_integ[0],p->leg.vel_integ[1],p->balance.i_sd,p->balance.i_thb,
        p->fsm.mature.speed_acceleration,p->fsm.mature.theta_ffd,p->position_origin};
    memcpy(values,v,sizeof(v));
}

/* Synthetic entry fixture: execute the real atomic mode's Return followed by
 * FsmCore's normal Mature transition. This is not a physical action test. */
void HostFsmPrepareReturn(HostFsm *p, int mode, float ds)
{
    p->ctx.mode = p->fsm.mode = (ChassisMode_e)mode;
    p->fsm.mature.pitch_slew = .45f;
    p->fsm.mature.pitch_slew_init = p->fsm.mature.swing_slew_init = 1U;
    p->fsm.mature.swing_slew[0] = p->fsm.mature.swing_slew[1] = .4f;
    p->fsm.mature.roll_integral = .02f;
    p->fsm.mature.land_tick = 99U;
    p->balance.i_sd = p->balance.i_thb = .3f;
    for (int i=0;i<2;++i) {
        p->leg.pid[i].Iout = 40.f;
        p->leg.vel_integ[i] = 20.f;
    }
    if (mode == CHASSIS_MODE_FLIGHT) {
        p->fsm.flight.phase = FSM_FLIGHT_RETURN;
        p->fsm.flight.ds = ds;
    } else if (mode == CHASSIS_MODE_STEP) {
        p->fsm.step.phase = FSM_STEP_RETURN;
        p->fsm.step.ds = ds;
    } else if (mode == CHASSIS_MODE_JUMP) {
        p->fsm.jump.phase = FSM_JUMP_RETURN;
        p->fsm.jump.ds = ds;
    }
}

void HostFsmMatureEvents(HostFsm *p, int fault, int bank_left, int bank_right)
{
    p->detect.fault = (FaultLevel_e)fault;
    p->detect.cross_bank[0] = bank_left;
    p->detect.cross_bank[1] = bank_right;
}

float HostFsmLoadedTime(void *ptr)
{
    HostFsm *p = (HostFsm *)ptr;
    return p ? p->handover.loaded_time : -1.0f;
}

int HostFsmHandoverReady(void *ptr)
{
    HostFsm *p = (HostFsm *)ptr;
    return p ? (int)StandupHandover_Ready(&p->handover, &p->observation) : 0;
}

void HostFsmPositionReference(HostFsm *p, float ref)
{
    p->fsm.mature.s_ref = p->ctx.ref.position_ref = ref;
    p->fsm.mature.s_ref_valid = 1U;
}

void *HostFsmCreate(int mode)
{
    HostFsm *p = calloc(1, sizeof(*p));
    if (!p) return NULL;
    FsmCore_Init(&p->fsm);
    StepDetect_Init(&p->step_detect);
    StandupHandover_Reset(&p->handover);
    LegLengthCtrl_Init(&p->leg);
    BalanceControl_Init(&p->balance);
    WorkMode_Init();
    p->work = chassis_work_mode;
    FsmMatureIo mature = {
        .raw=&p->raw, .estimator=&p->estimator, .ctx=&p->ctx, .detect=&p->detect,
        .leg_ctrl=&p->leg, .balance=&p->balance, .virtual_input=&p->output,
        .handover=&p->handover, .observation=&p->observation, .hard_stop=&p->hard_stop,
        .recovery_completed=&p->fsm.recovery.completed,
        .dbg_v_ground=&p->v_ground, .dbg_v_body=&p->v_body,
        .leg_target_mm=&p->leg_target_mm
    };
    FsmRecoveryIo recovery = {
        .raw=&p->raw, .estimator=&p->estimator, .ctx=&p->ctx, .detect=&p->detect,
        .leg_ctrl=&p->leg, .balance=&p->balance, .handover=&p->handover,
        .observation=&p->observation, .hard_stop=&p->hard_stop
    };
    FsmFlightIo flight = {
        .raw=&p->raw, .estimator=&p->estimator, .ctx=&p->ctx, .detect=&p->detect,
        .leg_ctrl=&p->leg, .balance=&p->balance, .virtual_input=&p->output
    };
    FsmStepIo step = {
        .raw=&p->raw, .estimator=&p->estimator, .ctx=&p->ctx, .detect=&p->detect,
        .leg_ctrl=&p->leg, .balance=&p->balance, .virtual_input=&p->output
    };
    FsmJumpIo jump = {
        .raw=&p->raw, .estimator=&p->estimator, .ctx=&p->ctx, .detect=&p->detect,
        .leg_ctrl=&p->leg, .balance=&p->balance, .virtual_input=&p->output
    };
    FsmMature_Bind(&p->fsm.mature, &mature);
    FsmRecovery_Bind(&p->fsm.recovery, &recovery);
    FsmFlight_Bind(&p->fsm.flight, &flight);
    FsmStep_Bind(&p->fsm.step, &step);
    FsmJump_Bind(&p->fsm.jump, &jump);
    p->ctx.mode = p->fsm.mode = (ChassisMode_e)mode;
    p->ctx.last_mode = CHASSIS_MODE_RECOVERY;
    if (mode != CHASSIS_MODE_DEAD)
        p->fsm.power.state = CHASSIS_MODE_MATURE;
    p->detect.on_ground[0] = p->detect.on_ground[1] = 1;
    if (mode == CHASSIS_MODE_MATURE) {
        /* Fixture: a completed handover, not a simulated physical standup. */
        p->handover.started = 1;
        p->handover.alpha = 1;
        p->handover.elapsed = STANDUP_HANDOVER_DURATION_S;
        p->handover.offset_valid = 1;
        p->handover.torque_elapsed = STANDUP_HANDOVER_TORQUE_DURATION_S;
        p->handover.height_ref[0] = p->handover.height_ref[1] = STANDUP_HANDOVER_HEIGHT_M;
        FsmMature_Enter(&p->fsm.mature, &p->ctx);
    } else if (mode == CHASSIS_MODE_RECOVERY) {
        FsmRecovery_Enter(&p->fsm.recovery, &p->ctx);
    }
    return p;
}

void HostFsmDestroy(void *p) { free(p); }

void HostFsmUseFaultDetect(HostFsm *p, int enabled)
{
    p->fault_detection = enabled ? 1U : 0U;
    FaultDetect_Init(&p->fault);
}

void HostFsmSetAutoStep(HostFsm *p, int enabled)
{
    p->auto_step = enabled ? 1U : 0U;
    StepDetect_Init(&p->step_detect);
}

void HostFsmSetCrossBankDetect(HostFsm *p, int enabled)
{
    p->cross_bank_detect = enabled ? 1U : 0U;
}

void HostFsmSetOffsetAngle(HostFsm *p, float angle)
{
    if (p != 0) p->offset_angle = isfinite(angle) ? angle : 0.0f;
}

void HostFsmSetLegTargetMm(HostFsm *p, int mm)
{
    if (p == 0) return;
    if (mm < 0) mm = 0;
    if (mm > 1000) mm = 1000;
    p->leg_target_mm = (uint16_t)mm;
}

void HostFsmRequestStep(HostFsm *p)
{
    if (p != 0) FsmCore_RequestStep(&p->fsm);
}

/* Deterministic slip-trust injection for host unit tests; 0 returns to real estimator. */
void HostFsmSetBodySupport(HostFsm *p, int supported)
{
    if (p != 0)
        p->body_support = supported ? 1U : 0U;
}

void HostFsmSetSlipOverride(HostFsm *p, int enabled, float trust, float warmup)
{
    p->slip_override = enabled ? 1U : 0U;
    if (p->slip_override) {
        if (!isfinite(trust)) trust = 1.0f;
        if (trust < 0.0f) trust = 0.0f;
        if (trust > 1.0f) trust = 1.0f;
        if (!isfinite(warmup) || warmup < 0.0f) warmup = 0.0f;
        p->estimator.trust = trust;
        p->estimator.slip.warmup_t = warmup;
        p->estimator.slip.ready = 1;
        p->estimator.slip.wheel[0].ready = 1;
        p->estimator.slip.wheel[1].ready = 1;
        p->estimator.valid = warmup >= 0.15f ? 1U : 0U;
    }
}

void HostFsmHeight(HostFsm *p, float height, int initialize)
{
    StandupHandover_SetHeightTarget(&p->handover, height);
    if (initialize) {
        for (int i=0; i<2; ++i) {
            p->handover.height_ref[i] = p->handover.height_target;
            p->handover.height_rate[i] = 0.0f;
            p->ctx.ref.leg_len[i] = p->handover.height_target;
        }
    }
}

void HostFsmObserve(HostFsm *p, const ChassisState_t *st, const float lengths[2],
                    const float q[4], const float qd[4])
{
    p->ctx.state = *st;
    p->ctx.state.s -= p->position_origin;
    p->estimator.position = p->ctx.state.s;
    memcpy(p->estimator.joints.q_active, q, sizeof(p->estimator.joints.q_active));
    memcpy(p->estimator.joints.q_rate_active, qd, sizeof(p->estimator.joints.q_rate_active));
    for (int i=0; i<2; ++i) {
        int f = i == LEG_SIDE_RIGHT ? 0 : 2;
        LegState_t *l = &p->estimator.joints.leg[i];
        float unused_swing_rate;
        l->length = lengths[i];
        l->swing = st->theta_l[i];
        l->swing_dot = st->theta_l_dot[i];
        l->valid = 1;
        if (CHASSIS_RECOVERY_FALL_SEQ && p->ctx.mode == CHASSIS_MODE_RECOVERY) {
            LegVirtual_t v;
            LegKinematics_ForwardRotary(i,q[f],q[f+1],&v);
            l->length_dot = v.jacobian[0][0]*qd[f] + v.jacobian[0][1]*qd[f+1];
        } else {
            LegKinematics_Velocity(i,q[f],q[f+1],qd[f],qd[f+1],
                                   &l->length_dot,&unused_swing_rate);
        }
        p->ctx.sensor.leg_len[i] = l->length;
        p->observation.length[i] = l->length;
        p->observation.swing[i] = l->swing;
        p->observation.swing_rate[i] = l->swing_dot;
        p->observation.on_ground[i] = p->detect.on_ground[i];
    }
    p->observation.pitch = st->theta_b;
    p->observation.pitch_rate = st->theta_b_dot;
    p->observation.speed = st->s_dot;
    p->leg.body_pitch = st->theta_b;
}

void HostFsmStartHandover(HostFsm *p, const float startup[4])
{
    StandupHandover_Reset(&p->handover);
    StandupHandover_Start(&p->handover, &p->observation, startup);
}

void HostFsmSupport(HostFsm *p, const float force[2])
{
    memcpy(p->estimator.support.force, force, sizeof(p->estimator.support.force));
    memcpy(p->observation.support, force, sizeof(p->observation.support));
    p->estimator.support.valid = p->observation.support_valid = 1;
}

void HostFsmAttitude(HostFsm *p, const float roll_gyro_accel[7], const float wheel[2])
{
    int i, ok = 1;
    p->raw.imu.roll = roll_gyro_accel[0];
    p->raw.imu.tilt_valid = 1U;
    memcpy(p->raw.imu.gyro, roll_gyro_accel+1, sizeof(p->raw.imu.gyro));
    memcpy(p->raw.imu.accel_b, roll_gyro_accel+4, sizeof(p->raw.imu.accel_b));
    p->raw.imu.pitch = -p->ctx.state.theta_b;
    p->raw.imu.yaw = p->ctx.state.phi;
    /* 与 chassis_estimate.c 一致: FSM 的架空/倒姿判据读 ctx.sensor. */
    p->ctx.sensor.roll = p->raw.imu.roll;
    p->ctx.sensor.pitch = p->raw.imu.pitch;
    memcpy(p->raw.wheel_omega, wheel, sizeof(p->raw.wheel_omega));
    p->observation.roll = p->raw.imu.roll;
    for (i = 0; i < 3; ++i)
        if (!isfinite(p->raw.imu.gyro[i]) || !isfinite(p->raw.imu.accel_b[i]))
            ok = 0;
    if (!isfinite(p->raw.imu.roll) || !isfinite(p->raw.imu.pitch) ||
        !isfinite(p->raw.imu.yaw) || !isfinite(wheel[0]) || !isfinite(wheel[1]))
        ok = 0;
    p->slip_inputs_ready = ok ? 1U : 0U;
}

/* Mirror ChassisEstimate: wheel odometry + slip observer from ideal sensors. */
static void host_update_slip(HostFsm *p, float dt)
{
    IMUState_t imu;
    float cp, sp, sr, cr, ax, ay, az;
    if (p->slip_override || !p->slip_inputs_ready)
        return;
    if (!p->estimator.joints.leg[0].valid ||
        !p->estimator.joints.leg[1].valid)
        return;
    imu = p->raw.imu;
    cp = cosf(imu.pitch); sp = sinf(imu.pitch);
    sr = sinf(imu.roll);  cr = cosf(imu.roll);
    ax = imu.accel_b[0]; ay = imu.accel_b[1]; az = imu.accel_b[2];
    imu.accel_n[0] = cp * ax + sp * sr * ay + sp * cr * az;
    imu.accel_n[2] = -sp * ax + cp * sr * ay + cp * cr * az - 9.81f;
    imu.accel_n[1] = cr * ay - sr * az;
    imu.valid = 1U;
    /* CAD 轮关节 qvel 与固件 raw.wheel_omega 的符号约定相反
     * (WheelOdometry 内部会再乘 WHEEL_DIR_SIGN_LEFT/RIGHT)。 */
    {
        float wheel_omega[2] = {-p->raw.wheel_omega[0],
                                -p->raw.wheel_omega[1]};
        WheelOdometry_Update(&p->estimator.joints, wheel_omega,
                             &imu, dt, &p->estimator.odom);
    }
    SlipObserver_Step(&p->estimator.slip,
                      p->estimator.odom.left, p->estimator.odom.right,
                      p->estimator.odom.ax, p->estimator.odom.ay,
                      imu.yaw, p->estimator.odom.lateral,
                      p->estimator.odom.valid, dt);
    p->estimator.trust = SlipObserver_Trust(&p->estimator.slip);
    p->estimator.valid = p->estimator.odom.valid;
}

void HostFsmTiltValid(HostFsm *p, int valid) { p->raw.imu.tilt_valid = valid ? 1U : 0U; }

void HostFsmUp(HostFsm *p, const float up[3])
{
    memcpy(p->raw.imu.up_b, up, sizeof(p->raw.imu.up_b));
}


void HostFsmEvents(HostFsm *p, int left_ground, int right_ground,
                   int flight, int step, int recovery, int estop, int jump)
{
    p->detect.on_ground[0] = left_ground;
    p->detect.on_ground[1] = right_ground;
    p->detect.need_flight = flight;
    p->detect.need_step = step;
    p->detect.need_jump = jump;
    p->detect.jump_allowed = jump;
    p->detect.step_allowed = 1;
    if (recovery) FsmCore_RequestRecovery(&p->fsm);
    FsmCore_RequestEstop(&p->fsm, estop);
}

void HostFsmFeedCom(void *ptr, const float force_l[2], const float moment[2],
                    const float accel_n[3], float trust)
{
    HostFsm *p = (HostFsm *)ptr;
    if (!p || !force_l || !moment || !accel_n)
        return;
    for (int i = 0; i < 2; ++i) {
        p->estimator.joints.leg[i].force_l = force_l[i];
        p->estimator.joints.leg[i].moment_theta = moment[i];
        p->estimator.joints.leg[i].valid = 1U;
    }
    for (int i = 0; i < 3; ++i)
        p->raw.imu.accel_n[i] = accel_n[i];
    p->raw.imu.valid = 1U;
    if (!isfinite(trust)) trust = 0.95f;
    ComObserver_Update(&p->estimator.com, &p->ctx.state, &p->estimator.joints,
                       &p->estimator.support, &p->raw.imu, trust, 0.001f);
}

static void snapshot(HostFsm *p, HostFsmResult *r)
{
    r->reference = p->ctx.ref;
    r->output_valid = 0;
    if (p->ctx.mode == CHASSIS_MODE_MATURE) r->output_valid = p->fsm.mature.output_valid;
    if (p->ctx.mode == CHASSIS_MODE_FLIGHT) r->output_valid = p->fsm.flight.output_valid;
    if (p->ctx.mode == CHASSIS_MODE_STEP) r->output_valid = p->fsm.step.output_valid;
    if (p->ctx.mode == CHASSIS_MODE_JUMP) r->output_valid = p->fsm.jump.output_valid;
    if (p->ctx.mode == CHASSIS_MODE_RECOVERY) r->output_valid = p->fsm.recovery.output_valid;
    memset(&r->output, 0, sizeof(r->output));
    memset(r->force, 0, sizeof(r->force));
    memset(r->gas_force, 0, sizeof(r->gas_force));
    if (r->output_valid && !p->hard_stop && !p->fsm.estop) {
        r->output = p->ctx.mode == CHASSIS_MODE_RECOVERY ? p->ctx.input : p->output;
        memcpy(r->force, p->leg.force, sizeof(r->force));
        memcpy(r->gas_force, p->leg.gas_force, sizeof(r->gas_force));
    }
    memset(r->joint_tau, 0, sizeof(r->joint_tau));
    r->joint_tau_valid = ((p->ctx.mode == CHASSIS_MODE_RECOVERY &&
                           p->fsm.recovery.joint_tau_valid) ||
                          (p->ctx.mode == CHASSIS_MODE_JUMP &&
                           p->fsm.jump.joint_tau_valid)) &&
                         r->output_valid && !p->hard_stop && !p->fsm.estop;
    if (r->joint_tau_valid) {
        const volatile float *src = (p->ctx.mode == CHASSIS_MODE_JUMP)
            ? p->fsm.jump.joint_tau : p->fsm.recovery.joint_tau;
        for (int j = 0; j < 4; ++j) r->joint_tau[j] = src[j];
    }
    memcpy(r->raw_output, p->balance.u, sizeof(r->raw_output));
    r->command[0] = p->ctx.command.speed;
    r->command[1] = p->ctx.command.yaw_rate;
    memcpy(r->recovery_start_length, p->fsm.recovery.start_len, sizeof(r->recovery_start_length));
    r->recovery_time = p->fsm.recovery.total_time;
    r->recovery_t0 = p->fsm.recovery.t0;
    r->recovery_phase = p->fsm.recovery.phase;
    r->feedback_authority = StandupHandover_FeedbackAuthority(&p->handover);
    r->handover_alpha = p->handover.alpha;
    r->exit_bits = p->fsm.recovery.exit_bits;
    r->liftoff_conf = p->liftoff_conf;
    r->liftoff = p->detect.liftoff;
    r->slip_trust = p->estimator.trust;
    r->slip_track_scale = p->balance.track_scale;
    r->slip_active = (uint32_t)p->estimator.slip.active |
                     ((uint32_t)p->estimator.slip.linear_active << 1);
    r->com_mass = p->estimator.com.mass;
    r->com_x = p->estimator.com.x_com;
    r->com_y = p->estimator.com.y_com;
    r->com_pitch_trim = p->estimator.com.pitch_trim;
    r->com_swing_trim = p->estimator.com.swing_trim;
    r->com_force_diff = p->estimator.com.leg_force_diff;
    r->com_confidence = p->estimator.com.confidence;
    r->com_valid = p->estimator.com.valid;
    r->mode = p->ctx.mode;
    r->armed_mask = p->fsm.mature.io.armed | (p->fsm.recovery.io.armed << 1) |
                   (p->fsm.flight.io.armed << 2) | (p->fsm.step.io.armed << 3);
    r->hard_stop = p->hard_stop;
    r->overtime = p->fsm.overtime;
}

void HostFsmStep(HostFsm *p, float speed, float yaw_rate, int work_mode,
                 int enabled, float dt, HostFsmResult *r)
{
    p->ctx.command.speed = speed;
    p->ctx.command.yaw_rate = yaw_rate;
    /* Swap singleton work-mode state so independent host fixtures can coexist. */
    chassis_work_mode = p->work;
    chassis_work_mode.request = (ChassisWorkMode_e)work_mode;
    WorkMode_Update(&p->ctx, p->offset_angle, yaw_rate, dt);
    p->work = chassis_work_mode;
    if (p->fault_detection && (p->tick % 5U) == 0U)
        FaultDetect_Update(&p->fault,&p->ctx.state,&p->estimator.joints,
            &p->raw.imu,&p->ctx.input,(uint8_t)p->ctx.mode,0.005f,&p->detect);
    /* 50 Hz 离地 KNN: 与 chassis.c 相同特征和节拍; 输入取上一控制拍的
     * 实际虚拟输入 (Recovery 写 ctx.input, 其余模式写 virtual_input)。 */
    if (p->tick >= 20U && (p->tick % 20U) == 0U && !p->body_support)
    {
        const ChassisVirtualInput_t *u =
            (p->ctx.mode == CHASSIS_MODE_RECOVERY) ? &p->ctx.input : &p->output;
        float feat[LIFTOFF_KNN_FEATURES];
        feat[0] = p->ctx.state.theta_b;
        feat[1] = p->ctx.state.theta_b_dot;
        feat[2] = p->ctx.state.s_dot;
        feat[3] = p->leg.force[LEG_SIDE_LEFT];
        feat[4] = p->leg.force[LEG_SIDE_RIGHT];
        feat[5] = u->wheel_torque[0];
        feat[6] = u->wheel_torque[1];
        feat[7] = u->leg_torque[0];
        feat[8] = u->leg_torque[1];
        feat[9] = 0.5f * (p->estimator.joints.leg[0].length +
                          p->estimator.joints.leg[1].length);
        feat[10] = p->estimator.support.force[LEG_SIDE_LEFT];
        feat[11] = p->estimator.support.force[LEG_SIDE_RIGHT];
        p->liftoff_conf = LiftoffKnn_Confidence(feat);
        {
            const float static_leg_load =
                (MODEL_M_LEG_L + MODEL_M_WHEEL + 0.5f * MODEL_M_BODY) * 9.81f;
            const float low =
                LIFTOFF_KNN_SUPPORT_GATE_RATIO * static_leg_load;
            const uint8_t support_low =
                (p->estimator.support.valid &&
                 p->estimator.support.force[0] < low &&
                 p->estimator.support.force[1] < low) ? 1U : 0U;
            if (LiftoffKnn_Detect(feat) && support_low)
            {
                if (p->liftoff_streak < LIFTOFF_KNN_CONFIRM_SAMPLES)
                    p->liftoff_streak++;
            }
            else
            {
                p->liftoff_streak = 0U;
            }
        }
        p->detect.liftoff =
            (p->liftoff_streak >= LIFTOFF_KNN_CONFIRM_SAMPLES) ? 1U : 0U;
    }
    else if (p->body_support)
    {
        p->liftoff_streak = 0U;
        p->detect.liftoff = 0U;
    }
    if (p->auto_step && (p->tick % 5U) == 0U)
    {
        float l0 = p->estimator.joints.leg[0].length;
        float l1 = p->estimator.joints.leg[1].length;
        float t0 = p->estimator.joints.leg[0].swing;
        float t1 = p->estimator.joints.leg[1].swing;
        float h_chassis = 0.5f * (l0 * cosf(t0) + l1 * cosf(t1)) + MODEL_R_WHEEL;
        uint8_t allowed = (enabled && !p->hard_stop && !p->fsm.estop &&
                           p->fsm.mature.io.armed) ? 1U : 0U;
        StepDetect_Update(&p->step_detect, &p->ctx.state,
                          &p->estimator.joints, p->ctx.command.speed,
                          h_chassis, allowed, (uint8_t)p->ctx.mode, 0.005f,
                          &p->detect);
    }
    p->ctx.detect = p->detect;
    FsmCore_SetControlEnabled(&p->fsm, enabled && !p->hard_stop && !p->fsm.estop,
                              p->tick, p->now_ms);
    if (p->fsm.mature.io.armed && (p->ctx.mode == CHASSIS_MODE_MATURE ||
                                  p->ctx.mode == CHASSIS_MODE_RECOVERY))
        StandupHandover_Observe(&p->handover, &p->observation,
            (0.5f * MODEL_M_BODY + MODEL_M_LEG_L + MODEL_M_WHEEL) * 9.81f, dt);
    host_update_slip(p, dt);
    if (p->cross_bank_detect && (p->tick % 5U) == 0U)
    {
        uint8_t allowed = (enabled && !p->hard_stop && !p->fsm.estop &&
                           p->fsm.mode_time > 0.10f &&
                           fabsf(p->ctx.command.speed) > 0.05f) ? 1U : 0U;
        CrossBank_Update(&p->cross_bank, &p->ctx.state,
                         &p->estimator.joints, &p->estimator.odom,
                         (uint8_t)p->ctx.mode, allowed, 0.005f,
                         &p->detect);
        p->ctx.detect = p->detect;
    }
    float position_before_return = p->ctx.state.s;
    const uint8_t was_mature = p->ctx.mode == CHASSIS_MODE_MATURE;
    const uint8_t was_init = p->fsm.mature.phase == FSM_MATURE_INIT;
    FsmCore_Step(&p->fsm, &p->ctx, &p->detect, 1, dt, p->now_ms);
    if (p->ctx.mode == CHASSIS_MODE_MATURE &&
        p->fsm.mature.phase == FSM_MATURE_CTRL && (!was_mature || was_init))
        p->position_origin += position_before_return - p->ctx.state.s;
    p->work = chassis_work_mode; /* Include a Return resetting mode/request/history. */
    snapshot(p, r);
    p->tick++;
    p->now_ms += (uint32_t)(dt * 1000.0f + 0.5f);
}
