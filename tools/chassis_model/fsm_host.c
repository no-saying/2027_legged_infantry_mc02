/* Host boundary only: all state transitions and control laws link firmware C.
 * Sensors/clock are supplied by the test. Hardware output uses output_host.py.
 */
#include <stdlib.h>
#include <string.h>
#include "fsm_core.h"
#include "work_mode.h"
#include "leg_kinematics.h"
#include "model_generated.h"
#include "fault_detect.h"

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
} HostFsm;

typedef struct {
    ChassisRef_t reference;
    ChassisVirtualInput_t output;
    float force[2], raw_output[4], command[2];
    float recovery_start_length[2], recovery_time, feedback_authority;
    float handover_alpha;
    uint32_t mode, recovery_phase, recovery_t0, armed_mask;
    uint32_t output_valid, hard_stop, overtime;
} HostFsmResult;

size_t HostFsmResultSize(void) { return sizeof(HostFsmResult); }

void HostFsmBalanceDebug(HostFsm *p, float K[40], float err[10], float ud[4], float u[4])
{
    memcpy(K, p->balance.K, sizeof(p->balance.K));
    memcpy(err, p->balance.x_err, sizeof(p->balance.x_err));
    memcpy(ud, p->balance.u_d, sizeof(p->balance.u_d));
    memcpy(u, p->balance.u, sizeof(p->balance.u));
}

void *HostFsmCreate(int mode)
{
    HostFsm *p = calloc(1, sizeof(*p));
    if (!p) return NULL;
    FsmCore_Init(&p->fsm);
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
        .dbg_v_ground=&p->v_ground, .dbg_v_body=&p->v_body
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
        .leg_ctrl=&p->leg, .virtual_input=&p->output
    };
    FsmMature_Bind(&p->fsm.mature, &mature);
    FsmRecovery_Bind(&p->fsm.recovery, &recovery);
    FsmFlight_Bind(&p->fsm.flight, &flight);
    FsmStep_Bind(&p->fsm.step, &step);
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
    p->raw.imu.roll = roll_gyro_accel[0];
    p->raw.imu.tilt_valid = 1U;
    memcpy(p->raw.imu.gyro, roll_gyro_accel+1, sizeof(p->raw.imu.gyro));
    memcpy(p->raw.imu.accel_b, roll_gyro_accel+4, sizeof(p->raw.imu.accel_b));
    p->raw.imu.pitch = -p->ctx.state.theta_b;
    p->raw.imu.yaw = p->ctx.state.phi;
    memcpy(p->raw.wheel_omega, wheel, sizeof(p->raw.wheel_omega));
    p->observation.roll = p->raw.imu.roll;
}

void HostFsmTiltValid(HostFsm *p, int valid) { p->raw.imu.tilt_valid = valid ? 1U : 0U; }


void HostFsmEvents(HostFsm *p, int left_ground, int right_ground,
                   int flight, int step, int recovery, int estop)
{
    p->detect.on_ground[0] = left_ground;
    p->detect.on_ground[1] = right_ground;
    p->detect.need_flight = flight;
    p->detect.need_step = step;
    p->detect.step_allowed = 1;
    if (recovery) FsmCore_RequestRecovery(&p->fsm);
    FsmCore_RequestEstop(&p->fsm, estop);
}

static void snapshot(HostFsm *p, HostFsmResult *r)
{
    r->reference = p->ctx.ref;
    r->output_valid = 0;
    if (p->ctx.mode == CHASSIS_MODE_MATURE) r->output_valid = p->fsm.mature.output_valid;
    if (p->ctx.mode == CHASSIS_MODE_FLIGHT) r->output_valid = p->fsm.flight.output_valid;
    if (p->ctx.mode == CHASSIS_MODE_STEP) r->output_valid = p->fsm.step.output_valid;
    if (p->ctx.mode == CHASSIS_MODE_RECOVERY) r->output_valid = p->fsm.recovery.output_valid;
    memset(&r->output, 0, sizeof(r->output));
    memset(r->force, 0, sizeof(r->force));
    if (r->output_valid && !p->hard_stop && !p->fsm.estop) {
        r->output = p->ctx.mode == CHASSIS_MODE_RECOVERY ? p->ctx.input : p->output;
        memcpy(r->force, p->leg.force, sizeof(r->force));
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
    WorkMode_Update(&p->ctx, 0.0f, yaw_rate, dt);
    p->work = chassis_work_mode;
    if (p->fault_detection && (p->tick % 5U) == 0U)
        FaultDetect_Update(&p->fault,&p->ctx.state,&p->estimator.joints,
            &p->raw.imu,&p->ctx.input,(uint8_t)p->ctx.mode,0.005f,&p->detect);
    p->ctx.detect = p->detect;
    FsmCore_SetControlEnabled(&p->fsm, enabled && !p->hard_stop && !p->fsm.estop,
                              p->tick, p->now_ms);
    if (p->fsm.mature.io.armed && (p->ctx.mode == CHASSIS_MODE_MATURE ||
                                  p->ctx.mode == CHASSIS_MODE_RECOVERY))
        StandupHandover_Observe(&p->handover, &p->observation,
            (0.5f * MODEL_M_BODY + MODEL_M_LEG_L + MODEL_M_WHEEL) * 9.81f, dt);
    FsmCore_Step(&p->fsm, &p->ctx, &p->detect, 1, dt, p->now_ms);
    snapshot(p, r);
    p->tick++;
    p->now_ms += (uint32_t)(dt * 1000.0f + 0.5f);
}
