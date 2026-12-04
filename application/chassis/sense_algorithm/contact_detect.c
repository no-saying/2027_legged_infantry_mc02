/**
 * @file contact_detect.c
 * @brief 触地/离地检测
 */
#include "contact_detect.h"
#include "leg_kinematics.h"
#include "model_generated.h"
#include <math.h>

#define OFF_TIME_NORMAL   0.020f
#define OFF_TIME_GYRO     0.100f
#define CONTACT_TIME      0.010f
#define STATIC_LOAD_G     9.81f

/* 逐腿离地系数, 用于补偿装配/弹簧预紧不对称 (PDF 11.1) */
static const float k_low[CHASSIS_LEG_NUM] = {0.2f, 0.2f};

static float static_leg_load(void)
{
    return (MODEL_M_LEG_L + MODEL_M_WHEEL + 0.5f * MODEL_M_BODY) * STATIC_LOAD_G;
}

void ContactDetect_Init(ContactDetect_t *cd)
{
    if (cd == 0)
        return;
    ContactDetect_Reset(cd);
    cd->on_ground[0] = cd->on_ground[1] = 1U;
    cd->initialized = 1U;
}

void ContactDetect_Reset(ContactDetect_t *cd)
{
    if (cd == 0)
        return;
    cd->on_ground[0] = cd->on_ground[1] = 1U;
    cd->off_timer[0] = cd->off_timer[1] = 0.0f;
    cd->contact_timer[0] = cd->contact_timer[1] = 0.0f;
    cd->peak_extension[0] = cd->peak_extension[1] = 0.0f;
}

void ContactDetect_Update(ContactDetect_t *cd, const JointState_t *joints,
                          const SupportForce_t *support, uint8_t enable_contact,
                          uint8_t gyro_mode, float dt, ChassisDetect_t *detect)
{
    const float off_time = gyro_mode ? OFF_TIME_GYRO : OFF_TIME_NORMAL;
    int i;

    if (cd == 0 || joints == 0 || support == 0 || detect == 0)
        return;
    if (!cd->initialized)
        ContactDetect_Init(cd);
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.005f;

    for (i = 0; i < CHASSIS_LEG_NUM; i++)
    {
        const LegState_t *leg = &joints->leg[i];
        float l_dot = leg->length_dot;
        float l = leg->length;
        float threshold = k_low[i] * static_leg_load();

        if (cd->on_ground[i])
        {
            if (support->valid && support->force[i] < threshold)
                cd->off_timer[i] += dt;
            else
                cd->off_timer[i] = 0.0f;

            if (cd->off_timer[i] >= off_time)
            {
                cd->on_ground[i] = 0U;
                cd->off_timer[i] = 0.0f;
                cd->contact_timer[i] = 0.0f;
                cd->peak_extension[i] = fmaxf(0.0f, l_dot);
            }
        }
        else
        {
            int judge_a = (l_dot < -0.05f);
            int judge_b = (l < LEG_KIN_LEN_MAX - 0.03f) &&
                          (cd->peak_extension[i] > 0.10f) &&
                          (cd->peak_extension[i] - l_dot > 0.15f);
            /* 判据 C: 支撑力已经建立(腿在承重) -> 触地。
             * 台架/起身时车体先被托住再被腿顶起, 没有腿长速度反向的特征,
             * 只有判据 A/B 会导致一直判成腾空, 状态机误进 FLIGHT。 */
            int judge_c = (support->valid &&
                           support->force[i] > 0.5f * static_leg_load());

            cd->peak_extension[i] = fmaxf(cd->peak_extension[i], l_dot);

            if (enable_contact && (judge_a || judge_b || judge_c))
                cd->contact_timer[i] += dt;
            else
                cd->contact_timer[i] = 0.0f;

            if (cd->contact_timer[i] >= CONTACT_TIME)
            {
                cd->on_ground[i] = 1U;
                cd->contact_timer[i] = 0.0f;
                cd->off_timer[i] = 0.0f;
                cd->peak_extension[i] = 0.0f;
            }
        }

        detect->on_ground[i] = cd->on_ground[i];
    }

    detect->need_flight = (!detect->on_ground[0] || !detect->on_ground[1]) ? 1U : 0U;
    detect->ltr = support->ltr;
}
