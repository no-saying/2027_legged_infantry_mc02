/**
 * @file leg_kinematics.c
 * @brief 物理左右分别拟合的二维五次虚拟腿运动学
 */
#include "leg_kinematics.h"
#include "model_generated.h"
#include <math.h>
#include <stddef.h>

/* 2D 五次完全多项式，按总次数递增排列，共 21 项。 */
static void poly2d_eval(const float c[21], float a, float b,
                        float *value, float *da, float *db)
{
    float a2 = a * a, a3 = a2 * a, a4 = a3 * a, a5 = a4 * a;
    float b2 = b * b, b3 = b2 * b, b4 = b3 * b, b5 = b4 * b;

    if (value)
        *value = c[0] + c[1] * a + c[2] * b + c[3] * a2 + c[4] * a * b
               + c[5] * b2 + c[6] * a3 + c[7] * a2 * b
               + c[8] * a * b2 + c[9] * b3 + c[10] * a4
               + c[11] * a3 * b + c[12] * a2 * b2 + c[13] * a * b3
               + c[14] * b4 + c[15] * a5 + c[16] * a4 * b
               + c[17] * a3 * b2 + c[18] * a2 * b3 + c[19] * a * b4
               + c[20] * b5;
    if (da)
        *da = c[1] + 2.0f * c[3] * a + c[4] * b + 3.0f * c[6] * a2
            + 2.0f * c[7] * a * b + c[8] * b2 + 4.0f * c[10] * a3
            + 3.0f * c[11] * a2 * b + 2.0f * c[12] * a * b2
            + c[13] * b3 + 5.0f * c[15] * a4 + 4.0f * c[16] * a3 * b
            + 3.0f * c[17] * a2 * b2 + 2.0f * c[18] * a * b3
            + c[19] * b4;
    if (db)
        *db = c[2] + c[4] * a + 2.0f * c[5] * b + c[7] * a2
            + 2.0f * c[8] * a * b + 3.0f * c[9] * b2 + c[11] * a3
            + 2.0f * c[12] * a2 * b + 3.0f * c[13] * a * b2
            + 4.0f * c[14] * b3 + c[16] * a4 + 2.0f * c[17] * a3 * b
            + 3.0f * c[18] * a2 * b2 + 4.0f * c[19] * a * b3
            + 5.0f * c[20] * b4;
}

static const float *kin_l_coeff(LegSide_e side)
{
    return (side == LEG_SIDE_RIGHT) ? model_kin_l_right : model_kin_l_left;
}

static const float *kin_theta_coeff(LegSide_e side)
{
    return (side == LEG_SIDE_RIGHT) ? model_kin_theta_right : model_kin_theta_left;
}

static float kin_front_nom(LegSide_e side)
{
    return (side == LEG_SIDE_RIGHT) ? MODEL_KIN_FRONT_NOM_RIGHT
                                    : MODEL_KIN_FRONT_NOM_LEFT;
}

static float kin_rear_nom(LegSide_e side)
{
    return (side == LEG_SIDE_RIGHT) ? MODEL_KIN_REAR_NOM_RIGHT
                                    : MODEL_KIN_REAR_NOM_LEFT;
}

static float kin_l_nom(LegSide_e side)
{
    return (side == LEG_SIDE_RIGHT) ? MODEL_KIN_L_NOM_RIGHT
                                    : MODEL_KIN_L_NOM_LEFT;
}

static float kin_theta_nom(LegSide_e side)
{
    return (side == LEG_SIDE_RIGHT) ? MODEL_KIN_THETA_NOM_RIGHT
                                    : MODEL_KIN_THETA_NOM_LEFT;
}

static float nominal_inv_j[2][2][2]; /* [side][row][col] */
static uint8_t nominal_ready[2];

static int invert2(const float j[2][2], float inv[2][2])
{
    float det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
    if (fabsf(det) < 1.0e-9f)
        return -1;
    inv[0][0] = j[1][1] / det;
    inv[0][1] = -j[0][1] / det;
    inv[1][0] = -j[1][0] / det;
    inv[1][1] = j[0][0] / det;
    return 0;
}

void LegKinematics_Init(void)
{
    int s;
    for (s = 0; s < 2; s++)
    {
        LegSide_e side = (LegSide_e)s;
        LegVirtual_t nominal;
        LegKinematics_Forward(side, kin_front_nom(side), kin_rear_nom(side), &nominal);
        nominal_ready[s] = (invert2(nominal.jacobian, nominal_inv_j[s]) == 0) ? 1U : 0U;
    }
}

void LegKinematics_Forward(LegSide_e side, float front, float rear,
                           LegVirtual_t *out)
{
    float l, theta, dl_df, dl_dr, dth_df, dth_dr;

    if (out == NULL)
        return;

    poly2d_eval(kin_l_coeff(side), front, rear, &l, &dl_df, &dl_dr);
    poly2d_eval(kin_theta_coeff(side), front, rear, &theta, &dth_df, &dth_dr);

    out->length = l;
    out->swing = theta;
    out->jacobian[0][0] = dl_df;
    out->jacobian[0][1] = dl_dr;
    out->jacobian[1][0] = dth_df;
    out->jacobian[1][1] = dth_dr;
}

void LegKinematics_ForwardRotary(LegSide_e side, float front, float rear,
                                 LegVirtual_t *out)
{
    float anchor;
    if (out == NULL)
        return;
    /* On this CAD linkage the front coordinate rigidly rotates the complete
     * leg, while the rear coordinate controls its shape. Evaluate the fitted
     * map at a fixed front angle inside its training domain; extend only the
     * exact rigid rotation, not the high-order polynomial. */
    anchor = kin_front_nom(side);
    LegKinematics_Forward(side, anchor, rear, out);
    out->swing += front - anchor;
    out->jacobian[0][0] = 0.0f;
    out->jacobian[1][0] = 1.0f;
}

void LegKinematics_Inverse(LegSide_e side, float length, float swing,
                           float *front, float *rear)
{
    int s = (int)side;
    float qf, qr;
    int iter;

    if (front == NULL || rear == NULL)
        return;

    if (length < LEG_KIN_LEN_MIN)
        length = LEG_KIN_LEN_MIN;
    if (length > LEG_KIN_LEN_MAX)
        length = LEG_KIN_LEN_MAX;

    if (!nominal_ready[s])
        LegKinematics_Init();
    if (!nominal_ready[s])
    {
        *front = kin_front_nom(side);
        *rear = kin_rear_nom(side);
        return;
    }

    /* 名义点线性初值 */
    qf = kin_front_nom(side)
       + nominal_inv_j[s][0][0] * (length - kin_l_nom(side))
       + nominal_inv_j[s][0][1] * (swing - kin_theta_nom(side));
    qr = kin_rear_nom(side)
       + nominal_inv_j[s][1][0] * (length - kin_l_nom(side))
       + nominal_inv_j[s][1][1] * (swing - kin_theta_nom(side));

    /* 牛顿迭代 */
    for (iter = 0; iter < 4; iter++)
    {
        LegVirtual_t kin;
        float inv[2][2];
        float e0, e1, dqf, dqr;

        LegKinematics_Forward(side, qf, qr, &kin);
        if (invert2(kin.jacobian, inv) != 0)
            break;
        e0 = length - kin.length;
        e1 = swing - kin.swing;
        dqf = inv[0][0] * e0 + inv[0][1] * e1;
        dqr = inv[1][0] * e0 + inv[1][1] * e1;
        qf += dqf;
        qr += dqr;
        if (fabsf(dqf) < 1.0e-6f && fabsf(dqr) < 1.0e-6f)
            break;
    }

    *front = qf;
    *rear = qr;
}

void LegKinematics_Velocity(LegSide_e side, float front, float rear,
                            float front_vel, float rear_vel,
                            float *length_dot, float *swing_dot)
{
    LegVirtual_t kin;
    LegKinematics_Forward(side, front, rear, &kin);
    if (length_dot)
        *length_dot = kin.jacobian[0][0] * front_vel + kin.jacobian[0][1] * rear_vel;
    if (swing_dot)
        *swing_dot = kin.jacobian[1][0] * front_vel + kin.jacobian[1][1] * rear_vel;
}

void LegKinematics_JointToVirtual(LegSide_e side, float front, float rear,
                                  float tau_front, float tau_rear,
                                  float *force_l, float *moment_theta)
{
    LegVirtual_t kin;
    float det;

    LegKinematics_Forward(side, front, rear, &kin);

    det = kin.jacobian[0][0] * kin.jacobian[1][1]
        - kin.jacobian[0][1] * kin.jacobian[1][0];
    if (fabsf(det) < 1.0e-7f || kin.length < LEG_KIN_LEN_MIN * 0.5f)
    {
        if (force_l) *force_l = 0.0f;
        if (moment_theta) *moment_theta = 0.0f;
        return;
    }

    /* 极坐标雅可比 J^T 的逆: [F_l, M_theta]^T = (J^T)^-1 * [tau_front, tau_rear]^T */
    if (force_l)
        *force_l = (kin.jacobian[1][1] * tau_front - kin.jacobian[1][0] * tau_rear) / det;
    if (moment_theta)
        *moment_theta = (-kin.jacobian[0][1] * tau_front + kin.jacobian[0][0] * tau_rear) / det;
}

void LegKinematics_VirtualToJoint(LegSide_e side, float front, float rear,
                                  float force_l, float moment_theta,
                                  float *tau_front, float *tau_rear)
{
    LegVirtual_t kin;

    LegKinematics_Forward(side, front, rear, &kin);
    if (kin.length < LEG_KIN_LEN_MIN * 0.5f)
    {
        if (tau_front) *tau_front = 0.0f;
        if (tau_rear) *tau_rear = 0.0f;
        return;
    }

    /* 极坐标雅可比 J^T: tau = J^T * [F_l, M_theta]^T。
     * jacobian[0][*]=∂l/∂q, jacobian[1][*]=∂θ/∂q。 */
    if (tau_front)
        *tau_front = kin.jacobian[0][0] * force_l + kin.jacobian[1][0] * moment_theta;
    if (tau_rear)
        *tau_rear = kin.jacobian[0][1] * force_l + kin.jacobian[1][1] * moment_theta;
}

void LegKinematics_VirtualToJointDecoupled(LegSide_e side, float front, float rear,
                                           float force_l, float moment_theta,
                                           float *tau_front, float *tau_rear)
{
    LegVirtual_t kin;

    LegKinematics_Forward(side, front, rear, &kin);
    if (kin.length < LEG_KIN_LEN_MIN * 0.5f)
    {
        if (tau_front) *tau_front = 0.0f;
        if (tau_rear) *tau_rear = 0.0f;
        return;
    }

    /* 三角解耦: 摆角只走前关节(∂l/∂q_front≈0), 腿长只走后关节。
     * 不再把 0.84·M 的摆矩耦合进后关节, 摆角控制彻底不碰腿长。 */
    if (tau_front)
        *tau_front = kin.jacobian[1][0] * moment_theta;
    if (tau_rear)
        *tau_rear = kin.jacobian[0][1] * force_l;
}
