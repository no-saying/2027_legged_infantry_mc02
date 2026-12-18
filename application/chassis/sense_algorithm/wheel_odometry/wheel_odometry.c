/**
 * @file wheel_odometry.c
 * @brief 轮速补偿与腿末端速度实现
 */
#include "wheel_odometry.h"
#include <math.h>

#define WHEEL_RADIUS_DEFAULT 0.0735f
#define HALF_TRACK_DEFAULT   0.2042f
#define COM_HEIGHT_DEFAULT   0.0f

/* 腿运动学奇异区的速度补偿保护 (2026-12-15 实车):
 * 在长腿大摆角 (l≈324mm, theta≈82°) 附近虚拟腿雅可比很敏感, 关节角
 * 0.07rad 的反馈抖动可解算出 ±4.4m/s 的 length_dot; 若直接代入
 * relative 补偿, 静止车会被算出 2.6m/s 的假 s_dot 并触发恢复速度硬停。
 * 这里对 ld/thetadot 限幅, 并在靠近最大腿长/水平摆角时连续降权。 */
#define ODOM_LEG_LEN_DOT_MAX   1.5f   /* m/s */
#define ODOM_LEG_SWING_RATE_MAX 8.0f  /* rad/s */
#define ODOM_ATTEN_LEN_START   0.310f /* m, 超过后开始降权 */
#define ODOM_ATTEN_LEN_END     LEG_KIN_LEN_MAX
#define ODOM_ATTEN_ANG_START   (60.0f * 0.017453292519943295f)
#define ODOM_ATTEN_ANG_END     (85.0f * 0.017453292519943295f)

static WheelOdometryConfig_t cfg;
static float leg_end_prev[2];
static float leg_end_acc[2];
static uint8_t initialized;

static float odom_clamp(float v, float lo, float hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

/* 奇异区连续降权: 正常站姿 (l<0.31, |theta|<60°) = 1;
 * 到最大腿长/近水平摆角 (|theta|>=85°) = 0, 只用轮速与 IMU 旋转项。 */
static float leg_velocity_weight(float l, float th)
{
    float w = 1.0f;
    float a = fabsf(th);
    if (l > ODOM_ATTEN_LEN_START)
    {
        float span = ODOM_ATTEN_LEN_END - ODOM_ATTEN_LEN_START;
        if (span > 1.0e-6f)
            w *= odom_clamp((ODOM_ATTEN_LEN_END - l) / span, 0.0f, 1.0f);
    }
    if (a > ODOM_ATTEN_ANG_START)
    {
        float span = ODOM_ATTEN_ANG_END - ODOM_ATTEN_ANG_START;
        if (span > 1.0e-6f)
            w *= odom_clamp((ODOM_ATTEN_ANG_END - a) / span, 0.0f, 1.0f);
    }
    return w;
}

static void odometry_reset_state(void)
{
    leg_end_prev[0] = leg_end_prev[1] = 0.0f;
    leg_end_acc[0] = leg_end_acc[1] = 0.0f;
}

void WheelOdometry_Init(void)
{
    cfg.wheel_radius = WHEEL_RADIUS_DEFAULT;
    cfg.half_track = HALF_TRACK_DEFAULT;
    cfg.wheel_dir_sign[0] = WHEEL_DIR_SIGN_LEFT;  /* 左轮 = C620 ID2 */
    cfg.wheel_dir_sign[1] = WHEEL_DIR_SIGN_RIGHT; /* 右轮 = C620 ID1 */
    cfg.com_height = COM_HEIGHT_DEFAULT;
    odometry_reset_state();
    initialized = 1U;
}

void WheelOdometry_Reset(void)
{
    odometry_reset_state();
}

void WheelOdometry_Update(const JointState_t *joints, const float wheel_omega[2],
                          const IMUState_t *imu, float dt, WheelOdometry_t *out)
{
    float cp, sp, sr, cr;
    int side;

    if (out == 0)
        return;
    if (!initialized)
        WheelOdometry_Init();
    if (joints == 0 || wheel_omega == 0 || imu == 0)
    {
        out->valid = 0;
        return;
    }
    if (!isfinite(dt) || dt <= 0.0f || dt > 0.05f)
        dt = 0.001f;

    cp = cosf(imu->pitch);
    sp = sinf(imu->pitch);
    cr = cosf(imu->roll);
    sr = sinf(imu->roll);

    out->valid = imu->valid ? 1U : 0U;
    out->ax = imu->accel_n[0];
    out->ay = imu->accel_n[1];
    out->lateral = 0.0f;

    for (side = 0; side < 2; side++)
    {
        const LegState_t *leg = &joints->leg[side];
        float l = leg->length;
        float th = leg->swing;
        float ld = odom_clamp(leg->length_dot,
                              -ODOM_LEG_LEN_DOT_MAX, ODOM_LEG_LEN_DOT_MAX);
        float thd = odom_clamp(leg->swing_dot,
                               -ODOM_LEG_SWING_RATE_MAX, ODOM_LEG_SWING_RATE_MAX);
        float y = (side == 0) ? cfg.half_track : -cfg.half_track; /* y 左正 */
        float x, z, xd, zd;
        float wx = imu->gyro[0];
        float wy = imu->gyro[1];
        float wz = imu->gyro[2];
        float vx, vy, vz, relative, omega, vwheel, term, raw_acc;

        if (!leg->valid || !isfinite(l) || !isfinite(th) ||
            !isfinite(ld) || !isfinite(thd) || l < 0.05f)
        {
            out->valid = 0;
            out->left = out->right = out->forward = 0.0f;
            out->leg_end[side] = 0.0f;
            out->leg_end_acc[side] = 0.0f;
            continue;
        }

        /* 腿运动速度限幅 + 奇异区降权 (只作用于轮心相对机体的运动项,
         * 轮速和 IMU 旋转项不受影响)。 */
        {
            float w = leg_velocity_weight(l, th);
            ld *= w;
            thd *= w;
        }

        /* 轮心相对髋关节 (x 前, z 上) */
        x = -l * sinf(th);
        z = -l * cosf(th);
        xd = -ld * sinf(th) - l * thd * cosf(th);
        zd = ld * cosf(th) - l * thd * sinf(th);

        /* 机体旋转引起的轮心速度 */
        vx = xd + wy * z - wz * y;
        vy = wz * x - wx * z;
        vz = zd + wx * y - wy * x;

        /* 投影到近世界系前向 */
        relative = cp * vx + sp * sr * vy + sp * cr * vz;

        /* 轮子绝对角速度 (前向为正)。
         * 车体速度 = 轮子滚动速度 - 轮心相对机体的速度 (relative):
         * 不打滑时轮心对地速度就等于 R·ω, 而轮心相对机体的运动 (腿伸缩/
         * 摆动 + 机体旋转) 已经包含在滚动里, 必须减掉。
         * 原来写 "+ relative" 等于把腿的运动算两遍: 腿一伸一摆, 静止的车
         * 也会被算出 0.2~0.7 m/s 的假速度, 位置/速度环因此不可用 (实测). */
        omega = wheel_omega[side] * cfg.wheel_dir_sign[side];
        vwheel = cfg.wheel_radius * (omega - wy) - relative;

        if (side == 0)
            out->left = vwheel;
        else
            out->right = vwheel;

        /* PDF 10.2 腿末端速度: 去掉腿伸缩/摆腿与俯仰项 */
        term = ld * sinf(th) + l * thd * cosf(th);
        out->leg_end[side] = vwheel - term - wy * cfg.com_height * cp;

        /* 差分 + 低通 */
        raw_acc = (out->leg_end[side] - leg_end_prev[side]) / dt;
        leg_end_acc[side] += dt / (0.02f + dt) * (raw_acc - leg_end_acc[side]);
        leg_end_prev[side] = out->leg_end[side];
        out->leg_end_acc[side] = leg_end_acc[side];
    }

    out->forward = 0.5f * (out->left + out->right);
    if (!isfinite(out->left) || !isfinite(out->right) ||
        !isfinite(out->ax) || !isfinite(out->ay))
        out->valid = 0;
}
