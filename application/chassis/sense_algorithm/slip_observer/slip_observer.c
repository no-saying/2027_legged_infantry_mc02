/**
 * @file slip_observer.c
 * @brief 轮速/惯性速度一致性观测 (移植 ZZU slip_observer.h)
 */
#include "slip_observer.h"
#include <math.h>
#include <string.h>

static void wheel_mismatch_step(WheelMismatch *w, float error, int valid, float dt)
{
    float derivative, evidence, delay;

    w->valid = valid && isfinite(error) && isfinite(dt) && dt > 0.0f;
    if (!w->valid)
    {
        w->ready = w->raw = 0;
        w->enter_t = w->exit_t = 0.0f;
        w->acceleration_error = 0.0f;
        w->trust = 0.0f;
        return;
    }

    derivative = w->ready ? (error - w->error) / dt : 0.0f;
    w->acceleration_error += dt / (0.020f + dt) * (derivative - w->acceleration_error);
    w->error = error;
    w->ready = 1;
    w->raw = fabsf(error) > WHEEL_OBSTACLE_V_ENTER ||
             (fabsf(error) > WHEEL_OBSTACLE_V_MIN &&
              fabsf(w->acceleration_error) > WHEEL_OBSTACLE_A_ENTER);

    if (w->raw)
    {
        w->exit_t = 0.0f;
        w->enter_t += dt;
        delay = fabsf(error) > SIMPLE_SLIP_FAST_V ? SIMPLE_SLIP_FAST_T
                                                   : WHEEL_OBSTACLE_ENTER_T;
        if (w->enter_t >= delay)
            w->active = 1;
    }
    else
    {
        w->enter_t = 0.0f;
        if (fabsf(error) < WHEEL_OBSTACLE_V_EXIT)
            w->exit_t += dt;
        else
            w->exit_t = 0.0f;
        if (w->exit_t >= WHEEL_OBSTACLE_EXIT_T)
            w->active = 0;
    }

    evidence = fmaxf(0.0f, fminf(1.0f,
        (fabsf(error) - WHEEL_OBSTACLE_V_EXIT) /
        (WHEEL_OBSTACLE_V_ENTER - WHEEL_OBSTACLE_V_EXIT)));
    if (w->raw || w->active)
        evidence = 1.0f;
    w->score += dt / (0.025f + dt) * (evidence - w->score);
    w->trust = 1.0f - w->score;
}

void SlipObserver_Reset(SlipObserver *s)
{
    if (s != 0)
        memset(s, 0, sizeof(*s));
}

float SlipObserver_Step(SlipObserver *s, float left, float right,
                        float ax, float ay, float yaw, float lateral_ref,
                        int valid, float dt)
{
    float c, n, v, alpha, common, wheel_error, acceleration_error;
    float enter_time, gain, tx, ty, speed;
    float error_prev;
    int linear_raw, i;

    if (s == 0)
        return 0.0f;

    c = cosf(yaw);
    n = sinf(yaw);
    if (!isfinite(dt) || dt <= 0.0f)
    {
        for (i = 0; i < 2; i++)
            wheel_mismatch_step(&s->wheel[i], 0.0f, 0, dt);
        s->raw = 0;
        return isfinite(yaw) ? c * s->vx + n * s->vy : 0.0f;
    }
    if (!isfinite(left) || !isfinite(right) || !isfinite(ax) ||
        !isfinite(ay) || !isfinite(yaw) || !isfinite(lateral_ref))
    {
        for (i = 0; i < 2; i++)
            wheel_mismatch_step(&s->wheel[i], 0.0f, 0, dt);
        s->raw = 0;
        return isfinite(yaw) ? c * s->vx + n * s->vy : 0.0f;
    }
    if (!valid && !s->ready)
    {
        for (i = 0; i < 2; i++)
            wheel_mismatch_step(&s->wheel[i], 0.0f, 0, dt);
        return 0.5f * (left + right);
    }

    if (!s->ready)
    {
        s->left = left;
        s->right = right;
        v = 0.5f * (left + right);
        s->vx = c * v - n * lateral_ref;
        s->vy = n * v + c * lateral_ref;
        s->ready = 1;
    }

    alpha = dt / (0.040f + dt);
    s->ax += alpha * (c * ax - n * ay - s->ax);
    s->ay += alpha * (n * ax + c * ay - s->ay);
    s->vx += s->ax * dt;
    s->vy += s->ay * dt;
    v = c * s->vx + n * s->vy;

    if (!valid)
    {
        s->raw = 0;
        s->enter_t = 0.0f;
        s->linear_enter_t = 0.0f;
        for (i = 0; i < 2; i++)
            wheel_mismatch_step(&s->wheel[i], 0.0f, 0, dt);
        if (s->linear_active)
            s->age += dt;
        return v;
    }

    s->left += alpha * (left - s->left);
    s->right += alpha * (right - s->right);
    common = 0.5f * (s->left + s->right);
    s->velocity_error = common - v;
    s->yaw_error = 0.5f * (s->left - s->right);

    if (s->warmup_t < 0.15f)
    {
        for (i = 0; i < 2; i++)
            wheel_mismatch_step(&s->wheel[i], 0.0f, 0, dt);
        s->warmup_t += dt;
        gain = dt / (0.020f + dt);
        s->vx += gain * (c * common - n * lateral_ref - s->vx);
        s->vy += gain * (n * common + c * lateral_ref - s->vy);
        return c * s->vx + n * s->vy;
    }

    wheel_mismatch_step(&s->wheel[0], s->velocity_error + s->yaw_error, 1, dt);
    wheel_mismatch_step(&s->wheel[1], s->velocity_error - s->yaw_error, 1, dt);

    error_prev = s->error_slow;
    s->error_slow += dt / (0.080f + dt) * (s->velocity_error - s->error_slow);
    acceleration_error = (s->error_slow - error_prev) / dt;

    if (s->linear_active && s->age > SIMPLE_SLIP_IMU_HORIZON &&
        fabsf(acceleration_error) < 0.8f && fabsf(s->yaw_error) < 0.12f)
        s->grip_t += dt;
    else
        s->grip_t = 0.0f;

    if (s->grip_t > 0.20f)
    {
        s->vx = c * common - n * lateral_ref;
        s->vy = n * common + c * lateral_ref;
        s->velocity_error = s->error_slow = 0.0f;
        s->linear_active = s->active = 0;
        s->enter_t = s->linear_enter_t = s->exit_t = s->linear_exit_t = 0.0f;
        s->age = s->grip_t = 0.0f;
        for (i = 0; i < 2; i++)
        {
            memset(&s->wheel[i], 0, sizeof(s->wheel[i]));
            s->wheel[i].error = (i ? -1.0f : 1.0f) * s->yaw_error;
            s->wheel[i].ready = 1;
        }
    }

    wheel_error = fmaxf(fabsf(s->velocity_error + s->yaw_error),
                        fabsf(s->velocity_error - s->yaw_error));
    linear_raw = fabsf(s->velocity_error) > SIMPLE_SLIP_V_ENTER ||
                 (fabsf(acceleration_error) > SIMPLE_SLIP_A_ENTER &&
                  fabsf(s->velocity_error) > 0.08f);
    s->raw = linear_raw ||
             fabsf(s->yaw_error) > SIMPLE_SLIP_YAW_V_ENTER ||
             wheel_error > SIMPLE_SLIP_WHEEL_V_ENTER;
    s->raw |= s->wheel[0].raw || s->wheel[1].raw;

    if (s->raw)
    {
        s->enter_t += dt;
        s->exit_t = 0.0f;
        enter_time = wheel_error > SIMPLE_SLIP_FAST_V ? SIMPLE_SLIP_FAST_T
                                                       : SIMPLE_SLIP_ENTER_T;
        if (s->enter_t >= enter_time)
            s->active = 1;
    }
    else
    {
        s->enter_t = 0.0f;
        s->exit_t += dt;
        if (s->exit_t >= SIMPLE_SLIP_EXIT_T)
            s->active = 0;
    }

    if (linear_raw)
    {
        s->linear_enter_t += dt;
        s->linear_exit_t = 0.0f;
        enter_time = fabsf(s->velocity_error) > SIMPLE_SLIP_FAST_V
                         ? SIMPLE_SLIP_FAST_T : SIMPLE_SLIP_ENTER_T;
        if (s->linear_enter_t >= enter_time)
            s->linear_active = 1;
    }
    else
    {
        s->linear_enter_t = 0.0f;
        s->linear_exit_t += dt;
        if (s->linear_exit_t >= SIMPLE_SLIP_EXIT_T)
            s->linear_active = 0;
    }
    s->active |= s->wheel[0].active || s->wheel[1].active;
    if ((s->wheel[0].active || s->wheel[1].active) &&
        fabsf(s->velocity_error) > SIMPLE_SLIP_V_ENTER)
        s->linear_active = 1;
    if (s->linear_active)
        s->age += dt;
    else
        s->age = 0.0f;

    /* 只在阈值以下重新锚定; 惯性滑行超时后有限回拉 */
    gain = (!s->active && !s->raw &&
            fabsf(s->velocity_error) <= SIMPLE_SLIP_V_ENTER)
               ? dt / (0.20f + dt) : 0.0f;
    if (s->age > SIMPLE_SLIP_IMU_HORIZON)
        gain = dt / (2.0f + dt);
    tx = c * common - n * lateral_ref;
    ty = n * common + c * lateral_ref;
    if (s->wheel[0].active != s->wheel[1].active)
    {
        float healthy = s->wheel[0].active ? s->right : s->left;
        if (!s->wheel[s->wheel[0].active ? 1 : 0].raw)
        {
            gain = dt / (0.040f + dt);
            tx = c * healthy - n * lateral_ref;
            ty = n * healthy + c * lateral_ref;
        }
    }
    s->vx += gain * (tx - s->vx);
    s->vy += gain * (ty - s->vy);
    speed = hypotf(s->vx, s->vy);
    if (speed > 5.0f)
    {
        s->vx *= 5.0f / speed;
        s->vy *= 5.0f / speed;
    }
    return c * s->vx + n * s->vy;
}

float SlipObserver_Trust(const SlipObserver *s)
{
    if (s == 0)
        return 0.0f;
    return fminf(s->wheel[0].trust, s->wheel[1].trust);
}

float SlipObserver_CompensatedWheelSpeed(const SlipObserver *s,
                                         float left, float right,
                                         float *trust_out)
{
    float w0, w1, sum;
    if (trust_out != 0)
        *trust_out = 0.0f;
    if (s == 0 || !isfinite(left) || !isfinite(right))
        return 0.0f;

    /* 每轮独立权重: 确认打滑(active)直接剔除; 刚开始失配(raw)先降权到 25%,
     * 避免单轮压弹丸/凸起瞬间把坏轮混进平均值. */
    w0 = s->wheel[0].valid ? s->wheel[0].trust : 0.0f;
    w1 = s->wheel[1].valid ? s->wheel[1].trust : 0.0f;
    if (s->wheel[0].active)
        w0 = 0.0f;
    else if (s->wheel[0].raw)
        w0 *= 0.25f;
    if (s->wheel[1].active)
        w1 = 0.0f;
    else if (s->wheel[1].raw)
        w1 *= 0.25f;
    if (!isfinite(w0) || w0 < 0.0f)
        w0 = 0.0f;
    if (!isfinite(w1) || w1 < 0.0f)
        w1 = 0.0f;
    if (w0 > 1.0f)
        w0 = 1.0f;
    if (w1 > 1.0f)
        w1 = 1.0f;
    sum = w0 + w1;
    if (sum <= 1.0e-4f)
    {
        /* 两轮都被判打滑: 不提供轮速观测, 让 SpeedKF 用 IMU 加速度预测. */
        if (trust_out != 0)
            *trust_out = 0.0f;
        return 0.5f * (left + right);
    }
    if (trust_out != 0)
        *trust_out = fmaxf(w0, w1);
    return (w0 * left + w1 * right) / sum;
}
