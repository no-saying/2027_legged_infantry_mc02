/**
 * @file lqr_gain.c
 * @brief 腿长调度 LQR 增益插值
 */
#include "lqr_gain.h"
#include "model_generated.h"
#include "lqr_ident_table.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

void LQRGain_Init(void)
{
    /* K 表为编译期常量, 无需初始化。 */
}

void LQRGain_Get(float leg_len_left, float leg_len_right, float K[4][10])
{
    float length;
    float t;
    int i, j, index = 0;

    if (K == NULL)
        return;
    if (LQR_IDENT_GRID_N <= 0)
    {
        memset(K, 0, sizeof(float) * 40);
        return;
    }
    if (LQR_IDENT_GRID_N == 1)
    {
        memcpy(K, lqr_ident_K[0], sizeof(float) * 40);
        return;
    }

    length = 0.5f * (leg_len_left + leg_len_right);
    if (length <= lqr_ident_grid[0])
        index = 0;
    else if (length >= lqr_ident_grid[LQR_IDENT_GRID_N - 1])
        index = LQR_IDENT_GRID_N - 2;
    else
    {
        for (i = 0; i < LQR_IDENT_GRID_N - 1; i++)
        {
            if (length < lqr_ident_grid[i + 1])
            {
                index = i;
                break;
            }
        }
    }

    {
        float l0 = lqr_ident_grid[index];
        float l1 = lqr_ident_grid[index + 1];
        t = (l1 > l0) ? (length - l0) / (l1 - l0) : 0.0f;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
    }

    for (i = 0; i < 4; i++)
        for (j = 0; j < 10; j++)
            K[i][j] = lqr_ident_K[index][i][j]
                    + t * (lqr_ident_K[index + 1][i][j] - lqr_ident_K[index][i][j]);
}

void LQRUd_Get(float leg_len_left, float leg_len_right, float ud[4])
{
    float length, t;
    int i, index = 0;

    if (ud == NULL)
        return;
    if (LQR_IDENT_GRID_N <= 0)
    {
        for (i = 0; i < 4; i++)
            ud[i] = 0.0f;
        return;
    }
    if (LQR_IDENT_GRID_N == 1)
    {
        for (i = 0; i < 4; i++)
            ud[i] = lqr_ident_ud[0][i];
        return;
    }

    length = 0.5f * (leg_len_left + leg_len_right);
    if (length <= lqr_ident_grid[0])
        index = 0;
    else if (length >= lqr_ident_grid[LQR_IDENT_GRID_N - 1])
        index = LQR_IDENT_GRID_N - 2;
    else
    {
        for (i = 0; i < LQR_IDENT_GRID_N - 1; i++)
        {
            if (length < lqr_ident_grid[i + 1])
            {
                index = i;
                break;
            }
        }
    }

    {
        float l0 = lqr_ident_grid[index];
        float l1 = lqr_ident_grid[index + 1];
        t = (l1 > l0) ? (length - l0) / (l1 - l0) : 0.0f;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
    }

    for (i = 0; i < 4; i++)
        ud[i] = lqr_ident_ud[index][i] + t * (lqr_ident_ud[index + 1][i] - lqr_ident_ud[index][i]);
}

void LQRTrim_Get(float leg_len_left, float leg_len_right,
                 float *pitch_ref, float *swing_ref)
{
    float length, t;
    int index = 0;

    if (pitch_ref == NULL || swing_ref == NULL)
        return;
    if (LQR_IDENT_GRID_N <= 1)
    {
        *pitch_ref = lqr_ident_trim_pitch[0];
        *swing_ref = lqr_ident_trim_swing[0];
        return;
    }

    length = 0.5f * (leg_len_left + leg_len_right);
    if (length <= lqr_ident_grid[0])
        index = 0;
    else if (length >= lqr_ident_grid[LQR_IDENT_GRID_N - 1])
        index = LQR_IDENT_GRID_N - 2;
    else
    {
        int i;
        for (i = 0; i < LQR_IDENT_GRID_N - 1; i++)
        {
            if (length < lqr_ident_grid[i + 1])
            {
                index = i;
                break;
            }
        }
    }

    {
        float l0 = lqr_ident_grid[index];
        float l1 = lqr_ident_grid[index + 1];
        t = (l1 > l0) ? (length - l0) / (l1 - l0) : 0.0f;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
    }
    *pitch_ref = lqr_ident_trim_pitch[index]
               + t * (lqr_ident_trim_pitch[index + 1] - lqr_ident_trim_pitch[index]);
    *swing_ref = lqr_ident_trim_swing[index]
               + t * (lqr_ident_trim_swing[index + 1] - lqr_ident_trim_swing[index]);
}
