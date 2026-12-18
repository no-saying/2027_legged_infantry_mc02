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

void LQRSupport_Get(float leg_len_left, float leg_len_right, float force[2])
{
    (void)leg_len_left;
    (void)leg_len_right;
    if (!force) return;
    force[0] = force[1] = 0.0f;
#if defined(LQR_IDENT_HAS_SUPPORT_TRIM) && LQR_IDENT_HAS_SUPPORT_TRIM
    const float length[2] = {leg_len_left, leg_len_right};
    for (int side = 0; side < 2; ++side) {
        int index = 0;
        float t = 0.0f;
        if (LQR_IDENT_GRID_N > 1) {
            while (index < LQR_IDENT_GRID_N - 2 && length[side] > lqr_ident_grid[index+1]) index++;
            t = (length[side] - lqr_ident_grid[index]) /
                (lqr_ident_grid[index+1] - lqr_ident_grid[index]);
            t = fmaxf(0.0f, fminf(1.0f, t));
        }
        force[side] = lqr_ident_support_force[index][side];
        if (LQR_IDENT_GRID_N > 1)
            force[side] += t * (lqr_ident_support_force[index+1][side] - force[side]);
    }
#endif
}

void LQRTrimLegs_Get(float leg_len_left, float leg_len_right, float swing_ref[2])
{
    if (swing_ref == NULL)
        return;
#if defined(LQR_IDENT_HAS_LEG_TRIMS) && LQR_IDENT_HAS_LEG_TRIMS
    float length = 0.5f * (leg_len_left + leg_len_right);
    float t = 0.0f;
    int index = 0, side;
    if (LQR_IDENT_GRID_N > 1)
    {
        while (index < LQR_IDENT_GRID_N - 2 && length > lqr_ident_grid[index + 1])
            index++;
        t = (length - lqr_ident_grid[index]) /
            (lqr_ident_grid[index + 1] - lqr_ident_grid[index]);
        t = fmaxf(0.0f, fminf(1.0f, t));
    }
    for (side = 0; side < 2; side++)
    {
        swing_ref[side] = lqr_ident_trim_swing_lr[index][side];
        if (LQR_IDENT_GRID_N > 1)
            swing_ref[side] += t * (lqr_ident_trim_swing_lr[index + 1][side] -
                                  lqr_ident_trim_swing_lr[index][side]);
    }
#else
    float pitch, swing;
    LQRTrim_Get(leg_len_left, leg_len_right, &pitch, &swing);
    swing_ref[0] = swing_ref[1] = swing;
#endif
}

#if defined(LQR_IDENT_HAS_LESO) && LQR_IDENT_HAS_LESO
void LQRGain_GetLeso(float leg_len_left, float leg_len_right,
                     float A[10][10], float B[10][4],
                     float Lx[10][10], float Ld[4][10])
{
    float length, t;
    int i, j, index = 0;

    if (A == NULL || B == NULL || Lx == NULL || Ld == NULL)
        return;
    if (LQR_IDENT_GRID_N <= 0)
    {
        memset(A, 0, sizeof(float) * 100);
        memset(B, 0, sizeof(float) * 40);
        memset(Lx, 0, sizeof(float) * 100);
        memset(Ld, 0, sizeof(float) * 40);
        return;
    }
    if (LQR_IDENT_GRID_N == 1)
    {
        memcpy(A, lqr_ident_leso_A[0], sizeof(float) * 100);
        memcpy(B, lqr_ident_leso_B[0], sizeof(float) * 40);
        memcpy(Lx, lqr_ident_leso_Lx[0], sizeof(float) * 100);
        memcpy(Ld, lqr_ident_leso_Ld[0], sizeof(float) * 40);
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

    for (i = 0; i < 10; i++)
        for (j = 0; j < 10; j++)
            A[i][j] = lqr_ident_leso_A[index][i][j] +
                      t * (lqr_ident_leso_A[index + 1][i][j] -
                           lqr_ident_leso_A[index][i][j]);
    for (i = 0; i < 10; i++)
        for (j = 0; j < 4; j++)
            B[i][j] = lqr_ident_leso_B[index][i][j] +
                      t * (lqr_ident_leso_B[index + 1][i][j] -
                           lqr_ident_leso_B[index][i][j]);
    for (i = 0; i < 10; i++)
        for (j = 0; j < 10; j++)
            Lx[i][j] = lqr_ident_leso_Lx[index][i][j] +
                       t * (lqr_ident_leso_Lx[index + 1][i][j] -
                            lqr_ident_leso_Lx[index][i][j]);
    for (i = 0; i < 4; i++)
        for (j = 0; j < 10; j++)
            Ld[i][j] = lqr_ident_leso_Ld[index][i][j] +
                       t * (lqr_ident_leso_Ld[index + 1][i][j] -
                            lqr_ident_leso_Ld[index][i][j]);
}
#endif
