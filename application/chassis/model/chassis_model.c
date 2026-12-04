/**
 * @file chassis_model.c
 * @brief PDF 式 (40)-(63) 的十维串联腿模型实现
 *
 * 矩阵下标约定:
 *   Θ̈ = [θ̈_w,l, θ̈_w,r, θ̈_l,l, θ̈_l,r, θ̈_b]
 *   X  = [s, ṡ, φ, φ̇, θ_l, θ̇_l, θ_r, θ̇_r, θ_b, θ̇_b]
 *   U  = [T_w,l, T_w,r, T_b,l, T_b,r]
 */
#include "chassis_model.h"
#include "leg_geometry.h"
#include "model_generated.h"
#include "chassis_config.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

static ChassisModel_t model;

/* ---------------- 小矩阵工具 ---------------- */

/* Gauss-Jordan 求逆, n <= 5 */
static int invert_square(const float *in, float *out, int n)
{
    float a[5][10];
    int i, j, k, pivot;

    if (in == NULL || out == NULL || n <= 0 || n > 5)
        return -1;

    memset(a, 0, sizeof(a));
    for (i = 0; i < n; i++)
    {
        for (j = 0; j < n; j++)
            a[i][j] = in[i * n + j];
        a[i][n + i] = 1.0f;
    }

    for (k = 0; k < n; k++)
    {
        pivot = k;
        for (i = k + 1; i < n; i++)
            if (fabsf(a[i][k]) > fabsf(a[pivot][k]))
                pivot = i;
        if (fabsf(a[pivot][k]) < 1.0e-9f)
            return -1;

        if (pivot != k)
        {
            float tmp;
            for (j = 0; j < 2 * n; j++)
            {
                tmp = a[k][j];
                a[k][j] = a[pivot][j];
                a[pivot][j] = tmp;
            }
        }

        {
            float inv = 1.0f / a[k][k];
            for (j = 0; j < 2 * n; j++)
                a[k][j] *= inv;
        }

        for (i = 0; i < n; i++)
        {
            float factor;
            if (i == k)
                continue;
            factor = a[i][k];
            if (fabsf(factor) < 1.0e-12f)
                continue;
            for (j = 0; j < 2 * n; j++)
                a[i][j] -= factor * a[k][j];
        }
    }

    for (i = 0; i < n; i++)
        for (j = 0; j < n; j++)
            out[i * n + j] = a[i][n + j];
    return 0;
}

/* 解 A x = b, n <= 5 (A 会被复制, 不修改输入) */
static int solve_square(const float *a_in, const float *b, float *x, int n)
{
    float a[5][6];
    int i, j, k, pivot;

    if (a_in == NULL || b == NULL || x == NULL || n <= 0 || n > 5)
        return -1;

    for (i = 0; i < n; i++)
    {
        for (j = 0; j < n; j++)
            a[i][j] = a_in[i * n + j];
        a[i][n] = b[i];
    }

    for (k = 0; k < n; k++)
    {
        pivot = k;
        for (i = k + 1; i < n; i++)
            if (fabsf(a[i][k]) > fabsf(a[pivot][k]))
                pivot = i;
        if (fabsf(a[pivot][k]) < 1.0e-9f)
            return -1;
        if (pivot != k)
        {
            for (j = 0; j <= n; j++)
            {
                float tmp = a[k][j];
                a[k][j] = a[pivot][j];
                a[pivot][j] = tmp;
            }
        }
        for (i = k + 1; i < n; i++)
        {
            float ratio = a[i][k] / a[k][k];
            for (j = k; j <= n; j++)
                a[i][j] -= ratio * a[k][j];
        }
    }
    for (i = n - 1; i >= 0; i--)
    {
        float sum = a[i][n];
        for (j = i + 1; j < n; j++)
            sum -= a[i][j] * x[j];
        x[i] = sum / a[i][i];
    }
    return 0;
}

/* ---------------- 模型组装 ---------------- */

static float sigma_of(float l, float lb, float lw)
{
    float ratio = (lb * lb + l * l - lw * lw) / (2.0f * lb * l);
    return sqrtf(fmaxf(0.0f, 1.0f - ratio * ratio));
}

static float eta_of(float l, float lb, float lw)
{
    float ratio = (-lb * lb + l * l + lw * lw) / (2.0f * l * lw);
    return sqrtf(fmaxf(0.0f, 1.0f - ratio * ratio));
}

void ChassisModel_Init(void)
{
    memset(&model, 0, sizeof(model));
}

const ChassisModel_t *ChassisModel_Get(void)
{
    return &model;
}

int ChassisModel_Update(float leg_len_left, float leg_len_right)
{
    const float m_b = MODEL_M_BODY;
    const float i_b = MODEL_I_BODY_PITCH;
    const float i_zz = MODEL_I_BODY_YAW;
    const float m_w = MODEL_M_WHEEL;
    const float i_w = MODEL_I_WHEEL_AXIS;
    const float m_ll = MODEL_M_LEG_L;
    const float m_lr = MODEL_M_LEG_R;
    const float l_c = MODEL_L_C;
    const float phi_c = MODEL_PHI_C;
    const float r_w = MODEL_R_WHEEL;
    const float r_l = MODEL_R_HALF_TRACK;

    LegGeometry_t gl, gr;
    float sl, el, sr, er;
    float l_l, l_r;
    float lb_l, lw_l, lb_r, lw_r;
    float i_ll, i_lr;
    float a_inv[5 * 5];
    float m_mat[5][5];
    int i, j;

    /* 限制在拟合/标定有效区间, 超出时不更新 */
    l_l = fminf(fmaxf(leg_len_left, model_leg_grid[0]),
                model_leg_grid[MODEL_LEG_GRID_N - 1]);
    l_r = fminf(fmaxf(leg_len_right, model_leg_grid[0]),
                model_leg_grid[MODEL_LEG_GRID_N - 1]);

    if (LegGeometry_Eval(l_l, &gl) != 0 || LegGeometry_Eval(l_r, &gr) != 0)
    {
        model.valid = 0;
        return -1;
    }

    lb_l = gl.lb;
    lw_l = gl.lw;
    lb_r = gr.lb;
    lw_r = gr.lw;
    i_ll = gl.ileg;
    i_lr = gr.ileg;

    sl = sigma_of(l_l, lb_l, lw_l);
    el = eta_of(l_l, lb_l, lw_l);
    sr = sigma_of(l_r, lb_r, lw_r);
    er = eta_of(l_r, lb_r, lw_r);

    memset(&model, 0, sizeof(model));
    model.leg_len[0] = l_l;
    model.leg_len[1] = l_r;

    /* ---- A_orig, 式 (40)-(53) ---- */
    model.a_orig[0][0] =
        -(2.0f * i_w * l_l * l_l + r_w * r_w * lb_l * lb_l * m_ll
          + r_w * r_w * l_l * l_l * m_ll + 2.0f * r_w * r_w * l_l * l_l * m_w
          - r_w * r_w * lw_l * lw_l * m_ll) / (2.0f * r_w * l_l);
    model.a_orig[0][2] =
        (8.0f * i_ll * l_l * l_l + powf(lb_l, 4.0f) * m_ll
         - 3.0f * powf(l_l, 4.0f) * m_ll + powf(lw_l, 4.0f) * m_ll
         + 2.0f * lb_l * lb_l * l_l * l_l * m_ll
         - 2.0f * lb_l * lb_l * lw_l * lw_l * m_ll
         + 2.0f * l_l * l_l * lw_l * lw_l * m_ll
         + 4.0f * lb_l * l_l * l_l * lw_l * m_ll * sl * el)
        / (8.0f * l_l * l_l);
    model.a_orig[0][3] = -lb_r * m_lr * (lb_l * sl - lw_l * el) * sr / 2.0f;
    model.a_orig[0][4] = l_c * m_b * sinf(phi_c) * (lb_l * sl - lw_l * el) / 2.0f;

    model.a_orig[1][1] =
        -(2.0f * i_w * l_r * l_r + r_w * r_w * lb_r * lb_r * m_lr
          + r_w * r_w * l_r * l_r * m_lr - r_w * r_w * lw_r * lw_r * m_lr
          + 2.0f * r_w * r_w * l_r * l_r * m_w) / (2.0f * r_w * l_r);
    model.a_orig[1][2] = -lb_l * m_ll * (lb_r * sr - lw_r * er) * sl / 2.0f;
    model.a_orig[1][3] =
        (8.0f * i_lr * l_r * l_r + powf(lb_r, 4.0f) * m_lr
         - 3.0f * powf(l_r, 4.0f) * m_lr + powf(lw_r, 4.0f) * m_lr
         + 2.0f * lb_r * lb_r * l_r * l_r * m_lr
         - 2.0f * lb_r * lb_r * lw_r * lw_r * m_lr
         + 2.0f * l_r * l_r * lw_r * lw_r * m_lr
         + 4.0f * lb_r * l_r * l_r * lw_r * m_lr * sr * er)
        / (8.0f * l_r * l_r);
    model.a_orig[1][4] = l_c * m_b * sinf(phi_c) * (lb_r * sr - lw_r * er) / 2.0f;

    model.a_orig[2][0] = r_w * m_b / 2.0f
        + (i_w + r_w * r_w * m_ll + r_w * r_w * m_w) / r_w;
    model.a_orig[2][1] = r_w * m_b / 2.0f
        + (i_w + r_w * r_w * m_lr + r_w * r_w * m_w) / r_w;
    model.a_orig[2][2] = l_l * m_b / 2.0f
        + m_ll * (-lb_l * lb_l + l_l * l_l + lw_l * lw_l) / (2.0f * l_l);
    model.a_orig[2][3] = l_r * m_b / 2.0f
        + m_lr * (-lb_r * lb_r + l_r * l_r + lw_r * lw_r) / (2.0f * l_r);
    model.a_orig[2][4] = l_c * m_b * cosf(phi_c);

    model.a_orig[3][0] = -l_c * cosf(phi_c)
        * (i_w + r_w * r_w * m_ll + r_w * r_w * m_w) / r_w;
    model.a_orig[3][1] = -l_c * cosf(phi_c)
        * (i_w + r_w * r_w * m_lr + r_w * r_w * m_w) / r_w;
    model.a_orig[3][2] = -l_c * m_ll * cosf(phi_c)
        * (-lb_l * lb_l + l_l * l_l + lw_l * lw_l) / (2.0f * l_l);
    model.a_orig[3][3] = -l_c * m_lr * cosf(phi_c)
        * (-lb_r * lb_r + l_r * l_r + lw_r * lw_r) / (2.0f * l_r);
    model.a_orig[3][4] = m_b * l_c * l_c * sinf(phi_c) * sinf(phi_c) + i_b;

    model.a_orig[4][0] = -(2.0f * i_w * r_l * r_l + i_zz * r_w * r_w)
        / (2.0f * r_l * r_w);
    model.a_orig[4][1] = (2.0f * i_w * r_l * r_l + i_zz * r_w * r_w)
        / (2.0f * r_l * r_w);
    model.a_orig[4][2] = -i_zz * l_l / (2.0f * r_l);
    model.a_orig[4][3] = i_zz * l_r / (2.0f * r_l);

    /* ---- B_u, 式 (54) ---- */
    model.b_u[0][0] = -(r_w + l_l) / r_w;
    model.b_u[0][2] = 1.0f;
    model.b_u[1][1] = -(r_w + l_r) / r_w;
    model.b_u[1][3] = 1.0f;
    model.b_u[2][0] = 1.0f / r_w;
    model.b_u[2][1] = 1.0f / r_w;
    model.b_u[3][0] = -l_c * cosf(phi_c) / r_w;
    model.b_u[3][1] = model.b_u[3][0];
    model.b_u[3][2] = -1.0f;
    model.b_u[3][3] = -1.0f;
    model.b_u[4][0] = -r_l / r_w;
    model.b_u[4][1] = r_l / r_w;

    /* ---- B_x, 式 (56) ---- */
    model.b_x[0][0] = 9.81f * (l_l * l_l * m_b - lb_l * lb_l * m_ll
                               + l_l * l_l * m_lr + lw_l * lw_l * m_ll)
        / (2.0f * l_l);
    model.b_x[1][1] = 9.81f * (l_r * l_r * m_b - lb_r * lb_r * m_lr
                               + l_r * l_r * m_ll + lw_r * lw_r * m_lr)
        / (2.0f * l_r);
    model.b_x[3][2] = 9.81f * l_c * m_b * cosf(phi_c);

    /* ---- B_offset, 式 (58)-(60) ---- */
    model.b_offset[0] = 9.81f * lb_l * sl * (m_b - m_ll + m_lr) / 2.0f
        - 9.81f * lw_l * el * (m_b + m_ll + m_lr) / 2.0f;
    model.b_offset[1] = 9.81f * lb_r * sr * (m_b + m_ll - m_lr) / 2.0f
        - 9.81f * lw_r * er * (m_b + m_ll + m_lr) / 2.0f;
    model.b_offset[3] = 9.81f * l_c * m_b * sinf(phi_c);

    /* ---- T_acc, 式 (35) 在平衡点 ---- */
    model.t_acc[0][0] = r_w / 2.0f;
    model.t_acc[0][1] = r_w / 2.0f;
    model.t_acc[1][0] = -r_w / (2.0f * r_l);
    model.t_acc[1][1] = r_w / (2.0f * r_l);
    model.t_acc[1][2] = -l_l / (2.0f * r_l);
    model.t_acc[1][3] = l_r / (2.0f * r_l);
    model.t_acc[2][2] = 1.0f;
    model.t_acc[3][3] = 1.0f;
    model.t_acc[4][4] = 1.0f;

    /* ---- M = T_acc * A_orig^-1 ---- */
    if (invert_square(&model.a_orig[0][0], a_inv, 5) != 0)
    {
        model.valid = 0;
        return -1;
    }
    for (i = 0; i < 5; i++)
        for (j = 0; j < 5; j++)
        {
            int k;
            float sum = 0.0f;
            for (k = 0; k < 5; k++)
                sum += model.t_acc[i][k] * a_inv[k * 5 + j];
            m_mat[i][j] = sum;
        }

    /* ---- A_L / B_L ---- */
    for (i = 0; i < 5; i++)
    {
        int acc_row = 2 * i + 1; /* acc 行: 0,1,2,3,4 对应状态行 1,3,5,7,9 */
        int jj;
        for (jj = 0; jj < 4; jj++)
        {
            float sum = 0.0f;
            for (j = 0; j < 5; j++)
                sum += m_mat[i][j] * model.b_u[j][jj];
            model.b_l[acc_row][jj] = sum;
        }
        for (jj = 0; jj < 3; jj++)
        {
            float sum = 0.0f;
            for (j = 0; j < 5; j++)
                sum += m_mat[i][j] * model.b_x[j][jj];
            model.a_l[acc_row][4 + 2 * jj] = sum;
        }
    }
    for (i = 0; i < 5; i++)
        model.a_l[2 * i][2 * i + 1] = 1.0f;

    /* ---- U_d, 式 (63): (B_u^T B_u) U_d = -B_u^T B_offset ---- */
    {
        float btb[4][4];
        float btbo[4];
        int r, c;
        for (r = 0; r < 4; r++)
        {
            btbo[r] = 0.0f;
            for (c = 0; c < 4; c++)
                btb[r][c] = 0.0f;
            for (i = 0; i < 5; i++)
            {
                btbo[r] -= model.b_u[i][r] * model.b_offset[i];
                for (c = 0; c < 4; c++)
                    btb[r][c] += model.b_u[i][r] * model.b_u[i][c];
            }
        }
        if (solve_square(&btb[0][0], btbo, model.u_d, 4) != 0)
        {
            model.valid = 0;
            return -1;
        }
    }

    model.valid = 1;
    return 0;
}
