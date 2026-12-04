# 拉格朗日模型修正（已从工作区回退，此文件保留代码供恢复）

> 背景：PDF《串联腿机器人建模与控制》的 `A_orig` 行序错位（第 3/4/5 行是
> 前进/俯仰/偏航，腿摆方程缺失），运行时把 `θ_ll/θ_lr/θ_b` 映射到错误的方程上，
> 腿摆动力学整个消失 → 剪刀腿、轮矩打满。此修正在 2026-12-04 被回退，
> 仅把代码留档；恢复时按下面三段改回即可。

---

## 1. `tools/chassis_model/generate_model.py` → `model_matrices()`

把原 PDF 推导的 `a` 矩阵整段替换为：

```python
    # ---- A_orig: 对称质量矩阵 M = ∂²T/∂Θ̇² (拉格朗日直接推导) ----
    # Θ = [θ_wl, θ_wr, θ_ll, θ_lr, θ_b]; 行/列严格对称 (质量矩阵性质)。
    # 注意: PDF 式(40)-(53) 的行序错位 (第3/4/5行是前进/俯仰/偏航),
    # 腿摆方程整个缺失; 这里用动能直接推导, 修正该 bug。
    cp = np.cos(phi_c)
    a = np.zeros((5, 5))
    a[0, 0] = (r_w ** 2 * m_b / 4.0 + r_w ** 2 * m_ll + r_w ** 2 * m_w + i_w
               + r_w ** 2 * i_zz / (4.0 * r_l ** 2))
    a[0, 1] = r_w ** 2 * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[0, 2] = r_w * (r_l ** 2 * (l_l ** 2 * m_b
                                 + 2.0 * m_ll * (-lb_l ** 2 + l_l ** 2 + lw_l ** 2))
                     + i_zz * l_l ** 2) / (4.0 * r_l ** 2 * l_l)
    a[0, 3] = r_w * l_r * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[0, 4] = r_w * l_c * m_b * cp / 2.0
    a[1, 1] = (r_w ** 2 * m_b / 4.0 + r_w ** 2 * m_lr + r_w ** 2 * m_w + i_w
               + r_w ** 2 * i_zz / (4.0 * r_l ** 2))
    a[1, 2] = r_w * l_l * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[1, 3] = r_w * (r_l ** 2 * (l_r ** 2 * m_b
                                 + 2.0 * m_lr * (-lb_r ** 2 + l_r ** 2 + lw_r ** 2))
                     + i_zz * l_r ** 2) / (4.0 * r_l ** 2 * l_r)
    a[1, 4] = r_w * l_c * m_b * cp / 2.0
    a[2, 2] = (i_ll + lb_l ** 2 * m_ll * sl ** 2 + l_l ** 2 * m_b / 4.0
               + m_ll * (-lb_l ** 2 + l_l ** 2 + lw_l ** 2) ** 2 / (4.0 * l_l ** 2)
               + i_zz * l_l ** 2 / (4.0 * r_l ** 2))
    a[2, 3] = l_l * l_r * (r_l ** 2 * m_b - i_zz) / (4.0 * r_l ** 2)
    a[2, 4] = l_c * l_l * m_b * cp / 2.0
    a[3, 3] = (i_lr + lb_r ** 2 * m_lr * sr ** 2 + l_r ** 2 * m_b / 4.0
               + m_lr * (-lb_r ** 2 + l_r ** 2 + lw_r ** 2) ** 2 / (4.0 * l_r ** 2)
               + i_zz * l_r ** 2 / (4.0 * r_l ** 2))
    a[3, 4] = l_c * l_r * m_b * cp / 2.0
    a[4, 4] = i_b + l_c ** 2 * m_b
    for i in range(5):
        for j in range(i + 1, 5):
            a[j, i] = a[i, j]

    # ---- B_u: 执行器广义力 ----
    # Twl: +θ_wl -θ_ll ; Twr: +θ_wr -θ_lr ; Tbl: +θ_ll -θ_b ; Tbr: +θ_lr -θ_b
    b_u = np.zeros((5, 4))
    b_u[0, 0] = 1.0
    b_u[1, 1] = 1.0
    b_u[2, 0] = -1.0
    b_u[2, 2] = 1.0
    b_u[3, 1] = -1.0
    b_u[3, 3] = 1.0
    b_u[4, 2] = -1.0
    b_u[4, 3] = -1.0

    # ---- B_x: 重力刚度 (列 = [θ_ll, θ_lr, θ_b]) ----
    b_x = np.zeros((5, 3))
    b_x[2, 0] = 9.81 * (l_l ** 2 * (m_b + m_lr)
                        + m_ll * (-lb_l ** 2 + lw_l ** 2)) / (2.0 * l_l)
    b_x[3, 1] = 9.81 * (l_r ** 2 * (m_b + m_ll)
                        + m_lr * (-lb_r ** 2 + lw_r ** 2)) / (2.0 * l_r)
    b_x[4, 2] = 9.81 * l_c * m_b * cp

    # ---- B_offset: 重力常数 (腿行直接承载腿自重矩, 原 PDF 错塞进轮子行) ----
    b_offset = np.zeros(5)
    b_offset[2] = -9.81 * lb_l * m_ll * sl
    b_offset[3] = -9.81 * lb_r * m_lr * sr
    b_offset[4] = 9.81 * l_c * m_b * np.sin(phi_c)
```

---

## 2. `application/chassis/model/chassis_model.c` → `ChassisModel_Update()`

### 2.1 辅助函数

保留 `sigma_of()`，**删除 `eta_of()`**（新模型不再需要 η）：

```c
static float sigma_of(float l, float lb, float lw)
{
    float ratio = (lb * lb + l * l - lw * lw) / (2.0f * lb * l);
    return sqrtf(fmaxf(0.0f, 1.0f - ratio * ratio));
}
```

### 2.2 声明与使用处

```c
    float sl, sr;          /* 原为 float sl, el, sr, er; */
```

```c
    sl = sigma_of(l_l, lb_l, lw_l);
    sr = sigma_of(l_r, lb_r, lw_r);
    /* 原 PDF 版这里还有 el/er = eta_of(...)，新模型删除 */
```

### 2.3 A_orig / B_u / B_x / B_offset 整段

```c
    /* ---- A_orig: 对称质量矩阵 M = ∂²T/∂Θ̇² (拉格朗日直接推导) ----
     * Θ = [θ_wl, θ_wr, θ_ll, θ_lr, θ_b]; 行/列严格对称。
     * 修正 PDF 式(40)-(53) 行序错位(第3/4/5行是前进/俯仰/偏航,
     * 腿摆方程整个缺失)的 bug。 */
    {
        float cp = cosf(phi_c);

        model.a_orig[0][0] = r_w * r_w * m_b / 4.0f + r_w * r_w * m_ll
            + r_w * r_w * m_w + i_w + r_w * r_w * i_zz / (4.0f * r_l * r_l);
        model.a_orig[0][1] = r_w * r_w * (r_l * r_l * m_b - i_zz)
            / (4.0f * r_l * r_l);
        model.a_orig[0][2] = r_w * (r_l * r_l * (l_l * l_l * m_b
                                     + 2.0f * m_ll * (-lb_l * lb_l + l_l * l_l + lw_l * lw_l))
                                     + i_zz * l_l * l_l) / (4.0f * r_l * r_l * l_l);
        model.a_orig[0][3] = r_w * l_r * (r_l * r_l * m_b - i_zz)
            / (4.0f * r_l * r_l);
        model.a_orig[0][4] = r_w * l_c * m_b * cp / 2.0f;

        model.a_orig[1][1] = r_w * r_w * m_b / 4.0f + r_w * r_w * m_lr
            + r_w * r_w * m_w + i_w + r_w * r_w * i_zz / (4.0f * r_l * r_l);
        model.a_orig[1][2] = r_w * l_l * (r_l * r_l * m_b - i_zz)
            / (4.0f * r_l * r_l);
        model.a_orig[1][3] = r_w * (r_l * r_l * (l_r * l_r * m_b
                                     + 2.0f * m_lr * (-lb_r * lb_r + l_r * l_r + lw_r * lw_r))
                                     + i_zz * l_r * l_r) / (4.0f * r_l * r_l * l_r);
        model.a_orig[1][4] = r_w * l_c * m_b * cp / 2.0f;

        model.a_orig[2][2] = i_ll + lb_l * lb_l * m_ll * sl * sl
            + l_l * l_l * m_b / 4.0f
            + m_ll * (-lb_l * lb_l + l_l * l_l + lw_l * lw_l)
              * (-lb_l * lb_l + l_l * l_l + lw_l * lw_l) / (4.0f * l_l * l_l)
            + i_zz * l_l * l_l / (4.0f * r_l * r_l);
        model.a_orig[2][3] = l_l * l_r * (r_l * r_l * m_b - i_zz)
            / (4.0f * r_l * r_l);
        model.a_orig[2][4] = l_c * l_l * m_b * cp / 2.0f;

        model.a_orig[3][3] = i_lr + lb_r * lb_r * m_lr * sr * sr
            + l_r * l_r * m_b / 4.0f
            + m_lr * (-lb_r * lb_r + l_r * l_r + lw_r * lw_r)
              * (-lb_r * lb_r + l_r * l_r + lw_r * lw_r) / (4.0f * l_r * l_r)
            + i_zz * l_r * l_r / (4.0f * r_l * r_l);
        model.a_orig[3][4] = l_c * l_r * m_b * cp / 2.0f;

        model.a_orig[4][4] = i_b + l_c * l_c * m_b;

        /* 对称填充下三角 */
        for (i = 0; i < 5; i++)
            for (j = i + 1; j < 5; j++)
                model.a_orig[j][i] = model.a_orig[i][j];
    }

    /* ---- B_u: 执行器广义力 ----
     * Twl: +θ_wl -θ_ll ; Twr: +θ_wr -θ_lr ; Tbl: +θ_ll -θ_b ; Tbr: +θ_lr -θ_b */
    model.b_u[0][0] = 1.0f;
    model.b_u[1][1] = 1.0f;
    model.b_u[2][0] = -1.0f;
    model.b_u[2][2] = 1.0f;
    model.b_u[3][1] = -1.0f;
    model.b_u[3][3] = 1.0f;
    model.b_u[4][2] = -1.0f;
    model.b_u[4][3] = -1.0f;

    /* ---- B_x: 重力刚度 (列 = [θ_ll, θ_lr, θ_b]) ---- */
    model.b_x[2][0] = 9.81f * (l_l * l_l * (m_b + m_lr)
                               + m_ll * (-lb_l * lb_l + lw_l * lw_l))
        / (2.0f * l_l);
    model.b_x[3][1] = 9.81f * (l_r * l_r * (m_b + m_ll)
                               + m_lr * (-lb_r * lb_r + lw_r * lw_r))
        / (2.0f * l_r);
    model.b_x[4][2] = 9.81f * l_c * m_b * cosf(phi_c);

    /* ---- B_offset: 重力常数 (腿行直接承载腿自重矩) ---- */
    model.b_offset[2] = -9.81f * lb_l * m_ll * sl;
    model.b_offset[3] = -9.81f * lb_r * m_lr * sr;
    model.b_offset[4] = 9.81f * l_c * m_b * sinf(phi_c);
```

---

## 3. 恢复步骤

1. 改完上面两处后重新生成头文件：
   ```bash
   python3 tools/chassis_model/generate_model.py
   ```
2. 自检（在生成器里临时打印）：
   - `max|A - A.T| == 0`
   - 开环极点应有 `±24.26`（前进/俯仰）与 `±17.16`（腿摆）两对不稳定极点
3. `make -j8`，确认 FLASH 大小变化合理（此版本曾为 165728 B 左右）。
4. **注意**：模型修正只解决结构问题。运行时 K/u_d 必须继续用 `lqr_gain.c` 的辨识表
   （`model_K` / `model_ud`），解析模型的轮→前进增益有 28× 误差（见交接文档 4.5）。
