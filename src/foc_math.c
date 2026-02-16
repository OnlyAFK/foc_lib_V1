/* foc_math.c - 定点数数学库实现 */
#include "foc_math.h"
#include <stdint.h>

/* 外部声明正弦查找表 */
extern const q_val_t g_sin_lut_q24[257];

/* ========================================
 * 三角函数
 * ======================================== */

void foc_fast_sin_cos(q_val_t angle, q_val_t *sin_val, q_val_t *cos_val) {
    /* 归一化处理，取低 24 位，自然溢出处理了回绕 */
    uint32_t idx = (uint32_t)angle; 
    
    /* 提取象限信息 (高2位) */
    uint8_t quad = (idx >> 22) & 0x03;
    
    /* 提取表索引 (接下来的8位，对应 256 份) */
    uint16_t tbl_idx = (idx >> 14) & 0xFF;
    
    q_val_t s = 0, c = 0;

    /* 利用对称性查表 */
    switch (quad) {
        case 0: // 0-90度
            s = g_sin_lut_q24[tbl_idx];
            c = g_sin_lut_q24[256 - tbl_idx];
            break;
        case 1: // 90-180度
            s = g_sin_lut_q24[256 - tbl_idx];
            c = -g_sin_lut_q24[tbl_idx];
            break;
        case 2: // 180-270度
            s = -g_sin_lut_q24[tbl_idx];
            c = -g_sin_lut_q24[256 - tbl_idx];
            break;
        case 3: // 270-360度
            s = -g_sin_lut_q24[256 - tbl_idx];
            c = g_sin_lut_q24[tbl_idx];
            break;
    }
    
    if (sin_val) *sin_val = s;
    if (cos_val) *cos_val = c;
}

q_val_t foc_sin(q_val_t angle) {
    q_val_t sin_val;
    foc_fast_sin_cos(angle, &sin_val, NULL);
    return sin_val;
}

q_val_t foc_cos(q_val_t angle) {
    q_val_t cos_val;
    foc_fast_sin_cos(angle, NULL, &cos_val);
    return cos_val;
}

q_val_t foc_atan2(q_val_t y, q_val_t x) {
    /* 快速 atan2 实现（基于查找表和线性插值）
     * 
     * 策略：
     * 1. 处理特殊情况
     * 2. 归一化到第一象限
     * 3. 使用小角度近似或查表
     * 4. 根据象限调整结果
     */
    
    /* 特殊情况处理 */
    if (x == 0 && y == 0) return 0;
    if (x == 0) return (y > 0) ? HALF_PI_Q : (HALF_PI_Q + PI_Q);
    
    /* 确定象限 */
    bool x_neg = (x < 0);
    bool y_neg = (y < 0);
    
    /* 转换到第一象限 */
    q_val_t abs_x = q_abs(x);
    q_val_t abs_y = q_abs(y);
    
    /* 计算 atan(y/x) 使用近似公式
     * atan(z) ≈ z * (π/4 + 0.273 * (1 - |z|))  当 |z| <= 1
     */
    q_val_t angle;
    
    if (abs_y <= abs_x) {
        /* |y/x| <= 1 */
        q_val_t ratio = q_div(abs_y, abs_x);
        q_val_t ratio_abs = q_abs(ratio);
        
        /* atan(z) ≈ z * (0.785 + 0.273 * (1 - |z|)) */
        q_val_t term1 = FLOAT_TO_Q(0.785f);
        q_val_t term2 = q_mul(FLOAT_TO_Q(0.273f), (FOC_ONE - ratio_abs));
        angle = q_mul(ratio, term1 + term2);
    } else {
        /* |y/x| > 1, 使用 atan(y/x) = π/2 - atan(x/y) */
        q_val_t ratio = q_div(abs_x, abs_y);
        q_val_t ratio_abs = q_abs(ratio);
        
        q_val_t term1 = FLOAT_TO_Q(0.785f);
        q_val_t term2 = q_mul(FLOAT_TO_Q(0.273f), (FOC_ONE - ratio_abs));
        angle = HALF_PI_Q - q_mul(ratio, term1 + term2);
    }
    
    /* 根据象限调整 */
    if (x_neg && !y_neg) {
        /* 第二象限 */
        angle = PI_Q - angle;
    } else if (x_neg && y_neg) {
        /* 第三象限 */
        angle = PI_Q + angle;
    } else if (!x_neg && y_neg) {
        /* 第四象限 */
        angle = TWO_PI_Q - angle;
    }
    
    return angle;
}

/* ========================================
 * 其他数学函数
 * ======================================== */

q_val_t foc_sqrt(q_val_t val) {
    if (val <= 0) return 0;
    
    /* 牛顿迭代法求平方根
     * x_{n+1} = (x_n + val/x_n) / 2
     */
    q_val_t x = val;
    q_val_t x_prev;
    
    /* 快速初始估计 */
    if (val > FOC_ONE) {
        x = val >> 1;
    } else {
        x = FOC_ONE;
    }
    
    /* 迭代 5 次（通常足够） */
    for (int i = 0; i < 5; i++) {
        x_prev = x;
        x = (x + q_div(val, x)) >> 1;
        
        /* 收敛检查 */
        if (q_abs(x - x_prev) < 100) break;
    }
    
    return x;
}

q_val_t foc_inv_sqrt(q_val_t val) {
    if (val <= 0) return 0x7FFFFFFF;
    
    /* 快速平方根倒数
     * 1/sqrt(x) = sqrt(1/x)
     */
    q_val_t sqrt_val = foc_sqrt(val);
    if (sqrt_val == 0) return 0x7FFFFFFF;
    
    return q_div(FOC_ONE, sqrt_val);
}

q_val_t foc_vector_mag(q_val_t x, q_val_t y) {
    /* 计算 sqrt(x^2 + y^2) */
    q_val_t x2 = q_mul(x, x);
    q_val_t y2 = q_mul(y, y);
    return foc_sqrt(x2 + y2);
}

void foc_vector_normalize(q_val_t *x, q_val_t *y) {
    if (!x || !y) return;
    
    /* 计算模长 */
    q_val_t mag = foc_vector_mag(*x, *y);
    
    if (mag < 100) {
        /* 向量太小，设为零 */
        *x = 0;
        *y = 0;
        return;
    }
    
    /* 归一化 */
    *x = q_div(*x, mag);
    *y = q_div(*y, mag);
}

/* ========================================
 * SVPWM 优化
 * ======================================== */

bool foc_is_overmodulation(q_val_t v_alpha, q_val_t v_beta, q_val_t v_bus) {
    /* 检查电压矢量是否超出六边形边界
     * 
     * 六边形内切圆半径：r = Vbus / sqrt(3)
     * 如果 sqrt(v_alpha^2 + v_beta^2) > r，则过调制
     */
    
    q_val_t v_mag = foc_vector_mag(v_alpha, v_beta);
    q_val_t v_max = q_mul(v_bus, ONE_BY_SQRT3_Q);
    
    return (v_mag > v_max);
}

void foc_circular_limit(q_val_t *v_alpha, q_val_t *v_beta, q_val_t v_max) {
    if (!v_alpha || !v_beta) return;
    
    /* 计算当前电压矢量模长 */
    q_val_t v_mag = foc_vector_mag(*v_alpha, *v_beta);
    
    /* 如果超过最大值，按比例缩放 */
    if (v_mag > v_max) {
        q_val_t scale = q_div(v_max, v_mag);
        *v_alpha = q_mul(*v_alpha, scale);
        *v_beta = q_mul(*v_beta, scale);
    }
}
