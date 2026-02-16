/* foc_math.h - 定点数数学库 */
#ifndef FOC_MATH_H
#define FOC_MATH_H

#include "foc_types.h"

/* PI 常量 (Q24 格式) */
#define PI_Q            (52707178)  // 3.1415926 * 2^24
#define TWO_PI_Q        (105414357) // 2*PI * 2^24
#define HALF_PI_Q       (26353589)  // PI/2 * 2^24

/* 平方根3 的 Q24 值 */
#define SQRT3_Q         (29058208)  // sqrt(3) * 2^24
#define ONE_BY_SQRT3_Q  (9686536)   // 1/sqrt(3) * 2^24
#define SQRT2_Q         (23726566)  // sqrt(2) * 2^24

/* 常用常量 */
#define E_Q             (45426473)  // e * 2^24

/* ========================================
 * 核心运算函数
 * ======================================== */

/**
 * @brief 定点数乘法 (Q24 * Q24 = Q24)
 * @param a 乘数1
 * @param b 乘数2
 * @return 乘积 (Q24格式)
 */
static inline q_val_t q_mul(q_val_t a, q_val_t b) {
    return (q_val_t)(((int64_t)a * b) >> FOC_Q_SHIFT);
}

/**
 * @brief 定点数除法 (Q24 / Q24 = Q24)
 * @param a 被除数
 * @param b 除数
 * @return 商 (Q24格式)
 */
static inline q_val_t q_div(q_val_t a, q_val_t b) {
    if (b == 0) return (a >= 0) ? 0x7FFFFFFF : 0x80000000; // 饱和处理
    return (q_val_t)(((int64_t)a << FOC_Q_SHIFT) / b);
}

/**
 * @brief 限幅函数
 * @param val 输入值
 * @param min 最小值
 * @param max 最大值
 * @return 限幅后的值
 */
static inline q_val_t q_sat(q_val_t val, q_val_t min, q_val_t max) {
    if (val > max) return max;
    if (val < min) return min;
    return val;
}

/**
 * @brief 绝对值
 * @param val 输入值
 * @return 绝对值
 */
static inline q_val_t q_abs(q_val_t val) {
    return (val < 0) ? -val : val;
}

/**
 * @brief 最小值
 * @param a 值1
 * @param b 值2
 * @return 最小值
 */
static inline q_val_t q_min(q_val_t a, q_val_t b) {
    return (a < b) ? a : b;
}

/**
 * @brief 最大值
 * @param a 值1
 * @param b 值2
 * @return 最大值
 */
static inline q_val_t q_max(q_val_t a, q_val_t b) {
    return (a > b) ? a : b;
}

/* ========================================
 * 三角函数
 * ======================================== */

/**
 * @brief 快速正余弦查表
 * @param angle 角度 (0 ~ TWO_PI_Q 对应 0 ~ 360度)
 * @param sin_val 输出正弦值
 * @param cos_val 输出余弦值
 */
void foc_fast_sin_cos(q_val_t angle, q_val_t *sin_val, q_val_t *cos_val);

/**
 * @brief 快速正弦
 * @param angle 角度 (0 ~ TWO_PI_Q 对应 0 ~ 360度)
 * @return 正弦值
 */
q_val_t foc_sin(q_val_t angle);

/**
 * @brief 快速余弦
 * @param angle 角度 (0 ~ TWO_PI_Q 对应 0 ~ 360度)
 * @return 余弦值
 */
q_val_t foc_cos(q_val_t angle);

/**
 * @brief 反正切函数 atan2(y, x)
 * @param y Y坐标
 * @param x X坐标
 * @return 角度 (0 ~ TWO_PI_Q)
 */
q_val_t foc_atan2(q_val_t y, q_val_t x);

/* ========================================
 * 其他数学函数
 * ======================================== */

/**
 * @brief 定点数平方根
 * @param val 输入值 (Q24格式)
 * @return 平方根 (Q24格式)
 */
q_val_t foc_sqrt(q_val_t val);

/**
 * @brief 快速平方根倒数 (1/sqrt(x))
 * @param val 输入值 (Q24格式)
 * @return 1/sqrt(val) (Q24格式)
 */
q_val_t foc_inv_sqrt(q_val_t val);

/**
 * @brief 向量模长
 * @param x X分量
 * @param y Y分量
 * @return sqrt(x^2 + y^2)
 */
q_val_t foc_vector_mag(q_val_t x, q_val_t y);

/**
 * @brief 向量归一化
 * @param x X分量（输入/输出）
 * @param y Y分量（输入/输出）
 */
void foc_vector_normalize(q_val_t *x, q_val_t *y);

/* ========================================
 * SVPWM 优化
 * ======================================== */

/**
 * @brief 检测过调制
 * @param v_alpha Alpha轴电压
 * @param v_beta Beta轴电压
 * @param v_bus 母线电压
 * @return true 如果过调制
 */
bool foc_is_overmodulation(q_val_t v_alpha, q_val_t v_beta, q_val_t v_bus);

/**
 * @brief 圆形限幅（防止过调制）
 * @param v_alpha Alpha轴电压（输入/输出）
 * @param v_beta Beta轴电压（输入/输出）
 * @param v_max 最大电压
 */
void foc_circular_limit(q_val_t *v_alpha, q_val_t *v_beta, q_val_t v_max);

#endif // FOC_MATH_H
