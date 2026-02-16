/**
 * @file foc_algo.h
 * @brief FOC 核心算法接口
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 * 
 * 本文件定义了 FOC 控制的核心算法：
 * - PID 控制器
 * - Clarke 变换（三相 → 两相）
 * - Park 变换（静止坐标系 → 旋转坐标系）
 * - 反 Park 变换（旋转坐标系 → 静止坐标系）
 * - SVPWM（空间矢量脉宽调制）
 */

#ifndef FOC_ALGO_H
#define FOC_ALGO_H

#include "foc_types.h"
#include "foc_components.h"

/**
 * @defgroup FOC_Algorithms FOC 核心算法
 * @{
 */

/* ========================================
 * PID 控制器
 * ======================================== */

/**
 * @brief PID 控制器计算
 * 
 * 实现标准的 PID 控制算法：
 * - P 项：Kp × error
 * - I 项：Ki × ∫error（带抗饱和）
 * - D 项：Kd × d(error)/dt
 * 
 * 特点：
 * - 积分抗饱和：当输出饱和时停止积分累加
 * - 输出限幅：自动限制在 [out_min, out_max]
 * - 定点数运算：高效且精确
 * 
 * @param pid PID 控制器对象指针
 * @param error 误差值 (Target - Feedback)，Q24 格式
 * @return 控制量输出，Q24 格式
 * 
 * @note 调用前需正确初始化 PID 参数（Kp, Ki, Kd, out_max, out_min）
 * 
 * @example
 * @code
 * pid_t pid_vel;
 * pid_vel.kp = FLOAT_TO_Q(0.1f);
 * pid_vel.ki = FLOAT_TO_Q(0.01f);
 * pid_vel.kd = 0;
 * pid_vel.out_max = FLOAT_TO_Q(10.0f);
 * pid_vel.out_min = FLOAT_TO_Q(-10.0f);
 * 
 * q_val_t error = target_vel - fb_vel;
 * q_val_t output = foc_pid_calc(&pid_vel, error);
 * @endcode
 */
q_val_t foc_pid_calc(pid_t *pid, q_val_t error);

/* ========================================
 * 坐标变换
 * ======================================== */

/**
 * @brief Clarke 变换（三相 → 两相）
 * 
 * 将三相静止坐标系（ABC）转换为两相静止坐标系（αβ）：
 * 
 * Iα = Ia
 * Iβ = (Ia + 2×Ib) / √3
 * 
 * 假设：Ia + Ib + Ic = 0（三相平衡）
 * 
 * @param ia A 相电流，Q24 格式
 * @param ib B 相电流，Q24 格式
 * @param ialpha 输出 Alpha 轴电流，Q24 格式
 * @param ibeta 输出 Beta 轴电流，Q24 格式
 * 
 * @note 不需要 Ic，因为三相平衡时 Ic = -(Ia + Ib)
 * 
 * @example
 * @code
 * q_val_t ia = FLOAT_TO_Q(5.0f);
 * q_val_t ib = FLOAT_TO_Q(-2.5f);
 * q_val_t ialpha, ibeta;
 * foc_clarke_transform(ia, ib, &ialpha, &ibeta);
 * @endcode
 */
void foc_clarke_transform(q_val_t ia, q_val_t ib, q_val_t *ialpha, q_val_t *ibeta);

/**
 * @brief Park 变换（静止坐标系 → 旋转坐标系）
 * 
 * 将两相静止坐标系（αβ）转换为旋转坐标系（dq）：
 * 
 * Id =  Iα × cos(θ) + Iβ × sin(θ)
 * Iq = -Iα × sin(θ) + Iβ × cos(θ)
 * 
 * 其中 θ 为电角度。
 * 
 * 在 dq 坐标系中：
 * - Id：直轴电流（励磁分量）
 * - Iq：交轴电流（转矩分量）
 * 
 * @param ialpha Alpha 轴电流，Q24 格式
 * @param ibeta Beta 轴电流，Q24 格式
 * @param sin_th 电角度正弦值，Q24 格式
 * @param cos_th 电角度余弦值，Q24 格式
 * @param id 输出 D 轴电流，Q24 格式
 * @param iq 输出 Q 轴电流，Q24 格式
 * 
 * @note sin_th 和 cos_th 可通过 foc_fast_sin_cos() 快速计算
 * 
 * @example
 * @code
 * q_val_t sin_th, cos_th;
 * foc_fast_sin_cos(elec_angle, &sin_th, &cos_th);
 * 
 * q_val_t id, iq;
 * foc_park_transform(ialpha, ibeta, sin_th, cos_th, &id, &iq);
 * @endcode
 */
void foc_park_transform(q_val_t ialpha, q_val_t ibeta, q_val_t sin_th, q_val_t cos_th, q_val_t *id, q_val_t *iq);

/**
 * @brief 反 Park 变换（旋转坐标系 → 静止坐标系）
 * 
 * 将旋转坐标系（dq）转换为两相静止坐标系（αβ）：
 * 
 * Vα = Vd × cos(θ) - Vq × sin(θ)
 * Vβ = Vd × sin(θ) + Vq × cos(θ)
 * 
 * 用于将 dq 坐标系中的电压指令转换回 αβ 坐标系，
 * 然后通过 SVPWM 生成三相 PWM 波形。
 * 
 * @param vd D 轴电压，Q24 格式
 * @param vq Q 轴电压，Q24 格式
 * @param sin_th 电角度正弦值，Q24 格式
 * @param cos_th 电角度余弦值，Q24 格式
 * @param valpha 输出 Alpha 轴电压，Q24 格式
 * @param vbeta 输出 Beta 轴电压，Q24 格式
 * 
 * @example
 * @code
 * q_val_t vd = foc_pid_calc(&pid_id, err_d);
 * q_val_t vq = foc_pid_calc(&pid_iq, err_q);
 * 
 * q_val_t valpha, vbeta;
 * foc_inv_park_transform(vd, vq, sin_th, cos_th, &valpha, &vbeta);
 * @endcode
 */
void foc_inv_park_transform(q_val_t vd, q_val_t vq, q_val_t sin_th, q_val_t cos_th, q_val_t *valpha, q_val_t *vbeta);

/* ========================================
 * SVPWM
 * ======================================== */

/**
 * @brief 空间矢量脉宽调制（SVPWM）
 * 
 * 将 αβ 坐标系中的电压矢量转换为三相 PWM 占空比。
 * 
 * SVPWM 特点：
 * - 直流母线利用率高（比正弦 PWM 高 15%）
 * - 谐波含量低
 * - 开关损耗小
 * 
 * 算法流程：
 * 1. 确定电压矢量所在扇区（1-6）
 * 2. 计算基本矢量作用时间
 * 3. 计算三相占空比
 * 4. 归一化到 [0, FOC_ONE]
 * 
 * @param v_alpha Alpha 轴电压，Q24 格式
 * @param v_beta Beta 轴电压，Q24 格式
 * @param v_bus 母线电压，Q24 格式（用于归一化）
 * @param duty_a 输出 A 相占空比，范围 [0, FOC_ONE]
 * @param duty_b 输出 B 相占空比，范围 [0, FOC_ONE]
 * @param duty_c 输出 C 相占空比，范围 [0, FOC_ONE]
 * 
 * @note 建议在调用前使用 foc_circular_limit() 防止过调制
 * 
 * @example
 * @code
 * // 防止过调制
 * q_val_t v_max = q_mul(v_bus, ONE_BY_SQRT3_Q);
 * foc_circular_limit(&valpha, &vbeta, v_max);
 * 
 * // 计算占空比
 * q_val_t da, db, dc;
 * foc_svpwm_calc(valpha, vbeta, v_bus, &da, &db, &dc);
 * 
 * // 设置 PWM
 * hal->set_pwm(da, db, dc);
 * @endcode
 */
void foc_svpwm_calc(q_val_t v_alpha, q_val_t v_beta, q_val_t v_bus, 
    q_val_t *duty_a, q_val_t *duty_b, q_val_t *duty_c);

/** @} */ // end of FOC_Algorithms

#endif // FOC_ALGO_H