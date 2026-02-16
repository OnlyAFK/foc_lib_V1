/* foc_observer.h - 速度估计与观测器模块 */
#ifndef FOC_OBSERVER_H
#define FOC_OBSERVER_H

#include "foc_types.h"

/* ========================================
 * 滑动窗口速度估计器
 * ======================================== */

/**
 * @brief 滑动窗口速度估计器结构体
 * 
 * 原理：通过计算位置差分来估计速度
 * v = (pos[n] - pos[n-k]) / (k * Ts)
 * 
 * 优点：
 * - 实现简单
 * - 低速时比直接差分更稳定
 * - 可调节窗口大小平衡响应速度和噪声
 */
#define FOC_VEL_WINDOW_MAX 16

typedef struct {
    q_val_t pos_buffer[FOC_VEL_WINDOW_MAX];  // 位置历史缓冲区
    q_val_t vel_estimate;                     // 速度估计值
    q_val_t sample_time;                      // 采样周期 Ts
    uint8_t window_size;                      // 窗口大小
    uint8_t index;                            // 当前索引
    uint8_t count;                            // 已填充数量
    bool    initialized;                      // 是否已初始化
} foc_vel_estimator_t;

/**
 * @brief 初始化滑动窗口速度估计器
 * @param est 估计器对象指针
 * @param window_size 窗口大小 (2 ~ FOC_VEL_WINDOW_MAX)
 * @param sample_time 采样周期 Ts (秒, Q24格式)
 * 
 * 示例: foc_vel_estimator_init(&est, 8, FLOAT_TO_Q(0.0001f));
 *       // 窗口大小 8, 采样周期 100us (10kHz)
 */
void foc_vel_estimator_init(foc_vel_estimator_t *est, uint8_t window_size, q_val_t sample_time);

/**
 * @brief 更新速度估计
 * @param est 估计器对象指针
 * @param position 当前位置 (Q24格式)
 * @return 估计的速度 (Q24格式)
 */
q_val_t foc_vel_estimator_update(foc_vel_estimator_t *est, q_val_t position);

/**
 * @brief 重置速度估计器
 * @param est 估计器对象指针
 */
void foc_vel_estimator_reset(foc_vel_estimator_t *est);

/* ========================================
 * Luenberger 观测器
 * ======================================== */

/**
 * @brief Luenberger 观测器结构体
 * 
 * 状态空间模型：
 * x[n+1] = A*x[n] + B*u[n]
 * y[n] = C*x[n]
 * 
 * 观测器方程：
 * x_hat[n+1] = A*x_hat[n] + B*u[n] + L*(y[n] - C*x_hat[n])
 * 
 * 其中：
 * x = [position; velocity]  (状态向量)
 * u = acceleration          (输入)
 * y = position              (测量值)
 * L = [L1; L2]              (观测器增益)
 * 
 * 优点：
 * - 同时估计位置和速度
 * - 对噪声鲁棒性好
 * - 可调节增益平衡响应和稳定性
 */
typedef struct {
    q_val_t pos_est;        // 位置估计值
    q_val_t vel_est;        // 速度估计值
    q_val_t sample_time;    // 采样周期 Ts
    q_val_t gain_L1;        // 观测器增益 L1 (位置校正)
    q_val_t gain_L2;        // 观测器增益 L2 (速度校正)
    bool    initialized;    // 是否已初始化
} foc_luenberger_t;

/**
 * @brief 初始化 Luenberger 观测器
 * @param obs 观测器对象指针
 * @param sample_time 采样周期 Ts (秒, Q24格式)
 * @param bandwidth 期望带宽 (Hz, Q24格式)
 * 
 * 增益自动计算：
 * L1 = 2 * ζ * ωn
 * L2 = ωn^2
 * 其中 ωn = 2π * bandwidth, ζ = 0.707 (临界阻尼)
 * 
 * 示例: foc_luenberger_init(&obs, FLOAT_TO_Q(0.0001f), FLOAT_TO_Q(100.0f));
 *       // 采样周期 100us, 带宽 100Hz
 */
void foc_luenberger_init(foc_luenberger_t *obs, q_val_t sample_time, q_val_t bandwidth);

/**
 * @brief 更新 Luenberger 观测器
 * @param obs 观测器对象指针
 * @param pos_measured 测量的位置 (Q24格式)
 * @param accel_input 加速度输入 (可选, 通常为0)
 * @return 估计的速度 (Q24格式)
 */
q_val_t foc_luenberger_update(foc_luenberger_t *obs, q_val_t pos_measured, q_val_t accel_input);

/**
 * @brief 重置 Luenberger 观测器
 * @param obs 观测器对象指针
 * @param init_pos 初始位置
 * @param init_vel 初始速度
 */
void foc_luenberger_reset(foc_luenberger_t *obs, q_val_t init_pos, q_val_t init_vel);

/* ========================================
 * 跟踪 PLL (Phase Locked Loop)
 * ======================================== */

/**
 * @brief 跟踪 PLL 结构体
 * 
 * 原理：使用 PI 控制器锁定位置相位
 * 
 * 相位误差：e = pos_measured - pos_estimated
 * 速度更新：vel += Kp*e + Ki*∫e
 * 位置更新：pos += vel * Ts
 * 
 * 优点：
 * - 对周期性信号跟踪效果好
 * - 自动适应速度变化
 * - 低速时稳定性好
 */
typedef struct {
    q_val_t pos_est;        // 位置估计值
    q_val_t vel_est;        // 速度估计值
    q_val_t integ_sum;      // 积分累计
    q_val_t sample_time;    // 采样周期 Ts
    q_val_t kp;             // 比例增益
    q_val_t ki;             // 积分增益
    q_val_t vel_max;        // 速度限幅
    q_val_t vel_min;        // 速度下限
    bool    initialized;    // 是否已初始化
} foc_pll_t;

/**
 * @brief 初始化跟踪 PLL
 * @param pll PLL 对象指针
 * @param sample_time 采样周期 Ts (秒, Q24格式)
 * @param bandwidth 期望带宽 (Hz, Q24格式)
 * @param vel_limit 速度限幅 (Q24格式)
 * 
 * 增益自动计算：
 * Kp = 2 * ζ * ωn
 * Ki = ωn^2 * Ts
 * 其中 ωn = 2π * bandwidth, ζ = 0.707
 * 
 * 示例: foc_pll_init(&pll, FLOAT_TO_Q(0.0001f), FLOAT_TO_Q(50.0f), FLOAT_TO_Q(1000.0f));
 *       // 采样周期 100us, 带宽 50Hz, 速度限幅 1000
 */
void foc_pll_init(foc_pll_t *pll, q_val_t sample_time, q_val_t bandwidth, q_val_t vel_limit);

/**
 * @brief 更新跟踪 PLL
 * @param pll PLL 对象指针
 * @param pos_measured 测量的位置 (Q24格式)
 * @return 估计的速度 (Q24格式)
 */
q_val_t foc_pll_update(foc_pll_t *pll, q_val_t pos_measured);

/**
 * @brief 重置跟踪 PLL
 * @param pll PLL 对象指针
 * @param init_pos 初始位置
 * @param init_vel 初始速度
 */
void foc_pll_reset(foc_pll_t *pll, q_val_t init_pos, q_val_t init_vel);

/* ========================================
 * 速度估计器选择器
 * ======================================== */

/**
 * @brief 速度估计器类型
 */
typedef enum {
    VEL_EST_NONE,           // 不使用估计器（直接使用传感器值）
    VEL_EST_WINDOW,         // 滑动窗口估计器
    VEL_EST_LUENBERGER,     // Luenberger 观测器
    VEL_EST_PLL             // 跟踪 PLL
} vel_estimator_type_t;

/**
 * @brief 速度估计器联合体
 * 
 * 用于在运行时选择不同的估计器
 */
typedef struct {
    vel_estimator_type_t type;          // 当前使用的估计器类型
    
    union {
        foc_vel_estimator_t window;     // 滑动窗口估计器
        foc_luenberger_t    luenberger; // Luenberger 观测器
        foc_pll_t           pll;        // 跟踪 PLL
    } estimator;
    
    q_val_t vel_output;                 // 最终输出速度
} foc_vel_observer_t;

/**
 * @brief 初始化速度观测器
 * @param obs 观测器对象指针
 * @param type 估计器类型
 * @param sample_time 采样周期 Ts (秒, Q24格式)
 * @param param1 参数1 (窗口大小 或 带宽)
 * @param param2 参数2 (速度限幅, 仅 PLL 使用)
 */
void foc_vel_observer_init(foc_vel_observer_t *obs, vel_estimator_type_t type, 
                           q_val_t sample_time, q_val_t param1, q_val_t param2);

/**
 * @brief 更新速度观测器
 * @param obs 观测器对象指针
 * @param pos_measured 测量的位置 (Q24格式)
 * @return 估计的速度 (Q24格式)
 */
q_val_t foc_vel_observer_update(foc_vel_observer_t *obs, q_val_t pos_measured);

/**
 * @brief 切换速度估计器类型
 * @param obs 观测器对象指针
 * @param type 新的估计器类型
 */
void foc_vel_observer_switch(foc_vel_observer_t *obs, vel_estimator_type_t type);

#endif // FOC_OBSERVER_H

