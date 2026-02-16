/**
 * @file foc_core.h
 * @brief FOC 核心控制器
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 * 
 * 本文件定义了 FOC 电机控制器的核心结构和接口。
 * 
 * 主要功能：
 * - 多环控制（位置环、速度环、电流环）
 * - 状态机管理（IDLE、CALIB、ALIGN、OPENLOOP、RUN、FAULT）
 * - 信号调理（滤波、斜坡、校准）
 * - 速度估计（观测器）
 * - 开环控制（V/f、I/f）
 * - 故障检测与保护
 */

#ifndef FOC_CORE_H
#define FOC_CORE_H

#include "foc_types.h"
#include "foc_components.h"
#include "foc_hal.h"
#include "foc_filter.h"
#include "foc_observer.h"
#include "foc_openloop.h"

/**
 * @defgroup FOC_Core FOC 核心控制器
 * @{
 */

/**
 * @brief FOC 电机控制器主结构体
 * 
 * 包含电机控制所需的所有状态、参数和控制器对象。
 * 
 * 结构组织：
 * 1. 基础配置与状态
 * 2. 数据流（指令与反馈）
 * 3. 控制器对象（PID）
 * 4. 输出变量（电压）
 * 5. 校准与对齐
 * 6. 斜坡规划
 * 7. 电机参数
 * 8. 滤波器与信号调理
 * 9. 速度估计与观测器
 * 10. 开环控制
 * 11. 故障检测与处理
 * 12. 硬件接口
 * 
 * @note 所有定点数均为 Q24 格式
 */
typedef struct {
    /* ========================================
     * 1. 基础配置与状态
     * ======================================== */
    
    foc_state_t state;          /**< 电机运行状态 */
    ctrl_mode_t mode;           /**< 控制模式（电流/速度/位置） */
    uint32_t    error_code;     /**< 错误代码（位掩码） */
    uint32_t    pwm_freq_hz;    /**< PWM 频率（Hz） */
    q_val_t     ts;             /**< 采样周期（秒），Q24 格式 */
    
    /* ========================================
     * 2. 数据流（指令与反馈）
     * ======================================== */
    
    foc_cmd_t   cmd;            /**< 指令与反馈数据 */
    dq_frame_t  dq;             /**< DQ 坐标系数据 */
    
    /* ========================================
     * 3. 控制器对象
     * ======================================== */
    
    pid_t       pid_pos;        /**< 位置环 PID 控制器 */
    pid_t       pid_vel;        /**< 速度环 PID 控制器 */
    pid_t       pid_id;         /**< D 轴电流环 PID 控制器 */
    pid_t       pid_iq;         /**< Q 轴电流环 PID 控制器 */
    
    /* ========================================
     * 4. 输出变量（用于 SVPWM）
     * ======================================== */
    
    q_val_t     v_alpha;        /**< Alpha 轴电压，Q24 格式 */
    q_val_t     v_beta;         /**< Beta 轴电压，Q24 格式 */
    q_val_t     v_d;            /**< D 轴电压，Q24 格式 */
    q_val_t     v_q;            /**< Q 轴电压，Q24 格式 */
    
    /* ========================================
     * 5. 校准与对齐相关
     * ======================================== */
    
    uint32_t    align_cnt;      /**< 对齐计数器（用于延时） */
    uint32_t    align_time_ms;  /**< 对齐总时间（毫秒） */
    q_val_t     align_voltage;  /**< 对齐电压（V），Q24 格式 */
    q_val_t     zero_offset;    /**< 零点偏差（电角度），Q24 格式 */
    
    /* ========================================
     * 6. 斜坡规划（用于慢速环）
     * ======================================== */
    
    q_val_t     ramp_curr;      /**< 当前规划值，Q24 格式 */
    q_val_t     ramp_step;      /**< 步进值（决定加减速快慢），Q24 格式 */
    
    /* ========================================
     * 7. 电机参数
     * ======================================== */
    
    uint8_t     pole_pairs;     /**< 极对数 */
    q_val_t     rated_current;  /**< 额定电流（A），Q24 格式 */
    q_val_t     max_current;    /**< 最大电流限制（A），Q24 格式 */
    
    /* ========================================
     * 8. 滤波器与信号调理
     * ======================================== */
    
    foc_lpf_t   lpf_ia;         /**< A 相电流低通滤波器 */
    foc_lpf_t   lpf_ib;         /**< B 相电流低通滤波器 */
    foc_lpf_t   lpf_vel;        /**< 速度低通滤波器 */
    foc_ramp_t  ramp_vel;       /**< 速度斜坡发生器 */
    foc_ramp_t  ramp_pos;       /**< 位置斜坡发生器 */
    foc_calib_t calib;          /**< 电流偏置校准 */
    
    /* ========================================
     * 9. 速度估计与观测器
     * ======================================== */
    
    foc_vel_observer_t vel_obs; /**< 速度观测器 */
    bool    use_vel_observer;   /**< 是否使用速度观测器 */
    
    /* ========================================
     * 10. 开环控制
     * ======================================== */
    
    foc_vf_t vf_ctrl;           /**< V/f 控制器 */
    foc_if_t if_ctrl;           /**< I/f 控制器 */
    bool     use_vf_mode;       /**< true = V/f, false = I/f */
    
    /* ========================================
     * 11. 故障检测与处理
     * ======================================== */
    
    foc_fault_detector_t fault_detector;  /**< 故障检测器 */
    
    /* ========================================
     * 12. 硬件接口指针（实现完全解耦）
     * ======================================== */
    
    const foc_hal_interface_t *hal;  /**< 硬件抽象层接口 */

} foc_motor_t;

/* ========================================
 * 公共 API
 * ======================================== */

/**
 * @brief 初始化 FOC 电机控制器
 * 
 * 初始化电机控制器的所有组件：
 * - 设置硬件接口
 * - 初始化 PID 控制器
 * - 初始化滤波器
 * - 初始化观测器
 * - 初始化故障检测器
 * - 设置默认参数
 * 
 * @param ctx 电机控制器上下文指针
 * @param hal_impl 硬件抽象层接口实现
 * 
 * @note 调用后需要配置电机参数（极对数、额定电流等）
 * 
 * @example
 * @code
 * foc_motor_t motor;
 * foc_init(&motor, &my_hal);
 * 
 * // 配置电机参数
 * motor.pole_pairs = 7;
 * motor.rated_current = FLOAT_TO_Q(10.0f);
 * motor.max_current = FLOAT_TO_Q(20.0f);
 * 
 * // 配置 PID 参数
 * motor.pid_iq.kp = FLOAT_TO_Q(0.1f);
 * motor.pid_iq.ki = FLOAT_TO_Q(0.01f);
 * @endcode
 */
void foc_init(foc_motor_t *ctx, const foc_hal_interface_t *hal_impl);

/**
 * @brief 快速控制环路（在高频中断中调用）
 * 
 * 执行 FOC 的核心控制算法：
 * 1. 读取传感器数据（电流、位置）
 * 2. 信号滤波
 * 3. Clarke 变换（ABC → αβ）
 * 4. Park 变换（αβ → dq）
 * 5. 电流环 PID 控制
 * 6. 反 Park 变换（dq → αβ）
 * 7. SVPWM 计算
 * 8. 输出 PWM
 * 
 * 调用频率：
 * - 推荐：10kHz ~ 20kHz
 * - 最低：5kHz
 * - 最高：50kHz
 * 
 * @param ctx 电机控制器上下文指针
 * 
 * @note 必须在定时器中断中调用，保证实时性
 * 
 * @example
 * @code
 * void TIM1_IRQHandler(void) {
 *     foc_loop_fast(&motor);
 *     TIM1->SR = 0;  // 清除中断标志
 * }
 * @endcode
 */
void foc_loop_fast(foc_motor_t *ctx);

/**
 * @brief 慢速控制环路（在主循环或低频定时器中调用）
 * 
 * 执行低频任务：
 * 1. 速度环 PID 控制
 * 2. 位置环 PID 控制
 * 3. 斜坡规划
 * 4. 速度估计
 * 5. 故障检测
 * 6. 状态机管理
 * 
 * 调用频率：
 * - 推荐：1kHz
 * - 最低：100Hz
 * - 最高：5kHz
 * 
 * @param ctx 电机控制器上下文指针
 * 
 * @note 可以在主循环中调用，也可以在低频定时器中调用
 * 
 * @example
 * @code
 * // 方式 1：主循环
 * while (1) {
 *     foc_loop_slow(&motor);
 *     delay_ms(1);  // 1kHz
 * }
 * 
 * // 方式 2：定时器中断
 * void TIM2_IRQHandler(void) {
 *     foc_loop_slow(&motor);
 *     TIM2->SR = 0;
 * }
 * @endcode
 */
void foc_loop_slow(foc_motor_t *ctx);

/** @} */ // end of FOC_Core

#endif // FOC_CORE_H
