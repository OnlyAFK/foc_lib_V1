/**
 * @file foc_components.h
 * @brief FOC 基础组件定义
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 * 
 * 本文件定义了 FOC 控制中使用的基础组件：
 * - PID 控制器
 * - DQ 坐标系数据结构
 * - 指令和反馈数据结构
 */

#ifndef FOC_COMPONENTS_H
#define FOC_COMPONENTS_H

#include "foc_types.h"

/**
 * @defgroup FOC_Components 基础组件
 * @{
 */

/**
 * @brief PID 控制器结构体
 * 
 * 实现标准的 PID 控制算法：
 * output = Kp * error + Ki * ∫error + Kd * d(error)/dt
 * 
 * 特点：
 * - 支持积分抗饱和
 * - 输出限幅
 * - 定点数运算
 * 
 * @note 所有参数均为 Q24 格式
 */
typedef struct {
    q_val_t kp;             /**< 比例系数 Kp */
    q_val_t ki;             /**< 积分系数 Ki */
    q_val_t kd;             /**< 微分系数 Kd */
    
    q_val_t integ_sum;      /**< 积分累计项 */
    q_val_t out_max;        /**< 输出上限 */
    q_val_t out_min;        /**< 输出下限 */
    
    q_val_t err_prev;       /**< 上一次误差（用于微分项） */
} pid_t;

/**
 * @brief DQ 坐标系数据结构
 * 
 * 包含 FOC 控制中的所有坐标变换数据：
 * - ABC 三相坐标系（静止坐标系）
 * - αβ 两相坐标系（静止坐标系）
 * - dq 旋转坐标系（同步坐标系）
 * 
 * 变换流程：
 * ABC → αβ (Clarke) → dq (Park)
 * 
 * @note 所有电流值均为 Q24 格式
 */
typedef struct {
    q_val_t i_a;            /**< A 相电流 */
    q_val_t i_b;            /**< B 相电流 */
    q_val_t i_c;            /**< C 相电流 */
    
    q_val_t i_alpha;        /**< Alpha 轴电流（静止坐标系） */
    q_val_t i_beta;         /**< Beta 轴电流（静止坐标系） */
    
    q_val_t i_d;            /**< D 轴电流（直轴，励磁分量） */
    q_val_t i_q;            /**< Q 轴电流（交轴，转矩分量） */
    
    q_val_t cos_theta;      /**< 当前电角度余弦值 */
    q_val_t sin_theta;      /**< 当前电角度正弦值 */
} dq_frame_t;

/**
 * @brief 指令与反馈数据结构
 * 
 * 包含所有控制指令和反馈信号：
 * - 目标值（位置、速度、电流）
 * - 反馈值（位置、速度、电流）
 * - 前馈值（速度、转矩）
 * 
 * 用于多环控制：
 * - 位置环：target_pos → fb_pos
 * - 速度环：target_vel → fb_vel
 * - 电流环：target_iq/id → fb_iq/id
 * 
 * @note 所有值均为 Q24 格式
 */
typedef struct {
    q_val_t target_pos;     /**< 目标位置（机械角度，单位：rad） */
    q_val_t target_vel;     /**< 目标速度（单位：rad/s 或 RPM） */
    q_val_t target_iq;      /**< 目标 Q 轴电流（转矩电流） */
    q_val_t target_id;      /**< 目标 D 轴电流（通常为 0，弱磁时非零） */

    q_val_t fb_pos;         /**< 反馈位置（机械角度） */
    q_val_t fb_vel;         /**< 反馈速度 */
    q_val_t fb_iq;          /**< 反馈 Q 轴电流 */
    q_val_t fb_id;          /**< 反馈 D 轴电流 */
    
    q_val_t ff_vel;         /**< 速度前馈（改善动态响应） */
    q_val_t ff_torque;      /**< 转矩前馈（补偿负载） */
} foc_cmd_t;

/** @} */ // end of FOC_Components

#endif // FOC_COMPONENTS_H
