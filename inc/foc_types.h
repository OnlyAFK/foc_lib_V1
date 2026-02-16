/**
 * @file foc_types.h
 * @brief FOC 库基础类型定义
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 * 
 * 本文件定义了 FOC 库使用的所有基础数据类型，包括：
 * - 定点数类型和转换宏
 * - 电机运行状态枚举
 * - 控制模式枚举
 */

#ifndef FOC_TYPES_H
#define FOC_TYPES_H

#include "foc_config.h"
#include <stdint.h>
#include <stdbool.h>

/**
 * @defgroup FOC_Types 基础类型定义
 * @{
 */

/**
 * @brief 定点数类型 (Q24 格式)
 * 
 * Q24 格式：1位符号 + 7位整数 + 24位小数
 * - 范围：-128.0 ~ +127.999999
 * - 精度：约 0.000000059 (2^-24)
 * - 适用于无 FPU 的 MCU
 */
typedef int32_t q_val_t;

/**
 * @brief 浮点数转定点数 (编译时常量)
 * @param f 浮点数值
 * @return 定点数值 (Q24 格式)
 * @note 仅用于编译时常量初始化
 * @example
 * @code
 * q_val_t pi = FLOAT_TO_Q(3.14159f);
 * @endcode
 */
#define FLOAT_TO_Q(f)   ((q_val_t)((f) * (float)FOC_ONE))

/**
 * @brief 整数转定点数
 * @param i 整数值
 * @return 定点数值 (Q24 格式)
 * @example
 * @code
 * q_val_t ten = INT_TO_Q(10);  // 10.0
 * @endcode
 */
#define INT_TO_Q(i)     ((q_val_t)((i) << FOC_Q_SHIFT))

/**
 * @brief 定点数转浮点数 (仅用于调试)
 * @param q 定点数值 (Q24 格式)
 * @return 浮点数值
 * @warning 仅用于调试输出，不要在实时代码中使用
 * @example
 * @code
 * float f = Q_TO_FLOAT(val);
 * printf("Value: %f\n", f);
 * @endcode
 */
#define Q_TO_FLOAT(q)   ((float)(q) / (float)FOC_ONE)

/**
 * @brief 电机运行状态
 * 
 * 状态转换流程：
 * IDLE → CALIB → ALIGN → OPENLOOP → RUN
 *   ↓                                  ↓
 * FAULT ←---------------------------←--
 */
typedef enum {
    FOC_STATE_IDLE,         /**< 空闲/停止状态，逆变器关闭 */
    FOC_STATE_CALIB,        /**< 校准模式，进行电流偏置校准 */
    FOC_STATE_ALIGN,        /**< 预定位，强制转子到已知位置 */
    FOC_STATE_OPENLOOP,     /**< 开环运行，V/f 或 I/f 控制 */
    FOC_STATE_RUN,          /**< 闭环运行，正常 FOC 控制 */
    FOC_STATE_FAULT         /**< 故障保护，逆变器关闭 */
} foc_state_t;

/**
 * @brief 控制模式
 * 
 * 控制层级：
 * - CURRENT: 电流环（最内环）
 * - VELOCITY: 速度环 → 电流环
 * - POSITION: 位置环 → 速度环 → 电流环
 */
typedef enum {
    CTRL_MODE_CURRENT,      /**< 纯电流环（力矩控制） */
    CTRL_MODE_VELOCITY,     /**< 速度环控制 */
    CTRL_MODE_POSITION      /**< 位置环控制 */
} ctrl_mode_t;

/** @} */ // end of FOC_Types

#endif // FOC_TYPES_H
