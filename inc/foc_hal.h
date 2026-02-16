/* foc_hal.h - 硬件抽象层接口定义 */
#ifndef FOC_HAL_H
#define FOC_HAL_H

#include "foc_types.h"

/* 向下调用的硬件接口 */
typedef struct {
    /* 设置 PWM 占空比 (输入为 Q格式的 0.0 ~ 1.0) */
    void (*set_pwm)(void *driver_ctx, q_val_t duty_a, q_val_t duty_b, q_val_t duty_c);
    
    /* 读取相电流 (返回定点格式的安培值) */
    void (*get_phase_currents)(void *driver_ctx, q_val_t *ia, q_val_t *ib, q_val_t *ic);
    
    /* 读取传感器 (位置/速度) */
    void (*get_sensor_data)(void *driver_ctx, q_val_t *mech_angle, q_val_t *mech_vel);
    
    /* 使能/禁用 逆变器 */
    void (*enable_inverter)(void *driver_ctx, bool enable);

    /* 硬件特定的驱动句柄/上下文 (例如保存了具体寄存器地址) */
    void *driver_ctx; 
} foc_hal_interface_t;

#endif // FOC_HAL_H
