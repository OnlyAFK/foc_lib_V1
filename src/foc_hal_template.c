/* foc_hal_template.c - 硬件抽象层实现模板 */
#include "foc_hal.h"
#include "foc_math.h"
#include <stdint.h>

/* * 这是一个具体硬件的私有结构体 
 * 用来存放诸如 TIM_HandleTypeDef (STM32) 或者寄存器基地址
 */
typedef struct {
    uint32_t pwm_timer_base;  // 模拟寄存器基地址
    uint32_t adc_base;        // 模拟 ADC 地址
} stm32_driver_t;

/* 实例化一个私有对象 */
static stm32_driver_t g_motor1_hw = {0x40000000, 0x50000000};

/* 1. 实现 PWM 设置接口 */
static void impl_set_pwm(void *driver_ctx, q_val_t da, q_val_t db, q_val_t dc) {
    stm32_driver_t *hw = (stm32_driver_t *)driver_ctx;
    
    /* 将 Q24 (0.0~1.0) 转换为 计数器值 (0 ~ ARR) */
    // 假设 ARR = 1000
    uint16_t ccr_a = (da * 1000) >> FOC_Q_SHIFT;
    uint16_t ccr_b = (db * 1000) >> FOC_Q_SHIFT;
    uint16_t ccr_c = (dc * 1000) >> FOC_Q_SHIFT;

    /* 写寄存器 (伪代码) */
    // HW_REG(hw->pwm_timer_base + CCR1) = ccr_a;
    // HW_REG(hw->pwm_timer_base + CCR2) = ccr_b;
    // HW_REG(hw->pwm_timer_base + CCR3) = ccr_c;
}

/* 2. 实现电流读取接口 */
static void impl_get_currents(void *driver_ctx, q_val_t *ia, q_val_t *ib, q_val_t *ic) {
    stm32_driver_t *hw = (stm32_driver_t *)driver_ctx;
    
    /* 读 ADC 原始值 */
    int16_t raw_a = 0; // HW_REG(hw->adc_base + DR1);
    int16_t raw_b = 0;
    
    /* 转换为物理量 (定点化) */
    // 电流 = (ADC值 - 偏置) * 比例系数
    // *ia = (raw_a - offset) * k_amp_per_bit;
    // *ib = ...
    // *ic = -(*ia + *ib); // 只有两路采样时
}

/* 3. 实现传感器读取接口 */
static void impl_get_sensor(void *driver_ctx, q_val_t *mech_pos, q_val_t *mech_vel) {
    /* 读取编码器 SPI 或 ABI 计数器 */
    // *mech_pos = ... 归一化到 0 ~ FOC_ONE
}

static void impl_enable(void *driver_ctx, bool enable) {
    if(enable) {
        // 开启 PWM 输出
    } else {
        // 刹车或高阻态
    }
}

/* 4. 对外暴露的接口结构体实例 */
const foc_hal_interface_t g_hal_stm32_impl = {
    .set_pwm = impl_set_pwm,
    .get_phase_currents = impl_get_currents,
    .get_sensor_data = impl_get_sensor,
    .enable_inverter = impl_enable,
    .driver_ctx = &g_motor1_hw  // 把私有数据传进去
};
