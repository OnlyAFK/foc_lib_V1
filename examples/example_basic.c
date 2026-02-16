/**
 * @file example_basic.c
 * @brief FOC 库基础使用示例
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 * 
 * 本示例展示如何使用 FOC 库控制一个简单的 BLDC 电机。
 */

#include "../inc/foc_core.h"
#include <stdio.h>

/* ========================================
 * 硬件接口实现（模拟）
 * ======================================== */

/**
 * @brief 模拟 PWM 输出
 */
void my_set_pwm(q_val_t duty_a, q_val_t duty_b, q_val_t duty_c, void *ctx) {
    float da = Q_TO_FLOAT(duty_a);
    float db = Q_TO_FLOAT(duty_b);
    float dc = Q_TO_FLOAT(duty_c);
    
    printf("  PWM: A=%.3f, B=%.3f, C=%.3f\n", da, db, dc);
}

/**
 * @brief 模拟电流采样
 */
void my_get_currents(q_val_t *ia, q_val_t *ib, q_val_t *ic, void *ctx) {
    // 模拟电流值
    *ia = FLOAT_TO_Q(5.0f);
    *ib = FLOAT_TO_Q(-2.5f);
    *ic = FLOAT_TO_Q(-2.5f);
}

/**
 * @brief 模拟传感器读取
 */
void my_get_sensor(q_val_t *position, q_val_t *velocity, void *ctx) {
    static float pos = 0.0f;
    static float vel = 100.0f;  // 100 RPM
    
    pos += vel * 0.0001f;  // 假设 10kHz 采样
    if (pos > 6.28318f) pos -= 6.28318f;
    
    *position = FLOAT_TO_Q(pos);
    *velocity = FLOAT_TO_Q(vel);
}

/**
 * @brief 模拟逆变器使能
 */
void my_enable_inverter(bool enable, void *ctx) {
    printf("  逆变器: %s\n", enable ? "使能" : "禁用");
}

/* 硬件接口定义 */
const foc_hal_interface_t my_hal = {
    .set_pwm = my_set_pwm,
    .get_phase_currents = my_get_currents,
    .get_sensor_data = my_get_sensor,
    .enable_inverter = my_enable_inverter,
    .driver_ctx = NULL
};

/* ========================================
 * 主程序
 * ======================================== */

int main(void) {
    printf("========================================\n");
    printf("FOC 库基础使用示例\n");
    printf("========================================\n\n");
    
    /* 1. 初始化电机控制器 */
    printf("1. 初始化电机控制器\n");
    foc_motor_t motor;
    foc_init(&motor, &my_hal);
    
    /* 2. 配置电机参数 */
    printf("2. 配置电机参数\n");
    motor.pole_pairs = 7;                           // 7 对极
    motor.rated_current = FLOAT_TO_Q(10.0f);        // 额定电流 10A
    motor.max_current = FLOAT_TO_Q(20.0f);          // 最大电流 20A
    motor.pwm_freq_hz = 20000;                      // PWM 频率 20kHz
    motor.ts = FLOAT_TO_Q(1.0f / 10000.0f);         // 采样周期 100us (10kHz)
    
    /* 3. 配置 PID 参数 */
    printf("3. 配置 PID 参数\n");
    
    // 电流环 PID
    motor.pid_iq.kp = FLOAT_TO_Q(0.1f);
    motor.pid_iq.ki = FLOAT_TO_Q(0.01f);
    motor.pid_iq.kd = 0;
    motor.pid_iq.out_max = FLOAT_TO_Q(24.0f);       // 最大电压 24V
    motor.pid_iq.out_min = FLOAT_TO_Q(-24.0f);
    
    motor.pid_id.kp = FLOAT_TO_Q(0.1f);
    motor.pid_id.ki = FLOAT_TO_Q(0.01f);
    motor.pid_id.kd = 0;
    motor.pid_id.out_max = FLOAT_TO_Q(24.0f);
    motor.pid_id.out_min = FLOAT_TO_Q(-24.0f);
    
    // 速度环 PID
    motor.pid_vel.kp = FLOAT_TO_Q(0.05f);
    motor.pid_vel.ki = FLOAT_TO_Q(0.005f);
    motor.pid_vel.kd = 0;
    motor.pid_vel.out_max = FLOAT_TO_Q(10.0f);      // 最大电流指令 10A
    motor.pid_vel.out_min = FLOAT_TO_Q(-10.0f);
    
    printf("  电流环: Kp=0.1, Ki=0.01\n");
    printf("  速度环: Kp=0.05, Ki=0.005\n");
    
    /* 4. 配置滤波器 */
    printf("4. 配置滤波器\n");
    foc_lpf_init(&motor.lpf_ia, FLOAT_TO_Q(0.1f));  // 截止频率系数 0.1
    foc_lpf_init(&motor.lpf_ib, FLOAT_TO_Q(0.1f));
    foc_lpf_init(&motor.lpf_vel, FLOAT_TO_Q(0.05f));
    printf("  电流滤波器: alpha=0.1\n");
    printf("  速度滤波器: alpha=0.05\n");
    
    /* 5. 电流校准 */
    printf("\n5. 电流偏置校准\n");
    motor.state = FOC_STATE_CALIB;
    
    // 模拟校准过程（通常需要 0.5 秒）
    for (int i = 0; i < 5000; i++) {
        foc_loop_fast(&motor);
        if (motor.calib.is_done) {
            printf("  校准完成！\n");
            printf("  偏置: ia_offset=%f, ib_offset=%f\n",
                   Q_TO_FLOAT(motor.calib.ia_offset),
                   Q_TO_FLOAT(motor.calib.ib_offset));
            break;
        }
    }
    
    /* 6. 电机对齐 */
    printf("\n6. 电机对齐\n");
    motor.state = FOC_STATE_ALIGN;
    motor.align_time_ms = 500;                      // 对齐 500ms
    motor.align_voltage = FLOAT_TO_Q(2.0f);         // 对齐电压 2V
    
    // 模拟对齐过程
    for (int i = 0; i < 5000; i++) {
        foc_loop_fast(&motor);
        if (motor.state == FOC_STATE_IDLE) {
            printf("  对齐完成！\n");
            break;
        }
    }
    
    /* 7. 启动电机（速度模式） */
    printf("\n7. 启动电机（速度模式）\n");
    motor.mode = CTRL_MODE_VELOCITY;
    motor.cmd.target_vel = FLOAT_TO_Q(100.0f);      // 目标速度 100 RPM
    motor.state = FOC_STATE_RUN;
    
    printf("  目标速度: 100 RPM\n");
    printf("  控制模式: 速度环\n");
    
    /* 8. 运行控制循环 */
    printf("\n8. 运行控制循环（模拟 1 秒）\n");
    for (int i = 0; i < 10000; i++) {
        // 快速环路（10kHz）
        foc_loop_fast(&motor);
        
        // 慢速环路（1kHz）
        if (i % 10 == 0) {
            foc_loop_slow(&motor);
        }
        
        // 每 1000 次打印一次状态
        if (i % 1000 == 0) {
            printf("\n  [%d ms] 状态:\n", i / 10);
            printf("    速度: %.1f RPM (目标: %.1f)\n",
                   Q_TO_FLOAT(motor.cmd.fb_vel),
                   Q_TO_FLOAT(motor.cmd.target_vel));
            printf("    电流: Id=%.2f A, Iq=%.2f A\n",
                   Q_TO_FLOAT(motor.dq.i_d),
                   Q_TO_FLOAT(motor.dq.i_q));
            printf("    电压: Vd=%.2f V, Vq=%.2f V\n",
                   Q_TO_FLOAT(motor.v_d),
                   Q_TO_FLOAT(motor.v_q));
        }
    }
    
    /* 9. 停止电机 */
    printf("\n9. 停止电机\n");
    motor.state = FOC_STATE_IDLE;
    foc_loop_fast(&motor);
    
    printf("\n========================================\n");
    printf("示例完成！\n");
    printf("========================================\n");
    
    return 0;
}

