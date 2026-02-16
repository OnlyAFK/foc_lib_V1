/* foc_core.c - FOC 核心控制逻辑 */
#include "foc_core.h"
#include "foc_algo.h"
#include "foc_math.h"
#include "foc_filter.h"
#include "foc_observer.h"
#include "foc_openloop.h"
#include <string.h>

/* 默认母线电压 (若未连接传感器，可设为定值) */
static q_val_t g_system_vbus = INT_TO_Q(24); // 24V

/* ========================================
 * 私有辅助函数声明
 * ======================================== */
static void foc_state_calib_handler(foc_motor_t *ctx);
static void foc_state_align_handler(foc_motor_t *ctx);
static void foc_state_openloop_handler(foc_motor_t *ctx);
static void foc_state_run_handler(foc_motor_t *ctx);

/* ========================================
 * 公共 API 实现
 * ======================================== */

void foc_init(foc_motor_t *ctx, const foc_hal_interface_t *hal_impl) {
    if (!ctx || !hal_impl) return;
    
    /* 清零上下文 */
    memset(ctx, 0, sizeof(foc_motor_t));
    
    /* 基础配置 */
    ctx->hal = hal_impl;
    ctx->state = FOC_STATE_IDLE;
    ctx->mode = CTRL_MODE_VELOCITY;
    ctx->pole_pairs = 7; // 默认7对极，需根据实际电机修改
    
    /* 电流限制 */
    ctx->rated_current = FLOAT_TO_Q(10.0f);  // 10A 额定
    ctx->max_current = FLOAT_TO_Q(20.0f);    // 20A 峰值
    
    /* 对齐参数 */
    ctx->align_time_ms = 1000;  // 1秒对齐时间
    ctx->align_voltage = FLOAT_TO_Q(2.0f);  // 2V 对齐电压
    
    /* 斜坡参数 */
    ctx->ramp_step = FLOAT_TO_Q(0.1f);  // 每次调用增加 0.1 (需根据调用频率调整)
    
    /* 初始化滤波器 */
    // 电流低通滤波器：截止频率 500Hz，采样频率 10kHz
    foc_lpf_init(&ctx->lpf_ia, FLOAT_TO_Q(500.0f), FLOAT_TO_Q(10000.0f));
    foc_lpf_init(&ctx->lpf_ib, FLOAT_TO_Q(500.0f), FLOAT_TO_Q(10000.0f));
    
    // 速度低通滤波器：截止频率 50Hz，采样频率 10kHz
    foc_lpf_init(&ctx->lpf_vel, FLOAT_TO_Q(50.0f), FLOAT_TO_Q(10000.0f));
    
    // 速度斜坡发生器：上升/下降步长根据加速度要求设置
    // 假设 10kHz 采样，0.1 步长 = 1000 单位/秒 的加速度
    foc_ramp_init(&ctx->ramp_vel, FLOAT_TO_Q(0.1f), FLOAT_TO_Q(0.1f),
                  FLOAT_TO_Q(-1000.0f), FLOAT_TO_Q(1000.0f));
    
    // 位置斜坡发生器
    foc_ramp_init(&ctx->ramp_pos, FLOAT_TO_Q(0.5f), FLOAT_TO_Q(0.5f),
                  FLOAT_TO_Q(-36000.0f), FLOAT_TO_Q(36000.0f));  // ±100圈
    
    // 电流偏置校准：采样 5000 次
    foc_calib_init(&ctx->calib, 5000);
    
    /* 初始化速度观测器 */
    // 默认使用 Luenberger 观测器，带宽 100Hz
    q_val_t sample_time = FLOAT_TO_Q(0.0001f);  // 100us = 10kHz
    foc_vel_observer_init(&ctx->vel_obs, VEL_EST_LUENBERGER, 
                          sample_time, FLOAT_TO_Q(100.0f), 0);
    ctx->use_vel_observer = true;  // 默认启用观测器
    
    /* 初始化开环控制器 */
    // V/f 控制器：V/f = 0.1 V/Hz, 起始电压 2V, 斜坡 50Hz/s
    foc_vf_init(&ctx->vf_ctrl, FLOAT_TO_Q(0.1f), FLOAT_TO_Q(2.0f), 
                FLOAT_TO_Q(50.0f), sample_time);
    
    // I/f 控制器：I/f = 0.02 A/Hz, 起始电流 1A, 斜坡 50Hz/s
    foc_if_init(&ctx->if_ctrl, FLOAT_TO_Q(0.02f), FLOAT_TO_Q(1.0f), 
                FLOAT_TO_Q(50.0f), sample_time);
    
    ctx->use_vf_mode = true;  // 默认使用 V/f 模式
    
    /* 初始化故障检测器 */
    foc_fault_detector_init(&ctx->fault_detector);
    // 根据电机参数设置故障阈值
    foc_fault_set_threshold(&ctx->fault_detector, FOC_FAULT_OVERCURRENT, ctx->max_current);
    
    /* 设置 PID 默认参数 (需根据电机调整) */
    // 电流环 Q (转矩)
    ctx->pid_iq.kp = FLOAT_TO_Q(0.1f);
    ctx->pid_iq.ki = FLOAT_TO_Q(0.01f);
    ctx->pid_iq.kd = 0;
    ctx->pid_iq.out_max = g_system_vbus;
    ctx->pid_iq.out_min = -g_system_vbus;
    
    // 电流环 D (磁链)
    ctx->pid_id.kp = FLOAT_TO_Q(0.1f);
    ctx->pid_id.ki = FLOAT_TO_Q(0.01f);
    ctx->pid_id.kd = 0;
    ctx->pid_id.out_max = g_system_vbus;
    ctx->pid_id.out_min = -g_system_vbus;
    
    // 速度环
    ctx->pid_vel.kp = FLOAT_TO_Q(0.5f);
    ctx->pid_vel.ki = FLOAT_TO_Q(0.05f);
    ctx->pid_vel.kd = 0;
    ctx->pid_vel.out_max = ctx->max_current;
    ctx->pid_vel.out_min = -ctx->max_current;
    
    // 位置环
    ctx->pid_pos.kp = FLOAT_TO_Q(1.0f);
    ctx->pid_pos.ki = 0;
    ctx->pid_pos.kd = FLOAT_TO_Q(0.01f);
    ctx->pid_pos.out_max = FLOAT_TO_Q(100.0f);  // 最大速度指令
    ctx->pid_pos.out_min = FLOAT_TO_Q(-100.0f);
}

/* ========================================
 * 快速控制环路 (高频中断中调用)
 * ======================================== */
void foc_loop_fast(foc_motor_t *ctx) {
    if (!ctx || !ctx->hal) return;
    
    /* 状态机分流 */
    switch (ctx->state) {
        case FOC_STATE_IDLE:
            ctx->hal->enable_inverter(ctx->hal->driver_ctx, false);
            return;
            
        case FOC_STATE_CALIB:
            // 电流偏置校准
            ctx->hal->enable_inverter(ctx->hal->driver_ctx, false);
            foc_state_calib_handler(ctx);
            return;
            
        case FOC_STATE_ALIGN:
            ctx->hal->enable_inverter(ctx->hal->driver_ctx, true);
            foc_state_align_handler(ctx);
            break;
            
        case FOC_STATE_OPENLOOP:
            ctx->hal->enable_inverter(ctx->hal->driver_ctx, true);
            foc_state_openloop_handler(ctx);
            break;

        case FOC_STATE_RUN:
            ctx->hal->enable_inverter(ctx->hal->driver_ctx, true);
            foc_state_run_handler(ctx);
            break;
            
        case FOC_STATE_FAULT:
            ctx->hal->enable_inverter(ctx->hal->driver_ctx, false);
            return;
            
        default:
            ctx->state = FOC_STATE_FAULT;
            return;
    }

    /* 公共出口：SVPWM 输出 */
    q_val_t da, db, dc;
    foc_svpwm_calc(ctx->v_alpha, ctx->v_beta, g_system_vbus, &da, &db, &dc);
    ctx->hal->set_pwm(ctx->hal->driver_ctx, da, db, dc);
}

/* ========================================
 * 私有辅助函数实现
 * ======================================== */

/* 校准状态处理 */
static void foc_state_calib_handler(foc_motor_t *ctx) {
    /* 读取原始电流值 */
    q_val_t ia_raw, ib_raw, ic_raw;
    ctx->hal->get_phase_currents(ctx->hal->driver_ctx, &ia_raw, &ib_raw, &ic_raw);
    
    /* 更新校准 */
    bool done = foc_calib_update(&ctx->calib, ia_raw, ib_raw, ic_raw);
    
    if (done) {
        /* 校准完成，自动切换到空闲状态 */
        ctx->state = FOC_STATE_IDLE;
    }
}

/* 对齐状态处理 */
static void foc_state_align_handler(foc_motor_t *ctx) {
    /* 1. 读取传感器 (记录初始位置) */
    ctx->hal->get_sensor_data(ctx->hal->driver_ctx, 
                              &ctx->cmd.fb_pos, &ctx->cmd.fb_vel);
    
    /* 2. 强制设定电角度为 0 (D轴对齐) */
    q_val_t align_angle = 0; 
    
    /* 3. 强制输出电压 (D轴给电压，Q轴为0) */
    ctx->v_d = ctx->align_voltage; 
    ctx->v_q = 0;

    /* 4. 执行逆变换 */
    q_val_t sin_th, cos_th;
    foc_fast_sin_cos(align_angle, &sin_th, &cos_th);
    foc_inv_park_transform(ctx->v_d, ctx->v_q, sin_th, cos_th, 
                           &ctx->v_alpha, &ctx->v_beta);
                           
    /* 5. 计数与状态切换 */
    ctx->align_cnt++;
    
    /* 假设 fast loop 频率为 10kHz (100us 一次)，1秒 = 10000 次 */
    uint32_t max_cnt = ctx->align_time_ms * 10; 
    
    if (ctx->align_cnt >= max_cnt) {
        /* 对齐完成，记录零点偏差 */
        ctx->zero_offset = ctx->cmd.fb_pos; 
        
        /* 切换到运行状态 */
        ctx->state = FOC_STATE_RUN;
        ctx->align_cnt = 0;  // 复位计数器
        
        /* 复位 PID 积分项，防止瞬间突变 */
        ctx->pid_id.integ_sum = 0;
        ctx->pid_iq.integ_sum = 0;
        ctx->pid_vel.integ_sum = 0;
        ctx->pid_pos.integ_sum = 0;
    }
}

/* 开环状态处理 */
static void foc_state_openloop_handler(foc_motor_t *ctx) {
    if (ctx->use_vf_mode) {
        /* V/f 模式 */
        q_val_t v_alpha, v_beta;
        foc_vf_update(&ctx->vf_ctrl, &v_alpha, &v_beta);
        
        ctx->v_alpha = v_alpha;
        ctx->v_beta = v_beta;
    } else {
        /* I/f 模式 */
        q_val_t iq_target, id_target;
        foc_if_update(&ctx->if_ctrl, &iq_target, &id_target);
        
        /* 读取电流 */
        q_val_t ia_raw, ib_raw, ic_raw;
        ctx->hal->get_phase_currents(ctx->hal->driver_ctx, &ia_raw, &ib_raw, &ic_raw);
        
        /* 应用校准和滤波 */
        if (ctx->calib.is_done) {
            foc_calib_apply(&ctx->calib, &ia_raw, &ib_raw, &ic_raw);
        }
        ctx->dq.i_a = foc_lpf_update(&ctx->lpf_ia, ia_raw);
        ctx->dq.i_b = foc_lpf_update(&ctx->lpf_ib, ib_raw);
        ctx->dq.i_c = -(ctx->dq.i_a + ctx->dq.i_b);
        
        /* 获取开环角度 */
        q_val_t angle = foc_if_get_angle(&ctx->if_ctrl);
        q_val_t sin_th, cos_th;
        foc_fast_sin_cos(angle, &sin_th, &cos_th);
        
        /* Clarke 变换 */
        foc_clarke_transform(ctx->dq.i_a, ctx->dq.i_b, 
                             &ctx->dq.i_alpha, &ctx->dq.i_beta);
        
        /* Park 变换 */
        foc_park_transform(ctx->dq.i_alpha, ctx->dq.i_beta, sin_th, cos_th, 
                           &ctx->dq.i_d, &ctx->dq.i_q);
        
        /* 电流环控制 */
        q_val_t err_d = id_target - ctx->dq.i_d;
        q_val_t err_q = iq_target - ctx->dq.i_q;
        
        ctx->v_d = foc_pid_calc(&ctx->pid_id, err_d);
        ctx->v_q = foc_pid_calc(&ctx->pid_iq, err_q);
        
        /* 反 Park 变换 */
        foc_inv_park_transform(ctx->v_d, ctx->v_q, sin_th, cos_th, 
                               &ctx->v_alpha, &ctx->v_beta);
    }
}

/* 运行状态处理 */
static void foc_state_run_handler(foc_motor_t *ctx) {
    /* 1. 传感器采样 */
    q_val_t ia_raw, ib_raw, ic_raw;
    ctx->hal->get_phase_currents(ctx->hal->driver_ctx, &ia_raw, &ib_raw, &ic_raw);
    
    /* 应用电流偏置校准 */
    if (ctx->calib.is_done) {
        foc_calib_apply(&ctx->calib, &ia_raw, &ib_raw, &ic_raw);
    }
    
    /* 电流低通滤波 */
    ctx->dq.i_a = foc_lpf_update(&ctx->lpf_ia, ia_raw);
    ctx->dq.i_b = foc_lpf_update(&ctx->lpf_ib, ib_raw);
    ctx->dq.i_c = -(ctx->dq.i_a + ctx->dq.i_b);  // 基尔霍夫电流定律
    
    /* 读取位置和速度 */
    q_val_t pos_raw, vel_raw;
    ctx->hal->get_sensor_data(ctx->hal->driver_ctx, &pos_raw, &vel_raw);
    
    /* 位置直接使用（通常不需要滤波） */
    ctx->cmd.fb_pos = pos_raw;
    
    /* 速度处理：优先使用观测器，否则使用滤波器 */
    if (ctx->use_vel_observer) {
        /* 使用速度观测器估计速度 */
        ctx->cmd.fb_vel = foc_vel_observer_update(&ctx->vel_obs, pos_raw);
    } else {
        /* 使用低通滤波器 */
        ctx->cmd.fb_vel = foc_lpf_update(&ctx->lpf_vel, vel_raw);
    }

    /* 2. 计算电角度 (机械角度 - 零点偏移) * 极对数 */
    q_val_t mech_angle = ctx->cmd.fb_pos - ctx->zero_offset;
    q_val_t elec_angle = q_mul(mech_angle, INT_TO_Q(ctx->pole_pairs));
    
    /* 3. 计算正余弦 */
    q_val_t sin_th, cos_th;
    foc_fast_sin_cos(elec_angle, &sin_th, &cos_th);

    /* 4. Clarke 变换 */
    foc_clarke_transform(ctx->dq.i_a, ctx->dq.i_b, 
                         &ctx->dq.i_alpha, &ctx->dq.i_beta);

    /* 5. Park 变换 */
    foc_park_transform(ctx->dq.i_alpha, ctx->dq.i_beta, sin_th, cos_th, 
                       &ctx->dq.i_d, &ctx->dq.i_q);

    /* 6. 多环级联控制 */
    q_val_t target_iq = 0;
    q_val_t target_id = 0; // D轴电流通常为0 (除非弱磁)
    
    if (ctx->mode == CTRL_MODE_POSITION) {
        /* 位置斜坡规划 */
        foc_ramp_set_target(&ctx->ramp_pos, ctx->cmd.target_pos);
        q_val_t pos_cmd = foc_ramp_update(&ctx->ramp_pos);
        
        /* 位置环 -> 速度指令 */
        q_val_t pos_err = pos_cmd - ctx->cmd.fb_pos;
        q_val_t vel_cmd = foc_pid_calc(&ctx->pid_pos, pos_err);
        
        /* 速度环 -> 电流指令 */
        q_val_t vel_err = vel_cmd - ctx->cmd.fb_vel;
        target_iq = foc_pid_calc(&ctx->pid_vel, vel_err);
    } 
    else if (ctx->mode == CTRL_MODE_VELOCITY) {
        /* 速度斜坡规划 */
        foc_ramp_set_target(&ctx->ramp_vel, ctx->cmd.target_vel);
        q_val_t vel_cmd = foc_ramp_update(&ctx->ramp_vel);
        
        /* 速度环 -> 电流指令 */
        q_val_t vel_err = vel_cmd - ctx->cmd.fb_vel;
        target_iq = foc_pid_calc(&ctx->pid_vel, vel_err);
        
        /* 加上前馈 */
        target_iq += ctx->cmd.ff_torque;
    } 
    else if (ctx->mode == CTRL_MODE_CURRENT) {
        /* 直接使用电流指令 */
        target_iq = ctx->cmd.target_iq;
        target_id = ctx->cmd.target_id;
    }
    
    /* 电流限幅保护 */
    target_iq = q_sat(target_iq, -ctx->max_current, ctx->max_current);
    target_id = q_sat(target_id, -ctx->max_current, ctx->max_current);

    /* 7. 电流环 */
    q_val_t err_d = target_id - ctx->dq.i_d;
    q_val_t err_q = target_iq - ctx->dq.i_q;

    ctx->v_d = foc_pid_calc(&ctx->pid_id, err_d);
    ctx->v_q = foc_pid_calc(&ctx->pid_iq, err_q);

    /* 8. 反 Park 变换 */
    foc_inv_park_transform(ctx->v_d, ctx->v_q, sin_th, cos_th, 
                           &ctx->v_alpha, &ctx->v_beta);
}
