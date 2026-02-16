/* foc_observer.c - 速度估计与观测器模块实现 */
#include "foc_observer.h"
#include "foc_math.h"
#include <string.h>

/* ========================================
 * 滑动窗口速度估计器
 * ======================================== */

void foc_vel_estimator_init(foc_vel_estimator_t *est, uint8_t window_size, q_val_t sample_time) {
    if (!est) return;
    
    /* 限制窗口大小 */
    if (window_size < 2) window_size = 2;
    if (window_size > FOC_VEL_WINDOW_MAX) window_size = FOC_VEL_WINDOW_MAX;
    
    est->window_size = window_size;
    est->sample_time = sample_time;
    est->vel_estimate = 0;
    est->index = 0;
    est->count = 0;
    est->initialized = false;
    
    /* 清空缓冲区 */
    memset(est->pos_buffer, 0, sizeof(est->pos_buffer));
}

q_val_t foc_vel_estimator_update(foc_vel_estimator_t *est, q_val_t position) {
    if (!est) return 0;
    
    /* 首次调用时初始化 */
    if (!est->initialized) {
        /* 填充整个缓冲区为当前位置 */
        for (uint8_t i = 0; i < est->window_size; i++) {
            est->pos_buffer[i] = position;
        }
        est->initialized = true;
        est->vel_estimate = 0;
        return 0;
    }
    
    /* 保存当前位置到缓冲区 */
    est->pos_buffer[est->index] = position;
    
    /* 计算旧位置的索引 */
    uint8_t old_index = (est->index + 1) % est->window_size;
    q_val_t old_position = est->pos_buffer[old_index];
    
    /* 更新索引 */
    est->index = old_index;
    
    /* 更新计数 */
    if (est->count < est->window_size) {
        est->count++;
    }
    
    /* 计算速度：v = Δpos / Δt */
    if (est->count >= est->window_size) {
        q_val_t delta_pos = position - old_position;
        q_val_t delta_time = q_mul(est->sample_time, INT_TO_Q(est->window_size));
        
        /* 避免除零 */
        if (delta_time != 0) {
            est->vel_estimate = q_div(delta_pos, delta_time);
        }
    }
    
    return est->vel_estimate;
}

void foc_vel_estimator_reset(foc_vel_estimator_t *est) {
    if (!est) return;
    
    est->vel_estimate = 0;
    est->index = 0;
    est->count = 0;
    est->initialized = false;
    memset(est->pos_buffer, 0, sizeof(est->pos_buffer));
}

/* ========================================
 * Luenberger 观测器
 * ======================================== */

void foc_luenberger_init(foc_luenberger_t *obs, q_val_t sample_time, q_val_t bandwidth) {
    if (!obs) return;
    
    obs->sample_time = sample_time;
    obs->pos_est = 0;
    obs->vel_est = 0;
    obs->initialized = false;
    
    /* 计算观测器增益
     * ωn = 2π * bandwidth
     * ζ = 0.707 (临界阻尼)
     * L1 = 2 * ζ * ωn = 1.414 * ωn
     * L2 = ωn^2
     */
    q_val_t omega_n = q_mul(TWO_PI_Q, bandwidth);
    
    /* L1 = 1.414 * ωn */
    obs->gain_L1 = q_mul(FLOAT_TO_Q(1.414f), omega_n);
    
    /* L2 = ωn^2 */
    obs->gain_L2 = q_mul(omega_n, omega_n);
}

q_val_t foc_luenberger_update(foc_luenberger_t *obs, q_val_t pos_measured, q_val_t accel_input) {
    if (!obs) return 0;
    
    /* 首次调用时初始化 */
    if (!obs->initialized) {
        obs->pos_est = pos_measured;
        obs->vel_est = 0;
        obs->initialized = true;
        return 0;
    }
    
    /* 计算位置误差 */
    q_val_t pos_error = pos_measured - obs->pos_est;
    
    /* 状态预测（开环）
     * pos_pred = pos_est + vel_est * Ts + 0.5 * accel * Ts^2
     * vel_pred = vel_est + accel * Ts
     */
    q_val_t pos_pred = obs->pos_est + q_mul(obs->vel_est, obs->sample_time);
    q_val_t vel_pred = obs->vel_est;
    
    if (accel_input != 0) {
        q_val_t accel_term = q_mul(accel_input, obs->sample_time);
        vel_pred += accel_term;
        pos_pred += q_mul(accel_term, obs->sample_time) >> 1;  // 0.5 * a * Ts^2
    }
    
    /* 状态校正（闭环）
     * pos_est = pos_pred + L1 * error
     * vel_est = vel_pred + L2 * error
     */
    obs->pos_est = pos_pred + q_mul(obs->gain_L1, pos_error);
    obs->vel_est = vel_pred + q_mul(obs->gain_L2, pos_error);
    
    return obs->vel_est;
}

void foc_luenberger_reset(foc_luenberger_t *obs, q_val_t init_pos, q_val_t init_vel) {
    if (!obs) return;
    
    obs->pos_est = init_pos;
    obs->vel_est = init_vel;
    obs->initialized = true;
}

/* ========================================
 * 跟踪 PLL
 * ======================================== */

void foc_pll_init(foc_pll_t *pll, q_val_t sample_time, q_val_t bandwidth, q_val_t vel_limit) {
    if (!pll) return;
    
    pll->sample_time = sample_time;
    pll->pos_est = 0;
    pll->vel_est = 0;
    pll->integ_sum = 0;
    pll->vel_max = vel_limit;
    pll->vel_min = -vel_limit;
    pll->initialized = false;
    
    /* 计算 PI 增益
     * ωn = 2π * bandwidth
     * ζ = 0.707
     * Kp = 2 * ζ * ωn = 1.414 * ωn
     * Ki = ωn^2 * Ts
     */
    q_val_t omega_n = q_mul(TWO_PI_Q, bandwidth);
    
    /* Kp = 1.414 * ωn */
    pll->kp = q_mul(FLOAT_TO_Q(1.414f), omega_n);
    
    /* Ki = ωn^2 * Ts */
    pll->ki = q_mul(q_mul(omega_n, omega_n), sample_time);
}

q_val_t foc_pll_update(foc_pll_t *pll, q_val_t pos_measured) {
    if (!pll) return 0;
    
    /* 首次调用时初始化 */
    if (!pll->initialized) {
        pll->pos_est = pos_measured;
        pll->vel_est = 0;
        pll->integ_sum = 0;
        pll->initialized = true;
        return 0;
    }
    
    /* 计算相位误差 */
    q_val_t phase_error = pos_measured - pll->pos_est;
    
    /* PI 控制器更新速度
     * vel = Kp * error + Ki * ∫error
     */
    pll->integ_sum += phase_error;
    
    q_val_t vel_p = q_mul(pll->kp, phase_error);
    q_val_t vel_i = q_mul(pll->ki, pll->integ_sum);
    
    pll->vel_est = vel_p + vel_i;
    
    /* 速度限幅 */
    pll->vel_est = q_sat(pll->vel_est, pll->vel_min, pll->vel_max);
    
    /* 积分抗饱和 */
    if (pll->vel_est >= pll->vel_max || pll->vel_est <= pll->vel_min) {
        pll->integ_sum -= phase_error;  // 回退积分
    }
    
    /* 更新位置估计 */
    pll->pos_est += q_mul(pll->vel_est, pll->sample_time);
    
    return pll->vel_est;
}

void foc_pll_reset(foc_pll_t *pll, q_val_t init_pos, q_val_t init_vel) {
    if (!pll) return;
    
    pll->pos_est = init_pos;
    pll->vel_est = init_vel;
    pll->integ_sum = 0;
    pll->initialized = true;
}

/* ========================================
 * 速度估计器选择器
 * ======================================== */

void foc_vel_observer_init(foc_vel_observer_t *obs, vel_estimator_type_t type, 
                           q_val_t sample_time, q_val_t param1, q_val_t param2) {
    if (!obs) return;
    
    obs->type = type;
    obs->vel_output = 0;
    
    switch (type) {
        case VEL_EST_WINDOW:
            /* param1 = 窗口大小 */
            {
                uint8_t window_size = (param1 >> FOC_Q_SHIFT);  // 转换为整数
                if (window_size == 0) window_size = 8;
                foc_vel_estimator_init(&obs->estimator.window, window_size, sample_time);
            }
            break;
            
        case VEL_EST_LUENBERGER:
            /* param1 = 带宽 */
            foc_luenberger_init(&obs->estimator.luenberger, sample_time, param1);
            break;
            
        case VEL_EST_PLL:
            /* param1 = 带宽, param2 = 速度限幅 */
            foc_pll_init(&obs->estimator.pll, sample_time, param1, param2);
            break;
            
        case VEL_EST_NONE:
        default:
            /* 不使用估计器 */
            break;
    }
}

q_val_t foc_vel_observer_update(foc_vel_observer_t *obs, q_val_t pos_measured) {
    if (!obs) return 0;
    
    switch (obs->type) {
        case VEL_EST_WINDOW:
            obs->vel_output = foc_vel_estimator_update(&obs->estimator.window, pos_measured);
            break;
            
        case VEL_EST_LUENBERGER:
            obs->vel_output = foc_luenberger_update(&obs->estimator.luenberger, pos_measured, 0);
            break;
            
        case VEL_EST_PLL:
            obs->vel_output = foc_pll_update(&obs->estimator.pll, pos_measured);
            break;
            
        case VEL_EST_NONE:
        default:
            /* 不使用估计器，返回 0 */
            obs->vel_output = 0;
            break;
    }
    
    return obs->vel_output;
}

void foc_vel_observer_switch(foc_vel_observer_t *obs, vel_estimator_type_t type) {
    if (!obs || obs->type == type) return;
    
    /* 保存当前速度估计值 */
    q_val_t current_vel = obs->vel_output;
    
    /* 切换类型 */
    obs->type = type;
    
    /* 使用当前速度初始化新的估计器 */
    switch (type) {
        case VEL_EST_LUENBERGER:
            if (obs->estimator.luenberger.initialized) {
                foc_luenberger_reset(&obs->estimator.luenberger, 
                                     obs->estimator.luenberger.pos_est, 
                                     current_vel);
            }
            break;
            
        case VEL_EST_PLL:
            if (obs->estimator.pll.initialized) {
                foc_pll_reset(&obs->estimator.pll, 
                              obs->estimator.pll.pos_est, 
                              current_vel);
            }
            break;
            
        default:
            break;
    }
}

