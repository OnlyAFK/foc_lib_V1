/* foc_openloop.c - 开环控制与故障处理模块实现 */
#include "foc_openloop.h"
#include "foc_math.h"
#include <string.h>

/* ========================================
 * 开环 V/f 控制
 * ======================================== */

void foc_vf_init(foc_vf_t *vf, q_val_t vf_ratio, q_val_t v_boost, 
                 q_val_t freq_ramp, q_val_t sample_time) {
    if (!vf) return;
    
    vf->vf_ratio = vf_ratio;
    vf->v_boost = v_boost;
    vf->freq_ramp = freq_ramp;
    vf->sample_time = sample_time;
    vf->freq_target = 0;
    vf->freq_current = 0;
    vf->angle = 0;
    vf->initialized = true;
}

void foc_vf_set_freq(foc_vf_t *vf, q_val_t freq_target) {
    if (!vf) return;
    vf->freq_target = freq_target;
}

void foc_vf_update(foc_vf_t *vf, q_val_t *v_alpha, q_val_t *v_beta) {
    if (!vf || !v_alpha || !v_beta) return;
    
    /* 1. 频率斜坡处理 */
    q_val_t freq_error = vf->freq_target - vf->freq_current;
    q_val_t freq_step = q_mul(vf->freq_ramp, vf->sample_time);
    
    if (q_abs(freq_error) > freq_step) {
        if (freq_error > 0) {
            vf->freq_current += freq_step;
        } else {
            vf->freq_current -= freq_step;
        }
    } else {
        vf->freq_current = vf->freq_target;
    }
    
    /* 2. 计算电压幅值：V = k * f + V0 */
    q_val_t v_magnitude = q_mul(vf->vf_ratio, q_abs(vf->freq_current)) + vf->v_boost;
    
    /* 3. 更新电角度：θ += 2π * f * Ts */
    q_val_t angle_increment = q_mul(TWO_PI_Q, q_mul(vf->freq_current, vf->sample_time));
    vf->angle += angle_increment;
    
    /* 角度归一化到 0 ~ 2π */
    while (vf->angle >= TWO_PI_Q) {
        vf->angle -= TWO_PI_Q;
    }
    while (vf->angle < 0) {
        vf->angle += TWO_PI_Q;
    }
    
    /* 4. 计算 Alpha/Beta 电压 */
    q_val_t sin_val, cos_val;
    foc_fast_sin_cos(vf->angle, &sin_val, &cos_val);
    
    *v_alpha = q_mul(v_magnitude, cos_val);
    *v_beta = q_mul(v_magnitude, sin_val);
}

void foc_vf_reset(foc_vf_t *vf) {
    if (!vf) return;
    
    vf->freq_current = 0;
    vf->angle = 0;
}

/* ========================================
 * 开环 I/f 控制
 * ======================================== */

void foc_if_init(foc_if_t *if_ctrl, q_val_t if_ratio, q_val_t i_boost, 
                 q_val_t freq_ramp, q_val_t sample_time) {
    if (!if_ctrl) return;
    
    if_ctrl->if_ratio = if_ratio;
    if_ctrl->i_boost = i_boost;
    if_ctrl->freq_ramp = freq_ramp;
    if_ctrl->sample_time = sample_time;
    if_ctrl->freq_target = 0;
    if_ctrl->freq_current = 0;
    if_ctrl->angle = 0;
    if_ctrl->initialized = true;
}

void foc_if_set_freq(foc_if_t *if_ctrl, q_val_t freq_target) {
    if (!if_ctrl) return;
    if_ctrl->freq_target = freq_target;
}

void foc_if_update(foc_if_t *if_ctrl, q_val_t *iq_target, q_val_t *id_target) {
    if (!if_ctrl || !iq_target || !id_target) return;
    
    /* 1. 频率斜坡处理 */
    q_val_t freq_error = if_ctrl->freq_target - if_ctrl->freq_current;
    q_val_t freq_step = q_mul(if_ctrl->freq_ramp, if_ctrl->sample_time);
    
    if (q_abs(freq_error) > freq_step) {
        if (freq_error > 0) {
            if_ctrl->freq_current += freq_step;
        } else {
            if_ctrl->freq_current -= freq_step;
        }
    } else {
        if_ctrl->freq_current = if_ctrl->freq_target;
    }
    
    /* 2. 计算电流幅值：I = k * f + I0 */
    q_val_t i_magnitude = q_mul(if_ctrl->if_ratio, q_abs(if_ctrl->freq_current)) + if_ctrl->i_boost;
    
    /* 3. 更新电角度 */
    q_val_t angle_increment = q_mul(TWO_PI_Q, q_mul(if_ctrl->freq_current, if_ctrl->sample_time));
    if_ctrl->angle += angle_increment;
    
    /* 角度归一化 */
    while (if_ctrl->angle >= TWO_PI_Q) {
        if_ctrl->angle -= TWO_PI_Q;
    }
    while (if_ctrl->angle < 0) {
        if_ctrl->angle += TWO_PI_Q;
    }
    
    /* 4. 输出电流指令 */
    *iq_target = i_magnitude;  // Q 轴电流（转矩）
    *id_target = 0;            // D 轴电流（磁链，通常为0）
}

q_val_t foc_if_get_angle(const foc_if_t *if_ctrl) {
    if (!if_ctrl) return 0;
    return if_ctrl->angle;
}

void foc_if_reset(foc_if_t *if_ctrl) {
    if (!if_ctrl) return;
    
    if_ctrl->freq_current = 0;
    if_ctrl->angle = 0;
}

/* ========================================
 * 故障检测与处理
 * ======================================== */

void foc_fault_detector_init(foc_fault_detector_t *detector) {
    if (!detector) return;
    
    memset(detector, 0, sizeof(foc_fault_detector_t));
    
    /* 设置默认阈值 */
    detector->overcurrent_threshold = FLOAT_TO_Q(30.0f);   // 30A
    detector->overspeed_threshold = FLOAT_TO_Q(3000.0f);   // 3000 RPM
    detector->overvoltage_threshold = FLOAT_TO_Q(60.0f);   // 60V
    detector->undervoltage_threshold = FLOAT_TO_Q(10.0f);  // 10V
    detector->overtemp_threshold = FLOAT_TO_Q(80.0f);      // 80°C
    
    /* 故障触发阈值（连续检测 10 次） */
    detector->fault_trigger_count = 10;
    
    /* 自动恢复配置 */
    detector->auto_recovery_enable = false;
    detector->recovery_delay_ms = 5000;  // 5秒后尝试恢复
    detector->max_recovery_attempts = 3;
}

void foc_fault_set_threshold(foc_fault_detector_t *detector, 
                              foc_fault_type_t type, q_val_t threshold) {
    if (!detector) return;
    
    switch (type) {
        case FOC_FAULT_OVERCURRENT:
            detector->overcurrent_threshold = threshold;
            break;
        case FOC_FAULT_OVERSPEED:
            detector->overspeed_threshold = threshold;
            break;
        case FOC_FAULT_OVERVOLTAGE:
            detector->overvoltage_threshold = threshold;
            break;
        case FOC_FAULT_UNDERVOLTAGE:
            detector->undervoltage_threshold = threshold;
            break;
        case FOC_FAULT_OVERTEMP:
            detector->overtemp_threshold = threshold;
            break;
        default:
            break;
    }
}

bool foc_fault_check_overcurrent(foc_fault_detector_t *detector, q_val_t current) {
    if (!detector) return false;
    
    /* 检查电流是否超过阈值 */
    if (q_abs(current) > detector->overcurrent_threshold) {
        detector->overcurrent_count++;
        
        /* 连续超过阈值次数达到触发条件 */
        if (detector->overcurrent_count >= detector->fault_trigger_count) {
            detector->fault_code |= FOC_FAULT_OVERCURRENT;
            detector->fault_history |= FOC_FAULT_OVERCURRENT;
            return true;
        }
    } else {
        /* 未超过阈值，清零计数器 */
        detector->overcurrent_count = 0;
    }
    
    return false;
}

bool foc_fault_check_overspeed(foc_fault_detector_t *detector, q_val_t speed) {
    if (!detector) return false;
    
    if (q_abs(speed) > detector->overspeed_threshold) {
        detector->overspeed_count++;
        
        if (detector->overspeed_count >= detector->fault_trigger_count) {
            detector->fault_code |= FOC_FAULT_OVERSPEED;
            detector->fault_history |= FOC_FAULT_OVERSPEED;
            return true;
        }
    } else {
        detector->overspeed_count = 0;
    }
    
    return false;
}

bool foc_fault_check_voltage(foc_fault_detector_t *detector, q_val_t voltage) {
    if (!detector) return false;
    
    bool fault = false;
    
    /* 检查过压 */
    if (voltage > detector->overvoltage_threshold) {
        detector->overvoltage_count++;
        
        if (detector->overvoltage_count >= detector->fault_trigger_count) {
            detector->fault_code |= FOC_FAULT_OVERVOLTAGE;
            detector->fault_history |= FOC_FAULT_OVERVOLTAGE;
            fault = true;
        }
    } else {
        detector->overvoltage_count = 0;
    }
    
    /* 检查欠压 */
    if (voltage < detector->undervoltage_threshold) {
        detector->undervoltage_count++;
        
        if (detector->undervoltage_count >= detector->fault_trigger_count) {
            detector->fault_code |= FOC_FAULT_UNDERVOLTAGE;
            detector->fault_history |= FOC_FAULT_UNDERVOLTAGE;
            fault = true;
        }
    } else {
        detector->undervoltage_count = 0;
    }
    
    return fault;
}

bool foc_fault_check_sensor(foc_fault_detector_t *detector, bool sensor_valid) {
    if (!detector) return false;
    
    if (!sensor_valid) {
        detector->sensor_loss_count++;
        
        if (detector->sensor_loss_count >= detector->fault_trigger_count) {
            detector->fault_code |= FOC_FAULT_SENSOR_LOSS;
            detector->fault_history |= FOC_FAULT_SENSOR_LOSS;
            return true;
        }
    } else {
        detector->sensor_loss_count = 0;
    }
    
    return false;
}

void foc_fault_clear(foc_fault_detector_t *detector, foc_fault_type_t fault_type) {
    if (!detector) return;
    
    if (fault_type == FOC_FAULT_NONE) {
        /* 清除所有故障 */
        detector->fault_code = 0;
        detector->overcurrent_count = 0;
        detector->overspeed_count = 0;
        detector->overvoltage_count = 0;
        detector->undervoltage_count = 0;
        detector->sensor_loss_count = 0;
        detector->recovery_timer = 0;
    } else {
        /* 清除指定故障 */
        detector->fault_code &= ~fault_type;
    }
}

bool foc_fault_has_fault(const foc_fault_detector_t *detector) {
    if (!detector) return false;
    return (detector->fault_code != 0);
}

uint32_t foc_fault_get_code(const foc_fault_detector_t *detector) {
    if (!detector) return 0;
    return detector->fault_code;
}

bool foc_fault_recovery_handler(foc_fault_detector_t *detector) {
    if (!detector) return false;
    
    /* 如果没有故障，直接返回 */
    if (!foc_fault_has_fault(detector)) {
        return true;
    }
    
    /* 如果未启用自动恢复，返回 false */
    if (!detector->auto_recovery_enable) {
        return false;
    }
    
    /* 如果超过最大恢复尝试次数，返回 false */
    if (detector->recovery_attempts >= detector->max_recovery_attempts) {
        return false;
    }
    
    /* 恢复延迟计时 */
    detector->recovery_timer++;
    
    /* 假设调用频率为 1kHz，转换为毫秒 */
    if (detector->recovery_timer >= detector->recovery_delay_ms) {
        /* 尝试恢复 */
        detector->recovery_attempts++;
        detector->recovery_timer = 0;
        
        /* 清除故障 */
        foc_fault_clear(detector, FOC_FAULT_NONE);
        
        return true;  // 可以尝试恢复
    }
    
    return false;  // 还在延迟中
}

