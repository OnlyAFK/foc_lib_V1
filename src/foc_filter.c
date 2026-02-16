/* foc_filter.c - 信号调理与滤波模块实现 */
#include "foc_filter.h"
#include "foc_math.h"
#include <string.h>

/* ========================================
 * 一阶低通滤波器 (IIR)
 * ======================================== */

void foc_lpf_init(foc_lpf_t *lpf, q_val_t cutoff_freq, q_val_t sample_freq) {
    if (!lpf) return;
    
    /* 计算滤波系数 α
     * α = 1 - e^(-2πf_c/f_s)
     * 
     * 简化近似（当 f_c << f_s 时）:
     * α ≈ 2πf_c/f_s
     * 
     * 为了避免浮点运算，我们使用定点数计算
     */
    
    // 计算 2π * f_c
    q_val_t two_pi_fc = q_mul(TWO_PI_Q, cutoff_freq);
    
    // 计算 α = 2πf_c / f_s
    lpf->alpha = q_div(two_pi_fc, sample_freq);
    
    // 限制 α 在合理范围内 (0.001 ~ 1.0)
    lpf->alpha = q_sat(lpf->alpha, FLOAT_TO_Q(0.001f), FOC_ONE);
    
    lpf->y_prev = 0;
    lpf->initialized = false;
}

q_val_t foc_lpf_update(foc_lpf_t *lpf, q_val_t input) {
    if (!lpf) return input;
    
    /* 首次调用时，直接使用输入值初始化 */
    if (!lpf->initialized) {
        lpf->y_prev = input;
        lpf->initialized = true;
        return input;
    }
    
    /* 一阶低通滤波器公式:
     * y[n] = α * x[n] + (1 - α) * y[n-1]
     * 
     * 优化为:
     * y[n] = y[n-1] + α * (x[n] - y[n-1])
     */
    q_val_t error = input - lpf->y_prev;
    q_val_t delta = q_mul(lpf->alpha, error);
    lpf->y_prev = lpf->y_prev + delta;
    
    return lpf->y_prev;
}

void foc_lpf_reset(foc_lpf_t *lpf, q_val_t init_value) {
    if (!lpf) return;
    
    lpf->y_prev = init_value;
    lpf->initialized = true;
}

/* ========================================
 * 斜坡发生器 (Ramp Generator)
 * ======================================== */

void foc_ramp_init(foc_ramp_t *ramp, q_val_t step_up, q_val_t step_down, 
                   q_val_t min_val, q_val_t max_val) {
    if (!ramp) return;
    
    ramp->current = 0;
    ramp->target = 0;
    ramp->step_up = q_abs(step_up);      // 确保为正值
    ramp->step_down = q_abs(step_down);  // 确保为正值
    ramp->min_value = min_val;
    ramp->max_value = max_val;
}

void foc_ramp_set_target(foc_ramp_t *ramp, q_val_t target) {
    if (!ramp) return;
    
    /* 限制目标值在合理范围内 */
    ramp->target = q_sat(target, ramp->min_value, ramp->max_value);
}

q_val_t foc_ramp_update(foc_ramp_t *ramp) {
    if (!ramp) return 0;
    
    /* 计算误差 */
    q_val_t error = ramp->target - ramp->current;
    
    /* 根据误差方向选择步长 */
    if (error > 0) {
        /* 需要上升 */
        if (error > ramp->step_up) {
            ramp->current += ramp->step_up;
        } else {
            ramp->current = ramp->target;  // 已接近目标，直接到达
        }
    } else if (error < 0) {
        /* 需要下降 */
        if (-error > ramp->step_down) {
            ramp->current -= ramp->step_down;
        } else {
            ramp->current = ramp->target;  // 已接近目标，直接到达
        }
    }
    
    /* 安全限幅 */
    ramp->current = q_sat(ramp->current, ramp->min_value, ramp->max_value);
    
    return ramp->current;
}

void foc_ramp_set_immediate(foc_ramp_t *ramp, q_val_t value) {
    if (!ramp) return;
    
    ramp->current = q_sat(value, ramp->min_value, ramp->max_value);
    ramp->target = ramp->current;
}

bool foc_ramp_is_settled(const foc_ramp_t *ramp) {
    if (!ramp) return true;
    
    /* 判断是否已到达目标（误差小于最小步长） */
    q_val_t error = q_abs(ramp->target - ramp->current);
    q_val_t min_step = (ramp->step_up < ramp->step_down) ? ramp->step_up : ramp->step_down;
    
    return (error <= min_step);
}

/* ========================================
 * 移动平均滤波器 (Moving Average)
 * ======================================== */

void foc_ma_init(foc_ma_filter_t *ma, uint8_t window_size) {
    if (!ma) return;
    
    /* 限制窗口大小 */
    if (window_size == 0) window_size = 1;
    if (window_size > FOC_MA_MAX_SIZE) window_size = FOC_MA_MAX_SIZE;
    
    ma->size = window_size;
    ma->index = 0;
    ma->count = 0;
    ma->sum = 0;
    
    /* 清空缓冲区 */
    memset(ma->buffer, 0, sizeof(ma->buffer));
}

q_val_t foc_ma_update(foc_ma_filter_t *ma, q_val_t input) {
    if (!ma || ma->size == 0) return input;
    
    /* 减去即将被替换的旧值 */
    if (ma->count >= ma->size) {
        ma->sum -= ma->buffer[ma->index];
    }
    
    /* 添加新值 */
    ma->buffer[ma->index] = input;
    ma->sum += input;
    
    /* 更新索引（循环） */
    ma->index++;
    if (ma->index >= ma->size) {
        ma->index = 0;
    }
    
    /* 更新计数 */
    if (ma->count < ma->size) {
        ma->count++;
    }
    
    /* 计算平均值 */
    if (ma->count > 0) {
        return ma->sum / ma->count;
    }
    
    return input;
}

void foc_ma_reset(foc_ma_filter_t *ma) {
    if (!ma) return;
    
    ma->index = 0;
    ma->count = 0;
    ma->sum = 0;
    memset(ma->buffer, 0, sizeof(ma->buffer));
}

/* ========================================
 * 电流偏置校准
 * ======================================== */

void foc_calib_init(foc_calib_t *calib, uint16_t sample_count) {
    if (!calib) return;
    
    calib->offset_a = 0;
    calib->offset_b = 0;
    calib->offset_c = 0;
    
    calib->sum_a = 0;
    calib->sum_b = 0;
    calib->sum_c = 0;
    
    calib->sample_count = 0;
    calib->target_count = (sample_count > 0) ? sample_count : 1000;
    calib->is_done = false;
}

bool foc_calib_update(foc_calib_t *calib, q_val_t ia, q_val_t ib, q_val_t ic) {
    if (!calib || calib->is_done) return calib->is_done;
    
    /* 累加采样值 */
    calib->sum_a += ia;
    calib->sum_b += ib;
    calib->sum_c += ic;
    calib->sample_count++;
    
    /* 检查是否完成 */
    if (calib->sample_count >= calib->target_count) {
        /* 计算平均值作为偏置 */
        calib->offset_a = calib->sum_a / calib->target_count;
        calib->offset_b = calib->sum_b / calib->target_count;
        calib->offset_c = calib->sum_c / calib->target_count;
        
        calib->is_done = true;
    }
    
    return calib->is_done;
}

void foc_calib_apply(const foc_calib_t *calib, q_val_t *ia, q_val_t *ib, q_val_t *ic) {
    if (!calib || !calib->is_done) return;
    if (!ia || !ib || !ic) return;
    
    /* 减去偏置 */
    *ia -= calib->offset_a;
    *ib -= calib->offset_b;
    *ic -= calib->offset_c;
}

void foc_calib_reset(foc_calib_t *calib) {
    if (!calib) return;
    
    calib->sum_a = 0;
    calib->sum_b = 0;
    calib->sum_c = 0;
    calib->sample_count = 0;
    calib->is_done = false;
}

