/* foc_filter.h - 信号调理与滤波模块 */
#ifndef FOC_FILTER_H
#define FOC_FILTER_H

#include "foc_types.h"

/* ========================================
 * 一阶低通滤波器 (IIR)
 * ======================================== */

/**
 * @brief 一阶低通滤波器结构体
 * 
 * 传递函数: H(z) = α / (1 - (1-α)z^-1)
 * 其中 α = 1 - e^(-2πf_c/f_s)
 * 
 * 使用方法:
 * 1. 调用 foc_lpf_init() 初始化
 * 2. 每次采样调用 foc_lpf_update() 更新
 */
typedef struct {
    q_val_t alpha;      // 滤波系数 (0 ~ FOC_ONE)
    q_val_t y_prev;     // 上一次输出值
    bool    initialized; // 是否已初始化
} foc_lpf_t;

/**
 * @brief 初始化低通滤波器
 * @param lpf 滤波器对象指针
 * @param cutoff_freq 截止频率 (Hz, Q24格式)
 * @param sample_freq 采样频率 (Hz, Q24格式)
 * 
 * 示例: foc_lpf_init(&lpf, FLOAT_TO_Q(100.0f), FLOAT_TO_Q(10000.0f));
 *       // 100Hz 截止频率, 10kHz 采样频率
 */
void foc_lpf_init(foc_lpf_t *lpf, q_val_t cutoff_freq, q_val_t sample_freq);

/**
 * @brief 更新低通滤波器
 * @param lpf 滤波器对象指针
 * @param input 输入值
 * @return 滤波后的输出值
 */
q_val_t foc_lpf_update(foc_lpf_t *lpf, q_val_t input);

/**
 * @brief 重置低通滤波器
 * @param lpf 滤波器对象指针
 * @param init_value 初始值
 */
void foc_lpf_reset(foc_lpf_t *lpf, q_val_t init_value);

/* ========================================
 * 斜坡发生器 (Ramp Generator)
 * ======================================== */

/**
 * @brief 斜坡发生器结构体
 * 
 * 用于平滑速度/位置指令，防止阶跃变化导致电流冲击
 */
typedef struct {
    q_val_t current;    // 当前输出值
    q_val_t target;     // 目标值
    q_val_t step_up;    // 上升步长 (每次调用的增量)
    q_val_t step_down;  // 下降步长 (每次调用的减量)
    q_val_t max_value;  // 最大值限制
    q_val_t min_value;  // 最小值限制
} foc_ramp_t;

/**
 * @brief 初始化斜坡发生器
 * @param ramp 斜坡发生器对象指针
 * @param step_up 上升步长
 * @param step_down 下降步长
 * @param min_val 最小值
 * @param max_val 最大值
 * 
 * 示例: foc_ramp_init(&ramp, FLOAT_TO_Q(0.1f), FLOAT_TO_Q(0.1f), 
 *                     FLOAT_TO_Q(-1000.0f), FLOAT_TO_Q(1000.0f));
 */
void foc_ramp_init(foc_ramp_t *ramp, q_val_t step_up, q_val_t step_down, 
                   q_val_t min_val, q_val_t max_val);

/**
 * @brief 设置斜坡目标值
 * @param ramp 斜坡发生器对象指针
 * @param target 目标值
 */
void foc_ramp_set_target(foc_ramp_t *ramp, q_val_t target);

/**
 * @brief 更新斜坡发生器
 * @param ramp 斜坡发生器对象指针
 * @return 当前输出值
 */
q_val_t foc_ramp_update(foc_ramp_t *ramp);

/**
 * @brief 立即设置斜坡当前值（跳过渐变）
 * @param ramp 斜坡发生器对象指针
 * @param value 要设置的值
 */
void foc_ramp_set_immediate(foc_ramp_t *ramp, q_val_t value);

/**
 * @brief 检查斜坡是否到达目标
 * @param ramp 斜坡发生器对象指针
 * @return true 如果已到达目标
 */
bool foc_ramp_is_settled(const foc_ramp_t *ramp);

/* ========================================
 * 移动平均滤波器 (Moving Average)
 * ======================================== */

/**
 * @brief 移动平均滤波器结构体
 * 
 * 适用于编码器等低频信号，能有效抑制脉冲噪声
 */
#define FOC_MA_MAX_SIZE 16  // 最大窗口大小

typedef struct {
    q_val_t buffer[FOC_MA_MAX_SIZE];  // 循环缓冲区
    q_val_t sum;                       // 当前和
    uint8_t size;                      // 窗口大小
    uint8_t index;                     // 当前索引
    uint8_t count;                     // 已填充的样本数
} foc_ma_filter_t;

/**
 * @brief 初始化移动平均滤波器
 * @param ma 滤波器对象指针
 * @param window_size 窗口大小 (1 ~ FOC_MA_MAX_SIZE)
 */
void foc_ma_init(foc_ma_filter_t *ma, uint8_t window_size);

/**
 * @brief 更新移动平均滤波器
 * @param ma 滤波器对象指针
 * @param input 输入值
 * @return 滤波后的输出值
 */
q_val_t foc_ma_update(foc_ma_filter_t *ma, q_val_t input);

/**
 * @brief 重置移动平均滤波器
 * @param ma 滤波器对象指针
 */
void foc_ma_reset(foc_ma_filter_t *ma);

/* ========================================
 * 电流偏置校准
 * ======================================== */

/**
 * @brief 电流偏置校准结构体
 */
typedef struct {
    q_val_t offset_a;       // A相偏置
    q_val_t offset_b;       // B相偏置
    q_val_t offset_c;       // C相偏置
    
    q_val_t sum_a;          // 累加和 A
    q_val_t sum_b;          // 累加和 B
    q_val_t sum_c;          // 累加和 C
    
    uint16_t sample_count;  // 已采样数量
    uint16_t target_count;  // 目标采样数量
    bool     is_done;       // 是否完成
} foc_calib_t;

/**
 * @brief 初始化电流偏置校准
 * @param calib 校准对象指针
 * @param sample_count 采样次数 (建议 1000 ~ 10000)
 */
void foc_calib_init(foc_calib_t *calib, uint16_t sample_count);

/**
 * @brief 更新校准（每次采样调用）
 * @param calib 校准对象指针
 * @param ia A相电流原始值
 * @param ib B相电流原始值
 * @param ic C相电流原始值
 * @return true 如果校准完成
 */
bool foc_calib_update(foc_calib_t *calib, q_val_t ia, q_val_t ib, q_val_t ic);

/**
 * @brief 应用偏置校准
 * @param calib 校准对象指针
 * @param ia A相电流原始值（输入/输出）
 * @param ib B相电流原始值（输入/输出）
 * @param ic C相电流原始值（输入/输出）
 */
void foc_calib_apply(const foc_calib_t *calib, q_val_t *ia, q_val_t *ib, q_val_t *ic);

/**
 * @brief 重置校准
 * @param calib 校准对象指针
 */
void foc_calib_reset(foc_calib_t *calib);

#endif // FOC_FILTER_H

