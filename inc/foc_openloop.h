/* foc_openloop.h - 开环控制模块 */
#ifndef FOC_OPENLOOP_H
#define FOC_OPENLOOP_H

#include "foc_types.h"

/* ========================================
 * 开环 V/f 控制
 * ======================================== */

/**
 * @brief 开环 V/f 控制器结构体
 * 
 * 原理：电压与频率成正比
 * V = k * f + V0
 * 
 * 其中：
 * - k: V/f 比例系数
 * - V0: 起始电压（克服静摩擦）
 * 
 * 优点：
 * - 无需传感器
 * - 实现简单
 * - 适合测试硬件连接
 */
typedef struct {
    q_val_t vf_ratio;       // V/f 比例系数 (V/Hz)
    q_val_t v_boost;        // 起始电压补偿 (V)
    q_val_t freq_target;    // 目标频率 (Hz)
    q_val_t freq_current;   // 当前频率 (Hz)
    q_val_t freq_ramp;      // 频率斜坡速率 (Hz/s)
    q_val_t angle;          // 当前电角度 (0 ~ 2π)
    q_val_t sample_time;    // 采样周期 (s)
    bool    initialized;    // 是否已初始化
} foc_vf_t;

/**
 * @brief 初始化 V/f 控制器
 * @param vf V/f 控制器对象指针
 * @param vf_ratio V/f 比例系数 (V/Hz, Q24格式)
 * @param v_boost 起始电压补偿 (V, Q24格式)
 * @param freq_ramp 频率斜坡速率 (Hz/s, Q24格式)
 * @param sample_time 采样周期 (s, Q24格式)
 * 
 * 示例: foc_vf_init(&vf, FLOAT_TO_Q(0.1f), FLOAT_TO_Q(2.0f), 
 *                   FLOAT_TO_Q(100.0f), FLOAT_TO_Q(0.0001f));
 *       // V/f = 0.1 V/Hz, 起始电压 2V, 斜坡 100Hz/s, 采样 100us
 */
void foc_vf_init(foc_vf_t *vf, q_val_t vf_ratio, q_val_t v_boost, 
                 q_val_t freq_ramp, q_val_t sample_time);

/**
 * @brief 设置 V/f 目标频率
 * @param vf V/f 控制器对象指针
 * @param freq_target 目标频率 (Hz, Q24格式)
 */
void foc_vf_set_freq(foc_vf_t *vf, q_val_t freq_target);

/**
 * @brief 更新 V/f 控制器
 * @param vf V/f 控制器对象指针
 * @param v_alpha 输出 Alpha 轴电压 (Q24格式)
 * @param v_beta 输出 Beta 轴电压 (Q24格式)
 */
void foc_vf_update(foc_vf_t *vf, q_val_t *v_alpha, q_val_t *v_beta);

/**
 * @brief 重置 V/f 控制器
 * @param vf V/f 控制器对象指针
 */
void foc_vf_reset(foc_vf_t *vf);

/* ========================================
 * 开环 I/f 控制
 * ======================================== */

/**
 * @brief 开环 I/f 控制器结构体
 * 
 * 原理：电流与频率成正比
 * I = k * f + I0
 * 
 * 优点：
 * - 转矩控制更精确
 * - 启动更平滑
 * - 适合低速运行
 */
typedef struct {
    q_val_t if_ratio;       // I/f 比例系数 (A/Hz)
    q_val_t i_boost;        // 起始电流补偿 (A)
    q_val_t freq_target;    // 目标频率 (Hz)
    q_val_t freq_current;   // 当前频率 (Hz)
    q_val_t freq_ramp;      // 频率斜坡速率 (Hz/s)
    q_val_t angle;          // 当前电角度 (0 ~ 2π)
    q_val_t sample_time;    // 采样周期 (s)
    bool    initialized;    // 是否已初始化
} foc_if_t;

/**
 * @brief 初始化 I/f 控制器
 * @param if_ctrl I/f 控制器对象指针
 * @param if_ratio I/f 比例系数 (A/Hz, Q24格式)
 * @param i_boost 起始电流补偿 (A, Q24格式)
 * @param freq_ramp 频率斜坡速率 (Hz/s, Q24格式)
 * @param sample_time 采样周期 (s, Q24格式)
 */
void foc_if_init(foc_if_t *if_ctrl, q_val_t if_ratio, q_val_t i_boost, 
                 q_val_t freq_ramp, q_val_t sample_time);

/**
 * @brief 设置 I/f 目标频率
 * @param if_ctrl I/f 控制器对象指针
 * @param freq_target 目标频率 (Hz, Q24格式)
 */
void foc_if_set_freq(foc_if_t *if_ctrl, q_val_t freq_target);

/**
 * @brief 更新 I/f 控制器
 * @param if_ctrl I/f 控制器对象指针
 * @param iq_target 输出 Q 轴电流指令 (A, Q24格式)
 * @param id_target 输出 D 轴电流指令 (A, Q24格式)
 */
void foc_if_update(foc_if_t *if_ctrl, q_val_t *iq_target, q_val_t *id_target);

/**
 * @brief 获取当前电角度
 * @param if_ctrl I/f 控制器对象指针
 * @return 当前电角度 (0 ~ 2π, Q24格式)
 */
q_val_t foc_if_get_angle(const foc_if_t *if_ctrl);

/**
 * @brief 重置 I/f 控制器
 * @param if_ctrl I/f 控制器对象指针
 */
void foc_if_reset(foc_if_t *if_ctrl);

/* ========================================
 * 故障检测与处理
 * ======================================== */

/**
 * @brief 故障类型定义
 */
typedef enum {
    FOC_FAULT_NONE          = 0x0000,   // 无故障
    FOC_FAULT_OVERCURRENT   = 0x0001,   // 过流
    FOC_FAULT_OVERSPEED     = 0x0002,   // 超速
    FOC_FAULT_OVERVOLTAGE   = 0x0004,   // 过压
    FOC_FAULT_UNDERVOLTAGE  = 0x0008,   // 欠压
    FOC_FAULT_OVERTEMP      = 0x0010,   // 过温
    FOC_FAULT_SENSOR_LOSS   = 0x0020,   // 传感器丢失
    FOC_FAULT_STALL         = 0x0040,   // 堵转
    FOC_FAULT_HARDWARE      = 0x0080,   // 硬件故障
    FOC_FAULT_TIMEOUT       = 0x0100,   // 超时
    FOC_FAULT_USER          = 0x8000    // 用户自定义故障
} foc_fault_type_t;

/**
 * @brief 故障检测器结构体
 */
typedef struct {
    uint32_t fault_code;            // 当前故障代码（位掩码）
    uint32_t fault_history;         // 历史故障记录
    
    /* 故障阈值 */
    q_val_t overcurrent_threshold;  // 过流阈值 (A)
    q_val_t overspeed_threshold;    // 超速阈值 (RPM)
    q_val_t overvoltage_threshold;  // 过压阈值 (V)
    q_val_t undervoltage_threshold; // 欠压阈值 (V)
    q_val_t overtemp_threshold;     // 过温阈值 (°C)
    
    /* 故障计数器（防抖） */
    uint16_t overcurrent_count;
    uint16_t overspeed_count;
    uint16_t overvoltage_count;
    uint16_t undervoltage_count;
    uint16_t sensor_loss_count;
    
    /* 故障触发阈值（连续检测次数） */
    uint16_t fault_trigger_count;
    
    /* 故障恢复 */
    bool    auto_recovery_enable;   // 是否启用自动恢复
    uint32_t recovery_delay_ms;     // 恢复延迟时间 (ms)
    uint32_t recovery_timer;        // 恢复计时器
    uint8_t  recovery_attempts;     // 恢复尝试次数
    uint8_t  max_recovery_attempts; // 最大恢复尝试次数
    
} foc_fault_detector_t;

/**
 * @brief 初始化故障检测器
 * @param detector 故障检测器对象指针
 */
void foc_fault_detector_init(foc_fault_detector_t *detector);

/**
 * @brief 设置故障阈值
 * @param detector 故障检测器对象指针
 * @param type 故障类型
 * @param threshold 阈值 (Q24格式)
 */
void foc_fault_set_threshold(foc_fault_detector_t *detector, 
                              foc_fault_type_t type, q_val_t threshold);

/**
 * @brief 检测过流故障
 * @param detector 故障检测器对象指针
 * @param current 当前电流 (A, Q24格式)
 * @return true 如果检测到故障
 */
bool foc_fault_check_overcurrent(foc_fault_detector_t *detector, q_val_t current);

/**
 * @brief 检测超速故障
 * @param detector 故障检测器对象指针
 * @param speed 当前速度 (RPM, Q24格式)
 * @return true 如果检测到故障
 */
bool foc_fault_check_overspeed(foc_fault_detector_t *detector, q_val_t speed);

/**
 * @brief 检测电压故障
 * @param detector 故障检测器对象指针
 * @param voltage 当前电压 (V, Q24格式)
 * @return true 如果检测到故障
 */
bool foc_fault_check_voltage(foc_fault_detector_t *detector, q_val_t voltage);

/**
 * @brief 检测传感器丢失
 * @param detector 故障检测器对象指针
 * @param sensor_valid 传感器是否有效
 * @return true 如果检测到故障
 */
bool foc_fault_check_sensor(foc_fault_detector_t *detector, bool sensor_valid);

/**
 * @brief 清除故障
 * @param detector 故障检测器对象指针
 * @param fault_type 要清除的故障类型（0 = 清除所有）
 */
void foc_fault_clear(foc_fault_detector_t *detector, foc_fault_type_t fault_type);

/**
 * @brief 检查是否有故障
 * @param detector 故障检测器对象指针
 * @return true 如果有故障
 */
bool foc_fault_has_fault(const foc_fault_detector_t *detector);

/**
 * @brief 获取故障代码
 * @param detector 故障检测器对象指针
 * @return 故障代码（位掩码）
 */
uint32_t foc_fault_get_code(const foc_fault_detector_t *detector);

/**
 * @brief 故障恢复处理
 * @param detector 故障检测器对象指针
 * @return true 如果可以尝试恢复
 */
bool foc_fault_recovery_handler(foc_fault_detector_t *detector);

#endif // FOC_OPENLOOP_H

