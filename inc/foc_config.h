/* foc_config.h - 全局配置文件 */
#ifndef FOC_CONFIG_H
#define FOC_CONFIG_H

/* ========================================
 * 定点数配置
 * ======================================== */
#define FOC_Q_SHIFT     24
#define FOC_ONE         (1 << FOC_Q_SHIFT)

/* ========================================
 * 系统配置
 * ======================================== */
#define FOC_MAX_MOTORS  4       // 最大支持电机数量
#define FOC_PWM_FREQ_HZ 20000   // PWM 频率 (Hz)
#define FOC_CTRL_FREQ_HZ 10000  // 控制环频率 (Hz)

/* ========================================
 * 安全限制
 * ======================================== */
#define FOC_MAX_VOLTAGE     48  // 最大母线电压 (V)
#define FOC_MAX_CURRENT     30  // 最大电流 (A)
#define FOC_MAX_SPEED       1000 // 最大速度 (RPM)

/* ========================================
 * 调试选项
 * ======================================== */
#define FOC_DEBUG_ENABLE    0   // 启用调试输出
#define FOC_USE_SHELL       1   // 启用 Shell 调试接口

#endif // FOC_CONFIG_H

