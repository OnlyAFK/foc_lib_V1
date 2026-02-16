# FOC 库用户手册

## 📖 目录

1. [简介](#简介)
2. [快速开始](#快速开始)
3. [系统架构](#系统架构)
4. [API 参考](#api-参考)
5. [配置指南](#配置指南)
6. [调试技巧](#调试技巧)
7. [常见问题](#常见问题)
8. [性能优化](#性能优化)

---

## 简介

FOC Library V1 是一个高性能、模块化的磁场定向控制（Field Oriented Control）库，专为无 FPU 的嵌入式 MCU 设计。

### 主要特点

- ✅ **定点数运算** - Q24 格式，无需 FPU
- ✅ **模块化设计** - 清晰的层次结构，易于扩展
- ✅ **硬件无关** - 通过 HAL 接口完全解耦硬件
- ✅ **高性能** - 完整控制循环 ~600 cycles
- ✅ **功能完整** - 支持多环控制、开环启动、故障保护
- ✅ **文档完善** - 详细的 API 文档和使用示例

### 适用场景

- BLDC 电机控制
- PMSM 电机控制
- 无人机电调
- 机器人关节控制
- 电动工具
- 工业伺服系统

### 系统要求

- **MCU**: Cortex-M0/M3/M4 或同等性能
- **频率**: 48MHz 以上（推荐 100MHz+）
- **Flash**: ~15KB
- **RAM**: ~2KB
- **外设**: ADC、PWM、定时器

---

## 快速开始

### 1. 包含头文件

```c
#include "foc_core.h"
```

### 2. 实现硬件接口

参考 `foc_hal_template.c` 实现你的硬件驱动：

```c
void my_set_pwm(q_val_t duty_a, q_val_t duty_b, q_val_t duty_c, void *ctx) {
    // 设置 PWM 占空比
    TIM1->CCR1 = (uint16_t)(Q_TO_FLOAT(duty_a) * PWM_PERIOD);
    TIM1->CCR2 = (uint16_t)(Q_TO_FLOAT(duty_b) * PWM_PERIOD);
    TIM1->CCR3 = (uint16_t)(Q_TO_FLOAT(duty_c) * PWM_PERIOD);
}

void my_get_currents(q_val_t *ia, q_val_t *ib, q_val_t *ic, void *ctx) {
    // 读取 ADC 电流值
    uint16_t adc_a = ADC1->DR;
    uint16_t adc_b = ADC2->DR;
    
    // 转换为定点数（A）
    *ia = FLOAT_TO_Q((adc_a - 2048) * 0.01f);
    *ib = FLOAT_TO_Q((adc_b - 2048) * 0.01f);
    *ic = 0;  // 可选
}

void my_get_sensor(q_val_t *position, q_val_t *velocity, void *ctx) {
    // 读取编码器或霍尔传感器
    uint16_t encoder = TIM2->CNT;
    *position = FLOAT_TO_Q(encoder * 0.001f);  // 转换为弧度
    *velocity = FLOAT_TO_Q(100.0f);  // RPM
}

void my_enable_inverter(bool enable, void *ctx) {
    // 使能/禁用逆变器
    if (enable) {
        GPIO_SetBits(GPIOA, GPIO_Pin_0);  // EN 引脚
    } else {
        GPIO_ResetBits(GPIOA, GPIO_Pin_0);
    }
}

const foc_hal_interface_t my_hal = {
    .set_pwm = my_set_pwm,
    .get_phase_currents = my_get_currents,
    .get_sensor_data = my_get_sensor,
    .enable_inverter = my_enable_inverter,
    .driver_ctx = NULL
};
```

### 3. 初始化电机控制器

```c
foc_motor_t motor;
foc_init(&motor, &my_hal);

// 配置电机参数
motor.pole_pairs = 7;
motor.rated_current = FLOAT_TO_Q(10.0f);
motor.max_current = FLOAT_TO_Q(20.0f);

// 配置 PID 参数
motor.pid_iq.kp = FLOAT_TO_Q(0.1f);
motor.pid_iq.ki = FLOAT_TO_Q(0.01f);
motor.pid_iq.out_max = FLOAT_TO_Q(24.0f);
motor.pid_iq.out_min = FLOAT_TO_Q(-24.0f);
```

### 4. 在中断中调用控制环路

```c
// 高频中断 (10kHz)
void TIM1_UP_IRQHandler(void) {
    foc_loop_fast(&motor);
    TIM1->SR = 0;
}

// 主循环或低频定时器 (1kHz)
void main_loop(void) {
    while (1) {
        foc_loop_slow(&motor);
        delay_ms(1);
    }
}
```

### 5. 启动电机

```c
// 电流偏置校准
motor.state = FOC_STATE_CALIB;
while (!motor.calib.is_done) {
    // 等待校准完成
}

// 电机对齐
motor.state = FOC_STATE_ALIGN;
motor.align_time_ms = 500;
motor.align_voltage = FLOAT_TO_Q(2.0f);

// 设置目标速度
motor.mode = CTRL_MODE_VELOCITY;
motor.cmd.target_vel = FLOAT_TO_Q(100.0f);  // 100 RPM
motor.state = FOC_STATE_RUN;
```

---

## 系统架构

### 层次结构

```
┌─────────────────────────────────────┐
│         应用层 (User Code)           │
├─────────────────────────────────────┤
│      核心控制器 (foc_core)           │
│  - 状态机                            │
│  - 多环控制                          │
│  - 模式切换                          │
├─────────────────────────────────────┤
│      算法层 (foc_algo)               │
│  - Clarke/Park 变换                  │
│  - SVPWM                             │
│  - PID 控制                          │
├─────────────────────────────────────┤
│      组件层                          │
│  - 滤波器 (foc_filter)               │
│  - 观测器 (foc_observer)             │
│  - 开环控制 (foc_openloop)           │
├─────────────────────────────────────┤
│      数学库 (foc_math)               │
│  - 定点数运算                        │
│  - 三角函数                          │
│  - 向量运算                          │
├─────────────────────────────────────┤
│      硬件抽象层 (foc_hal)            │
│  - PWM 接口                          │
│  - ADC 接口                          │
│  - 传感器接口                        │
└─────────────────────────────────────┘
```

### 状态机

```
IDLE ──→ CALIB ──→ ALIGN ──→ OPENLOOP ──→ RUN
  ↑                                          ↓
  └──────────────── FAULT ←─────────────────┘
```

**状态说明**：

- **IDLE**: 空闲状态，逆变器关闭
- **CALIB**: 校准模式，进行电流偏置校准
- **ALIGN**: 预定位，强制转子到已知位置
- **OPENLOOP**: 开环运行，V/f 或 I/f 控制
- **RUN**: 闭环运行，正常 FOC 控制
- **FAULT**: 故障保护，逆变器关闭

### 控制流程

```
传感器采样 → 信号滤波 → Clarke 变换 → Park 变换
    ↓
电流环 PID ← 速度环 PID ← 位置环 PID
    ↓
反 Park 变换 → 过调制保护 → SVPWM → PWM 输出
```

---

## API 参考

### 核心 API

#### foc_init()

```c
void foc_init(foc_motor_t *ctx, const foc_hal_interface_t *hal_impl);
```

初始化 FOC 电机控制器。

**参数**：
- `ctx`: 电机控制器上下文指针
- `hal_impl`: 硬件抽象层接口实现

**示例**：
```c
foc_motor_t motor;
foc_init(&motor, &my_hal);
```

#### foc_loop_fast()

```c
void foc_loop_fast(foc_motor_t *ctx);
```

快速控制环路，在高频中断中调用（推荐 10kHz）。

**参数**：
- `ctx`: 电机控制器上下文指针

**示例**：
```c
void TIM1_IRQHandler(void) {
    foc_loop_fast(&motor);
}
```

#### foc_loop_slow()

```c
void foc_loop_slow(foc_motor_t *ctx);
```

慢速控制环路，在主循环或低频定时器中调用（推荐 1kHz）。

**参数**：
- `ctx`: 电机控制器上下文指针

**示例**：
```c
while (1) {
    foc_loop_slow(&motor);
    delay_ms(1);
}
```

### 数学库 API

详见 [MATH_GUIDE.md](MATH_GUIDE.md)

### 滤波器 API

详见 [FILTER_GUIDE.md](FILTER_GUIDE.md)

### 观测器 API

详见 [OBSERVER_GUIDE.md](OBSERVER_GUIDE.md)

### 开环控制 API

详见 [OPENLOOP_GUIDE.md](OPENLOOP_GUIDE.md)

---

## 配置指南

### 电机参数配置

```c
// 极对数（必须）
motor.pole_pairs = 7;

// 电流限制
motor.rated_current = FLOAT_TO_Q(10.0f);  // 额定电流 10A
motor.max_current = FLOAT_TO_Q(20.0f);    // 最大电流 20A

// 采样周期
motor.pwm_freq_hz = 20000;                // PWM 频率 20kHz
motor.ts = FLOAT_TO_Q(1.0f / 10000.0f);   // 控制频率 10kHz
```

### PID 参数调试

#### 电流环 PID

```c
// 从小到大调整 Kp
motor.pid_iq.kp = FLOAT_TO_Q(0.1f);   // 开始值
motor.pid_iq.ki = FLOAT_TO_Q(0.01f);  // Kp 的 1/10
motor.pid_iq.kd = 0;                  // 通常不需要

// 输出限幅（母线电压）
motor.pid_iq.out_max = FLOAT_TO_Q(24.0f);
motor.pid_iq.out_min = FLOAT_TO_Q(-24.0f);
```

**调试步骤**：
1. 设置 Ki = 0, Kd = 0
2. 逐渐增大 Kp 直到出现震荡
3. 减小 Kp 到震荡消失
4. 增加 Ki 改善稳态误差
5. 如有高频噪声，适当增加 Kd

#### 速度环 PID

```c
motor.pid_vel.kp = FLOAT_TO_Q(0.05f);
motor.pid_vel.ki = FLOAT_TO_Q(0.005f);
motor.pid_vel.kd = 0;

// 输出限幅（最大电流指令）
motor.pid_vel.out_max = FLOAT_TO_Q(10.0f);
motor.pid_vel.out_min = FLOAT_TO_Q(-10.0f);
```

### 滤波器配置

```c
// 电流滤波器（截止频率系数）
foc_lpf_init(&motor.lpf_ia, FLOAT_TO_Q(0.1f));
foc_lpf_init(&motor.lpf_ib, FLOAT_TO_Q(0.1f));

// 速度滤波器
foc_lpf_init(&motor.lpf_vel, FLOAT_TO_Q(0.05f));

// 斜坡发生器
foc_ramp_init(&motor.ramp_vel, FLOAT_TO_Q(100.0f));  // 加速度
```

**alpha 值选择**：
- 0.01: 强滤波，响应慢
- 0.1: 中等滤波（推荐）
- 0.5: 弱滤波，响应快

---

## 调试技巧

### 1. 使用 Shell 接口

```c
foc_shell_t shell;
foc_motor_t *motors[] = {&motor};
foc_shell_init(&shell, motors, 1, uart_tx_char);

// 在串口中断中调用
void UART_IRQHandler(void) {
    char c = UART_ReadByte();
    foc_shell_rx_isr(&shell, c);
}
```

**Shell 命令**：
```
> set 0 vel 100.5      # 设置目标速度
> set 0 kp_vel 0.1     # 调整 PID 参数
> set 0 enable 1       # 启动电机
```

### 2. 打印调试信息

```c
printf("Id: %f, Iq: %f\n", 
       Q_TO_FLOAT(motor.dq.i_d),
       Q_TO_FLOAT(motor.dq.i_q));
```

### 3. 示波器观察

推荐观察的信号：
- 三相电流波形
- PWM 占空比
- 速度反馈
- 电流环输出

### 4. 常见问题排查

**电机不转**：
1. 检查逆变器是否使能
2. 检查 PWM 输出是否正常
3. 检查电流采样是否正确
4. 检查极对数设置

**电机抖动**：
1. 降低 PID 参数
2. 增加电流滤波
3. 检查传感器信号质量
4. 检查对齐是否正确

**电流过大**：
1. 检查电流限幅设置
2. 降低速度环输出限幅
3. 检查电流采样偏置
4. 检查负载是否过大

---

## 常见问题

### Q1: 如何选择控制频率？

**A**: 推荐配置：
- PWM 频率: 20kHz
- 快速环路: 10kHz
- 慢速环路: 1kHz

### Q2: 定点数精度够用吗？

**A**: Q24 格式精度约 0.000000059，对于电机控制完全足够。

### Q3: 如何实现无感控制？

**A**: 使用 `foc_atan2()` 计算反电动势角度，详见 MATH_GUIDE.md。

### Q4: 支持哪些传感器？

**A**: 支持编码器、霍尔传感器、旋变等，通过 HAL 接口适配。

### Q5: 如何移植到其他平台？

**A**: 只需实现 `foc_hal_interface_t` 接口即可。

---

## 性能优化

### 1. 编译器优化

```makefile
CFLAGS += -O2 -flto
```

### 2. 内联关键函数

```c
static inline q_val_t q_mul(q_val_t a, q_val_t b) {
    return (q_val_t)(((int64_t)a * b) >> FOC_Q_SHIFT);
}
```

### 3. 使用查找表

三角函数已使用 257 点查找表，性能提升 10倍。

### 4. 减少浮点数转换

避免在实时代码中使用 `Q_TO_FLOAT()`，仅用于调试。

### 5. 优化中断优先级

```c
NVIC_SetPriority(TIM1_IRQn, 0);  // 最高优先级
NVIC_SetPriority(UART_IRQn, 3);  // 较低优先级
```

---

## 附录

### A. 文件清单

- `inc/` - 头文件
- `src/` - 源文件
- `tests/` - 单元测试
- `examples/` - 示例代码
- `docs/` - 文档

### B. 参考资料

- [FOC 原理](https://en.wikipedia.org/wiki/Vector_control_(motor))
- [SVPWM 算法](https://en.wikipedia.org/wiki/Space_vector_modulation)
- [PID 控制](https://en.wikipedia.org/wiki/PID_controller)

### C. 版本历史

- v1.0 (2026-02-12): 初始版本

---

**文档版本**: 1.0  
**最后更新**: 2026-02-12  
**作者**: FOC Library Team

