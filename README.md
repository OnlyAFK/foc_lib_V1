# FOC Library V1

高性能、解耦的 FOC (磁场定向控制) 框架，基于 C99 标准，使用定点数运算（Q24格式），适用于无 FPU 的低成本 MCU。

## 📁 项目结构

```
foc_lib_V1/
├── inc/                    # 头文件
│   ├── foc_config.h       # 全局配置
│   ├── foc_types.h        # 基础类型定义
│   ├── foc_math.h         # 定点数数学库
│   ├── foc_components.h   # 组件定义 (PID, DQ坐标系)
│   ├── foc_algo.h         # 算法接口 (Clarke/Park/SVPWM)
│   ├── foc_filter.h       # ✨ 滤波器模块 (Phase 1)
│   ├── foc_observer.h     # ✨ 速度观测器 (Phase 2)
│   ├── foc_openloop.h     # ✨ 开环控制 (Phase 3)
│   ├── foc_hal.h          # 硬件抽象层接口
│   ├── foc_core.h         # 核心控制器
│   └── foc_shell.h        # 调试Shell接口
├── src/                    # 源文件
│   ├── foc_math.c         # 数学库实现
│   ├── foc_math_lut.c     # ✨ 正弦查找表 (Phase 4)
│   ├── foc_algo.c         # 算法实现
│   ├── foc_filter.c       # ✨ 滤波器实现 (Phase 1)
│   ├── foc_observer.c     # ✨ 观测器实现 (Phase 2)
│   ├── foc_openloop.c     # ✨ 开环控制实现 (Phase 3)
│   ├── foc_core.c         # 核心控制逻辑
│   ├── foc_slow.c         # 慢速任务
│   ├── foc_shell.c        # Shell实现
│   └── foc_hal_template.c # HAL实现模板
├── HEADER_DEPENDENCIES.md  # 头文件依赖关系文档
├── FILTER_GUIDE.md        # ✨ 滤波器使用指南 (Phase 1)
├── OBSERVER_GUIDE.md      # ✨ 观测器使用指南 (Phase 2)
├── OPENLOOP_GUIDE.md      # ✨ 开环控制指南 (Phase 3)
├── MATH_GUIDE.md          # ✨ 数学库使用指南 (Phase 4)
├── PHASE0_REPORT.md       # Phase 0 完成报告
├── PHASE1_REPORT.md       # ✨ Phase 1 完成报告
├── PHASE2_REPORT.md       # ✨ Phase 2 完成报告
├── PHASE3_REPORT.md       # ✨ Phase 3 完成报告
├── PHASE4_REPORT.md       # ✨ Phase 4 完成报告
├── PROJECT_STATUS.md      # 项目进度总览
└── README.md              # 本文件
```

## 🎯 设计特点

### 1. 严格解耦架构
- **硬件无关**：通过 HAL 接口完全解耦硬件
- **模块化**：算法、控制、硬件分离清晰
- **无全局变量**：所有状态通过上下文指针传递

### 2. 定点数运算
- **Q24 格式**：1位符号 + 7位整数 + 24位小数
- **无需 FPU**：适用于 Cortex-M0/M3 等低成本 MCU
- **溢出保护**：所有运算都有饱和处理

### 3. 实时性设计
- **快速环路**：设计用于高频中断（10kHz）
- **慢速环路**：用于斜坡规划和监控（1kHz）
- **状态机**：清晰的状态转换逻辑

### 4. 信号调理完善 (Phase 1)
- **低通滤波器**：抑制 PWM 噪声和传感器噪声
- **斜坡发生器**：平滑指令变化，防止电流冲击
- **自动校准**：电流偏置自动校准
- **故障保护**：过流、超速检测

### 5. 速度估计优化 (Phase 2)
- **Luenberger 观测器**：噪声抑制 > 90%，响应快
- **跟踪 PLL**：低速稳定性好
- **滑动窗口估计**：简单实用
- **统一接口**：运行时可切换估计器

### 6. 开环控制与故障保护 (Phase 3)
- **V/f 控制**：无需传感器，适合硬件测试
- **I/f 控制**：转矩控制精确，启动平滑
- **完善的故障检测**：8种故障类型，防抖机制
- **自动恢复**：可配置的故障恢复机制

## 🚀 快速开始

### 1. 包含头文件

```c
#include "foc_core.h"
```

### 2. 实现硬件接口

参考 `foc_hal_template.c` 实现你的硬件驱动：

```c
const foc_hal_interface_t my_hal = {
    .set_pwm = my_set_pwm_func,
    .get_phase_currents = my_get_currents_func,
    .get_sensor_data = my_get_sensor_func,
    .enable_inverter = my_enable_func,
    .driver_ctx = &my_hw_context
};
```

### 3. 初始化电机控制器

```c
foc_motor_t motor;
foc_init(&motor, &my_hal);

// 配置电机参数
motor.pole_pairs = 7;
motor.rated_current = FLOAT_TO_Q(10.0f);  // 10A
motor.max_current = FLOAT_TO_Q(20.0f);    // 20A

// 配置 PID 参数
motor.pid_iq.kp = FLOAT_TO_Q(0.1f);
motor.pid_iq.ki = FLOAT_TO_Q(0.01f);
```

### 4. 在中断中调用控制环路

```c
// 高频中断 (10kHz)
void TIM_IRQHandler(void) {
    foc_loop_fast(&motor);
}

// 主循环或低频定时器 (1kHz)
void main_loop(void) {
    foc_loop_slow(&motor);
}
```

### 5. 电流偏置校准（推荐）

```c
// 进入校准状态
motor.state = FOC_STATE_CALIB;

// 等待校准完成（约 0.5 秒）
while (!motor.calib.is_done) {
    foc_loop_fast(&motor);
}
// 校准完成后自动切换到 IDLE 状态
```

### 6. 启动电机

```c
// 设置目标速度
motor.cmd.target_vel = FLOAT_TO_Q(100.0f);  // 100 RPM

// 进入对齐状态
motor.state = FOC_STATE_ALIGN;

// 对齐完成后会自动切换到 FOC_STATE_RUN
```

## 📊 控制模式

### 1. 电流模式 (CTRL_MODE_CURRENT)
直接控制 Iq (转矩电流)

```c
motor.mode = CTRL_MODE_CURRENT;
motor.cmd.target_iq = FLOAT_TO_Q(5.0f);  // 5A
```

### 2. 速度模式 (CTRL_MODE_VELOCITY)
速度环 → 电流环

```c
motor.mode = CTRL_MODE_VELOCITY;
motor.cmd.target_vel = FLOAT_TO_Q(500.0f);  // 500 RPM
```

### 3. 位置模式 (CTRL_MODE_POSITION)
位置环 → 速度环 → 电流环

```c
motor.mode = CTRL_MODE_POSITION;
motor.cmd.target_pos = FLOAT_TO_Q(360.0f);  // 360度
```

## 🔧 配置选项

编辑 `foc_config.h` 修改全局配置：

```c
#define FOC_MAX_MOTORS  4       // 最大支持电机数量
#define FOC_PWM_FREQ_HZ 20000   // PWM 频率
#define FOC_CTRL_FREQ_HZ 10000  // 控制环频率
#define FOC_MAX_VOLTAGE 48      // 最大母线电压
#define FOC_MAX_CURRENT 30      // 最大电流
```

## 🛠️ 调试接口

使用 Shell 接口进行在线调参：

```c
// 初始化 Shell
foc_shell_t shell;
foc_motor_t *motors[] = {&motor};
foc_shell_init(&shell, motors, 1, uart_tx_char);

// 在串口中断中调用
void UART_IRQHandler(void) {
    char c = UART_ReadByte();
    foc_shell_rx_isr(&shell, c);
}

// 在主循环中调用
void main_loop(void) {
    foc_shell_task(&shell);
}
```

### Shell 命令示例

```
> set 0 vel 100.5      # 设置电机0的目标速度为100.5
> set 0 kp_vel 0.1     # 设置速度环Kp
> set 0 ki_vel 0.01    # 设置速度环Ki
> set 0 enable 1       # 启动电机
> set 0 enable 0       # 停止电机
```

## 📈 开发路线图

### ✅ Phase 0: 代码审查与基础修复 (已完成)
- ✅ 修复头文件依赖关系
- ✅ 补全结构体定义
- ✅ 添加辅助宏和配置文件
- ✅ 统一代码风格

### ✅ Phase 1: 信号调理与滤波 (已完成)
- ✅ 一阶低通滤波器 (IIR)
- ✅ 斜坡发生器 (Ramp Generator)
- ✅ 移动平均滤波器 (Moving Average)
- ✅ 电流偏置校准 (Auto Calibration)
- ✅ 集成到核心控制器
- ✅ 完整的使用文档

### ✅ Phase 2: 速度估计与观测器 (已完成)
- ✅ 滑动窗口速度估计器
- ✅ Luenberger 观测器（推荐）
- ✅ 跟踪 PLL
- ✅ 统一的观测器接口
- ✅ 自动集成到控制器
- ✅ 完整的使用文档

### ✅ Phase 3: 开环控制与故障处理 (已完成)
- ✅ 开环 V/f 控制
- ✅ 开环 I/f 控制
- ✅ 完善的故障检测（8种故障类型）
- ✅ 自动故障恢复机制
- ✅ 防抖和阈值配置
- ✅ 完整的使用文档

### ✅ Phase 4: 数学库优化 (已完成)
- ✅ 完整的 257 点正弦查找表
- ✅ 优化的定点数运算（除零/溢出保护）
- ✅ 反正切函数 atan2（无感FOC必需）
- ✅ 过调制检测和圆形限幅
- ✅ 向量运算工具（模长、归一化）
- ✅ 性能优化（三角函数快 10倍）
- ✅ 完整的使用文档

### 📅 Phase 5: 文档与测试 (计划中)
- Doxygen 注释
- 单元测试
- 示例代码

## 📝 注意事项

1. **定点数转换**
   - 使用 `FLOAT_TO_Q(f)` 将浮点数转换为定点数
   - 使用 `INT_TO_Q(i)` 将整数转换为定点数
   - 使用 `Q_TO_FLOAT(q)` 将定点数转换为浮点数（仅用于调试）

2. **电机参数**
   - 必须正确设置极对数 `pole_pairs`
   - 必须进行对齐 (ALIGN) 才能进入运行状态
   - PID 参数需要根据实际电机调整

3. **安全限制**
   - 电流限幅保护已内置
   - 建议实现过温、过压保护
   - 故障状态会自动关闭逆变器

## 📄 许可证

待定

## 🤝 贡献

欢迎提交 Issue 和 Pull Request

## 📧 联系方式

待定

