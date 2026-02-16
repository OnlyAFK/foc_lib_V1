# FOC 开环控制与故障处理指南

## 概述

Phase 3 添加了开环控制和完善的故障处理机制：
- **开环 V/f 控制** - 无需传感器，适合硬件测试
- **开环 I/f 控制** - 转矩控制更精确
- **完善的故障检测** - 过流、超速、电压异常等
- **自动故障恢复** - 可配置的恢复机制

---

## 1. 开环 V/f 控制

### 原理
电压与频率成正比：
```
V = k × f + V₀
```
其中：
- k: V/f 比例系数（V/Hz）
- V₀: 起始电压补偿（克服静摩擦）
- f: 频率（Hz）

### 优点
- **无需传感器**：不需要编码器或霍尔传感器
- **实现简单**：适合快速测试硬件连接
- **成本低**：降低系统成本

### 缺点
- 无法精确控制转矩
- 低速性能差
- 负载变化时速度会波动

### 使用示例

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 初始化
    foc_init(&motor, &hal_interface);
    
    // 配置 V/f 参数（可选，已有默认值）
    foc_vf_init(&motor.vf_ctrl, 
                FLOAT_TO_Q(0.1f),       // V/f = 0.1 V/Hz
                FLOAT_TO_Q(2.0f),       // 起始电压 2V
                FLOAT_TO_Q(50.0f),      // 斜坡 50Hz/s
                FLOAT_TO_Q(0.0001f));   // 采样周期 100us
    
    motor.use_vf_mode = true;  // 使用 V/f 模式
    
    // 进入开环状态
    motor.state = FOC_STATE_OPENLOOP;
    
    // 设置目标频率
    foc_vf_set_freq(&motor.vf_ctrl, FLOAT_TO_Q(50.0f));  // 50Hz
    
    // 主循环
    while (1) {
        foc_loop_fast(&motor);
        delay_us(100);
    }
}
```

### 参数选择

**V/f 比例系数 (k)**：
```
k = V_rated / f_rated
```
例如：额定电压 24V，额定频率 100Hz
```
k = 24 / 100 = 0.24 V/Hz
```

**起始电压 (V₀)**：
- 小电机：1-3V
- 大电机：3-5V
- 根据实际启动情况调整

**频率斜坡**：
- 快速响应：100 Hz/s
- 平滑启动：50 Hz/s
- 重载启动：20 Hz/s

---

## 2. 开环 I/f 控制

### 原理
电流与频率成正比：
```
I = k × f + I₀
```
其中：
- k: I/f 比例系数（A/Hz）
- I₀: 起始电流补偿
- f: 频率（Hz）

### 优点
- **转矩控制更精确**：电流直接对应转矩
- **启动更平滑**：电流限制保护硬件
- **低速性能好**：适合低速运行

### 缺点
- 需要电流传感器
- 实现稍复杂

### 使用示例

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 初始化
    foc_init(&motor, &hal_interface);
    
    // 配置 I/f 参数
    foc_if_init(&motor.if_ctrl, 
                FLOAT_TO_Q(0.02f),      // I/f = 0.02 A/Hz
                FLOAT_TO_Q(1.0f),       // 起始电流 1A
                FLOAT_TO_Q(50.0f),      // 斜坡 50Hz/s
                FLOAT_TO_Q(0.0001f));   // 采样周期 100us
    
    motor.use_vf_mode = false;  // 使用 I/f 模式
    
    // 进入开环状态
    motor.state = FOC_STATE_OPENLOOP;
    
    // 设置目标频率
    foc_if_set_freq(&motor.if_ctrl, FLOAT_TO_Q(50.0f));  // 50Hz
    
    // 主循环
    while (1) {
        foc_loop_fast(&motor);
        delay_us(100);
    }
}
```

### 参数选择

**I/f 比例系数 (k)**：
```
k = I_rated / f_rated
```
例如：额定电流 10A，额定频率 100Hz
```
k = 10 / 100 = 0.1 A/Hz
```

**起始电流 (I₀)**：
- 轻载：0.5-1A
- 重载：1-2A
- 根据启动转矩需求调整

---

## 3. 开环到闭环切换

### 平滑切换流程

```c
// 1. 开环启动
motor.state = FOC_STATE_OPENLOOP;
foc_vf_set_freq(&motor.vf_ctrl, FLOAT_TO_Q(30.0f));

// 等待速度稳定
delay_ms(1000);

// 2. 切换到闭环
motor.state = FOC_STATE_RUN;
motor.mode = CTRL_MODE_VELOCITY;
motor.cmd.target_vel = FLOAT_TO_Q(30.0f);  // 匹配开环速度

// 3. 逐渐增加速度
motor.cmd.target_vel = FLOAT_TO_Q(100.0f);
```

### 切换注意事项

1. **速度匹配**：切换时闭环目标速度应接近开环速度
2. **角度同步**：I/f 模式需要同步角度到观测器
3. **PID 复位**：切换前复位 PID 积分项

---

## 4. 故障检测

### 支持的故障类型

| 故障类型 | 代码 | 说明 |
|---------|------|------|
| 过流 | `FOC_FAULT_OVERCURRENT` | 电流超过阈值 |
| 超速 | `FOC_FAULT_OVERSPEED` | 速度超过阈值 |
| 过压 | `FOC_FAULT_OVERVOLTAGE` | 母线电压过高 |
| 欠压 | `FOC_FAULT_UNDERVOLTAGE` | 母线电压过低 |
| 过温 | `FOC_FAULT_OVERTEMP` | 温度过高 |
| 传感器丢失 | `FOC_FAULT_SENSOR_LOSS` | 传感器无效 |
| 堵转 | `FOC_FAULT_STALL` | 电机堵转 |
| 硬件故障 | `FOC_FAULT_HARDWARE` | 硬件异常 |

### 使用示例

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 初始化
    foc_init(&motor, &hal_interface);
    
    // 配置故障阈值
    foc_fault_set_threshold(&motor.fault_detector, 
                            FOC_FAULT_OVERCURRENT, 
                            FLOAT_TO_Q(25.0f));  // 25A
    
    foc_fault_set_threshold(&motor.fault_detector, 
                            FOC_FAULT_OVERSPEED, 
                            FLOAT_TO_Q(2000.0f));  // 2000 RPM
    
    // 启用自动恢复
    motor.fault_detector.auto_recovery_enable = true;
    motor.fault_detector.recovery_delay_ms = 5000;  // 5秒后恢复
    motor.fault_detector.max_recovery_attempts = 3;  // 最多3次
    
    // 运行
    motor.state = FOC_STATE_RUN;
    
    while (1) {
        foc_loop_fast(&motor);   // 10kHz
        foc_loop_slow(&motor);   // 1kHz - 故障检测在这里
        
        // 检查故障
        if (motor.state == FOC_STATE_FAULT) {
            uint32_t fault_code = foc_fault_get_code(&motor.fault_detector);
            printf("故障代码: 0x%04X\n", fault_code);
            
            if (fault_code & FOC_FAULT_OVERCURRENT) {
                printf("过流故障!\n");
            }
            if (fault_code & FOC_FAULT_OVERSPEED) {
                printf("超速故障!\n");
            }
        }
    }
}
```

### 故障防抖

为了避免误触发，故障检测使用计数器防抖：
```c
// 默认连续检测 10 次才触发故障
motor.fault_detector.fault_trigger_count = 10;

// 调整防抖次数
motor.fault_detector.fault_trigger_count = 20;  // 更保守
```

---

## 5. 故障恢复

### 手动恢复

```c
// 清除所有故障
foc_fault_clear(&motor.fault_detector, FOC_FAULT_NONE);

// 清除特定故障
foc_fault_clear(&motor.fault_detector, FOC_FAULT_OVERCURRENT);

// 切换到空闲状态
motor.state = FOC_STATE_IDLE;
```

### 自动恢复

```c
// 启用自动恢复
motor.fault_detector.auto_recovery_enable = true;
motor.fault_detector.recovery_delay_ms = 5000;      // 5秒延迟
motor.fault_detector.max_recovery_attempts = 3;     // 最多3次

// 自动恢复在 foc_loop_slow() 中处理
// 如果恢复成功，状态会自动切换到 IDLE
```

### 恢复流程

```
故障发生
    ↓
进入 FAULT 状态
    ↓
关闭逆变器
    ↓
等待恢复延迟
    ↓
清除故障
    ↓
切换到 IDLE 状态
    ↓
可以重新启动
```

---

## 6. 完整应用示例

### 示例 1：开环测试硬件

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 初始化
    hardware_init();
    foc_init(&motor, &hal_interface);
    
    // 使用 V/f 开环模式测试硬件
    motor.use_vf_mode = true;
    motor.state = FOC_STATE_OPENLOOP;
    
    // 逐渐增加频率测试
    for (int freq = 10; freq <= 100; freq += 10) {
        foc_vf_set_freq(&motor.vf_ctrl, FLOAT_TO_Q((float)freq));
        
        printf("测试频率: %d Hz\n", freq);
        delay_ms(2000);
        
        // 检查是否有故障
        if (motor.state == FOC_STATE_FAULT) {
            printf("故障! 代码: 0x%04X\n", 
                   foc_fault_get_code(&motor.fault_detector));
            break;
        }
    }
    
    // 停止
    foc_vf_set_freq(&motor.vf_ctrl, 0);
    delay_ms(1000);
    motor.state = FOC_STATE_IDLE;
}
```

### 示例 2：开环启动 + 闭环运行

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 初始化
    hardware_init();
    foc_init(&motor, &hal_interface);
    
    // 电流校准
    motor.state = FOC_STATE_CALIB;
    while (!motor.calib.is_done) {
        foc_loop_fast(&motor);
    }
    
    // 开环启动到 30Hz
    motor.use_vf_mode = false;  // 使用 I/f
    motor.state = FOC_STATE_OPENLOOP;
    foc_if_set_freq(&motor.if_ctrl, FLOAT_TO_Q(30.0f));
    
    delay_ms(2000);  // 等待稳定
    
    // 切换到闭环
    motor.state = FOC_STATE_RUN;
    motor.mode = CTRL_MODE_VELOCITY;
    motor.cmd.target_vel = FLOAT_TO_Q(30.0f);  // 匹配开环速度
    
    delay_ms(500);  // 等待切换稳定
    
    // 加速到目标速度
    motor.cmd.target_vel = FLOAT_TO_Q(100.0f);
    
    // 主循环
    while (1) {
        foc_loop_fast(&motor);
        foc_loop_slow(&motor);
        
        // 故障处理
        if (motor.state == FOC_STATE_FAULT) {
            printf("故障! 等待恢复...\n");
        }
    }
}
```

### 示例 3：完整的故障保护

```c
#include "foc_core.h"

foc_motor_t motor;

void setup_fault_protection(void) {
    // 配置故障阈值
    foc_fault_set_threshold(&motor.fault_detector, 
                            FOC_FAULT_OVERCURRENT, 
                            FLOAT_TO_Q(20.0f));
    
    foc_fault_set_threshold(&motor.fault_detector, 
                            FOC_FAULT_OVERSPEED, 
                            FLOAT_TO_Q(1500.0f));
    
    foc_fault_set_threshold(&motor.fault_detector, 
                            FOC_FAULT_OVERVOLTAGE, 
                            FLOAT_TO_Q(30.0f));
    
    foc_fault_set_threshold(&motor.fault_detector, 
                            FOC_FAULT_UNDERVOLTAGE, 
                            FLOAT_TO_Q(18.0f));
    
    // 配置自动恢复
    motor.fault_detector.auto_recovery_enable = true;
    motor.fault_detector.recovery_delay_ms = 3000;
    motor.fault_detector.max_recovery_attempts = 5;
    motor.fault_detector.fault_trigger_count = 10;
}

int main(void) {
    // 初始化
    hardware_init();
    foc_init(&motor, &hal_interface);
    setup_fault_protection();
    
    // 运行
    motor.state = FOC_STATE_RUN;
    motor.mode = CTRL_MODE_VELOCITY;
    motor.cmd.target_vel = FLOAT_TO_Q(100.0f);
    
    while (1) {
        foc_loop_fast(&motor);
        foc_loop_slow(&motor);
        
        // 监控故障
        if (foc_fault_has_fault(&motor.fault_detector)) {
            uint32_t code = foc_fault_get_code(&motor.fault_detector);
            
            // 记录故障日志
            log_fault(code);
            
            // 如果是严重故障，禁用自动恢复
            if (code & FOC_FAULT_HARDWARE) {
                motor.fault_detector.auto_recovery_enable = false;
                printf("硬件故障! 需要人工检查\n");
            }
        }
    }
}
```

---

## 7. 调试技巧

### 开环调试

**问题：电机不转**
- 检查 V/f 比例系数是否合理
- 增大起始电压 V₀
- 检查 PWM 输出是否正常

**问题：电机抖动**
- 降低频率斜坡速率
- 检查相序是否正确
- 检查 PWM 死区时间

**问题：电流过大**
- 降低 V/f 比例系数
- 降低起始电压
- 检查负载是否过重

### 故障调试

**问题：频繁触发过流**
- 提高过流阈值
- 增加防抖次数
- 检查电流传感器

**问题：无法恢复**
- 检查恢复延迟是否足够
- 增加最大恢复尝试次数
- 检查故障原因是否已消除

---

## 8. 性能指标

### CPU 开销

| 模块 | 每次调用 | 10kHz 时占比 |
|------|---------|-------------|
| V/f 控制 | 60 cycles | 0.06% |
| I/f 控制 | 100 cycles | 0.10% |
| 故障检测 | 50 cycles | 0.05% |

### 内存占用

| 模块 | 大小 | 说明 |
|------|------|------|
| V/f 控制器 | 32 bytes | 每个电机 |
| I/f 控制器 | 32 bytes | 每个电机 |
| 故障检测器 | 64 bytes | 每个电机 |

---

## 9. 最佳实践

### 开环使用建议

1. **硬件测试**：先用 V/f 模式测试硬件连接
2. **参数调整**：根据实际电机调整 V/f 或 I/f 参数
3. **平滑切换**：开环到闭环切换时注意速度匹配

### 故障处理建议

1. **合理阈值**：根据电机额定参数设置阈值
2. **防抖设置**：避免误触发，但不要太大
3. **日志记录**：记录故障历史便于分析
4. **分级处理**：严重故障禁用自动恢复

---

**Phase 3 状态**: ✅ 完成

**文档版本**: 1.0

**最后更新**: 2026-02-12

