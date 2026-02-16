# FOC 滤波器使用指南

## 概述

Phase 1 添加了完整的信号调理与滤波模块，包括：
1. 一阶低通滤波器（IIR）
2. 斜坡发生器
3. 移动平均滤波器
4. 电流偏置校准

这些功能已经集成到 `foc_core.c` 中，开箱即用。

---

## 1. 一阶低通滤波器 (LPF)

### 用途
- 电流信号滤波（抑制 PWM 开关噪声）
- 速度信号滤波（平滑编码器噪声）
- 任何需要平滑的信号

### 使用示例

```c
#include "foc_filter.h"

// 定义滤波器对象
foc_lpf_t current_filter;

// 初始化：截止频率 500Hz，采样频率 10kHz
foc_lpf_init(&current_filter, FLOAT_TO_Q(500.0f), FLOAT_TO_Q(10000.0f));

// 在控制循环中使用
void control_loop(void) {
    q_val_t raw_current = read_adc();
    q_val_t filtered_current = foc_lpf_update(&current_filter, raw_current);
    
    // 使用滤波后的电流
    // ...
}
```

### 参数选择

| 信号类型 | 推荐截止频率 | 说明 |
|---------|-------------|------|
| 相电流 | 500 ~ 1000 Hz | 抑制 PWM 噪声 |
| 速度 | 20 ~ 100 Hz | 平滑编码器噪声 |
| 位置 | 不推荐滤波 | 会引入相位延迟 |

**注意**：截止频率越低，滤波效果越强，但相位延迟越大。

---

## 2. 斜坡发生器 (Ramp)

### 用途
- 速度指令平滑（防止电流冲击）
- 位置指令平滑
- 任何需要渐变的指令

### 使用示例

```c
#include "foc_filter.h"

// 定义斜坡发生器
foc_ramp_t velocity_ramp;

// 初始化
// 参数：上升步长, 下降步长, 最小值, 最大值
foc_ramp_init(&velocity_ramp, 
              FLOAT_TO_Q(0.1f),      // 上升步长
              FLOAT_TO_Q(0.2f),      // 下降步长（可以不同）
              FLOAT_TO_Q(-1000.0f),  // 最小速度
              FLOAT_TO_Q(1000.0f));  // 最大速度

// 设置目标
foc_ramp_set_target(&velocity_ramp, FLOAT_TO_Q(500.0f));

// 在控制循环中更新
void control_loop(void) {
    q_val_t smooth_velocity = foc_ramp_update(&velocity_ramp);
    
    // 使用平滑后的速度指令
    // ...
    
    // 检查是否到达目标
    if (foc_ramp_is_settled(&velocity_ramp)) {
        // 已到达目标
    }
}
```

### 步长计算

假设控制频率为 10kHz：

```
加速度 (单位/秒²) = 步长 × 控制频率
```

示例：
- 步长 = 0.1，控制频率 = 10kHz
- 加速度 = 0.1 × 10000 = 1000 单位/秒²

如果速度单位是 RPM：
- 从 0 加速到 1000 RPM 需要 1 秒

---

## 3. 移动平均滤波器 (MA)

### 用途
- 编码器位置滤波
- 抑制脉冲噪声
- 低频信号平滑

### 使用示例

```c
#include "foc_filter.h"

// 定义移动平均滤波器
foc_ma_filter_t position_filter;

// 初始化：窗口大小 8
foc_ma_init(&position_filter, 8);

// 在控制循环中使用
void control_loop(void) {
    q_val_t raw_position = read_encoder();
    q_val_t filtered_position = foc_ma_update(&position_filter, raw_position);
    
    // 使用滤波后的位置
    // ...
}
```

### 窗口大小选择

| 窗口大小 | 延迟 | 滤波效果 | 适用场景 |
|---------|------|---------|---------|
| 4 | 低 | 弱 | 高速响应 |
| 8 | 中 | 中 | 通用 |
| 16 | 高 | 强 | 低速高精度 |

**注意**：窗口越大，延迟越大，但滤波效果越好。

---

## 4. 电流偏置校准

### 用途
- 自动校准 ADC 零点偏移
- 消除电流传感器偏置
- 提高电流测量精度

### 使用示例

```c
#include "foc_core.h"

foc_motor_t motor;

// 初始化电机控制器
foc_init(&motor, &hal_interface);

// 进入校准状态
motor.state = FOC_STATE_CALIB;

// 在控制循环中，校准会自动进行
void control_loop(void) {
    foc_loop_fast(&motor);
    
    // 检查校准是否完成
    if (motor.calib.is_done && motor.state == FOC_STATE_IDLE) {
        // 校准完成，可以开始运行
        printf("Calibration done!\n");
        printf("Offset A: %f\n", Q_TO_FLOAT(motor.calib.offset_a));
        printf("Offset B: %f\n", Q_TO_FLOAT(motor.calib.offset_b));
        printf("Offset C: %f\n", Q_TO_FLOAT(motor.calib.offset_c));
        
        // 进入对齐状态
        motor.state = FOC_STATE_ALIGN;
    }
}
```

### 校准流程

1. **上电后立即校准**
   ```c
   motor.state = FOC_STATE_CALIB;
   ```

2. **等待校准完成**（默认 5000 次采样，约 0.5 秒）
   ```c
   while (!motor.calib.is_done) {
       foc_loop_fast(&motor);
   }
   ```

3. **校准完成后自动应用**
   - 校准值会自动保存在 `motor.calib` 中
   - 运行状态下会自动应用偏置校正

---

## 5. 集成使用示例

### 完整的启动流程

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 1. 初始化硬件
    hardware_init();
    
    // 2. 初始化 FOC 控制器
    foc_init(&motor, &hal_interface);
    
    // 3. 配置滤波器参数（可选，已有默认值）
    foc_lpf_init(&motor.lpf_ia, FLOAT_TO_Q(800.0f), FLOAT_TO_Q(10000.0f));
    foc_lpf_init(&motor.lpf_ib, FLOAT_TO_Q(800.0f), FLOAT_TO_Q(10000.0f));
    foc_lpf_init(&motor.lpf_vel, FLOAT_TO_Q(50.0f), FLOAT_TO_Q(10000.0f));
    
    // 4. 配置斜坡参数（可选）
    foc_ramp_init(&motor.ramp_vel, 
                  FLOAT_TO_Q(0.5f),      // 更快的加速
                  FLOAT_TO_Q(1.0f),      // 更快的减速
                  FLOAT_TO_Q(-2000.0f), 
                  FLOAT_TO_Q(2000.0f));
    
    // 5. 电流偏置校准
    motor.state = FOC_STATE_CALIB;
    while (!motor.calib.is_done) {
        foc_loop_fast(&motor);
        delay_us(100);  // 10kHz 采样
    }
    printf("Calibration done!\n");
    
    // 6. 电机对齐
    motor.state = FOC_STATE_ALIGN;
    while (motor.state == FOC_STATE_ALIGN) {
        foc_loop_fast(&motor);
        delay_us(100);
    }
    printf("Alignment done!\n");
    
    // 7. 设置速度并运行
    motor.mode = CTRL_MODE_VELOCITY;
    motor.cmd.target_vel = FLOAT_TO_Q(100.0f);  // 100 RPM
    motor.state = FOC_STATE_RUN;
    
    // 8. 主循环
    while (1) {
        foc_loop_fast(&motor);   // 10kHz
        foc_loop_slow(&motor);   // 1kHz (每 10 次调用一次)
        delay_us(100);
    }
}
```

---

## 6. 调试技巧

### 查看滤波效果

```c
// 在控制循环中打印原始值和滤波值
printf("Raw: %f, Filtered: %f\n", 
       Q_TO_FLOAT(raw_value), 
       Q_TO_FLOAT(filtered_value));
```

### 调整滤波器参数

如果发现：
- **响应太慢**：增大截止频率或减小窗口大小
- **噪声太大**：减小截止频率或增大窗口大小
- **电流震荡**：检查斜坡步长是否太大

### 常见问题

**Q: 电流滤波后还是有噪声？**
A: 尝试降低截止频率，或者增加采样频率。

**Q: 速度指令变化太慢？**
A: 增大斜坡步长，或者直接使用 `foc_ramp_set_immediate()` 跳过渐变。

**Q: 校准后电流还是有偏差？**
A: 检查 ADC 参考电压是否稳定，增加校准采样次数。

---

## 7. 性能影响

### CPU 开销（估算）

| 模块 | 每次调用耗时 | 说明 |
|------|------------|------|
| LPF | ~10 cycles | 非常轻量 |
| Ramp | ~20 cycles | 包含比较和限幅 |
| MA | ~30 cycles | 包含数组操作 |
| Calib | ~50 cycles | 仅在校准时 |

**总开销**：约 100 cycles / 控制周期（10kHz 时占用 < 1% CPU @ 100MHz）

### 内存占用

| 模块 | RAM 占用 | 说明 |
|------|---------|------|
| LPF | 12 bytes | 每个滤波器 |
| Ramp | 24 bytes | 每个斜坡 |
| MA | 68 bytes | 窗口大小 16 |
| Calib | 32 bytes | 每个电机 |

**总占用**：约 200 bytes / 电机

---

## 8. 下一步

Phase 1 完成后，建议：
1. 在实际硬件上测试滤波效果
2. 根据电机特性调整参数
3. 准备进入 Phase 2：速度估计优化

---

**Phase 1 状态**: ✅ 完成

**文档版本**: 1.0

**最后更新**: 2026-02-12

