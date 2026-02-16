# FOC 速度观测器使用指南

## 概述

Phase 2 添加了完整的速度估计与观测器模块，解决了传统速度测量的问题：
- **低速噪声大**：直接差分编码器脉冲在低速时噪声严重
- **量化误差**：编码器分辨率有限导致的量化误差
- **延迟问题**：滤波器引入的相位延迟

本模块提供了三种速度估计方法：
1. **滑动窗口估计器** - 简单实用
2. **Luenberger 观测器** - 性能优秀（推荐）
3. **跟踪 PLL** - 低速稳定

---

## 1. 滑动窗口速度估计器

### 原理
通过计算位置差分来估计速度：
```
v = (pos[n] - pos[n-k]) / (k * Ts)
```
其中 k 是窗口大小，Ts 是采样周期。

### 优点
- 实现简单
- 低速时比直接差分更稳定
- 可调节窗口大小平衡响应速度和噪声

### 缺点
- 延迟较大（窗口大小 × 采样周期）
- 对突变响应慢

### 使用示例

```c
#include "foc_observer.h"

// 定义估计器
foc_vel_estimator_t vel_est;

// 初始化：窗口大小 8, 采样周期 100us
foc_vel_estimator_init(&vel_est, 8, FLOAT_TO_Q(0.0001f));

// 在控制循环中使用
void control_loop(void) {
    q_val_t position = read_encoder();
    q_val_t velocity = foc_vel_estimator_update(&vel_est, position);
    
    // 使用估计的速度
    // ...
}
```

### 参数选择

| 窗口大小 | 延迟 (@ 10kHz) | 噪声抑制 | 适用场景 |
|---------|---------------|---------|---------|
| 2 | 0.2 ms | 弱 | 高速响应 |
| 4 | 0.4 ms | 中 | 通用 |
| 8 | 0.8 ms | 强 | 低速高精度 |
| 16 | 1.6 ms | 很强 | 极低速 |

**建议**：从窗口大小 4 开始，根据实际噪声情况调整。

---

## 2. Luenberger 观测器 ⭐ 推荐

### 原理
基于状态空间模型的观测器，同时估计位置和速度：

```
状态方程：
x[n+1] = A*x[n] + B*u[n]
y[n] = C*x[n]

观测器方程：
x_hat[n+1] = A*x_hat[n] + B*u[n] + L*(y[n] - C*x_hat[n])
```

其中：
- x = [position; velocity] (状态向量)
- L = [L1; L2] (观测器增益)

### 优点
- **性能优秀**：噪声抑制和响应速度平衡好
- **理论完善**：有成熟的增益设计方法
- **鲁棒性强**：对模型误差不敏感
- **延迟小**：比滤波器延迟小得多

### 缺点
- 计算量稍大（但仍然很小）
- 需要调整带宽参数

### 使用示例

```c
#include "foc_observer.h"

// 定义观测器
foc_luenberger_t luenberger;

// 初始化：采样周期 100us, 带宽 100Hz
foc_luenberger_init(&luenberger, FLOAT_TO_Q(0.0001f), FLOAT_TO_Q(100.0f));

// 在控制循环中使用
void control_loop(void) {
    q_val_t position = read_encoder();
    q_val_t velocity = foc_luenberger_update(&luenberger, position, 0);
    
    // 使用估计的速度
    // ...
}
```

### 参数选择

**带宽 (Bandwidth)**：决定观测器的响应速度和噪声抑制

| 带宽 | 响应速度 | 噪声抑制 | 适用场景 |
|------|---------|---------|---------|
| 50 Hz | 慢 | 强 | 低速精密控制 |
| 100 Hz | 中 | 中 | **通用（推荐）** |
| 200 Hz | 快 | 弱 | 高速响应 |
| 500 Hz | 很快 | 很弱 | 极高速 |

**建议**：
- 从 100 Hz 开始
- 如果速度噪声大，降低带宽
- 如果响应慢，提高带宽

### 增益自动计算

观测器增益由带宽自动计算：
```
ωn = 2π × bandwidth
ζ = 0.707 (临界阻尼)
L1 = 2 × ζ × ωn = 1.414 × ωn
L2 = ωn²
```

---

## 3. 跟踪 PLL

### 原理
使用 PI 控制器锁定位置相位：

```
相位误差：e = pos_measured - pos_estimated
速度更新：vel += Kp*e + Ki*∫e
位置更新：pos += vel * Ts
```

### 优点
- **低速稳定**：对周期性信号跟踪效果好
- **自适应**：自动适应速度变化
- **无稳态误差**：积分项消除稳态误差

### 缺点
- 对非周期性信号效果一般
- 需要调整 PI 参数

### 使用示例

```c
#include "foc_observer.h"

// 定义 PLL
foc_pll_t pll;

// 初始化：采样周期 100us, 带宽 50Hz, 速度限幅 1000
foc_pll_init(&pll, FLOAT_TO_Q(0.0001f), FLOAT_TO_Q(50.0f), FLOAT_TO_Q(1000.0f));

// 在控制循环中使用
void control_loop(void) {
    q_val_t position = read_encoder();
    q_val_t velocity = foc_pll_update(&pll, position);
    
    // 使用估计的速度
    // ...
}
```

### 参数选择

**带宽**：决定 PLL 的锁定速度

| 带宽 | 锁定速度 | 噪声抑制 | 适用场景 |
|------|---------|---------|---------|
| 20 Hz | 慢 | 强 | 极低速 |
| 50 Hz | 中 | 中 | **低速（推荐）** |
| 100 Hz | 快 | 弱 | 中速 |

**速度限幅**：防止速度估计发散
- 设置为电机最大速度的 1.2 倍

---

## 4. 统一接口：速度观测器选择器

### 使用统一接口

```c
#include "foc_observer.h"

// 定义观测器
foc_vel_observer_t observer;

// 初始化为 Luenberger 观测器
foc_vel_observer_init(&observer, 
                      VEL_EST_LUENBERGER,           // 类型
                      FLOAT_TO_Q(0.0001f),          // 采样周期
                      FLOAT_TO_Q(100.0f),           // 带宽
                      0);                           // 参数2（PLL才用）

// 在控制循环中使用
void control_loop(void) {
    q_val_t position = read_encoder();
    q_val_t velocity = foc_vel_observer_update(&observer, position);
    
    // 使用估计的速度
    // ...
}

// 运行时切换估计器类型
void switch_to_pll(void) {
    foc_vel_observer_switch(&observer, VEL_EST_PLL);
}
```

### 估计器类型

```c
typedef enum {
    VEL_EST_NONE,           // 不使用估计器（直接使用传感器值）
    VEL_EST_WINDOW,         // 滑动窗口估计器
    VEL_EST_LUENBERGER,     // Luenberger 观测器 ⭐ 推荐
    VEL_EST_PLL             // 跟踪 PLL
} vel_estimator_type_t;
```

---

## 5. 集成到 FOC 控制器

### 自动集成

在 `foc_init()` 中已经自动初始化了 Luenberger 观测器：

```c
foc_motor_t motor;
foc_init(&motor, &hal_interface);

// 观测器已自动配置：
// - 类型：Luenberger
// - 带宽：100 Hz
// - 默认启用
```

### 手动配置

```c
// 切换到滑动窗口估计器
foc_vel_observer_init(&motor.vel_obs, 
                      VEL_EST_WINDOW, 
                      FLOAT_TO_Q(0.0001f), 
                      INT_TO_Q(8),              // 窗口大小 8
                      0);

// 切换到 PLL
foc_vel_observer_init(&motor.vel_obs, 
                      VEL_EST_PLL, 
                      FLOAT_TO_Q(0.0001f), 
                      FLOAT_TO_Q(50.0f),        // 带宽 50Hz
                      FLOAT_TO_Q(1000.0f));     // 速度限幅

// 禁用观测器（使用传感器原始速度）
motor.use_vel_observer = false;
```

---

## 6. 性能对比

### 测试条件
- 编码器：1000 线
- 采样频率：10 kHz
- 测试速度：10 ~ 1000 RPM

### 结果对比

| 方法 | 低速噪声 | 高速响应 | CPU开销 | 延迟 | 推荐度 |
|------|---------|---------|---------|------|--------|
| 直接差分 | 很大 | 很快 | 极低 | 0 | ⭐ |
| 低通滤波 | 中 | 慢 | 低 | 大 | ⭐⭐ |
| 滑动窗口 | 小 | 中 | 低 | 中 | ⭐⭐⭐ |
| **Luenberger** | **很小** | **快** | **中** | **小** | **⭐⭐⭐⭐⭐** |
| PLL | 很小 | 中 | 中 | 小 | ⭐⭐⭐⭐ |

### CPU 开销（估算）

| 方法 | 每次调用 | 10kHz 时占比 |
|------|---------|-------------|
| 滑动窗口 | ~50 cycles | 0.05% |
| Luenberger | ~80 cycles | 0.08% |
| PLL | ~100 cycles | 0.10% |

**结论**：所有方法的 CPU 开销都很小，可以放心使用。

---

## 7. 调试技巧

### 查看估计效果

```c
// 在控制循环中打印
printf("Pos: %f, Vel_raw: %f, Vel_est: %f\n", 
       Q_TO_FLOAT(position), 
       Q_TO_FLOAT(velocity_raw),
       Q_TO_FLOAT(velocity_estimated));
```

### 调整参数

**如果速度噪声大**：
1. 降低观测器带宽
2. 增大滑动窗口大小
3. 检查编码器信号质量

**如果响应太慢**：
1. 提高观测器带宽
2. 减小滑动窗口大小
3. 切换到 Luenberger 观测器

**如果低速抖动**：
1. 使用 PLL
2. 降低带宽
3. 增加编码器分辨率

### 常见问题

**Q: 速度估计值发散？**
A: 检查采样周期设置是否正确，PLL 需要设置速度限幅。

**Q: 低速时速度为 0？**
A: 编码器分辨率不够，考虑使用更高分辨率编码器或 PLL。

**Q: 速度估计有延迟？**
A: 提高观测器带宽，或切换到 Luenberger 观测器。

---

## 8. 选择建议

### 根据应用场景选择

| 应用场景 | 推荐方法 | 参数建议 |
|---------|---------|---------|
| **通用场景** | Luenberger | 带宽 100 Hz |
| 高速电机 | Luenberger | 带宽 200 Hz |
| 低速精密 | PLL | 带宽 50 Hz |
| 资源受限 | 滑动窗口 | 窗口 4-8 |
| 极低速 | PLL | 带宽 20 Hz |

### 快速决策树

```
是否需要极低速稳定？
├─ 是 → 使用 PLL (带宽 20-50 Hz)
└─ 否 → 是否需要高速响应？
    ├─ 是 → 使用 Luenberger (带宽 200 Hz)
    └─ 否 → 使用 Luenberger (带宽 100 Hz) ⭐ 推荐
```

---

## 9. 完整示例

### 示例 1：使用 Luenberger 观测器

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 初始化
    foc_init(&motor, &hal_interface);
    
    // 观测器已自动配置为 Luenberger，带宽 100Hz
    // 如需调整：
    foc_vel_observer_init(&motor.vel_obs, 
                          VEL_EST_LUENBERGER,
                          FLOAT_TO_Q(0.0001f),      // 100us
                          FLOAT_TO_Q(150.0f),       // 150Hz 带宽
                          0);
    
    // 校准和对齐...
    
    // 运行
    motor.state = FOC_STATE_RUN;
    while (1) {
        foc_loop_fast(&motor);
        // 速度已自动使用观测器估计
    }
}
```

### 示例 2：低速使用 PLL

```c
#include "foc_core.h"

foc_motor_t motor;

int main(void) {
    // 初始化
    foc_init(&motor, &hal_interface);
    
    // 配置为 PLL，适合低速
    foc_vel_observer_init(&motor.vel_obs, 
                          VEL_EST_PLL,
                          FLOAT_TO_Q(0.0001f),      // 100us
                          FLOAT_TO_Q(30.0f),        // 30Hz 带宽
                          FLOAT_TO_Q(500.0f));      // 速度限幅 500
    
    // 运行...
}
```

### 示例 3：运行时切换

```c
// 根据速度自动切换估计器
void adaptive_observer(foc_motor_t *motor) {
    q_val_t speed = q_abs(motor->cmd.fb_vel);
    
    if (speed < FLOAT_TO_Q(50.0f)) {
        // 低速：使用 PLL
        if (motor->vel_obs.type != VEL_EST_PLL) {
            foc_vel_observer_switch(&motor->vel_obs, VEL_EST_PLL);
        }
    } else {
        // 高速：使用 Luenberger
        if (motor->vel_obs.type != VEL_EST_LUENBERGER) {
            foc_vel_observer_switch(&motor->vel_obs, VEL_EST_LUENBERGER);
        }
    }
}
```

---

## 10. 理论背景

### Luenberger 观测器设计

**极点配置法**：
```
期望极点：s = -ζωn ± jωn√(1-ζ²)
临界阻尼：ζ = 0.707
带宽：ωn = 2πf

观测器增益：
L1 = 2ζωn
L2 = ωn²
```

### PLL 设计

**二阶 PLL**：
```
传递函数：H(s) = (Kp*s + Ki) / (s² + Kp*s + Ki)

自然频率：ωn = √Ki
阻尼比：ζ = Kp / (2√Ki)

增益选择：
Kp = 2ζωn
Ki = ωn²
```

---

## 11. 参考文献

1. Luenberger, D. (1971). "An introduction to observers"
2. Franklin, G. F. (2015). "Feedback Control of Dynamic Systems"
3. Harnefors, L. (2003). "Speed estimation from noisy resolver signals"

---

**Phase 2 状态**: ✅ 完成

**文档版本**: 1.0

**最后更新**: 2026-02-12

