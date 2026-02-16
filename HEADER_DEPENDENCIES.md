# FOC Library - 头文件依赖关系

## 包含层次结构

```
foc_config.h (全局配置)
    ↓
foc_types.h (基础类型定义)
    ↓
foc_math.h (数学工具)
    ↓
foc_components.h (组件定义：PID, DQ坐标系等)
    ↓
    ├─→ foc_algo.h (算法接口)
    └─→ foc_hal.h (硬件接口)
        ↓
        foc_core.h (顶层控制器)
            ↓
            foc_shell.h (调试接口)
```

## 各文件职责

### 1. foc_config.h
- 全局配置参数
- 编译选项
- 安全限制定义

### 2. foc_types.h
- 基础类型定义 (q_val_t)
- 枚举类型 (状态、模式)
- 辅助宏 (FLOAT_TO_Q, INT_TO_Q)

### 3. foc_math.h
- 定点数运算 (乘、除、限幅)
- 三角函数 (sin/cos 查表)
- 平方根

### 4. foc_components.h
- PID 控制器结构体
- DQ 坐标系数据结构
- 指令与反馈结构体

### 5. foc_algo.h
- PID 计算
- Clarke/Park 变换
- SVPWM 算法

### 6. foc_hal.h
- 硬件抽象层接口
- 函数指针定义

### 7. foc_core.h
- 电机控制器主结构体
- 公共 API 声明

### 8. foc_shell.h
- 串口调试接口
- 命令解析器

## 编译顺序

源文件编译顺序（无依赖 → 有依赖）：

1. foc_math.c
2. foc_algo.c
3. foc_core.c
4. foc_slow.c
5. foc_shell.c
6. foc_hal_template.c (用户实现)

## 注意事项

- 所有头文件都有 `#ifndef` 保护
- 避免循环依赖
- 使用前置声明减少依赖
- const 正确性：HAL 接口使用 const 指针

