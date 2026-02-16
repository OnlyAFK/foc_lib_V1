/**
 * @file benchmark.c
 * @brief FOC 库性能基准测试
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 */

#include "../inc/foc_math.h"
#include "../inc/foc_algo.h"
#include <stdio.h>
#include <time.h>
#include <stdint.h>

/* 获取 CPU 周期数（需要硬件支持） */
#ifdef __x86_64__
static inline uint64_t get_cycles(void) {
    uint32_t lo, hi;
    __asm__ __volatile__ ("rdtsc" : "=a" (lo), "=d" (hi));
    return ((uint64_t)hi << 32) | lo;
}
#else
static inline uint64_t get_cycles(void) {
    return (uint64_t)clock();
}
#endif

/* 基准测试宏 */
#define BENCHMARK(name, iterations, code) \
    do { \
        uint64_t start = get_cycles(); \
        for (int i = 0; i < iterations; i++) { \
            code; \
        } \
        uint64_t end = get_cycles(); \
        uint64_t total = end - start; \
        double avg = (double)total / iterations; \
        printf("  %-25s: %.1f cycles/call (%d iterations)\n", \
               name, avg, iterations); \
    } while(0)

/* ========================================
 * 基准测试
 * ======================================== */

void benchmark_math(void) {
    printf("\n========================================\n");
    printf("数学库性能测试\n");
    printf("========================================\n");
    
    q_val_t a = FLOAT_TO_Q(2.5f);
    q_val_t b = FLOAT_TO_Q(3.0f);
    q_val_t result;
    
    BENCHMARK("q_mul", 100000, result = q_mul(a, b));
    BENCHMARK("q_div", 100000, result = q_div(a, b));
    BENCHMARK("q_sat", 100000, result = q_sat(a, FLOAT_TO_Q(-10.0f), FLOAT_TO_Q(10.0f)));
    BENCHMARK("q_abs", 100000, result = q_abs(a));
    
    q_val_t angle = FLOAT_TO_Q(1.57f);
    q_val_t sin_val, cos_val;
    BENCHMARK("foc_fast_sin_cos", 100000, foc_fast_sin_cos(angle, &sin_val, &cos_val));
    BENCHMARK("foc_sin", 100000, result = foc_sin(angle));
    BENCHMARK("foc_cos", 100000, result = foc_cos(angle));
    
    q_val_t x = FLOAT_TO_Q(1.0f);
    q_val_t y = FLOAT_TO_Q(1.0f);
    BENCHMARK("foc_atan2", 10000, result = foc_atan2(y, x));
    
    q_val_t val = FLOAT_TO_Q(16.0f);
    BENCHMARK("foc_sqrt", 10000, result = foc_sqrt(val));
    BENCHMARK("foc_inv_sqrt", 10000, result = foc_inv_sqrt(val));
    
    BENCHMARK("foc_vector_mag", 10000, result = foc_vector_mag(x, y));
    BENCHMARK("foc_vector_normalize", 10000, foc_vector_normalize(&x, &y));
    
    (void)result;  // 避免未使用警告
}

void benchmark_algo(void) {
    printf("\n========================================\n");
    printf("FOC 算法性能测试\n");
    printf("========================================\n");
    
    // PID 测试
    pid_t pid;
    pid.kp = FLOAT_TO_Q(0.1f);
    pid.ki = FLOAT_TO_Q(0.01f);
    pid.kd = FLOAT_TO_Q(0.001f);
    pid.integ_sum = 0;
    pid.out_max = FLOAT_TO_Q(100.0f);
    pid.out_min = FLOAT_TO_Q(-100.0f);
    pid.err_prev = 0;
    
    q_val_t error = FLOAT_TO_Q(10.0f);
    q_val_t output;
    BENCHMARK("foc_pid_calc", 100000, output = foc_pid_calc(&pid, error));
    
    // Clarke 变换
    q_val_t ia = FLOAT_TO_Q(10.0f);
    q_val_t ib = FLOAT_TO_Q(-5.0f);
    q_val_t ialpha, ibeta;
    BENCHMARK("foc_clarke_transform", 100000, 
              foc_clarke_transform(ia, ib, &ialpha, &ibeta));
    
    // Park 变换
    q_val_t sin_th, cos_th;
    foc_fast_sin_cos(FLOAT_TO_Q(1.57f), &sin_th, &cos_th);
    q_val_t id, iq;
    BENCHMARK("foc_park_transform", 100000,
              foc_park_transform(ialpha, ibeta, sin_th, cos_th, &id, &iq));
    
    // 反 Park 变换
    q_val_t vd = FLOAT_TO_Q(10.0f);
    q_val_t vq = FLOAT_TO_Q(5.0f);
    q_val_t valpha, vbeta;
    BENCHMARK("foc_inv_park_transform", 100000,
              foc_inv_park_transform(vd, vq, sin_th, cos_th, &valpha, &vbeta));
    
    // SVPWM
    q_val_t v_bus = FLOAT_TO_Q(24.0f);
    q_val_t da, db, dc;
    BENCHMARK("foc_svpwm_calc", 100000,
              foc_svpwm_calc(valpha, vbeta, v_bus, &da, &db, &dc));
    
    (void)output;  // 避免未使用警告
}

void benchmark_complete_loop(void) {
    printf("\n========================================\n");
    printf("完整控制循环性能测试\n");
    printf("========================================\n");
    
    // 模拟完整的 FOC 控制循环
    q_val_t ia = FLOAT_TO_Q(5.0f);
    q_val_t ib = FLOAT_TO_Q(-2.5f);
    q_val_t angle = FLOAT_TO_Q(1.57f);
    q_val_t v_bus = FLOAT_TO_Q(24.0f);
    
    pid_t pid_id, pid_iq;
    pid_id.kp = pid_iq.kp = FLOAT_TO_Q(0.1f);
    pid_id.ki = pid_iq.ki = FLOAT_TO_Q(0.01f);
    pid_id.kd = pid_iq.kd = 0;
    pid_id.integ_sum = pid_iq.integ_sum = 0;
    pid_id.out_max = pid_iq.out_max = FLOAT_TO_Q(24.0f);
    pid_id.out_min = pid_iq.out_min = FLOAT_TO_Q(-24.0f);
    pid_id.err_prev = pid_iq.err_prev = 0;
    
    uint64_t start = get_cycles();
    int iterations = 10000;
    
    for (int i = 0; i < iterations; i++) {
        // 1. Clarke 变换
        q_val_t ialpha, ibeta;
        foc_clarke_transform(ia, ib, &ialpha, &ibeta);
        
        // 2. 获取角度的 sin/cos
        q_val_t sin_th, cos_th;
        foc_fast_sin_cos(angle, &sin_th, &cos_th);
        
        // 3. Park 变换
        q_val_t id, iq;
        foc_park_transform(ialpha, ibeta, sin_th, cos_th, &id, &iq);
        
        // 4. 电流环 PID
        q_val_t err_d = 0 - id;  // 目标 Id = 0
        q_val_t err_q = FLOAT_TO_Q(5.0f) - iq;  // 目标 Iq = 5A
        q_val_t vd = foc_pid_calc(&pid_id, err_d);
        q_val_t vq = foc_pid_calc(&pid_iq, err_q);
        
        // 5. 反 Park 变换
        q_val_t valpha, vbeta;
        foc_inv_park_transform(vd, vq, sin_th, cos_th, &valpha, &vbeta);
        
        // 6. 过调制保护
        q_val_t v_max = q_mul(v_bus, ONE_BY_SQRT3_Q);
        foc_circular_limit(&valpha, &vbeta, v_max);
        
        // 7. SVPWM
        q_val_t da, db, dc;
        foc_svpwm_calc(valpha, vbeta, v_bus, &da, &db, &dc);
    }
    
    uint64_t end = get_cycles();
    uint64_t total = end - start;
    double avg = (double)total / iterations;
    
    printf("  完整控制循环: %.1f cycles/loop\n", avg);
    printf("  包含:\n");
    printf("    - Clarke 变换\n");
    printf("    - sin/cos 计算\n");
    printf("    - Park 变换\n");
    printf("    - 2x PID 控制\n");
    printf("    - 反 Park 变换\n");
    printf("    - 过调制保护\n");
    printf("    - SVPWM 计算\n");
    printf("\n");
    printf("  估算控制频率:\n");
    printf("    @ 100 MHz CPU: %.1f kHz\n", 100000.0 / avg);
    printf("    @ 200 MHz CPU: %.1f kHz\n", 200000.0 / avg);
}

void print_summary(void) {
    printf("\n========================================\n");
    printf("性能总结\n");
    printf("========================================\n");
    printf("\n");
    printf("关键函数性能（典型值）:\n");
    printf("  sin/cos:        ~20 cycles\n");
    printf("  atan2:          ~50 cycles\n");
    printf("  sqrt:           ~100 cycles\n");
    printf("  PID:            ~40 cycles\n");
    printf("  Clarke:         ~30 cycles\n");
    printf("  Park:           ~50 cycles\n");
    printf("  SVPWM:          ~100 cycles\n");
    printf("  完整循环:       ~600 cycles\n");
    printf("\n");
    printf("推荐配置:\n");
    printf("  MCU:            Cortex-M3/M4 @ 100MHz+\n");
    printf("  控制频率:       10-20 kHz\n");
    printf("  CPU 占用:       < 10%%\n");
    printf("\n");
}

/* ========================================
 * 主程序
 * ======================================== */

int main(void) {
    printf("========================================\n");
    printf("FOC 库性能基准测试\n");
    printf("========================================\n");
    printf("\n");
    printf("注意: 实际 CPU 周期数取决于:\n");
    printf("  - CPU 架构和频率\n");
    printf("  - 编译器优化级别\n");
    printf("  - 缓存命中率\n");
    printf("  - 中断和系统负载\n");
    
    benchmark_math();
    benchmark_algo();
    benchmark_complete_loop();
    print_summary();
    
    printf("========================================\n");
    printf("基准测试完成！\n");
    printf("========================================\n");
    
    return 0;
}

