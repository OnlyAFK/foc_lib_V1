/**
 * @file test_algo.c
 * @brief FOC 算法单元测试
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 */

#include "../inc/foc_algo.h"
#include "../inc/foc_math.h"
#include <stdio.h>
#include <math.h>

/* 测试辅助宏 */
#define TEST_ASSERT(cond, msg) \
    do { \
        if (!(cond)) { \
            printf("❌ FAIL: %s\n", msg); \
            return 0; \
        } \
    } while(0)

#define TEST_PASS(msg) \
    do { \
        printf("✅ PASS: %s\n", msg); \
        return 1; \
    } while(0)

#define FLOAT_EQ(a, b, eps) (fabsf((a) - (b)) < (eps))

/* ========================================
 * 测试用例
 * ======================================== */

/**
 * @brief 测试 PID 控制器
 */
int test_pid(void) {
    pid_t pid;
    
    // 初始化 PID
    pid.kp = FLOAT_TO_Q(1.0f);
    pid.ki = FLOAT_TO_Q(0.1f);
    pid.kd = FLOAT_TO_Q(0.01f);
    pid.integ_sum = 0;
    pid.out_max = FLOAT_TO_Q(100.0f);
    pid.out_min = FLOAT_TO_Q(-100.0f);
    pid.err_prev = 0;
    
    // 测试 P 项
    q_val_t error = FLOAT_TO_Q(10.0f);
    q_val_t output = foc_pid_calc(&pid, error);
    float out_f = Q_TO_FLOAT(output);
    
    // 第一次调用：P=10, I=1, D=10
    printf("  第一次: error=10.0, output=%f\n", out_f);
    TEST_ASSERT(out_f > 10.0f && out_f < 25.0f, "PID output in expected range");
    
    // 测试积分累加
    for (int i = 0; i < 10; i++) {
        output = foc_pid_calc(&pid, error);
    }
    out_f = Q_TO_FLOAT(output);
    printf("  10次后: output=%f (积分累加)\n", out_f);
    
    TEST_PASS("pid");
}

/**
 * @brief 测试 Clarke 变换
 */
int test_clarke(void) {
    // 测试平衡三相电流
    q_val_t ia = FLOAT_TO_Q(10.0f);
    q_val_t ib = FLOAT_TO_Q(-5.0f);
    // ic = -5.0 (隐含)
    
    q_val_t ialpha, ibeta;
    foc_clarke_transform(ia, ib, &ialpha, &ibeta);
    
    float alpha_f = Q_TO_FLOAT(ialpha);
    float beta_f = Q_TO_FLOAT(ibeta);
    
    printf("  ia=10.0, ib=-5.0\n");
    printf("  ialpha=%f, ibeta=%f\n", alpha_f, beta_f);
    
    // ialpha 应该等于 ia
    TEST_ASSERT(FLOAT_EQ(alpha_f, 10.0f, 0.1f), "ialpha = ia");
    
    // ibeta = (ia + 2*ib) / sqrt(3) = (10 - 10) / 1.732 = 0
    TEST_ASSERT(FLOAT_EQ(beta_f, 0.0f, 0.1f), "ibeta = 0");
    
    TEST_PASS("clarke");
}

/**
 * @brief 测试 Park 变换
 */
int test_park(void) {
    // 测试 0 度
    q_val_t ialpha = FLOAT_TO_Q(10.0f);
    q_val_t ibeta = 0;
    q_val_t sin_th = 0;
    q_val_t cos_th = FOC_ONE;
    
    q_val_t id, iq;
    foc_park_transform(ialpha, ibeta, sin_th, cos_th, &id, &iq);
    
    float id_f = Q_TO_FLOAT(id);
    float iq_f = Q_TO_FLOAT(iq);
    
    printf("  角度=0°, ialpha=10.0, ibeta=0\n");
    printf("  id=%f, iq=%f\n", id_f, iq_f);
    
    // 0 度时：id = ialpha, iq = -ibeta
    TEST_ASSERT(FLOAT_EQ(id_f, 10.0f, 0.1f), "id = ialpha at 0°");
    TEST_ASSERT(FLOAT_EQ(iq_f, 0.0f, 0.1f), "iq = 0 at 0°");
    
    TEST_PASS("park");
}

/**
 * @brief 测试反 Park 变换
 */
int test_inv_park(void) {
    // 测试 0 度
    q_val_t vd = FLOAT_TO_Q(10.0f);
    q_val_t vq = 0;
    q_val_t sin_th = 0;
    q_val_t cos_th = FOC_ONE;
    
    q_val_t valpha, vbeta;
    foc_inv_park_transform(vd, vq, sin_th, cos_th, &valpha, &vbeta);
    
    float alpha_f = Q_TO_FLOAT(valpha);
    float beta_f = Q_TO_FLOAT(vbeta);
    
    printf("  角度=0°, vd=10.0, vq=0\n");
    printf("  valpha=%f, vbeta=%f\n", alpha_f, beta_f);
    
    // 0 度时：valpha = vd, vbeta = vq
    TEST_ASSERT(FLOAT_EQ(alpha_f, 10.0f, 0.1f), "valpha = vd at 0°");
    TEST_ASSERT(FLOAT_EQ(beta_f, 0.0f, 0.1f), "vbeta = 0 at 0°");
    
    TEST_PASS("inv_park");
}

/**
 * @brief 测试 Park 和反 Park 的可逆性
 */
int test_park_reversibility(void) {
    printf("\n测试 Park 变换可逆性:\n");
    
    int pass_count = 0;
    int total_count = 0;
    
    for (int deg = 0; deg < 360; deg += 30) {
        float rad = deg * 3.14159265f / 180.0f;
        q_val_t sin_th, cos_th;
        foc_fast_sin_cos(FLOAT_TO_Q(rad), &sin_th, &cos_th);
        
        // 原始值
        q_val_t ialpha_orig = FLOAT_TO_Q(10.0f);
        q_val_t ibeta_orig = FLOAT_TO_Q(5.0f);
        
        // Park 变换
        q_val_t id, iq;
        foc_park_transform(ialpha_orig, ibeta_orig, sin_th, cos_th, &id, &iq);
        
        // 反 Park 变换
        q_val_t ialpha_back, ibeta_back;
        foc_inv_park_transform(id, iq, sin_th, cos_th, &ialpha_back, &ibeta_back);
        
        float alpha_orig_f = Q_TO_FLOAT(ialpha_orig);
        float beta_orig_f = Q_TO_FLOAT(ibeta_orig);
        float alpha_back_f = Q_TO_FLOAT(ialpha_back);
        float beta_back_f = Q_TO_FLOAT(ibeta_back);
        
        float error_alpha = fabsf(alpha_orig_f - alpha_back_f);
        float error_beta = fabsf(beta_orig_f - beta_back_f);
        
        if (error_alpha < 0.1f && error_beta < 0.1f) {
            pass_count++;
        } else {
            printf("  %3d°: alpha误差=%f, beta误差=%f\n", 
                   deg, error_alpha, error_beta);
        }
        total_count++;
    }
    
    printf("  通过率: %d/%d (%.1f%%)\n", pass_count, total_count, 
           100.0f * pass_count / total_count);
    
    TEST_ASSERT(pass_count == total_count, "Park transform is reversible");
    TEST_PASS("park_reversibility");
}

/**
 * @brief 测试 SVPWM
 */
int test_svpwm(void) {
    q_val_t v_alpha = FLOAT_TO_Q(10.0f);
    q_val_t v_beta = 0;
    q_val_t v_bus = FLOAT_TO_Q(24.0f);
    
    q_val_t da, db, dc;
    foc_svpwm_calc(v_alpha, v_beta, v_bus, &da, &db, &dc);
    
    float da_f = Q_TO_FLOAT(da);
    float db_f = Q_TO_FLOAT(db);
    float dc_f = Q_TO_FLOAT(dc);
    
    printf("  v_alpha=10.0, v_beta=0, v_bus=24.0\n");
    printf("  duty_a=%f, duty_b=%f, duty_c=%f\n", da_f, db_f, dc_f);
    
    // 占空比应该在 [0, 1] 范围内
    TEST_ASSERT(da_f >= 0.0f && da_f <= 1.0f, "duty_a in [0, 1]");
    TEST_ASSERT(db_f >= 0.0f && db_f <= 1.0f, "duty_b in [0, 1]");
    TEST_ASSERT(dc_f >= 0.0f && dc_f <= 1.0f, "duty_c in [0, 1]");
    
    TEST_PASS("svpwm");
}

/* ========================================
 * 测试运行器
 * ======================================== */

typedef int (*test_func_t)(void);

typedef struct {
    const char *name;
    test_func_t func;
} test_case_t;

static const test_case_t test_cases[] = {
    {"pid", test_pid},
    {"clarke", test_clarke},
    {"park", test_park},
    {"inv_park", test_inv_park},
    {"park_reversibility", test_park_reversibility},
    {"svpwm", test_svpwm},
};

int main(void) {
    printf("========================================\n");
    printf("FOC 算法单元测试\n");
    printf("========================================\n\n");
    
    int total = sizeof(test_cases) / sizeof(test_cases[0]);
    int passed = 0;
    
    for (int i = 0; i < total; i++) {
        printf("[%d/%d] 测试: %s\n", i + 1, total, test_cases[i].name);
        if (test_cases[i].func()) {
            passed++;
        }
        printf("\n");
    }
    
    printf("========================================\n");
    printf("测试结果: %d/%d 通过 (%.1f%%)\n", 
           passed, total, 100.0f * passed / total);
    printf("========================================\n");
    
    return (passed == total) ? 0 : 1;
}

