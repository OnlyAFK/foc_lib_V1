/**
 * @file test_math.c
 * @brief 数学库单元测试
 * @author FOC Library Team
 * @version 1.0
 * @date 2026-02-12
 */

#include "../inc/foc_math.h"
#include <stdio.h>
#include <math.h>
#include <assert.h>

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

/* 浮点数比较（允许误差） */
#define FLOAT_EQ(a, b, eps) (fabsf((a) - (b)) < (eps))

/* ========================================
 * 测试用例
 * ======================================== */

/**
 * @brief 测试定点数乘法
 */
int test_q_mul(void) {
    q_val_t a = FLOAT_TO_Q(2.5f);
    q_val_t b = FLOAT_TO_Q(3.0f);
    q_val_t c = q_mul(a, b);
    
    float result = Q_TO_FLOAT(c);
    TEST_ASSERT(FLOAT_EQ(result, 7.5f, 0.001f), "q_mul(2.5, 3.0) = 7.5");
    TEST_PASS("q_mul");
}

/**
 * @brief 测试定点数除法
 */
int test_q_div(void) {
    q_val_t a = FLOAT_TO_Q(10.0f);
    q_val_t b = FLOAT_TO_Q(2.0f);
    q_val_t c = q_div(a, b);
    
    float result = Q_TO_FLOAT(c);
    TEST_ASSERT(FLOAT_EQ(result, 5.0f, 0.001f), "q_div(10.0, 2.0) = 5.0");
    TEST_PASS("q_div");
}

/**
 * @brief 测试除零保护
 */
int test_q_div_by_zero(void) {
    q_val_t a = FLOAT_TO_Q(10.0f);
    q_val_t b = 0;
    q_val_t c = q_div(a, b);
    
    // 应该返回饱和值
    TEST_ASSERT(c == 0x7FFFFFFF, "q_div(10.0, 0) returns saturated value");
    TEST_PASS("q_div_by_zero");
}

/**
 * @brief 测试限幅函数
 */
int test_q_sat(void) {
    q_val_t val = FLOAT_TO_Q(15.0f);
    q_val_t min = FLOAT_TO_Q(-10.0f);
    q_val_t max = FLOAT_TO_Q(10.0f);
    q_val_t result = q_sat(val, min, max);
    
    float f = Q_TO_FLOAT(result);
    TEST_ASSERT(FLOAT_EQ(f, 10.0f, 0.001f), "q_sat(15.0, -10.0, 10.0) = 10.0");
    TEST_PASS("q_sat");
}

/**
 * @brief 测试正弦函数精度
 */
int test_sin_accuracy(void) {
    int pass_count = 0;
    int total_count = 0;
    float max_error = 0.0f;
    
    printf("\n测试正弦函数精度（0-360度）:\n");
    
    for (int deg = 0; deg <= 360; deg += 10) {
        float rad = deg * 3.14159265f / 180.0f;
        q_val_t angle = FLOAT_TO_Q(rad);
        q_val_t sin_val = foc_sin(angle);
        
        float expected = sinf(rad);
        float actual = Q_TO_FLOAT(sin_val);
        float error = fabsf(expected - actual);
        
        if (error > max_error) max_error = error;
        
        if (error < 0.001f) {
            pass_count++;
        } else {
            printf("  %3d°: expected=%f, actual=%f, error=%f\n", 
                   deg, expected, actual, error);
        }
        total_count++;
    }
    
    printf("  通过率: %d/%d (%.1f%%)\n", pass_count, total_count, 
           100.0f * pass_count / total_count);
    printf("  最大误差: %f\n", max_error);
    
    TEST_ASSERT(max_error < 0.001f, "sin() max error < 0.001");
    TEST_PASS("sin_accuracy");
}

/**
 * @brief 测试余弦函数精度
 */
int test_cos_accuracy(void) {
    int pass_count = 0;
    int total_count = 0;
    float max_error = 0.0f;
    
    printf("\n测试余弦函数精度（0-360度）:\n");
    
    for (int deg = 0; deg <= 360; deg += 10) {
        float rad = deg * 3.14159265f / 180.0f;
        q_val_t angle = FLOAT_TO_Q(rad);
        q_val_t cos_val = foc_cos(angle);
        
        float expected = cosf(rad);
        float actual = Q_TO_FLOAT(cos_val);
        float error = fabsf(expected - actual);
        
        if (error > max_error) max_error = error;
        
        if (error < 0.001f) {
            pass_count++;
        }
        total_count++;
    }
    
    printf("  通过率: %d/%d (%.1f%%)\n", pass_count, total_count, 
           100.0f * pass_count / total_count);
    printf("  最大误差: %f\n", max_error);
    
    TEST_ASSERT(max_error < 0.001f, "cos() max error < 0.001");
    TEST_PASS("cos_accuracy");
}

/**
 * @brief 测试 atan2 函数
 */
int test_atan2(void) {
    int pass_count = 0;
    int total_count = 0;
    float max_error = 0.0f;
    
    printf("\n测试 atan2 函数（0-360度）:\n");
    
    for (int deg = 0; deg < 360; deg += 15) {
        float rad = deg * 3.14159265f / 180.0f;
        q_val_t x = FLOAT_TO_Q(cosf(rad));
        q_val_t y = FLOAT_TO_Q(sinf(rad));
        q_val_t angle = foc_atan2(y, x);
        
        float expected = rad;
        float actual = Q_TO_FLOAT(angle);
        float error = fabsf(expected - actual);
        
        // 处理 2π 回绕
        if (error > 3.14159f) error = 6.28318f - error;
        
        if (error > max_error) max_error = error;
        
        if (error < 0.02f) {  // 约 1 度
            pass_count++;
        } else {
            printf("  %3d°: expected=%f, actual=%f, error=%f rad (%.1f°)\n", 
                   deg, expected, actual, error, error * 180.0f / 3.14159f);
        }
        total_count++;
    }
    
    printf("  通过率: %d/%d (%.1f%%)\n", pass_count, total_count, 
           100.0f * pass_count / total_count);
    printf("  最大误差: %f rad (%.1f°)\n", max_error, max_error * 180.0f / 3.14159f);
    
    TEST_ASSERT(max_error < 0.02f, "atan2() max error < 0.02 rad (1.15°)");
    TEST_PASS("atan2");
}

/**
 * @brief 测试平方根函数
 */
int test_sqrt(void) {
    int pass_count = 0;
    int total_count = 0;
    float max_error = 0.0f;
    
    printf("\n测试平方根函数:\n");
    
    for (int i = 1; i <= 100; i += 5) {
        q_val_t val = INT_TO_Q(i);
        q_val_t sqrt_val = foc_sqrt(val);
        
        float expected = sqrtf((float)i);
        float actual = Q_TO_FLOAT(sqrt_val);
        float error = fabsf(expected - actual);
        
        if (error > max_error) max_error = error;
        
        if (error < 0.01f) {
            pass_count++;
        } else {
            printf("  sqrt(%d): expected=%f, actual=%f, error=%f\n", 
                   i, expected, actual, error);
        }
        total_count++;
    }
    
    printf("  通过率: %d/%d (%.1f%%)\n", pass_count, total_count, 
           100.0f * pass_count / total_count);
    printf("  最大误差: %f\n", max_error);
    
    TEST_ASSERT(max_error < 0.01f, "sqrt() max error < 0.01");
    TEST_PASS("sqrt");
}

/**
 * @brief 测试向量模长
 */
int test_vector_mag(void) {
    q_val_t x = FLOAT_TO_Q(3.0f);
    q_val_t y = FLOAT_TO_Q(4.0f);
    q_val_t mag = foc_vector_mag(x, y);
    
    float result = Q_TO_FLOAT(mag);
    TEST_ASSERT(FLOAT_EQ(result, 5.0f, 0.01f), "vector_mag(3, 4) = 5");
    TEST_PASS("vector_mag");
}

/**
 * @brief 测试向量归一化
 */
int test_vector_normalize(void) {
    q_val_t x = FLOAT_TO_Q(3.0f);
    q_val_t y = FLOAT_TO_Q(4.0f);
    
    foc_vector_normalize(&x, &y);
    
    float x_norm = Q_TO_FLOAT(x);
    float y_norm = Q_TO_FLOAT(y);
    
    TEST_ASSERT(FLOAT_EQ(x_norm, 0.6f, 0.01f), "normalized x = 0.6");
    TEST_ASSERT(FLOAT_EQ(y_norm, 0.8f, 0.01f), "normalized y = 0.8");
    
    // 检查模长是否为 1
    q_val_t mag = foc_vector_mag(x, y);
    float mag_f = Q_TO_FLOAT(mag);
    TEST_ASSERT(FLOAT_EQ(mag_f, 1.0f, 0.01f), "normalized magnitude = 1.0");
    
    TEST_PASS("vector_normalize");
}

/**
 * @brief 测试过调制检测
 */
int test_overmodulation(void) {
    q_val_t v_bus = FLOAT_TO_Q(24.0f);
    q_val_t v_max = q_mul(v_bus, ONE_BY_SQRT3_Q);  // 约 13.86V
    
    // 测试不过调制
    q_val_t v_alpha1 = FLOAT_TO_Q(10.0f);
    q_val_t v_beta1 = 0;
    bool is_over1 = foc_is_overmodulation(v_alpha1, v_beta1, v_bus);
    TEST_ASSERT(!is_over1, "10V should not overmodulate");
    
    // 测试过调制
    q_val_t v_alpha2 = FLOAT_TO_Q(20.0f);
    q_val_t v_beta2 = 0;
    bool is_over2 = foc_is_overmodulation(v_alpha2, v_beta2, v_bus);
    TEST_ASSERT(is_over2, "20V should overmodulate");
    
    TEST_PASS("overmodulation");
}

/**
 * @brief 测试圆形限幅
 */
int test_circular_limit(void) {
    q_val_t v_alpha = FLOAT_TO_Q(20.0f);
    q_val_t v_beta = FLOAT_TO_Q(15.0f);
    q_val_t v_max = FLOAT_TO_Q(13.86f);
    
    foc_circular_limit(&v_alpha, &v_beta, v_max);
    
    q_val_t mag = foc_vector_mag(v_alpha, v_beta);
    float mag_f = Q_TO_FLOAT(mag);
    
    TEST_ASSERT(mag_f <= 13.87f, "magnitude after limit <= v_max");
    TEST_PASS("circular_limit");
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
    {"q_mul", test_q_mul},
    {"q_div", test_q_div},
    {"q_div_by_zero", test_q_div_by_zero},
    {"q_sat", test_q_sat},
    {"sin_accuracy", test_sin_accuracy},
    {"cos_accuracy", test_cos_accuracy},
    {"atan2", test_atan2},
    {"sqrt", test_sqrt},
    {"vector_mag", test_vector_mag},
    {"vector_normalize", test_vector_normalize},
    {"overmodulation", test_overmodulation},
    {"circular_limit", test_circular_limit},
};

int main(void) {
    printf("========================================\n");
    printf("FOC 数学库单元测试\n");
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

