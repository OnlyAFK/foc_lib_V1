/* foc_algo.c - FOC 算法实现 */
#include "foc_algo.h"
#include "foc_math.h"

/* ========================================
 * PID 控制器
 * ======================================== */
/* ========================================
 * PID 控制器
 * ======================================== */

q_val_t foc_pid_calc(pid_t *pid, q_val_t error) {
    q_val_t p_term, d_term, out;

    /* P 项 */
    p_term = q_mul(pid->kp, error);

    /* I 项 (抗饱和) */
    pid->integ_sum += q_mul(pid->ki, error);
    pid->integ_sum = q_sat(pid->integ_sum, pid->out_min, pid->out_max);

    /* D 项 */
    d_term = q_mul(pid->kd, (error - pid->err_prev));
    pid->err_prev = error;

    /* 总输出 */
    out = p_term + pid->integ_sum + d_term;
    out = q_sat(out, pid->out_min, pid->out_max);

    return out;
}

/* ========================================
 * 坐标变换
 * ======================================== */

/* Clarke 变换: Ia + Ib + Ic = 0 -> Ialpha = Ia */
void foc_clarke_transform(q_val_t ia, q_val_t ib, q_val_t *ialpha, q_val_t *ibeta) {
    *ialpha = ia;
    // Ibeta = (Ia + 2Ib) / sqrt(3) 
    // 常用优化: Ibeta = (2*Ib + Ia) * (1/sqrt(3))
    *ibeta = q_mul((ib << 1) + ia, ONE_BY_SQRT3_Q);
}

/* Park 变换 */
void foc_park_transform(q_val_t ialpha, q_val_t ibeta, q_val_t sin_th, q_val_t cos_th, q_val_t *id, q_val_t *iq) {
    *id = q_mul(ialpha, cos_th) + q_mul(ibeta, sin_th);
    *iq = q_mul(ibeta, cos_th) - q_mul(ialpha, sin_th);
}

/* 反 Park 变换 */
void foc_inv_park_transform(q_val_t vd, q_val_t vq, q_val_t sin_th, q_val_t cos_th, q_val_t *valpha, q_val_t *vbeta) {
    *valpha = q_mul(vd, cos_th) - q_mul(vq, sin_th);
    *vbeta  = q_mul(vq, cos_th) + q_mul(vd, sin_th);
}

/* ========================================
 * SVPWM
 * ======================================== */

/* SVPWM (中点钳位法 / 马鞍波生成) 
 * 输入: Valpha, Vbeta (Q24)
 * 输入: v_bus (Q24)
 * 输出: duty_a, duty_b, duty_c (0 ~ FOC_ONE)
 */
void foc_svpwm_calc(q_val_t v_alpha, q_val_t v_beta, q_val_t v_bus, 
                    q_val_t *duty_a, q_val_t *duty_b, q_val_t *duty_c) {
    
    q_val_t va, vb, vc;
    q_val_t v_min, v_max, v_com;
    q_val_t inv_vbus;

    /* 1. 反 Clarke 变换得到三相电压 (未钳位) */
    va = v_alpha;
    // vb = (-Va + sqrt(3)*Vbeta) / 2
    q_val_t sqrt3_beta = q_mul(SQRT3_Q, v_beta);
    vb = (-v_alpha + sqrt3_beta) >> 1;
    vc = (-v_alpha - sqrt3_beta) >> 1;

    /* 2. 寻找最大最小值 */
    v_max = va;
    if (vb > v_max) v_max = vb;
    if (vc > v_max) v_max = vc;

    v_min = va;
    if (vb < v_min) v_min = vb;
    if (vc < v_min) v_min = vc;

    /* 3. 计算零序分量 (中点偏移) */
    v_com = -((v_max + v_min) >> 1);

    /* 4. 注入零序分量 (生成马鞍波) */
    va += v_com;
    vb += v_com;
    vc += v_com;

    /* 5. 归一化并计算占空比 ( Duty = (V + Vbus/2) / Vbus ) 
     * 这里假设 PWM 中心对齐，且输入电压范围为 -Vbus/2 ~ +Vbus/2
     */
    inv_vbus = q_div(FOC_ONE, v_bus);
    
    // 偏移到 0 ~ Vbus 范围 -> (V + Vbus/2)
    q_val_t offset = v_bus >> 1;
    
    *duty_a = q_mul(va + offset, inv_vbus);
    *duty_b = q_mul(vb + offset, inv_vbus);
    *duty_c = q_mul(vc + offset, inv_vbus);

    /* 安全限幅 */
    *duty_a = q_sat(*duty_a, 0, FOC_ONE);
    *duty_b = q_sat(*duty_b, 0, FOC_ONE);
    *duty_c = q_sat(*duty_c, 0, FOC_ONE);
}
