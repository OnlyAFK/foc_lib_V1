/* foc_slow.c - 慢速任务 */
#include "foc_core.h"
#include "foc_filter.h"
#include "foc_openloop.h"

void foc_loop_slow(foc_motor_t *ctx) {
    if (!ctx) return;
    
    /* 故障检测（所有状态都需要） */
    
    /* 1. 过流检测 */
    q_val_t i_total = foc_sqrt(q_mul(ctx->dq.i_d, ctx->dq.i_d) + 
                                q_mul(ctx->dq.i_q, ctx->dq.i_q));
    if (foc_fault_check_overcurrent(&ctx->fault_detector, i_total)) {
        ctx->state = FOC_STATE_FAULT;
        return;
    }
    
    /* 2. 超速检测 */
    if (foc_fault_check_overspeed(&ctx->fault_detector, ctx->cmd.fb_vel)) {
        ctx->state = FOC_STATE_FAULT;
        return;
    }
    
    /* 3. 电压检测（需要从 HAL 读取母线电压） */
    // TODO: 添加母线电压读取接口
    // q_val_t vbus = ctx->hal->get_bus_voltage(ctx->hal->driver_ctx);
    // if (foc_fault_check_voltage(&ctx->fault_detector, vbus)) {
    //     ctx->state = FOC_STATE_FAULT;
    //     return;
    // }
    
    /* 4. 传感器检测 */
    // TODO: 添加传感器有效性检查
    // bool sensor_valid = check_sensor_valid();
    // if (foc_fault_check_sensor(&ctx->fault_detector, sensor_valid)) {
    //     ctx->state = FOC_STATE_FAULT;
    //     return;
    // }
    
    /* 故障恢复处理 */
    if (ctx->state == FOC_STATE_FAULT) {
        if (foc_fault_recovery_handler(&ctx->fault_detector)) {
            /* 可以尝试恢复，切换到空闲状态 */
            ctx->state = FOC_STATE_IDLE;
        }
        return;
    }
    
    /* 运行状态下的其他慢速任务 */
    if (ctx->state != FOC_STATE_RUN) return;
    
    /* 5. 其他监控任务 */
    // TODO: 添加温度监控、堵转检测等
}
