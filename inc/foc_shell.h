#ifndef FOC_SHELL_H
#define FOC_SHELL_H

#include "foc_core.h"
#include <stdint.h>

#define SHELL_RX_BUF_SIZE 64
#define SHELL_MAX_ARGS    4

/* Shell 上下文 */
typedef struct {
    /* 指向电机实例数组的指针 */
    foc_motor_t **motors;
    uint8_t motor_count;
    
    /* 接收缓冲区 */
    char rx_buffer[SHELL_RX_BUF_SIZE];
    uint16_t rx_idx;
    
    /* 发送字符的接口回调 (用于 printf 回显) */
    void (*tx_char)(char c);
} foc_shell_t;

/* 初始化 */
void foc_shell_init(foc_shell_t *shell, foc_motor_t **motors, uint8_t count, void (*tx_func)(char));

/* 接收字符处理 (在串口中断中调用) */
void foc_shell_rx_isr(foc_shell_t *shell, char data);

/* 主循环处理 (在 main while(1) 中调用) */
void foc_shell_task(foc_shell_t *shell);

#endif // FOC_SHELL_H
