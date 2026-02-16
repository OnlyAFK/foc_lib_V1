#include "foc_shell.h"
#include "foc_math.h"
#include <string.h>
#include <stdlib.h> // for atoi, but we can avoid heavy stdlib if needed

/* ---------------------------------------------------------
   私有辅助函数：字符串转定点数 (Custom String to Q24)
   支持格式: "123", "-123", "12.34", "-0.5"
   --------------------------------------------------------- */
static q_val_t shell_str_to_q(const char *str) {
    int32_t int_part = 0;
    int32_t frac_part = 0;
    int32_t div_factor = 1;
    int sign = 1;
    const char *p = str;

    /* 处理符号 */
    if (*p == '-') {
        sign = -1;
        p++;
    }

    /* 处理整数部分 */
    while (*p >= '0' && *p <= '9') {
        int_part = int_part * 10 + (*p - '0');
        p++;
    }

    /* 处理小数部分 */
    if (*p == '.') {
        p++;
        while (*p >= '0' && *p <= '9') {
            frac_part = frac_part * 10 + (*p - '0');
            div_factor *= 10;
            p++;
        }
    }

    /* 组合并转换为 Q24 */
    /* Q_val = (int_part * 2^24) + (frac_part * 2^24 / div_factor) */
    /* 注意：这里为了防止溢出，运算顺序很重要，简易版如下 */
    q_val_t res = (int_part << FOC_Q_SHIFT);
    
    if (frac_part > 0) {
        // 使用 64 位中间变量防止溢出
        int64_t tmp = (int64_t)frac_part << FOC_Q_SHIFT;
        res += (q_val_t)(tmp / div_factor);
    }

    return (sign == 1) ? res : -res;
}

/* ---------------------------------------------------------
   命令处理逻辑
   --------------------------------------------------------- */
static void shell_exec_cmd(foc_shell_t *shell, int argc, char *argv[]) {
    if (argc < 3) return; // 至少需要: cmd motor_id param

    /* 1. 解析电机 ID */
    int motor_id = argv[1][0] - '0';
    if (motor_id < 0 || motor_id >= shell->motor_count) return;

    foc_motor_t *motor = shell->motors[motor_id];

    /* 2. 判断指令类型 */
    if (strcmp(argv[0], "set") == 0) {
        if (argc < 4) return; // set 还需要 value
        q_val_t val = shell_str_to_q(argv[3]);

        /* 参数匹配 (可以使用查找表优化，这里用 if-else 简单直观) */
        if (strcmp(argv[2], "vel") == 0) {
            motor->cmd.target_vel = val;
        } 
        else if (strcmp(argv[2], "kp_vel") == 0) {
            motor->pid_vel.kp = val;
        }
        else if (strcmp(argv[2], "ki_vel") == 0) {
            motor->pid_vel.ki = val;
        }
        else if (strcmp(argv[2], "kp_iq") == 0) {
            motor->pid_iq.kp = val;
        }
        else if (strcmp(argv[2], "ki_iq") == 0) {
            motor->pid_iq.ki = val;
        }
        else if (strcmp(argv[2], "enable") == 0) {
            // 0 或 1
            if (val > 0) motor->state = FOC_STATE_RUN; // 简化处理，实际可能需经过 Align
            else motor->state = FOC_STATE_IDLE;
        }
    }
    /* else if (strcmp(argv[0], "get") == 0) {
        // 实现读取逻辑，需要一个 q_to_string 函数
    } 
    */
}

/* ---------------------------------------------------------
   公共 API 实现
   --------------------------------------------------------- */
void foc_shell_init(foc_shell_t *shell, foc_motor_t **motors, uint8_t count, void (*tx_func)(char)) {
    shell->motors = motors;
    shell->motor_count = count;
    shell->tx_func = tx_func;
    shell->rx_idx = 0;
    memset(shell->rx_buffer, 0, SHELL_RX_BUF_SIZE);
}

void foc_shell_rx_isr(foc_shell_t *shell, char data) {
    /* 防止缓冲区溢出 */
    if (shell->rx_idx >= SHELL_RX_BUF_SIZE - 1) {
        shell->rx_idx = 0; // 简单的丢弃策略
    }

    /* 回显 (可选) */
    if (shell->tx_func) shell->tx_func(data);

    /* 存入缓冲区 */
    if (data == '\r' || data == '\n') {
        shell->rx_buffer[shell->rx_idx] = '\0'; // 字符串结束符
        
        /* 标记行结束 (这里可以设置一个 flag 供 main 循环检测) 
           但在裸机中，我们通常用非阻塞方式轮询 buffer 状态
           或者在这里不做处理，留给 task 处理
        */
    } else {
        shell->rx_buffer[shell->rx_idx++] = data;
    }
}

void foc_shell_task(foc_shell_t *shell) {
    /* 简单的状态机：检测是否收到完整的行 */
    // 注意：这里的逻辑假设 rx_isr 在收到 \n 时写入 \0 并且我们在这里检测 \0
    // 更好的方式是用环形缓冲区，这里为了代码极简，采用"一问一答"的阻塞式逻辑简化版
    
    if (shell->rx_idx > 0 && shell->rx_buffer[shell->rx_idx] == '\0') {
        /* 解析参数 */
        char *argv[SHELL_MAX_ARGS];
        int argc = 0;
        
        /* 使用 strtok 分割空格 */
        char *token = strtok(shell->rx_buffer, " ");
        while (token != NULL && argc < SHELL_MAX_ARGS) {
            argv[argc++] = token;
            token = strtok(NULL, " ");
        }

        /* 执行 */
        if (argc > 0) {
            shell_exec_cmd(shell, argc, argv);
        }

        /* 清空缓冲区准备下一次接收 */
        shell->rx_idx = 0;
        memset(shell->rx_buffer, 0, SHELL_RX_BUF_SIZE);
        
        /* 发送提示符 */
        if(shell->tx_func) {
            shell->tx_func('>'); 
            shell->tx_func(' ');
        }
    }
}
