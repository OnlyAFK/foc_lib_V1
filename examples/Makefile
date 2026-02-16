# FOC 库示例 Makefile

CC = gcc
CFLAGS = -Wall -Wextra -O2 -g -I../inc -std=c99
LDFLAGS = -lm

# 源文件目录
SRC_DIR = ../src
INC_DIR = ../inc

# FOC 库源文件
FOC_SRCS = $(SRC_DIR)/foc_math.c \
           $(SRC_DIR)/foc_math_lut.c \
           $(SRC_DIR)/foc_algo.c \
           $(SRC_DIR)/foc_filter.c \
           $(SRC_DIR)/foc_observer.c \
           $(SRC_DIR)/foc_openloop.c \
           $(SRC_DIR)/foc_core.c \
           $(SRC_DIR)/foc_slow.c

FOC_OBJS = $(FOC_SRCS:.c=.o)

# 示例程序
EXAMPLES = example_basic

# 默认目标
all: $(EXAMPLES)
	@echo "========================================="
	@echo "所有示例编译完成！"
	@echo "========================================="

# 编译示例程序
example_basic: example_basic.o $(FOC_OBJS)
	$(CC) -o $@ $^ $(LDFLAGS)
	@echo "✅ example_basic 编译完成"

# 编译规则
%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

# 运行示例
run: example_basic
	@echo ""
	@./example_basic

# 清理
clean:
	rm -f $(EXAMPLES) *.o $(FOC_OBJS)
	@echo "清理完成"

# 帮助
help:
	@echo "FOC 库示例 Makefile"
	@echo ""
	@echo "可用目标:"
	@echo "  all   - 编译所有示例（默认）"
	@echo "  run   - 运行基础示例"
	@echo "  clean - 清理编译文件"
	@echo "  help  - 显示此帮助信息"

.PHONY: all run clean help

