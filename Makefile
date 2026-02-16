# Makefile for FOC Library
# 用于验证编译一致性（不生成可执行文件，仅编译检查）

# 编译器设置
CC = gcc
CFLAGS = -std=c99 -Wall -Wextra -Werror -pedantic -O2
CFLAGS += -Iinc

# 源文件
SRCS = src/foc_math.c \
       src/foc_math_lut.c \
       src/foc_algo.c \
       src/foc_filter.c \
       src/foc_observer.c \
       src/foc_openloop.c \
       src/foc_core.c \
       src/foc_slow.c \
       src/foc_shell.c \
       src/foc_hal_template.c

# 目标文件
OBJS = $(SRCS:.c=.o)

# 默认目标：编译所有源文件
all: $(OBJS)
	@echo "✓ All files compiled successfully!"

# 编译规则
%.o: %.c
	@echo "Compiling $<..."
	$(CC) $(CFLAGS) -c $< -o $@

# 清理
clean:
	rm -f $(OBJS)
	@echo "✓ Cleaned"

# 语法检查（不生成目标文件）
check:
	@echo "Checking syntax..."
	$(CC) $(CFLAGS) -fsyntax-only $(SRCS)
	@echo "✓ Syntax check passed!"

# 显示头文件依赖
deps:
	@echo "Header dependencies:"
	@$(CC) $(CFLAGS) -MM $(SRCS)

.PHONY: all clean check deps

