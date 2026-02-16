# FOC 库测试 Makefile

CC = gcc
CFLAGS = -Wall -Wextra -O2 -g -I../inc -std=c99
LDFLAGS = -lm

# 源文件目录
SRC_DIR = ../src
INC_DIR = ../inc
TEST_DIR = .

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

# 测试程序
TESTS = test_math test_algo

# 默认目标
all: $(TESTS)
	@echo "========================================="
	@echo "所有测试编译完成！"
	@echo "========================================="

# 编译测试程序
test_math: test_math.o $(FOC_OBJS)
	$(CC) -o $@ $^ $(LDFLAGS)
	@echo "✅ test_math 编译完成"

test_algo: test_algo.o $(FOC_OBJS)
	$(CC) -o $@ $^ $(LDFLAGS)
	@echo "✅ test_algo 编译完成"

# 编译规则
%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

# 运行所有测试
test: all
	@echo ""
	@echo "========================================="
	@echo "运行所有测试..."
	@echo "========================================="
	@echo ""
	@./test_math
	@echo ""
	@./test_algo
	@echo ""
	@echo "========================================="
	@echo "所有测试完成！"
	@echo "========================================="

# 运行单个测试
test-math: test_math
	@echo ""
	@./test_math

test-algo: test_algo
	@echo ""
	@./test_algo

# 清理
clean:
	rm -f $(TESTS) *.o $(FOC_OBJS)
	@echo "清理完成"

# 帮助
help:
	@echo "FOC 库测试 Makefile"
	@echo ""
	@echo "可用目标:"
	@echo "  all        - 编译所有测试（默认）"
	@echo "  test       - 编译并运行所有测试"
	@echo "  test-math  - 运行数学库测试"
	@echo "  test-algo  - 运行算法测试"
	@echo "  clean      - 清理编译文件"
	@echo "  help       - 显示此帮助信息"

.PHONY: all test test-math test-algo clean help

