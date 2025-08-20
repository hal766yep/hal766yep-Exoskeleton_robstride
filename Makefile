# 编译器
CC = gcc
CXX = g++

# 源文件目录（当前目录）
SRC_DIR = .

# 中间产物目录
BUILD_DIR = build

# 输出文件
TARGET = main.exe

# 查找所有 .c 和 .cpp 文件
CSRC = $(wildcard $(SRC_DIR)/*.c)
CPPSRC = $(wildcard $(SRC_DIR)/*.cpp)

# 生成对应的 .o 文件路径（放到 build/ 里）
COBJS = $(patsubst $(SRC_DIR)/%.c, $(BUILD_DIR)/%.o, $(CSRC))
CPPOBJS = $(patsubst $(SRC_DIR)/%.cpp, $(BUILD_DIR)/%.o, $(CPPSRC))
OBJS = $(COBJS) $(CPPOBJS)

# 编译选项
CFLAGS = -g -Wall
CXXFLAGS = -g -Wall

# -------------------
# 默认目标
# -------------------
all: $(BUILD_DIR) $(TARGET) run

# 链接
$(TARGET): $(OBJS)
	@echo "Linking objects: $(OBJS)"
	$(CXX) $(OBJS) -o $@ -static-libstdc++ -static-libgcc
# 编译规则：C 文件
$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c
	@echo "Compiling C file: $<"
	$(CC) $(CFLAGS) -c $< -o $@

# 编译规则：C++ 文件
$(BUILD_DIR)/%.o: $(SRC_DIR)/%.cpp
	@echo "Compiling C++ file: $<"
	$(CXX) $(CXXFLAGS) -c $< -o $@

# 确保 build 目录存在
$(BUILD_DIR):
	@mkdir $(BUILD_DIR)

run: $(TARGET)
	@echo "Running $(TARGET)..."
	@./$(TARGET)
# 清理
clean:
	@if exist $(BUILD_DIR) rmdir /S /Q $(BUILD_DIR)
	@if exist $(TARGET) del /Q $(TARGET)
	@echo "Clean done."
