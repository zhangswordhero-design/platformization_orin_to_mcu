#!/bin/bash

# CXZL MCU Protocol Library 快速编译脚�?
# 编译后的库文件输出到 build/lib/ 目录

set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$SCRIPT_DIR/build"

echo "=========================================="
echo "  CXZL MCU Protocol Library Build"
echo "=========================================="
echo ""

# 创建编译目录
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"

# 运行 CMake
echo "[1/2] Running CMake..."
cmake .. -DCMAKE_BUILD_TYPE=Release

# 编译
echo "[2/2] Building..."
make -j$(nproc)

echo ""
echo "=========================================="
echo "  Build Complete!"
echo "=========================================="
echo ""
echo "库文件位�?"
echo "  $BUILD_DIR/lib/libcxzl_mcu_protocol.a"
echo "  $BUILD_DIR/lib/libcxzl_mcu_protocol.so"
echo ""

# 编译 examples 用于测试
echo "[3/3] Building Examples for Testing..."
echo ""

cd "$SCRIPT_DIR"

# 创建 bin 目录
mkdir -p "$BUILD_DIR/bin"

# 编译 demo_app
echo "Compiling demo.cpp..."
g++ -std=c++17 -O2 -Wall -Wextra \
    -I./include \
    examples/demo.cpp \
    $BUILD_DIR/lib/libcxzl_mcu_protocol.a \
    -pthread \
    -o "$BUILD_DIR/bin/demo_app"

echo ""
echo "=========================================="
echo "  All Build Complete!"
echo "=========================================="
echo ""
echo "可执行文件位�?"
echo "  $BUILD_DIR/bin/demo_app"
echo ""
echo "运行Demo示例:"
echo "  $BUILD_DIR/bin/demo_app"
echo ""
