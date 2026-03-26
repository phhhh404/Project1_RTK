#!/bin/bash
# RTK Processor 构建脚本

set -e  # 遇到错误时退出

echo "RTK Processor 构建脚本"
echo "======================"

# 检查CMake是否安装
if ! command -v cmake &> /dev/null; then
    echo "错误: CMake未安装。请先安装CMake。"
    echo "Ubuntu/Debian: sudo apt-get install cmake"
    echo "CentOS/RHEL: sudo yum install cmake"
    echo "macOS: brew install cmake"
    exit 1
fi

# 检查编译器是否安装
if ! command -v g++ &> /dev/null && ! command -v clang++ &> /dev/null; then
    echo "错误: C++编译器未安装。请安装g++或clang++。"
    exit 1
fi

# 创建构建目录
if [ ! -d "build" ]; then
    echo "创建构建目录..."
    mkdir build
fi

cd build

# 运行CMake
echo "运行CMake配置..."
cmake .. -DCMAKE_BUILD_TYPE=Release

# 编译
echo "编译项目..."
cores=$(nproc 2>/dev/null || sysctl -n hw.ncpu 2>/dev/null || echo 2)
echo "使用 $cores 个CPU核心进行编译..."
make -j$cores

echo ""
echo "构建成功！"
echo "可执行文件位于: $(pwd)/rtk_processor"
echo ""
echo "运行程序:"
echo "  ./rtk_processor"
echo ""
echo "请确保数据文件位于 ./data/ 目录中。"