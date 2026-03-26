@echo off
REM RTK Processor Windows构建脚本

echo RTK Processor 构建脚本
echo ======================

REM 检查CMake是否在PATH中
where cmake >nul 2>nul
if %errorlevel% neq 0 (
    echo 错误: CMake未安装或不在PATH中。
    echo 请从 https://cmake.org/download/ 下载并安装CMake。
    pause
    exit /b 1
)

REM 检查Visual Studio构建工具
where cl >nul 2>nul
if %errorlevel% neq 0 (
    echo 警告: 未找到Visual Studio编译器。
    echo 请确保已安装Visual Studio构建工具。
    echo 或者安装MinGW-w64。
)

REM 创建构建目录
if not exist "build" (
    echo 创建构建目录...
    mkdir build
)

cd build

REM 运行CMake（使用Visual Studio生成器）
echo 运行CMake配置...
cmake .. -G "Visual Studio 16 2019" -A x64

if %errorlevel% neq 0 (
    echo 尝试使用MinGW生成器...
    cmake .. -G "MinGW Makefiles"
)

if %errorlevel% neq 0 (
    echo CMake配置失败。
    pause
    exit /b 1
)

REM 编译
echo 编译项目...
cmake --build . --config Release

if %errorlevel% neq 0 (
    echo 编译失败。
    pause
    exit /b 1
)

echo.
echo 构建成功！
echo 可执行文件位于: %cd%\Release\rtk_processor.exe
echo.
echo 运行程序:
echo   rtk_processor.exe
echo.
echo 请确保数据文件位于 .\data\ 目录中。
pause