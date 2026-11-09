#!/usr/bin/env bash

# 定义绝对路径和 Linux 专用编译目录，避免复用 Windows 生成的 CMake 缓存。
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" &>/dev/null && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build/LinuxDebug"
ELF_FILE="${BUILD_DIR}/stm32_chassis_ctrl_ros2control.elf"

echo "================================================="
echo " STM32 一键编译与 ST-Link 烧录脚本 (Ubuntu)"
echo "================================================="

# 1. 检查是否安装了 openocd
if ! command -v openocd &> /dev/null; then
    echo "[错误] 未检测到 openocd 烧录服务。请先运行以下命令安装："
    echo "       sudo apt update && sudo apt install openocd"
    exit 1
fi

# 2. 执行编译
echo "--> [1/2] 正在编译 STM32 固件..."
cmake \
    -S "${SCRIPT_DIR}" \
    -B "${BUILD_DIR}" \
    -G "Unix Makefiles" \
    -DCMAKE_TOOLCHAIN_FILE="${SCRIPT_DIR}/cmake/gcc-arm-none-eabi.cmake" \
    -DCMAKE_BUILD_TYPE=Debug
if [ $? -ne 0 ]; then
    echo "[错误] CMake 配置失败，请检查 ARM GCC 工具链。"
    exit 1
fi

cmake --build "${BUILD_DIR}" --parallel
if [ $? -ne 0 ]; then
    echo "[错误] 编译失败，请检查固件代码。"
    exit 1
fi
echo "[成功] 固件编译完成。"

# 3. 执行烧录
echo "--> [2/2] 正在通过 ST-Link 烧录到单片机..."
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg -c "program ${ELF_FILE} verify reset exit"

if [ $? -eq 0 ]; then
    echo "================================================="
    echo " [成功] 烧录完成并已复位运行底盘固件！"
    echo "================================================="
else
    echo "================================================="
    echo " [错误] 烧录失败！请检查以下几项："
    echo "   1. ST-Link 是否与单片机连接牢固"
    echo "   2. 目标开发板是否正常供电"
    echo "   3. 是否有其他程序占用 USB 烧录器"
    echo "================================================="
    exit 1
fi
