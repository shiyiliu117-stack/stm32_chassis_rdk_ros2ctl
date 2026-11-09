#!/usr/bin/env bash
# 无硬件测试：只在 /tmp 生成测试产物，不连接串口，不烧录固件。
set -euo pipefail
test_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
test_output=$(mktemp -d /tmp/stm32-host-tests-XXXXXX)
cd "$test_root"
compiler=${CC:-cc}
flags=(-std=c11 -Wall -Wextra -Werror -pedantic -IUser)
if [[ ${SANITIZE:-0} == 1 ]]; then
    flags+=(-fsanitize=address,undefined -fno-omit-frame-pointer)
    export ASAN_OPTIONS=${ASAN_OPTIONS:-detect_leaks=0}
fi
"$compiler" "${flags[@]}" User/config/vehicle_config.c tests/test_vehicle_config.c -lm -o "$test_output/config"
"$test_output/config"
"$compiler" "${flags[@]}" User/control/control_authority.c tests/test_control_authority.c -o "$test_output/authority"
"$test_output/authority"
"$compiler" "${flags[@]}" -Itests/remote_stubs -ffunction-sections -fdata-sections \
    tests/test_remote_return.c User/control/control_authority.c -Wl,--gc-sections -lm -o "$test_output/remote_return"
"$test_output/remote_return"
"$compiler" "${flags[@]}" User/communication/ros2/ros2_protocol.c tests/test_ros2_protocol.c -o "$test_output/protocol"
"$test_output/protocol"
python3 tests/test_user_layout.py
# 只链接纯软件解析器做协议回归，不包含HAL或CAN2初始化。
"$compiler" "${flags[@]}" User/drivers/imu/imu_can.c tests/test_imu_can.c -lm -o "$test_output/imu"
"$test_output/imu"
# 初始化BSP使用真实实现+独立HAL替身；每个场景新进程，避免静态生命周期互相影响。
"$compiler" "${flags[@]}" -Itests/imu_stubs User/bsp/bsp_imu_can.c tests/test_bsp_imu_can.c -o "$test_output/imu_bsp"
for scenario in preconditions lifecycle failures changed init filter0 filter1 filter2 filter3 filter4 filter5 filter6 filter7 global fifo route notification rx_order rx_budget rx_invalid rx_read rx_errors rx_critical; do
    "$test_output/imu_bsp" "$scenario"
done
printf 'IMU FDCAN2 lifecycle/RX: 23 HAL-mock scenarios PASS (no hardware, IRQ disabled)\n'
python3 tests/test_imu_rx_wiring.py
python3 tests/test_bridge_timebase_wiring.py
"$compiler" "${flags[@]}" -Itests/probe_stubs -ICore/Inc \
    User/drivers/probe/probe_lift_motor.c tests/test_probe_lift_motor.c -o "$test_output/probe"
"$test_output/probe"
"$compiler" "${flags[@]}" -Itests/rs485_stubs User/bsp/rs485_bus.c \
    User/drivers/scan/scan_motor.c User/drivers/lift/lift_motor.c tests/test_rs485_motors.c -o "$test_output/rs485"
"$test_output/rs485"
SERVO_SANITIZERS=${SANITIZE:-0} bash tests/servo/run_servo_tests.sh
ROBOT_SANITIZERS=${SANITIZE:-0} bash tests/test_robot_runtime.sh
python3 tools/inspect_robot.py --self-test
printf 'Test artifacts: %s\n' "$test_output"
