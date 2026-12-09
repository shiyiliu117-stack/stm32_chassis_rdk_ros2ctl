#!/usr/bin/env bash
set -euo pipefail
robot_test_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
robot_test_build="$(mktemp -d /tmp/robot-runtime-tests.XXXXXX)"
robot_test_flags=()
if [[ "${ROBOT_SANITIZERS:-0}" == 1 ]]; then
  robot_test_flags=(-fsanitize=address,undefined -fno-omit-frame-pointer)
fi
cc -std=c11 -Wall -Wextra -Werror -pedantic "${robot_test_flags[@]}" \
  -I"$robot_test_root/tests" -I"$robot_test_root/tests/rs485_stubs" -I"$robot_test_root/User" \
  "$robot_test_root/tests/test_robot_runtime.c" "$robot_test_root/User/control/control_authority.c" \
  "$robot_test_root/User/config/vehicle_config.c" "$robot_test_root/User/control/imu_rotation.c" -lm -o "$robot_test_build/test_robot_runtime"
ASAN_OPTIONS="${ASAN_OPTIONS:-detect_leaks=0}" "$robot_test_build/test_robot_runtime"
