#!/usr/bin/env bash
# 独立宿主机测试；不修改父测试入口，不依赖固定工程路径或 /tmp 的旧文件。
# 用法：bash tests/servo/run_servo_tests.sh
# 可选：CC=clang；SERVO_SANITIZERS=1 开启 ASan/UBSan。
# 模拟层只覆盖测试所用 HAL/寄存器；不替代预装载时序与实机波形验收。
set -euo pipefail
test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "$test_dir/../.." && pwd)"
build_dir="$(mktemp -d "${TMPDIR:-/tmp}/servo-tests.XXXXXX")"
cleanup() {
    rm -f -- "$build_dir/test_servo"
    rmdir -- "$build_dir"
}
trap cleanup EXIT
flags=(-std=c11 -O1 -g -Wall -Wextra -Werror)
if [[ "${SERVO_SANITIZERS:-0}" == 1 ]]; then
    flags+=(-fsanitize=address,undefined -fno-omit-frame-pointer)
fi
"${CC:-cc}" "${flags[@]}" -I"$test_dir/mock" -I"$project_dir/User" \
    "$test_dir/test_servo.c" "$project_dir/User/drivers/servo/servo_control.c" \
    "$project_dir/User/bsp/timer_accessories.c" "$project_dir/Core/Src/tim.c" \
    -lm -o "$build_dir/test_servo"
"$build_dir/test_servo"
