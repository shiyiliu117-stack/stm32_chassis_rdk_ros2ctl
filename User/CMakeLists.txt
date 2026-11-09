# 自研业务源码入口。Core/HAL由上一级stm32cubemx管理，不在此重复登记。
# 模块采用“同目录.c/.h”，所有引用均相对User根路径。
# 显式列出源文件：禁止GLOB自动收集未接入的驱动或历史备份。
# 保持原源码登记顺序，本次不改变程序逻辑或初始化顺序。
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/communication/ros2/ros2_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/bsp_fdcan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/chassis/chassis_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/control/control_authority.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/delay.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/chassis/dm_motor_ctrl.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/chassis/dm_motor_drv.c
    ${CMAKE_CURRENT_SOURCE_DIR}/communication/ros2/ros2control_bridge.c
    ${CMAKE_CURRENT_SOURCE_DIR}/communication/remote/sbus_remote.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/probe/probe_lift_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/config/vehicle_config.c
    ${CMAKE_CURRENT_SOURCE_DIR}/app/robot.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/rs485_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/scan/scan_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/lift/lift_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/timer_accessories.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/servo/servo_control.c
    # ISR/共享回调引用本模块，但main不调用，通知/NVIC仍关闭。
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/bsp_imu_can.c
)

# Core、各业务层共享此搜索根；include写模块路径，避免同名头文件遮蔽。
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# drivers/imu/imu_can.c：纯解析器仍未接入主循环，暂不加入运行清单。
# bsp/bsp_imu_can.c仅为ISR/回调提供链接，不会自动初始化或开放CAN2中断。
# archive/User在业务目录外，任何历史备份均不参与编译。
