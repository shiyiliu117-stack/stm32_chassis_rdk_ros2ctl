# 默认 IMU 从 UART7 接收；显式 CAN3Raw 构建保留原来的 CAN 排查入口。
if(CAN3_RAW_DIAG)
    set(imu_service_source app/imu_service.c)
else()
    set(imu_service_source app/imu_service_uart7.c)
endif()
# 自研业务源码入口。Core/HAL由上一级stm32cubemx管理，不在此重复登记。
# 模块采用“同目录.c/.h”，所有引用均相对User根路径。
# 显式列出源文件：禁止GLOB自动收集未接入的驱动或历史备份。
# 保持原源码登记顺序，本次不改变程序逻辑或初始化顺序。
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/communication/ros2/ros2_protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/bsp_fdcan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/chassis/chassis_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/control/control_authority.c
    ${CMAKE_CURRENT_SOURCE_DIR}/control/imu_rotation.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/delay.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/chassis/dm_motor_ctrl.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/chassis/dm_motor_drv.c
    ${CMAKE_CURRENT_SOURCE_DIR}/communication/ros2/ros2control_bridge.c
    ${CMAKE_CURRENT_SOURCE_DIR}/communication/remote/sbus_remote.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/probe/probe_lift_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/config/vehicle_config.c
    ${CMAKE_CURRENT_SOURCE_DIR}/app/robot.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/rs485_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/bsp_aux_rs485.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/scan/scan_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/lift/lift_motor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/lift/ydmt_speed_store.c
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/timer_accessories.c
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/servo/servo_control.c
    # ISR/共享回调与主循环队列引用本模块，硬件由服务Start显式启用。
    ${CMAKE_CURRENT_SOURCE_DIR}/bsp/bsp_imu_can.c
    # 主循环有界出队/解析/缓存；软件Init不会启动CAN3。
    ${CMAKE_CURRENT_SOURCE_DIR}/drivers/imu/imu_can.c
    ${CMAKE_CURRENT_SOURCE_DIR}/${imu_service_source}
    ${CMAKE_CURRENT_SOURCE_DIR}/communication/ros2/imu_telemetry.c
)

# Core、各业务层共享此搜索根；include写模块路径，避免同名头文件遮蔽。
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# main按ROBOT_BOOT_IMU_ENABLED启动所选接收服务，并在主循环推进解包。
# archive/User在业务目录外，任何历史备份均不参与编译。
