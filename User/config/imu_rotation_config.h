/** @file imu_rotation_config.h
 * @brief 定角旋转安装/PD参数。只影响显式旋转，不影响普通底盘、探头或IMU上传。
 * 必须核对IMU输出坐标（包含厂家上位机安装转换）与车体坐标的一致性。
 */
#ifndef IMU_ROTATION_CONFIG_H
#define IMU_ROTATION_CONFIG_H
/* 车体+Z（离开贴壁表面）在IMU输出坐标内的单位向量。
 * 缺省假定输出已与车体对齐；倒装、轴交换时按实际修改，不能仅改世界yaw符号。 */
#define IMU_ROTATION_AXIS_X 0.0f
#define IMU_ROTATION_AXIS_Y 0.0f
#define IMU_ROTATION_AXIS_Z 1.0f
/* Chassis_Differential_Control的正角速度与车体+Z右手方向对应，默认+1。
 * 仅在实测执行方向相反时改为-1；两驱的ROS线速度反向映射不改变转向。 */
#define IMU_ROTATION_MOTOR_SIGN 1.0f
#define IMU_ROTATION_KP 1.5f
#define IMU_ROTATION_KD 0.2f
/* 显式旋转需要控制器持续发送底盘心跳；普通轮速零值不能续本计时。 */
#define IMU_ROTATION_COMMAND_TIMEOUT_MS 300U
#endif
