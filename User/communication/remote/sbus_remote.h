/**
 * @file sbus_remote.h
 * @brief SBUS 通道数组、遥控任务、帧解析和人工接管查询 API。
 */
#ifndef __SBUS_REMOTE_H__
#define __SBUS_REMOTE_H__

#include "main.h"
#include <stdbool.h>

/**
 * @brief 遥控器与上位机通信数据解析与任务调度模块
 *
 * UART5 接收人工遥控器 SBUS，按 mag_ctrl_20260721 转换到约
 * 874..2153，中位约 1500。
 *
 * UART1 作为系统的主要命令入口，同时承载：
 * 
 * 1. 上位机参数帧：
 *    - 长度 8 字节，以 0xA5 0x5A 开头。
 *    - 由 sbus_remote.c 内部解析，用于设置/读取底盘速度、车型和几何参数。
 *
 * 2. ros2_control 二进制帧（0xB5 0x5B）。
 */
#define SBUS_FRAME_LEN          25U
#define SBUS_CHANNEL_NUM        16U
#define SBUS_FRAME_HEAD         0x0FU
#define SBUS_FRAME_END          0x00U

/** 
 * @brief UART5 人工遥控器解析后的 16 路通道值（约 874..2153，中位约 1500）
 */
extern volatile uint16_t SBUS_thoroughfare[SBUS_CHANNEL_NUM];

/** @brief 初始化 SBUS 通信资源并开启 UART1 中断接收 */
void Sbus_Remote_Init(void);

/** @brief 遥控通信主任务：应在主循环中高频调用，处理待解析的数据帧和维护超时失联保护 */
void Sbus_Remote_Task(void);

/** 
 * @brief 解析单帧 25 字节 SBUS 数据
 * @param buf 指向以 0x0F 开头、0x00 结尾的 SBUS 数据帧首地址
 */
void Sbus_Data_Count(volatile uint8_t *buf);

/** 
 * @brief 遥控器动作映射执行任务
 * @note CH1/CH2 控制底盘，CH3/CH4 控制探头电机1/2；CH5高/低位按照
 *       CH8 的 1/2/3rad/s 档位持续前进/后退，中位退出。
 *       回中只停车；CH1～CH5连续回中至少500ms且至少5帧后，CH11低→高申请交还。
 *       须在线、无故障、底盘反馈停稳；失败需重新拨动，上位机仍须人工重新启动循迹。
 *       SBUS 丢帧、failsafe 或 200ms 无有效帧会立即停止遥控输出；恢复后须先回中。
 */
void MC6RE(void);

/** @brief 判断遥控杆是否提出人工接管请求 */
bool MC6RE_IsTakeoverRequested(void);

/** @brief 遥控在线/CH11高位/重接管锁，依次对应 bit0/1/2；高位不等于已交还。 */
uint8_t Remote_GetAuthorityFlags(void);
/** @brief 本次上电CH11人工确认且检查通过的底盘交还次数；失联释放不计数。 */
uint32_t Remote_GetChassisReturnCount(void);

#endif /* __SBUS_REMOTE_H__ */
