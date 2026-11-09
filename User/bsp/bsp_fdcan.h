/**
 * @file bsp_fdcan.h
 * @brief FDCAN 公共类型、收发 API 与可覆盖的接收回调声明。
 */
#ifndef __BSP_FDCAN_H__
#define __BSP_FDCAN_H__
#include "main.h"
#include "fdcan.h"

/**
 * @brief STM32H7 FDCAN 底层驱动封装
 *
 * 提供 CAN FD / Classic CAN 的波特率计算配置、发送 FIFO 压入、接收 FIFO 轮询读取等接口。
 */

#define hcan_t FDCAN_HandleTypeDef

#define CAN_CLASS   0
#define CAN_FD_BRS  1

#define CAN_BR_125K 0
#define CAN_BR_200K 1
#define CAN_BR_250K 2
#define CAN_BR_500K 3
#define CAN_BR_1M   4
#define CAN_BR_2M   5
#define CAN_BR_2M5  6
#define CAN_BR_3M2  7
#define CAN_BR_4M   8
#define CAN_BR_5M   9

/** @brief 初始化 FDCAN 硬件外设并启动 */
void bsp_can_init(void);

/** @brief 初始化 FDCAN 硬件接收滤波器 (默认全部接收到 FIFO0) */
void can_filter_init(void);

/** 
 * @brief 动态设置 FDCAN 波特率参数
 * @param hfdcan FDCAN 句柄
 * @param mode CAN_CLASS(传统CAN) 或 CAN_FD_BRS(具备波特率切换的 CAN-FD)
 * @param baud 目标波特率枚举值 (如 CAN_BR_1M)
 */
void bsp_fdcan_set_baud(hcan_t *hfdcan, uint8_t mode, uint8_t baud);

/** 
 * @brief 向 FDCAN Tx FIFO 压入一帧标准数据帧
 * @return 0 成功，1 失败 (参数错误或 FIFO 满)
 */
uint8_t fdcanx_send_data(hcan_t *hfdcan, uint16_t id, uint8_t *data, uint32_t len);

/** 
 * @brief 从 FDCAN Rx FIFO 读取一帧数据
 * @return 实际读取到的数据长度，0 表示 FIFO 为空无数据
 */
uint8_t fdcanx_receive(hcan_t *hfdcan, uint16_t *rec_id, uint8_t *buf);

/** @brief FDCAN1 接收中断回调函数 (使用 weak 修饰，供业务层覆盖) */
void fdcan1_rx_callback(void);
/**
 * @brief fdcan2_rx_callback：FDCAN 初始化、发送、接收或回调接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void fdcan2_rx_callback(void);
/**
 * @brief fdcan3_rx_callback：FDCAN 初始化、发送、接收或回调接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void fdcan3_rx_callback(void);

#endif /* __BSP_FDCAN_H__ */
