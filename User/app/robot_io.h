/** @file robot_io.h @brief 仅供 HAL 串口回调使用；Robot 公共数据接口不依赖 HAL。 */
#ifndef ROBOT_IO_H
#define ROBOT_IO_H
#include "main.h"
void Robot_OnUartRxComplete(UART_HandleTypeDef *uart);
void Robot_OnUartTxComplete(UART_HandleTypeDef *uart);
void Robot_OnUartError(UART_HandleTypeDef *uart);
#endif
