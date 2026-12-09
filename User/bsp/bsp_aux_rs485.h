/** @file bsp_aux_rs485.h @brief YDMTMCA 专用 USART2 总线，按装配初始化。 */
#ifndef BSP_AUX_RS485_H
#define BSP_AUX_RS485_H
#include "bsp/rs485_bus.h"

RS485_Result BSP_AuxRS485_Init(RS485_Bus *bus, uint32_t now_ms);
#endif
