/* 主机协议测试专用HAL替身；生产编译使用Core/Inc/main.h。 */
#ifndef TEST_RS485_MAIN_H
#define TEST_RS485_MAIN_H
#include <stdint.h>
typedef struct {
    uint32_t BaudRate, WordLength, StopBits, Parity, Mode, HwFlowCtl;
} UART_InitTypeDef;
typedef struct {
    void *Instance;
    UART_InitTypeDef Init;
    uint32_t gState, RxState;
} UART_HandleTypeDef;
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef void GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
#define USART3 ((void *)(uintptr_t)3U)
#define UART_WORDLENGTH_8B 8U
#define UART_PARITY_NONE 0U
#define UART_STOPBITS_1 1U
#define UART_MODE_TX_RX 3U
#define UART_HWCONTROL_NONE 0U
#define HAL_UART_STATE_READY 1U
#define RS485_DE_GPIO_Port ((void *)(uintptr_t)14U)
#define RS485_DE_Pin 14U
#define __DMB() ((void)0)
#define __HAL_UART_CLEAR_OREFLAG(uart) ((void)(uart))
#define __HAL_UART_CLEAR_FEFLAG(uart) ((void)(uart))
#define __HAL_UART_CLEAR_NEFLAG(uart) ((void)(uart))
#define __HAL_UART_CLEAR_PEFLAG(uart) ((void)(uart))
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length);
HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t length);
HAL_StatusTypeDef HAL_UART_AbortTransmit(UART_HandleTypeDef *uart);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);
void HAL_GPIO_WritePin(void *port, uint16_t pin, GPIO_PinState state);
uint32_t HAL_GetTick(void);
#endif
