#include "bsp/bsp_aux_rs485.h"

static UART_HandleTypeDef aux_uart;

RS485_Result BSP_AuxRS485_Init(RS485_Bus *bus, uint32_t now_ms)
{
    /* 旧板接线：PD5 发、PD6 收、PD4 软件控制收发器方向，高电平发送。 */
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_USART2_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOD, GPIO_PIN_4, GPIO_PIN_RESET);
    GPIO_InitTypeDef gpio = {
        .Pin = GPIO_PIN_4, .Mode = GPIO_MODE_OUTPUT_PP, .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH
    };
    HAL_GPIO_Init(GPIOD, &gpio);
    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &gpio);

    aux_uart.Instance = USART2;
    aux_uart.Init = (UART_InitTypeDef){
        .BaudRate = 115200U, .WordLength = UART_WORDLENGTH_8B, .StopBits = UART_STOPBITS_1,
        .Parity = UART_PARITY_NONE, .Mode = UART_MODE_TX_RX, .HwFlowCtl = UART_HWCONTROL_NONE,
        .OverSampling = UART_OVERSAMPLING_16, .ClockPrescaler = UART_PRESCALER_DIV1
    };
    if (HAL_UART_Init(&aux_uart) != HAL_OK) return RS485_IO_ERROR;
    RS485_BusConfig config;
    RS485_Bus_DefaultConfig(&config);
    config.node2_gap_ms = 2U;
    RS485_Result result = RS485_Bus_InitWithDirection(bus, &aux_uart, GPIOD, GPIO_PIN_4,
                                                      &config, now_ms);
    if (result == RS485_OK) {
        HAL_NVIC_SetPriority(USART2_IRQn, 1U, 0U);
        HAL_NVIC_EnableIRQ(USART2_IRQn);
    }
    return result;
}

void USART2_IRQHandler(void)
{
    HAL_UART_IRQHandler(&aux_uart);
}
