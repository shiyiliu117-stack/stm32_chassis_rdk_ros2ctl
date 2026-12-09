/** @file rs485_bus.h
 * @brief USART3 / PD8、PD9 / PB14 DE，115200 8N1 共享事务引擎。
 * 所有 Init/Submit/Cancel/Task 在同一个主循环调用；仅 On* 回调在中断调用。
 * USART3_IRQHandler 调用 HAL_UART_IRQHandler(&huart3)，并开启 USART3 NVIC。
 * 现有 HAL_UART_RxCpltCallback/TxCpltCallback/ErrorCallback 转发到下列 On* API。
 * 不重配 UART/GPIO：先运行工程已有的 MX_GPIO_Init/MX_USART3_UART_Init。
 * Init 只挂接接收中断，绝不下发电机动作。Task 的 now_ms 与 HAL_GetTick 同一时基。
 */
#ifndef RS485_BUS_H
#define RS485_BUS_H
#include "main.h"
#include <stdbool.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define RS485_FRAME_MAX 32U
#define RS485_QUEUE_MAX 8U
#define RS485_RX_RING_SIZE 128U

typedef enum {
    RS485_IDLE = 0, RS485_ACCEPTED, RS485_OK, RS485_BUSY,
    RS485_INVALID_ARGUMENT, RS485_NOT_READY, RS485_UNSUPPORTED,
    RS485_TIMEOUT, RS485_CRC_ERROR, RS485_PROTOCOL_ERROR,
    RS485_EXCEPTION, RS485_IO_ERROR, RS485_CANCELLED
} RS485_Result;
typedef enum { RS485_PRIORITY_STOP = 0, RS485_PRIORITY_COMMAND, RS485_PRIORITY_POLL } RS485_Priority;

typedef struct {
    uint32_t quiet_ms;           /**< 帧间至少2ms；115200 下大于 RTU 1.75ms。 */
    uint32_t recovery_ms;        /**< 超时后迟到回复隔离期，默认100ms。 */
    uint32_t node2_gap_ms;       /**< 沿用源设备2的80ms最小发送间隔。 */
    uint32_t queue_timeout_ms;   /**< 队列最长等待，默认1000ms。 */
} RS485_BusConfig;

/** 请求对象必须持续存在至 result 不再为 ACCEPTED；排队期间不可改写。
 * OK 仅代表严格匹配的正常回复，绝不代表机械动作已完成。
 * 03 回复不回显寄存器地址：只能用独占事务、字节数及隔离期关联，
 * 无法识别超过 recovery_ms 才到达的同地址同长度旧回复。禁止自动重试运动写。
 */
typedef struct {
    const void *owner;
    uint8_t node, function;
    uint16_t reg, count, words[8];
    RS485_Priority priority;
    uint32_t timeout_ms;
    RS485_Result result;
    uint8_t exception_code;
    uint32_t submitted_ms, started_ms, completed_ms;
    bool started, cancelled;
} RS485_Request;

/** 主机测试/其他平台注入异步传输。start只启动，禁止等待；通过下列ISR入口回报。
 * abort只停止本事务的物理发送，不能修改外部外设配置。生产初始化不需要此结构。 */
typedef struct {
    bool (*start)(void *context, const uint8_t *frame, uint16_t length);
    void (*abort)(void *context);
    void *context;
} RS485_Transport;

typedef struct {
    UART_HandleTypeDef *uart;
    GPIO_TypeDef *direction_port;
    uint16_t direction_pin;
    RS485_BusConfig config;
    RS485_Transport transport;
    RS485_Request *queue[RS485_QUEUE_MAX];
    RS485_Request * volatile active;
    uint8_t tx[RS485_FRAME_MAX], rx[RS485_FRAME_MAX];
    uint8_t ring[RS485_RX_RING_SIZE];
    uint8_t rx_byte;
    uint32_t ring_time[RS485_RX_RING_SIZE];
    volatile uint16_t read_index, write_index, tx_index, tx_length;
    volatile bool tx_done, io_error;
    volatile uint32_t tx_done_ms, last_rx_ms;
    uint16_t rx_length;
    uint32_t released_ms, guard_ms, node2_sent_ms, rx_sample_ms;
    bool initialized, node2_sent;
    RS485_Result bad_reply;
} RS485_Bus;

void RS485_Bus_DefaultConfig(RS485_BusConfig *config);
RS485_Result RS485_Bus_Init(RS485_Bus *bus, UART_HandleTypeDef *uart,
                           const RS485_BusConfig *config, uint32_t now_ms);
/** 使用板级提供的 DE 引脚；每个 UART 由独立实例调度。 */
RS485_Result RS485_Bus_InitWithDirection(RS485_Bus *bus, UART_HandleTypeDef *uart,
                                        GPIO_TypeDef *direction_port, uint16_t direction_pin,
                                        const RS485_BusConfig *config, uint32_t now_ms);
RS485_Result RS485_Bus_InitTransport(RS485_Bus *bus, const RS485_Transport *transport,
                                    const RS485_BusConfig *config, uint32_t now_ms);
RS485_Result RS485_Bus_Submit(RS485_Bus *bus, RS485_Request *request, uint32_t now_ms);
/** 排队请求立即撤销；在途请求仍占有总线至合法回复/超时，不抢断半帧。
 * 此函数只取消事务，不会让机械停止；电机 Stop 会另排优先停止寄存器写。 */
void RS485_Bus_CancelOwner(RS485_Bus *bus, const void *owner, uint32_t now_ms);
void RS485_Bus_Task(RS485_Bus *bus, uint32_t now_ms);
void RS485_Bus_OnRxComplete(RS485_Bus *bus, UART_HandleTypeDef *uart);
void RS485_Bus_OnTxComplete(RS485_Bus *bus, UART_HandleTypeDef *uart);
void RS485_Bus_OnError(RS485_Bus *bus, UART_HandleTypeDef *uart);
void RS485_Bus_RxISR(RS485_Bus *bus, uint8_t byte, uint32_t now_ms);
void RS485_Bus_TxDoneISR(RS485_Bus *bus, uint32_t now_ms);
void RS485_Bus_ErrorISR(RS485_Bus *bus);
uint16_t RS485_Bus_CRC16(const uint8_t *bytes, uint16_t length);
#ifdef __cplusplus
}
#endif
#endif
