/**
 * @file ros2_protocol.h
 * @brief ROS2 串口帧结构、ACK 结果码与编解码工具 API。
 *
 * 通信契约（详细字段在 ros2control_bridge.c 的各组包函数旁维护）：
 * - USART1: 921600、8N1；与 A5 参数协议共线，UART5 另接 SBUS。
 * - B5 5B | command:u8 | sequence:u8 | payload | CRC16_LO | CRC16_HI。
 * - CRC16-Modbus：初值0xFFFF、多项式0xA001，覆盖包头至 payload 最后字节。
 * - 整数及 IEEE-754 float32 为小端；不是 Modbus 设备寄存器的大端格式。
 * - 报文无长度字段，按 command 查固定总长；一次串口收包不一定对应一帧。
 * - sequence 为8位循环序号；主动周期反馈各类型独立递增，不能混算丢帧。
 * - ACK 表示接收/拒绝结果，不证明电机动作到位或轴回零完成。
 *
 * 已实现命令（总长含4字节头与2字节CRC）：
 *   0x30  15字节：M2速度f32、M4速度f32、flags:u8；履带实际轮轴 rad/s。
 *   0x33  23字节：M1..M4速度各f32、flags:u8；四轮实际轮轴 rad/s。
 *                 flags bit0请求使能，bit1停车；构型不匹配拒绝命令。
 *   0x38  10字节：探头1/2 duty各i16，千分比范围[-1000,1000]。
 *   0x3A   8字节：sync_id:u16，发起双向单调时钟同步。
 *
 * 已实现反馈：
 *   0x31 30字节 / 50ms：履带M2/M4位置rad、速度rad/s、故障/状态和tick。
 *   0x32 46字节 / 50ms：四轮独立位置/速度、故障/状态和tick。
 *   0x34 32字节 / 500ms：欠压阈值、读回有效位、欠压锁存和电机状态。
 *   0x35 32字节 / 50ms：活动位、反馈有效位、四电机转矩及状态。
 *   0x36 20字节 / 轮询：motor_index:u8、motor_id:u16、RID:u8、type:u8、
 *                       valid:u8、raw_value:u32、tick:u32。
 *                       type=0浮点、1无符号整数；valid=0表示读取重试后仍失败。
 *   0x37 20字节 / 50ms：四电机MOS/线圈温度和tick。
 *   0x39 12字节 / 50ms：duty1:i16、duty2:i16、owner:u8、flags:u8。
 *                       这是施加的PWM，不是探头实际速度/位置，也不带tick。
 *   0x3B 24字节：sync_id:u16、rx_time_us:u64、tx_time_us:u64。
 *   0x3C 16字节 / 50ms：tick:u32、CH11底盘交还累计次数:u32、owner:u8、版本/flags:u8。
 *        flags高4位版本1，低bit0在线/bit1 CH11高/bit2失联回中锁；失联不增加交还计数。
 *   0x7F 10字节：original_command:u8、result:u8、detail:u16。
 *
 * 0x3B 的 RX 时间为请求最后一字节到达，TX 时间为应答真正开始发送前。
 * DWT 周期计数扩展为64位微秒；周期状态的tick记录组包快照时间的低32位毫秒，
 * 0x36寄存器反馈另保留CAN应答采集时间（超时记录为失败时刻），不是UART发送完成时间。
 * 收发排队延迟不能算作机械采样时间。
 * MAX_PAYLOAD_LEN 限制的是接收命令容器，不代表所有发送反馈均不超过26字节负载。
 *
 * Humble 的 0x40～0x56 附件命令保持原编号和长度；通过 Robot API 分发。
 * 0x48～0x4A 虚拟脉冲和 0x52 辅助轴 enable 明确返回 UNSUPPORTED。
 * 内部 RobotResult/VehicleProfile 也不能直接强转成 ACK 或 A5 车型编号。
 */
#ifndef __ROS2_PROTOCOL_H__
#define __ROS2_PROTOCOL_H__

#include <stdint.h>

#define ROS2_PROTOCOL_FRAME_HEAD1 0xB5U
#define ROS2_PROTOCOL_FRAME_HEAD2 0x5BU
#define ROS2_PROTOCOL_MAX_FRAME_LEN 64U
#define ROS2_PROTOCOL_MAX_PAYLOAD_LEN 26U
/* 普通命令允许的最大接收排队时间，保持原有500ms边界；停止命令不受此限制。 */
#define ROS2_PROTOCOL_COMMAND_MAX_AGE_MS 500U

/* ROS2 控制命令/反馈帧编号。 */
#define ROS2_CMD_SET_TRACK_SPEED   0x30U
#define ROS2_CMD_SET_WHEEL_SPEED   0x33U
#define ROS2_CMD_SET_PROBE_DUTY    0x38U
#define ROS2_FRAME_PROBE_STATUS    0x39U
#define ROS2_FRAME_CONTROL_AUTHORITY 0x3CU /* 16字节：tick/u32、CH11交还次数/u32、owner/u8、版本及flags/u8 */
#define ROS2_CMD_TIME_SYNC_REQUEST 0x3AU
#define ROS2_FRAME_TIME_SYNC_REPLY 0x3BU
#define ROS2_FRAME_ACK             0x7FU

/* Humble 附件协议编号；对外统一使用扫描电机名称，不暴露具体驱动型号。 */
#define ROS2_CMD_SCAN_SET_PROFILE       0x40U
#define ROS2_CMD_SCAN_MOVE_ABSOLUTE     0x41U
#define ROS2_CMD_SCAN_STOP              0x42U
#define ROS2_CMD_SCAN_ENABLE            0x43U
#define ROS2_CMD_SCAN_SET_COUNTER       0x44U
#define ROS2_CMD_SCAN_QUERY             0x45U
#define ROS2_FRAME_SCAN_STATUS          0x46U
#define ROS2_CMD_SCAN_CLEAR_ALARM       0x47U
#define ROS2_CMD_PULSE_START            0x48U
#define ROS2_CMD_PULSE_ENABLE           0x49U
#define ROS2_CMD_PULSE_STOP             0x4AU
#define ROS2_CMD_AUX_MOVE_ABSOLUTE      0x50U
#define ROS2_CMD_AUX_STOP               0x51U
#define ROS2_CMD_AUX_ENABLE             0x52U
#define ROS2_CMD_AUX_QUERY              0x54U
#define ROS2_FRAME_AUX_STATUS           0x55U
#define ROS2_CMD_AUX_VELOCITY           0x56U
#define ROS2_CMD_SCAN_HOME              0x57U
#define ROS2_CMD_AUX_HOME               0x58U
#define ROS2_CMD_AUX_SPEED_CONFIG       0x6CU
#define ROS2_CMD_SERVO_ANGLE            0x59U
#define ROS2_CMD_CAPABILITIES           0x5AU
#define ROS2_FRAME_CAPABILITIES         0x5BU
#define ROS2_CMD_OPERATION_QUERY        0x5CU
#define ROS2_FRAME_OPERATION            0x5DU
#define ROS2_CMD_HEARTBEAT              0x5EU
#define ROS2_FRAME_REQUEST              0x5FU
#define ROS2_CMD_CLEAR_FAULT            0x60U
#define ROS2_CMD_RESET_EMERGENCY        0x61U
#define ROS2_CMD_SERVO_STOP             0x62U
#define ROS2_CMD_SERVO_QUERY            0x63U
#define ROS2_FRAME_SERVO_STATUS         0x64U
#define ROS2_CMD_AUX_MOVE_RELATIVE      0x65U
#define ROS2_CMD_AXIS_DETAIL_QUERY      0x66U
#define ROS2_FRAME_AXIS_DETAIL          0x67U
/* 原地IMU定角：6A共14B，angle_deg:f32,max_omega_rad_s:f32；6B共6B，无payload。
 * 只新增类型，不改原轮速/附件格式。ACK后沿用5F关联、5C/5D查询实际操作终态。 */
#define ROS2_CMD_CHASSIS_ROTATE         0x6AU
#define ROS2_CMD_CHASSIS_ROTATE_STOP    0x6BU
/* IMU发送扩展由imu_telemetry.h组包，不是主机可下发的运动命令。
 * 68/42B：version:u8,item:u8,flags:u8,reserved:u8,generation:u32,now:u32,
 * sample_tick:u32,count:u32,data[16]。69/46B：version/flags/reserved16,
 * generation/now/received_mask/received_frames/overflow/lost/read_errors/hal_error/error_status各u32。
 * 时间均为HAL毫秒tick，四元数原始Q0..3；未知状态保留原位模式。 */
/* 固定总长包含4字节前缀和2字节CRC；以下字段按负载内的发送顺序排列：
 * 40/14: start:u16, accel_ms:u16, decel_ms:u16, run:u16（转速单位rpm）。
 * 41,44/10: pulse:i32; 42,43/7: emergency/enable:u8; 45,47/6：空负载。
 * 46/19: position:i32, rpm:i16, raw_status:u16, flags:u8, tick:u32.
 * flags：bit0/1/2分别表示位置/转速/原始状态有效，bit3运行，bit4到位，
 * bit5虚拟轴运行，bit6虚拟轴使能；本阶段bit5/6恒0，缺失或过期字段不得标有效。
 * 48/17: turns_x1000:u16, pulses_per_rev:u32, speed_hz:u32, bidirectional:u8.
 * 49/7: enable:u8; 4A/6：空负载。
 * 50/15: axis:u8, pulse:i32, speed_raw:u32; 51,52/8: axis:u8, bool:u8.
 * 54/7: axis:u8; 55/17: axis:u8, pulse:i32, valid:u8, reserved:u8=0,tick:u32.
 * 56/11: axis:u8, signed_pulse_hz:i32。轴编号1=升降、2=推杆。
 * 57/6：空负载；58/7: axis:u8; 59/11: servo:u8, angle_deg:f32。
 * 5A/6: 空负载；5B/26: version:u8=1, chassis:u8（0四轮、1履带），
 * flags:u16（bit0已激活、bit1急停锁存），configured/compiled/ready/faulted各u32。
 * 能力位序号对应VehicleModule，分别报告配置/编译/就绪/故障；profile不能当车型编号。
 * 5C/10: request_id:u32; 5D/20: request_id:u32,state:u8,result:u8,detail:u16,
 * tick:u32,reserved:u16=0.
 * 操作状态：0未知、1待执行、2运行、3成功、4失败、5取消。
 * 5E/10: modules:u32；心跳仅续已有控制权，不获取控制权或刷新运动意图。
 * 5F/12: original_command:u8,result:u8,request_id:u32；sequence回显原请求，
 * 将8位序号关联到设备生成的操作号，供5C查询。默认不发送；收到有效5A后5秒内，
 * 仅已接受且有可查询操作记录的附件写命令发送5F。
 * 核心速度/探头、只读查询、心跳和60/61同步安全恢复均不发送5F。
 * 新诊断工具在附件动作前发送5A；5秒不续协商则恢复旧主机兼容模式。
 * 60/6：清整车故障；61/6：解除急停锁存，均为空负载且须显式请求。
 * 两者须经Robot安全条件检查；成功不自动使能、不恢复旧动作、不替代设备清报警。
 * 60/61仅回复ACK，不创建操作记录，不返回5F请求号。
 * 62/7：servo:u8，停止指定舵机输出；63/7：servo:u8，只读查询。
 * 64/16：servo:u8,flags:u8,applied_angle_deg:f32,applied_tick_ms:u32。
 * flags bit0=施加命令有效、bit1=输出使能，bit2..7保留0；这不是实测角度。
 * 舵机编号1/2；64仅响应63，sequence回显查询，不新增周期帧。
 * 65/15：axis:u8（1升降、2推杆）,delta:i32（有符号脉冲增量）,speed_raw:u32。
 * 速度单位/范围同50，由Robot校验；直接调用相对移动API，不在桥接层累计目标。
 * 65沿用附件写命令ACK/5F关联、命令过期及按轴停止取消规则。
 * 66/7：id:u8（0扫描、1升降、2推杆），只读缓存，不取权、不激活、不发送5F。
 * 67/22：id:u8,flags:u8,position:i32（脉冲）,error:u32,sample_tick_ms:u32,
 * aux_speed_pps:u16（轴 1/2 已确认速度，0 不可用）；仅响应66，sequence回显，并另按既有规则回复ACK。
 * flags bit0位置有效、bit1运动状态有效、bit2运动中、bit3回零状态有效、
 * bit4已回零、bit5限位有效、bit6限位激活、bit7错误有效；不由目标推导状态。
 * 状态位仅在对应有效位成立时置位；采样年龄>500ms时全部flags清零。
 * error仅bit7有效时携带，否则为0；无效位置仍可携带缓存值，不得当作有效测量。
 * sample_tick来自Robot缓存，不以查询时间刷新；毫秒差按u32回绕计算。
 * ACK仍为7F/10: original_command:u8,result:u8,detail:u16；detail=0常规，
 * 1未就绪、2反馈过期、3配置错误、4无控制权、5RX队列满、6分发前取消、7命令过期。
 * ACK成功不等于动作完成。4B..4F和53继续保留；52明确返回UNSUPPORTED。
 * 底盘flags仅bit0/1有定义，其余位必须为0；已支持命令的bool字段只允许0/1。
 * 所有反馈中的保留位/保留字段均发送0；接收端不得自行解释这些位。
 */

/* ACK 结果：0 表示已接收并进入执行路径。 */
#define ROS2_ACK_ACCEPTED          0U
#define ROS2_ACK_REJECTED          1U
#define ROS2_ACK_UNSUPPORTED       2U
#define ROS2_ACK_BUSY              3U
#define ROS2_ACK_INVALID_ARGUMENT  4U
#define ROS2_ACK_FAILED            5U
#define ROS2_ACK_SAFETY_LOCKED     6U

/**
 * @brief ROS2 串口通信协议帧结构
 *
 * 帧格式：
 * B5 5B | command | sequence | payload (0~26 字节) | crc16_lo | crc16_hi
 * 
 * 注意：多字节整数（如速度、位置）在有效载荷（payload）中均为小端序 (Little-Endian)。
 * 校验和使用的是 CRC16-Modbus (多项式 0xA001)，低字节在前发送。
 */
typedef struct {
    uint8_t command;                                  /*!< 命令字，决定了有效载荷的长度和解析方式 */
    uint8_t sequence;                                 /*!< 序列号，用于上位机统计丢包率 */
    uint8_t payload_len;                              /*!< 有效载荷长度 (计算得出，不在帧中直接传输) */
    uint8_t payload[ROS2_PROTOCOL_MAX_PAYLOAD_LEN];   /*!< 提取出的有效载荷 */
    uint64_t received_time_us;                        /*!< DWT微秒接收时间，仅供0x3A/0x3B校时使用 */
    uint32_t received_tick_ms;                        /*!< 完整帧接收时的HAL_GetTick；用于命令超时和Robot租约 */
} Ros2ProtocolFrame;

/* 调用者负责队列互斥，ISR/主循环必须保持进入前的PRIMASK。
 * 停止优先于普通动作，并移除同执行器的旧动作；队列函数不调用硬件。
 * discarded[]必须容纳RX_DEPTH个元素，供调用者对取消的命令回复ACK。
 */
#define ROS2_PROTOCOL_RX_DEPTH 16U
typedef struct {
    Ros2ProtocolFrame frames[ROS2_PROTOCOL_RX_DEPTH];
    uint8_t count;
} Ros2ProtocolQueue;
uint8_t Ros2Protocol_IsPriorityStop(const Ros2ProtocolFrame *frame);
/** 判断接收排队是否超过500ms；now必须在帧出队后重新读取HAL_GetTick。
 * 只使用received_tick_ms，禁止从DWT微秒时间换算；支持uint32毫秒计数自然回绕。
 * 真正过期/异常将来时间仍拒绝；合法停止保留原有优先执行语义。
 * 两个接收时间均为MCU内部元数据，不改变任何串口报文长度或字段。
 */
uint8_t Ros2Protocol_CommandExpired(const Ros2ProtocolFrame *frame, uint32_t now);
uint8_t Ros2Protocol_QueuePush(Ros2ProtocolQueue *queue, const Ros2ProtocolFrame *frame,
                              Ros2ProtocolFrame *discarded, uint8_t *discarded_count);
uint8_t Ros2Protocol_QueuePop(Ros2ProtocolQueue *queue, Ros2ProtocolFrame *frame);

/** 校验固定负载长度及已定义的标志/保留位；设备能力/量程由Robot校验。 */
uint8_t Ros2Protocol_CommandFieldsValid(const Ros2ProtocolFrame *frame);
/** 发送队列预留4个位置给ACK/请求关联及查询应答；仅判断容量，不修改队列。 */
uint8_t Ros2Protocol_TxCanEnqueue(uint8_t count, uint8_t depth, uint8_t priority);
/** 判断是否属于优先发送的完整帧；支持既有A5参数ACK和B5协议应答。 */
uint8_t Ros2Protocol_IsPriorityTx(const uint8_t *frame, uint8_t length);
/** 最近5秒内协商成功且附件写命令被接受时才发送5F；无副作用。 */
uint8_t Ros2Protocol_ShouldTagRequest(uint8_t command, uint8_t ack,
    uint8_t negotiated, uint32_t negotiated_tick, uint32_t now);
/** 写入67的16字节负载（调用方保证空间和id有效）；flags来自真实反馈，
 * 本函数仅清理失效状态、过期位和无效错误码，保留字段恒0，不接触硬件。 */
void Ros2Protocol_WriteAxisDetailPayload(uint8_t *payload, uint8_t id, uint8_t flags,
    int32_t position, uint32_t error, uint32_t sample_tick, uint32_t now);

/**
 * @brief ROS2 串口流式接收与解码状态机
 *
 * 供 UART1 每收到一个字节时调用一次，以组装出完整的帧。
 */
typedef struct {
    uint8_t state;                                    /*!< 当前解码状态 (等待包头、等待指令、接收数据等) */
    uint8_t frame[ROS2_PROTOCOL_MAX_FRAME_LEN];       /*!< 帧缓存区 */
    uint8_t count;                                    /*!< 当前已接收字节数 */
    uint8_t expected_len;                             /*!< 根据 command 查表得出的当前帧预期总长度 */
} Ros2ProtocolDecoder;

/** @brief 初始化帧接收状态机 */
void Ros2Protocol_DecoderInit(Ros2ProtocolDecoder *decoder);

/**
 * @brief 喂入串口接收到的单字节，驱动解码状态机
 * @param decoder 状态机指针
 * @param data 新接收的字节
 * @param decoded [out] 解码成功后输出的完整帧数据
 * @return 1 表示解码出一个完整且 CRC 校验通过的帧；0 表示尚未就绪或校验失败。
 */
uint8_t Ros2Protocol_DecoderFeed(Ros2ProtocolDecoder *decoder,
                                 uint8_t data,
                                 Ros2ProtocolFrame *decoded);

/** @brief 根据命令字返回固定帧的预期总长度；对于未知命令返回 0。 */
uint8_t Ros2Protocol_GetFrameLength(uint8_t command);

/** @brief 计算 CRC16-Modbus，返回值可直接按低字节在前发送。 */
uint16_t Ros2Protocol_Crc16(const uint8_t *data, uint16_t length);

/*
 * 小端字段工具不校验指针或缓冲区长度。调用方必须已完成整帧长度/CRC验证，
 * 并保证 data 至少可读/可写对应的2、4或8字节；它们不负责单位/数值范围校验。
 */
/* ================= 小端序字段读取工具 ================= */
uint16_t Ros2Protocol_ReadU16(const uint8_t *data);
/**
 * @brief Ros2Protocol_ReadI16：B5 5B 协议编解码接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
int16_t Ros2Protocol_ReadI16(const uint8_t *data);
/**
 * @brief Ros2Protocol_ReadU32：B5 5B 协议编解码接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
uint32_t Ros2Protocol_ReadU32(const uint8_t *data);
/** @brief 从小端字节流读取 64 位无符号整数。 */
uint64_t Ros2Protocol_ReadU64(const uint8_t *data);
/**
 * @brief Ros2Protocol_ReadI32：B5 5B 协议编解码接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
int32_t Ros2Protocol_ReadI32(const uint8_t *data);

/* ================= 小端序字段写入工具 ================= */
/**
 * @brief Ros2Protocol_WriteU16：B5 5B 协议编解码接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void Ros2Protocol_WriteU16(uint8_t *data, uint16_t value);
/** @brief 将 32 位无符号整数写为小端字节流。 */
void Ros2Protocol_WriteU32(uint8_t *data, uint32_t value);
/** @brief 将 64 位无符号整数写为小端字节流。 */
void Ros2Protocol_WriteU64(uint8_t *data, uint64_t value);
/**
 * @brief Ros2Protocol_WriteI16：B5 5B 协议编解码接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Ros2Protocol_WriteI16(uint8_t *data, int16_t value);
/**
 * @brief Ros2Protocol_WriteI32：B5 5B 协议编解码接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Ros2Protocol_WriteI32(uint8_t *data, int32_t value);
/**
 * @brief Ros2Protocol_WriteF32：B5 5B 协议编解码接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void Ros2Protocol_WriteF32(uint8_t *data, float value);

#endif /* __ROS2_PROTOCOL_H__ */
