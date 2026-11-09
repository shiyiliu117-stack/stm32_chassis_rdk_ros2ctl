/**
 * @file dm_motor_drv.h
 * @brief 达妙电机协议常量、寄存器表、反馈结构与 CAN 操作 API。
 */
#ifndef __DM_MOTOR_DRV_H__
#define __DM_MOTOR_DRV_H__

#include "main.h"
#include "fdcan.h"
#include "bsp/bsp_fdcan.h"

/**
 * @brief 达妙电机控制模式标识符，用于计算报文 ID
 */
#define MIT_MODE            0x000   /*!< MIT 控制模式，可控制位、速、力矩和 PID 增益 */
#define POS_MODE            0x100   /*!< 位置速度模式 */
#define SPD_MODE            0x200   /*!< 速度模式 */
#define PSI_MODE            0x300   /*!< 位置速度电流混控模式 */

/**
 * @brief 达妙 MIT 模式下 PID 增益的有效范围
 */
#define KP_MIN 0.0f
#define KP_MAX 500.0f
#define KD_MIN 0.0f
#define KD_MAX 5.0f

/**
 * @brief 内部逻辑电机数组的索引枚举
 * 当前底盘只使用 Motor1 到 Motor4（对应四轮）。
 */
typedef enum
{
    Motor1,
    Motor2,
    Motor3,
    Motor4,
    Motor5,
    Motor6,
    Motor7,
    Motor8,
    Motor9,
    Motor10,
    num
} motor_num;

/**
 * @brief 电机运行模式枚举
 */
typedef enum
{
    mit_mode = 1,
    pos_mode = 2,
    spd_mode = 3,
    psi_mode = 4
} mode_e;

/**
 * @brief 达妙电机寄存器地址，用于读写电机参数
 */
typedef enum {
    RID_UV_VALUE = 0,     /*!< 欠压保护值 */
    RID_KT_VALUE = 1,     /*!< 转矩系数 */
    RID_OT_VALUE = 2,     /*!< 过温保护值 */
    RID_OC_VALUE = 3,     /*!< 过流保护值 */
    RID_ACC      = 4,     /*!< 加速度 */
    RID_DEC      = 5,     /*!< 减速度 */
    RID_MAX_SPD  = 6,     /*!< 最大速度 */
    RID_MST_ID   = 7,     /*!< 反馈帧 ID */
    RID_ESC_ID   = 8,     /*!< 电机控制 ID */
    RID_TIMEOUT  = 9,     /*!< 超时保护时间 */
    RID_CMODE    = 10,    /*!< 控制模式 */
    RID_DAMP     = 11,    /*!< 阻尼系数 */
    RID_INERTIA  = 12,    /*!< 转动惯量 */
    RID_HW_VER   = 13,    /*!< 硬件版本 */
    RID_SW_VER   = 14,    /*!< 软件版本 */
    RID_SN       = 15,    /*!< 序列号 */
    RID_NPP      = 16,    /*!< 极对数 */
    RID_RS       = 17,    /*!< 相电阻 */
    RID_LS       = 18,    /*!< 相电感 */
    RID_FLUX     = 19,    /*!< 磁链 */
    RID_GR       = 20,    /*!< 减速比 */
    RID_PMAX     = 21,    /*!< 位置映射范围 (rad) */
    RID_VMAX     = 22,    /*!< 速度映射范围 (rad/s) */
    RID_TMAX     = 23,    /*!< 转矩映射范围 (Nm) */
    RID_I_BW     = 24,    /*!< 电流环带宽 */
    RID_KP_ASR   = 25,    /*!< 速度环 Kp */
    RID_KI_ASR   = 26,    /*!< 速度环 Ki */
    RID_KP_APR   = 27,    /*!< 位置环 Kp */
    RID_KI_APR   = 28,    /*!< 位置环 Ki */
    RID_OV_VALUE = 29,    /*!< 过压保护值 */
    RID_GREF     = 30,    /*!< 齿槽补偿参数 */
    RID_DETA     = 31,    /*!< 速度环阻尼系数 */
    RID_V_BW     = 32,    /*!< 速度环滤波带宽 */
    RID_IQ_CL    = 33,    /*!< 电流环增强系数 */
    RID_VL_CL    = 34,    /*!< 速度环增强系数 */
    RID_CAN_BR   = 35,    /*!< CAN 波特率代码 */
    RID_SUB_VER  = 36,    /*!< 子版本号 */
    RID_U_OFF    = 50,    /*!< U 相偏置 */
    RID_V_OFF    = 51,    /*!< V 相偏置 */
    RID_K1       = 52,    /*!< 补偿参数 1 */
    RID_K2       = 53,    /*!< 补偿参数 2 */
    RID_M_OFF    = 54,    /*!< 角度偏置 */
    RID_DIR      = 55,    /*!< 方向 */
    RID_P_M      = 80,    /*!< 机械位置 */
    RID_X_OUT    = 81     /*!< 输出轴位置 */
} rid_e;

/**
 * @brief 电机寄存器参数缓存
 * 用于在上电或初始化时读取电机参数，包括映射极值 (PMAX, VMAX, TMAX) 等。
 */
typedef struct
{
    uint8_t read_flag;    /*!< 参数轮询读取状态机进度标志 */
    uint8_t write_flag;
    uint8_t save_flag;

    float UV_Value;       /*!< 欠压保护值 */
    float KT_Value;       /*!< 转矩系数 */
    float OT_Value;       /*!< 过温保护值 */
    float OC_Value;       /*!< 过流保护值 */
    float ACC;            /*!< 加速度 */
    float DEC;            /*!< 减速度 */
    float MAX_SPD;        /*!< 最大速度 */
    uint32_t MST_ID;      /*!< 反馈帧 ID */
    uint32_t ESC_ID;      /*!< 电机控制 ID */
    uint32_t TIMEOUT;     /*!< 超时保护时间 */
    uint32_t cmode;       /*!< 控制模式 */
    float Damp;           /*!< 阻尼系数 */
    float Inertia;        /*!< 转动惯量 */
    uint32_t hw_ver;      /*!< 硬件版本 */
    uint32_t sw_ver;      /*!< 软件版本 */
    uint32_t SN;          /*!< 序列号 */
    uint32_t NPP;         /*!< 极对数 */
    float Rs;             /*!< 相电阻 */
    float Ls;             /*!< 相电感 */
    float Flux;           /*!< 磁链 */
    float Gr;             /*!< 减速比 */
    float PMAX;           /*!< 位置映射范围 (对应十六进制 0~0xFFFF 的满量程) */
    float VMAX;           /*!< 速度映射范围 */
    float TMAX;           /*!< 转矩映射范围 */
    float I_BW;           /*!< 电流环带宽 */
    float KP_ASR;         /*!< 速度环 Kp */
    float KI_ASR;         /*!< 速度环 Ki */
    float KP_APR;         /*!< 位置环 Kp */
    float KI_APR;         /*!< 位置环 Ki */
    float OV_Value;       /*!< 过压保护值 */
    float GREF;           /*!< 齿槽补偿参数 */
    float Deta;           /*!< 速度环阻尼系数 */
    float V_BW;           /*!< 速度环滤波带宽 */
    float IQ_cl;          /*!< 电流环增强系数 */
    float VL_cl;          /*!< 速度环增强系数 */
    uint32_t can_br;      /*!< CAN 波特率代码 */
    uint32_t sub_ver;     /*!< 子版本号 */
    float u_off;          /*!< U 相偏置 */
    float v_off;          /*!< V 相偏置 */
    float k1;             /*!< 补偿参数 1 */
    float k2;             /*!< 补偿参数 2 */
    float m_off;          /*!< 角度偏置 */
    float dir;            /*!< 方向 */
    float p_m;            /*!< 机械位置 */
    float x_out;          /*!< 输出轴位置 */
} esc_inf_t;

/**
 * @brief 从电机反馈帧中解析出的实时运行状态和参数
 */
typedef struct
{
    int id;                       /*!< 提取的电机 ID */
    int state;                    /*!< 电机运行状态/故障码 */
    uint16_t p_int;               /*!< 反馈帧中的原始 16 位位置计数值 */
    int v_int;                    /*!< 反馈帧中的原始 12 位速度计数值 */
    int t_int;                    /*!< 反馈帧中的原始 12 位转矩计数值 */
    int kp_int;
    int kd_int;
    uint16_t p_last_int;          /*!< 上一帧 16 位位置原始值，用于识别跨越映射极值的回绕 */
    int32_t p_total_int;          /*!< 从首次收到反馈起累计的连续位置增量计数，涵盖多圈 */
    uint8_t p_total_initialized;  /*!< 多圈位置累计是否已获取第一帧的初始基准 */
    float pos;                    /*!< 当前协议映射范围内的位置值 ([-PMAX, +PMAX] 弧度) */
    float pos_multi_turn;         /*!< 转换为连续多圈的真实输出轴位置 (弧度) */
    float vel;                    /*!< 实时转速 (rad/s) */
    float tor;                    /*!< 实时输出转矩 (Nm) */
    float cur;                    /*!< 实时电流 */
    float Kp;                     
    float Kd;                     
    float Tmos;                   /*!< MOS 管温度 */
    float Tcoil;                  /*!< 线圈温度 */
} motor_fbpara_t;

/**
 * @brief 电机的目标控制给定量
 */
typedef struct
{
    uint8_t mode;        /*!< 当前使用的控制模式 */
    float pos_set;       /*!< 目标位置 (rad) */
    float vel_set;       /*!< 目标速度 (rad/s) */
    float tor_set;       /*!< 目标转矩 (Nm) */
    float cur_set;       /*!< 目标电流 */
    float kp_set;        /*!< 目标 P 增益 */
    float kd_set;        /*!< 目标 D 增益 */
} motor_ctrl_t;

/**
 * @brief 单个达妙电机的完整状态与控制对象
 */
typedef struct
{
    uint16_t id;          /*!< 电机自身 ID (控制报文目的地) */
    uint16_t mst_id;      /*!< 主机反馈接收 ID (电机发送反馈的目的地) */
    motor_fbpara_t para;  /*!< 实时反馈解析结果 */
    motor_ctrl_t ctrl;    /*!< 目标控制参数下发区 */
    esc_inf_t tmp;        /*!< 寄存器参数备份 */
} motor_t;

/**
 * @brief dm3519_current_set：达妙 CAN 协议接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void dm3519_current_set(hcan_t* hcan, uint16_t id, float m1_cur_set, float m2_cur_set, float m3_cur_set, float m4_cur_set);
/**
 * @brief dm3519_fbdata：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void dm3519_fbdata(motor_t *motor, uint8_t *rx_data);

/**
 * @brief uint_to_float：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
float uint_to_float(int x_int, float x_min, float x_max, int bits);
/**
 * @brief float_to_uint：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
int float_to_uint(float x_float, float x_min, float x_max, int bits);

/**
 * @brief dm_motor_ctrl_send：达妙 CAN 协议接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void dm_motor_ctrl_send(hcan_t* hcan, motor_t *motor);
/**
 * @brief dm_motor_enable：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void dm_motor_enable(hcan_t* hcan, motor_t *motor);
/**
 * @brief dm_motor_disable：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void dm_motor_disable(hcan_t* hcan, motor_t *motor);
/**
 * @brief dm_motor_clear_para：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void dm_motor_clear_para(motor_t *motor);
/**
 * @brief dm_motor_clear_err：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void dm_motor_clear_err(hcan_t* hcan, motor_t *motor);
/**
 * @brief dm_motor_fbdata：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data);

/**
 * @brief enable_motor_mode：达妙 CAN 协议接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void enable_motor_mode(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id);
/**
 * @brief disable_motor_mode：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void disable_motor_mode(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id);

/**
 * @brief mit_ctrl：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void mit_ctrl(hcan_t* hcan, motor_t *motor, uint16_t motor_id, float pos, float vel,float kp, float kd, float tor);
/**
 * @brief pos_ctrl：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void pos_ctrl(hcan_t* hcan, uint16_t motor_id, float pos, float vel);
/**
 * @brief spd_ctrl：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void spd_ctrl(hcan_t* hcan, uint16_t motor_id, float vel);
/**
 * @brief psi_ctrl：达妙 CAN 协议接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void psi_ctrl(hcan_t* hcan, uint16_t motor_id, float pos, float vel, float cur);

/**
 * @brief save_pos_zero：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void save_pos_zero(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id);
/**
 * @brief clear_err：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void clear_err(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id);

/**
 * @brief read_motor_data：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void read_motor_data(uint16_t id, uint8_t rid);
/**
 * @brief read_motor_ctrl_fbdata：达妙 CAN 协议接口。
 * @details 调用前应满足本文件中定义的量程和状态约束；返回值用于判断请求是否被接受或数据是否有效。
 */
void read_motor_ctrl_fbdata(uint16_t id);
/**
 * @brief write_motor_data：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void write_motor_data(uint16_t id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3);
/**
 * @brief save_motor_data：达妙 CAN 协议接口。
 * @details 参数的物理单位、有效范围和返回值语义由相邻声明及模块级说明共同约束。
 */
void save_motor_data(uint16_t id);

#endif /* __DM_MOTOR_DRV_H__ */
