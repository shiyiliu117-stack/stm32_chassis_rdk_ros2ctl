/**
 * @file dm_motor_drv.c
 * @brief 达妙 DM-S2325/DM-S3519 CAN 协议编码、反馈解码与寄存器读写。
 * @details 本文件只处理电机协议，不做底盘差速解算或控制权仲裁。
 */
#include "drivers/chassis/dm_motor_drv.h"
#include "fdcan.h"

/**
 * @brief dm3519_current_set：达妙 CAN 协议驱动层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
void dm3519_current_set(hcan_t* hcan, uint16_t id, float m1_cur_set, float m2_cur_set, float m3_cur_set, float m4_cur_set)
{
	uint8_t data[8];

	int16_t m1_cur_tmp = m1_cur_set*(16384.0f/20.0f);
	int16_t m2_cur_tmp = m2_cur_set*(16384.0f/20.0f);
	int16_t m3_cur_tmp = m3_cur_set*(16384.0f/20.0f);
	int16_t m4_cur_tmp = m4_cur_set*(16384.0f/20.0f);

	data[0] = (m1_cur_tmp >> 8);
	data[1] = m1_cur_tmp;

	data[2] = (m2_cur_tmp >> 8);
	data[3] = m2_cur_tmp;

	data[4] = (m3_cur_tmp >> 8);
	data[5] = m3_cur_tmp;

	data[6] = (m4_cur_tmp >> 8);
	data[7] = m4_cur_tmp;

	fdcanx_send_data(hcan, id, data, 8);
}

/**
 * @brief dm3519_fbdata：达妙 CAN 协议驱动层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void dm3519_fbdata(motor_t *motor, uint8_t *rx_data)
{
	int16_t pos_int16 = ((rx_data[0] << 8)|(rx_data[1]));
	int16_t spd_int16 = ((rx_data[2] << 8)|(rx_data[3]));
	int16_t cur_int16 = (rx_data[4] << 8)|(rx_data[5]);

	motor->para.pos =  pos_int16/8192.0f*360.0f;
	motor->para.vel =  (float)spd_int16;
	motor->para.cur =  ((float)cur_int16)/(16384.0f/20.0f);
	motor->para.Tcoil = (float)(rx_data[6]);
	motor->para.Tmos = (float)(rx_data[7]);
}

/**
************************************************************************
* @brief:       dm_motor_enable: 使能达妙电机控制模式
* @param[in]:   hcan:  FDCAN 句柄
* @param[in]:   motor: 电机结构体指针
* @retval:      void
* @details:     按 motor->ctrl.mode 选择 MIT、位置、速度或混控模式并发送使能帧。
************************************************************************
**/
void dm_motor_enable(hcan_t* hcan, motor_t *motor)
{
	switch(motor->ctrl.mode)
	{
		case mit_mode:
			enable_motor_mode(hcan, motor->id, MIT_MODE);
			break;
		case pos_mode:
			enable_motor_mode(hcan, motor->id, POS_MODE);
			break;
		case spd_mode:
			enable_motor_mode(hcan, motor->id, SPD_MODE);
			break;
		case psi_mode:
			enable_motor_mode(hcan, motor->id, PSI_MODE);
			break;
	}
}

/**
************************************************************************
* @brief:       dm_motor_disable: 禁用达妙电机控制模式
* @param[in]:   hcan:  FDCAN 句柄
* @param[in]:   motor: 电机结构体指针
* @retval:      void
* @details:     按当前控制模式发送禁用帧，并清零控制给定。
************************************************************************
**/
void dm_motor_disable(hcan_t* hcan, motor_t *motor)
{
	switch(motor->ctrl.mode)
	{
		case mit_mode:
			disable_motor_mode(hcan, motor->id, MIT_MODE);
			break;
		case pos_mode:
			disable_motor_mode(hcan, motor->id, POS_MODE);
			break;
		case spd_mode:
			disable_motor_mode(hcan, motor->id, SPD_MODE);
			break;
		case psi_mode:
			disable_motor_mode(hcan, motor->id, PSI_MODE);
			break;
	}
	dm_motor_clear_para(motor);
}

/**
************************************************************************
* @brief:       dm_motor_ctrl_send: 发送达妙电机控制命令
* @param[in]:   hcan:  FDCAN 句柄
* @param[in]:   motor: 电机结构体指针
* @retval:      void
* @details:     根据控制模式发送 MIT、位置、速度或混控命令帧。
************************************************************************
**/
void dm_motor_ctrl_send(hcan_t* hcan, motor_t *motor)
{
	switch(motor->ctrl.mode)
	{
		case mit_mode:
			mit_ctrl(hcan, motor, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set, motor->ctrl.kp_set, motor->ctrl.kd_set, motor->ctrl.tor_set);
			break;
		case pos_mode:
			pos_ctrl(hcan, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set);
			break;
		case spd_mode:
			spd_ctrl(hcan, motor->id, motor->ctrl.vel_set);
			break;
		case psi_mode:
			psi_ctrl(hcan, motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set, motor->ctrl.cur_set);
			break;
	}
}

/**
************************************************************************
* @brief:       dm_motor_clear_para: 清零电机控制给定
* @param[in]:   motor: 电机结构体指针
* @retval:      void
* @details:     清零位置、速度、转矩、电流以及控制增益给定。
************************************************************************
**/
void dm_motor_clear_para(motor_t *motor)
{
	motor->ctrl.kd_set = 0;
	motor->ctrl.kp_set = 0;
	motor->ctrl.pos_set = 0;
	motor->ctrl.vel_set = 0;
	motor->ctrl.tor_set = 0;
	motor->ctrl.cur_set = 0;
}

/**
************************************************************************
* @brief:       dm_motor_clear_err: 清除电机错误
* @param[in]:   hcan:  FDCAN 句柄
* @param[in]:   motor: 电机结构体指针
* @retval:      void
* @details:     根据当前控制模式发送对应的清错命令。
************************************************************************
**/
void dm_motor_clear_err(hcan_t* hcan, motor_t *motor)
{
	switch(motor->ctrl.mode)
	{
		case mit_mode:
			clear_err(hcan, motor->id, MIT_MODE);
			break;
		case pos_mode:
			clear_err(hcan, motor->id, POS_MODE);
			break;
		case spd_mode:
			clear_err(hcan, motor->id, SPD_MODE);
			break;
		case psi_mode:
			clear_err(hcan, motor->id, PSI_MODE);
			break;
	}
}

/**
************************************************************************
* @brief:       dm_motor_fbdata: 解析达妙电机反馈帧
* @param[in]:   motor:   电机结构体指针
* @param[in]:   rx_data: FDCAN 接收数据
* @retval:      void
* @details:     解析电机状态、位置、速度、转矩和温度反馈。
************************************************************************
**/
void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data)
{
	int16_t position_delta;

	motor->para.id = (rx_data[0])&0x0F;
	motor->para.state = (rx_data[0])>>4;
	motor->para.p_int=(uint16_t)(((uint16_t)rx_data[1]<<8)|rx_data[2]);
	motor->para.v_int=(rx_data[3]<<4)|(rx_data[4]>>4);
	motor->para.t_int=((rx_data[4]&0xF)<<8)|rx_data[5];
	motor->para.pos = uint_to_float(motor->para.p_int, -motor->tmp.PMAX, motor->tmp.PMAX, 16); // 位置反馈映射

	/*
	 * 位置反馈只有 16 位，会在 0 和 65535 之间回绕。直接使用当前映射位置
	 * 减去动作起点，跨过映射边界后会丢失已经转过的圈数。
	 *
	 * 这里累计相邻两帧的最短有符号计数差：
	 * - 65535 -> 0 视为继续正转 1 个计数；
	 * - 0 -> 65535 视为继续反转 1 个计数。
	 * 最后按协议的 [-PMAX, +PMAX] 映射范围换算为连续多圈弧度。
	 */
	if (motor->para.p_total_initialized == 0U) {
		motor->para.p_last_int = motor->para.p_int;
		motor->para.p_total_int = 0;
		motor->para.pos_multi_turn = 0.0f;
		motor->para.p_total_initialized = 1U;
	} else {
		position_delta = (int16_t)(motor->para.p_int - motor->para.p_last_int);

		motor->para.p_total_int += position_delta;
		motor->para.p_last_int = motor->para.p_int;
		motor->para.pos_multi_turn = ((float)motor->para.p_total_int) *
		                                ((2.0f * motor->tmp.PMAX) / 65535.0f);
	}

	motor->para.vel = uint_to_float(motor->para.v_int, -motor->tmp.VMAX, motor->tmp.VMAX, 12); // 速度反馈映射
	motor->para.tor = uint_to_float(motor->para.t_int, -motor->tmp.TMAX, motor->tmp.TMAX, 12); // 转矩反馈映射
	motor->para.Tmos = (float)(rx_data[6]);
	motor->para.Tcoil = (float)(rx_data[7]);
}

/**
************************************************************************
* @brief:       float_to_uint: 浮点数映射为无符号整数
* @param[in]:   x_float: 待转换浮点数
* @param[in]:   x_min:   映射最小值
* @param[in]:   x_max:   映射最大值
* @param[in]:   bits:    目标整数位数
* @retval:      映射后的整数值
* @details:     将指定范围内的浮点数线性映射到固定位宽整数。
************************************************************************
**/
int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	return (int) ((x_float-offset)*((float)((1<<bits)-1))/span);
}

/**
************************************************************************
* @brief:       uint_to_float: 无符号整数映射为浮点数
* @param[in]:   x_int: 待转换整数
* @param[in]:   x_min: 映射最小值
* @param[in]:   x_max: 映射最大值
* @param[in]:   bits:  原始整数位数
* @retval:      映射后的浮点数
* @details:     将固定位宽整数线性还原到指定浮点范围。
************************************************************************
**/
float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int)*span/((float)((1<<bits)-1)) + offset;
}

/**
************************************************************************
* @brief:       enable_motor_mode: 发送电机模式使能帧
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor_id: 电机 ID
* @param[in]:   mode_id:  模式 ID
* @retval:      void
* @details:     通过 FDCAN 向指定电机发送 0xFC 使能命令。
************************************************************************
**/
void enable_motor_mode(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;

	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFC;

	fdcanx_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:       disable_motor_mode: 发送电机模式禁用帧
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor_id: 电机 ID
* @param[in]:   mode_id:  模式 ID
* @retval:      void
* @details:     通过 FDCAN 向指定电机发送 0xFD 禁用命令。
************************************************************************
**/
void disable_motor_mode(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;

	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFD;

	fdcanx_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:       save_pos_zero: 保存电机当前位置为零点
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor_id: 电机 ID
* @param[in]:   mode_id:  模式 ID
* @retval:      void
* @details:     通过 FDCAN 向指定电机发送 0xFE 零点保存命令。
************************************************************************
**/
void save_pos_zero(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;

	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFE;

	fdcanx_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:       clear_err: 发送电机清错帧
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor_id: 电机 ID
* @param[in]:   mode_id:  模式 ID
* @retval:      void
* @details:     通过 FDCAN 向指定电机发送 0xFB 清错命令。
************************************************************************
**/
void clear_err(hcan_t* hcan, uint16_t motor_id, uint16_t mode_id)
{
	uint8_t data[8];
	uint16_t id = motor_id + mode_id;

	data[0] = 0xFF;
	data[1] = 0xFF;
	data[2] = 0xFF;
	data[3] = 0xFF;
	data[4] = 0xFF;
	data[5] = 0xFF;
	data[6] = 0xFF;
	data[7] = 0xFB;

	fdcanx_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:       mit_ctrl: MIT 模式控制
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor:    电机结构体指针，用于提供映射范围
* @param[in]:   motor_id: 电机 ID
* @param[in]:   pos:      位置给定
* @param[in]:   vel:      速度给定
* @param[in]:   kp:       位置比例系数
* @param[in]:   kd:       位置微分系数
* @param[in]:   tor:      转矩给定
* @retval:      void
* @details:     将浮点控制量映射为协议整数并发送 8 字节 MIT 控制帧。
************************************************************************
**/
void mit_ctrl(hcan_t* hcan, motor_t *motor, uint16_t motor_id, float pos, float vel,float kp, float kd, float tor)
{
	uint8_t data[8];
	uint16_t pos_tmp,vel_tmp,kp_tmp,kd_tmp,tor_tmp;
	uint16_t id = motor_id + MIT_MODE;

	pos_tmp = float_to_uint(pos, -motor->tmp.PMAX, motor->tmp.PMAX, 16);
	vel_tmp = float_to_uint(vel, -motor->tmp.VMAX, motor->tmp.VMAX, 12);
	tor_tmp = float_to_uint(tor, -motor->tmp.TMAX, motor->tmp.TMAX, 12);
	kp_tmp  = float_to_uint(kp,  KP_MIN, KP_MAX, 12);
	kd_tmp  = float_to_uint(kd,  KD_MIN, KD_MAX, 12);

	data[0] = (pos_tmp >> 8);
	data[1] = pos_tmp;
	data[2] = (vel_tmp >> 4);
	data[3] = ((vel_tmp&0xF)<<4)|(kp_tmp>>8);
	data[4] = kp_tmp;
	data[5] = (kd_tmp >> 4);
	data[6] = ((kd_tmp&0xF)<<4)|(tor_tmp>>8);
	data[7] = tor_tmp;

	fdcanx_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:       pos_ctrl: 位置速度模式控制
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor_id: 电机 ID
* @param[in]:   pos:      位置给定
* @param[in]:   vel:      速度给定
* @retval:      void
* @details:     按达妙位置速度模式发送位置和速度浮点数。
************************************************************************
**/
void pos_ctrl(hcan_t* hcan,uint16_t motor_id, float pos, float vel)
{
	uint16_t id;
	uint8_t *pbuf, *vbuf;
	uint8_t data[8];

	id = motor_id + POS_MODE;
	pbuf=(uint8_t*)&pos;
	vbuf=(uint8_t*)&vel;

	data[0] = *pbuf;
	data[1] = *(pbuf+1);
	data[2] = *(pbuf+2);
	data[3] = *(pbuf+3);

	data[4] = *vbuf;
	data[5] = *(vbuf+1);
	data[6] = *(vbuf+2);
	data[7] = *(vbuf+3);

	fdcanx_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:       spd_ctrl: 速度模式控制
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor_id: 电机 ID
* @param[in]:   vel:      速度给定
* @retval:      void
* @details:     按达妙速度模式发送 4 字节速度浮点数。
************************************************************************
**/
void spd_ctrl(hcan_t* hcan, uint16_t motor_id, float vel)
{
	uint16_t id;
	uint8_t *vbuf;
	uint8_t data[4];

	id = motor_id + SPD_MODE;
	vbuf=(uint8_t*)&vel;

	data[0] = *vbuf;
	data[1] = *(vbuf+1);
	data[2] = *(vbuf+2);
	data[3] = *(vbuf+3);

	fdcanx_send_data(hcan, id, data, 4);
}

/**
************************************************************************
* @brief:       psi_ctrl: 位置速度电流混控
* @param[in]:   hcan:     FDCAN 句柄
* @param[in]:   motor_id: 电机 ID
* @param[in]:   pos:      位置给定
* @param[in]:   vel:      速度给定
* @param[in]:   cur:      电流给定
* @retval:      void
* @details:     按达妙混控模式发送位置、速度和电流给定。
************************************************************************
**/
void psi_ctrl(hcan_t* hcan, uint16_t motor_id, float pos, float vel, float cur)
{
	uint16_t id;
	uint8_t *pbuf, *vbuf, *ibuf;
	uint8_t data[8];

	uint16_t u16_vel = vel*100;
	uint16_t u16_cur  = cur*10000;

	id = motor_id + PSI_MODE;
	pbuf=(uint8_t*)&pos;
	vbuf=(uint8_t*)&u16_vel;
	ibuf=(uint8_t*)&u16_cur;

	data[0] = *pbuf;
	data[1] = *(pbuf+1);
	data[2] = *(pbuf+2);
	data[3] = *(pbuf+3);

	data[4] = *vbuf;
	data[5] = *(vbuf+1);

	data[6] = *ibuf;
	data[7] = *(ibuf+1);

	fdcanx_send_data(hcan, id, data, 8);
}

/**
************************************************************************
* @brief:       read_motor_data: 发送寄存器读取命令
* @param[in]:   id:  电机 CAN ID
* @param[in]:   rid: 寄存器地址
* @retval:      void
* @details:     通过广播 ID 0x7FF 请求指定电机返回寄存器数据。
************************************************************************
**/
void read_motor_data(uint16_t id, uint8_t rid)
{
	uint8_t can_id_l = id & 0xFF;
	uint8_t can_id_h = (id >> 8) & 0x07;
	uint8_t data[8] = {can_id_l, can_id_h, 0x33, rid, 0, 0, 0, 0};
	fdcanx_send_data(&hfdcan1, 0x7FF, data, 8);
}

/**
************************************************************************
* @brief:       read_motor_ctrl_fbdata: 读取电机控制反馈
* @param[in]:   id: 电机 CAN ID
* @retval:      void
* @details:     发送控制反馈读取命令。
************************************************************************
**/
void read_motor_ctrl_fbdata(uint16_t id)
{
	uint8_t can_id_l = id & 0xFF;
	uint8_t can_id_h = (id >> 8) & 0x07;
	uint8_t data[4] = {can_id_l, can_id_h, 0xCC, 0x00};
	fdcanx_send_data(&hfdcan1, 0x7FF, data, 4);
}

/**
************************************************************************
* @brief:       write_motor_data: 发送寄存器写入命令
* @param[in]:   id:     电机 CAN ID
* @param[in]:   rid:    寄存器地址
* @param[in]:   d0-d3:  写入数据
* @retval:      void
* @details:     向指定电机寄存器写入 4 字节数据。
************************************************************************
**/
void write_motor_data(uint16_t id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3)
{
	uint8_t can_id_l = id & 0xFF;
	uint8_t can_id_h = (id >> 8) & 0x07;
	uint8_t data[8] = {can_id_l, can_id_h, 0x55, rid, d0, d1, d2, d3};
	fdcanx_send_data(&hfdcan1, 0x7FF, data, 8);
}

/**
************************************************************************
* @brief:       save_motor_data: 保存电机寄存器参数
* @param[in]:   id:  电机 CAN ID
* @retval:      void
* @details:     发送保存命令，一次性保存驱动器的全部参数。
************************************************************************
**/
void save_motor_data(uint16_t id)
{
	uint8_t can_id_l = id & 0xFF;
	uint8_t can_id_h = (id >> 8) & 0x07;
	uint8_t data[4] = {can_id_l, can_id_h, 0xAA, 0x01};
	fdcanx_send_data(&hfdcan1, 0x7FF, data, 4);
}
