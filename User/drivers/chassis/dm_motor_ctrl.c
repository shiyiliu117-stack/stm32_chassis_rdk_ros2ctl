/**
 * @file dm_motor_ctrl.c
 * @brief 达妙底盘电机对象、CAN 反馈分发、参数缓存与诊断状态管理。
 * @details 该层将底层 CAN 报文转换为 Motor1～Motor4 的连续位置、速度、转矩、温度和寄存器反馈。
 */
#include "drivers/chassis/dm_motor_drv.h"
#include "drivers/chassis/dm_motor_ctrl.h"
#include "string.h"
#include "stdbool.h"

motor_t motor[num];

#define DM_REGISTER_RESPONSE_NONE        0xFFU
#define DM_REGISTER_RESPONSE_TIMEOUT_MS  50U
#define DM_UV_VERIFY_TOLERANCE_V         0.05f
#define DM_UV_MIN_ALLOWED_V              10.0f
#define DM_UV_MAX_ALLOWED_V              60.0f

/* FDCAN 中断在收到寄存器响应后写入对应电机最近一次响应的 RID。 */
static volatile uint8_t motor_register_response_rid[num];
/* bit0~bit3 分别对应 Motor1~Motor4。 */
static volatile uint8_t motor_uv_valid_mask;
static volatile uint8_t motor_undervoltage_latched_mask;
static volatile uint8_t motor_feedback_seen_mask;
static volatile uint32_t motor_last_feedback_tick[num];
static volatile uint8_t motor_register_feedback_pending;
static volatile dm_motor_register_feedback_t motor_register_feedback;

/**
 * @brief dm_motor_register_value_type：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t dm_motor_register_value_type(uint8_t rid)
{
	switch (rid)
	{
		case RID_MST_ID:
		case RID_ESC_ID:
		case RID_TIMEOUT:
		case RID_CMODE:
		case RID_HW_VER:
		case RID_SW_VER:
		case RID_SN:
		case RID_NPP:
		case RID_CAN_BR:
		case RID_SUB_VER:
			return 1U;
		default:
			return 0U;
	}
}


/**
 * @brief motor_array_index：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static int16_t motor_array_index(const motor_t *m)
{
	for (uint8_t i = Motor1; i <= Motor4; i++)
	{
		if (&motor[i] == m)
			return (int16_t)i;
	}
	return -1;
}

static bool wait_motor_register_response(const motor_t *m, uint8_t rid,
                                         uint32_t timeout_ms)
{
	int16_t index = motor_array_index(m);
	uint32_t start_tick;

	if (index < 0)
		return false;

	start_tick = HAL_GetTick();
	while ((HAL_GetTick() - start_tick) < timeout_ms)
	{
		if (motor_register_response_rid[index] == rid)
			return true;
		HAL_Delay(1U);
	}

	return false;
}

/*
 * 配置单个 DM-S2325/DM-S3519 底盘电机的默认参数。
 * esc_id 为电机本体 ID；mst_id 按达妙例程默认使用 0x00。
 */
static void motor_cfg(motor_t *m, uint16_t esc_id, uint16_t mst_id, mode_e mode)
{
	memset(m, 0, sizeof(motor_t));

	m->id = esc_id;
	m->mst_id = mst_id;

	m->tmp.read_flag = 1;
	m->ctrl.mode = mode;
	m->ctrl.vel_set = 0.0f;      // 初始化速度为 0，速度由单独接口设置
	m->ctrl.pos_set = 0.0f;
	m->ctrl.tor_set = 0.0f;
	m->ctrl.cur_set = 0.0f;
	m->ctrl.kp_set = 0.0f;
	m->ctrl.kd_set = 0.0f;

	/* 反馈量程必须与所有 DM3520 驱动器中的 PMAX/VMAX/TMAX 配置一致。 */
	m->tmp.PMAX = DM_FEEDBACK_PMAX_RAD;
	m->tmp.VMAX = DM_FEEDBACK_VMAX_RAD_S;
	m->tmp.TMAX = DM_FEEDBACK_TMAX_NM;
}

static motor_t *find_motor_by_mst_id(uint16_t rec_id)
{
	for (uint8_t i = Motor1; i <= Motor4; i++)
	{
		if (motor[i].mst_id == rec_id)
			return &motor[i];
	}
	return NULL;
}

static motor_t *find_motor_by_esc_id(uint16_t esc_id)
{
	for (uint8_t i = Motor1; i <= Motor4; i++)
	{
		if (motor[i].id == esc_id)
			return &motor[i];
	}
	return NULL;
}

/**
 * @brief is_motor_register_data：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 仅供本文件内部调用；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
static bool is_motor_register_data(const motor_t *m, uint8_t *data)
{
	uint8_t can_id_l = m->id & 0xFF;
	uint8_t can_id_h = (m->id >> 8) & 0x07;

	return (data[0] == can_id_l) && ((data[1] & 0x07) == can_id_h) && (data[2] == 0x33);
}

static motor_t *find_motor_by_rx_data(uint16_t rec_id, uint8_t *data)
{
	motor_t *m;

	/* 达妙默认反馈帧 ID 为 0，四个电机需要从数据内容里再区分具体电机。 */
	if (rec_id == 0x00)
	{
		if (data[2] == 0x33)
			return find_motor_by_esc_id(data[0]);        // 寄存器返回帧的第 0 字节是电机 ID 低字节

		return find_motor_by_esc_id(data[0] & 0x0F);  // 普通反馈帧低 4 位是电机 ID
	}

	m = find_motor_by_mst_id(rec_id);
	if (m != NULL)
		return m;

	return NULL;
}

/**
************************************************************************
 * @brief:       dm_motor_init: 初始化四个 DM3520 底盘电机对象
* @param:       void
* @retval:      void
* @details:     四个底盘电机均使用 FDCAN1 速度模式，初始化速度给定为 0。
************************************************************************
**/
void dm_motor_init(void)
{
	motor_uv_valid_mask = 0U;
	motor_undervoltage_latched_mask = 0U;
	motor_feedback_seen_mask = 0U;
	motor_register_feedback_pending = 0U;

	for (uint8_t i = 0U; i < num; i++)
	{
		motor_register_response_rid[i] = DM_REGISTER_RESPONSE_NONE;
		motor_last_feedback_tick[i] = 0U;
	}

	motor_cfg(&motor[Motor1], 0x01, 0x00, spd_mode);
	motor_cfg(&motor[Motor2], 0x02, 0x00, spd_mode);
	motor_cfg(&motor[Motor3], 0x03, 0x00, spd_mode);
	motor_cfg(&motor[Motor4], 0x04, 0x00, spd_mode);
}

/**
 * @brief dm_motor_take_register_feedback：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
bool dm_motor_take_register_feedback(dm_motor_register_feedback_t *feedback)
{
	uint32_t primask;

	if (feedback == NULL)
		return false;

	primask = __get_PRIMASK();
	__disable_irq();
	if (motor_register_feedback_pending == 0U)
	{
		if (primask == 0U)
			__enable_irq();
		return false;
	}

	*feedback = motor_register_feedback;
	motor_register_feedback_pending = 0U;
	if (primask == 0U)
		__enable_irq();
	return true;
}

/**
 * @brief dm_motor_clear_register_feedback：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
void dm_motor_clear_register_feedback(void)
{
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	motor_register_feedback_pending = 0U;
	if (primask == 0U)
		__enable_irq();
}

/**
 * @brief dm_motor_set_uv_protection：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
bool dm_motor_set_uv_protection(motor_t *m, float voltage_v)
{
	float_type_u value;
	float error;
	int16_t index;
	uint8_t mask;

	if ((m == NULL) || (voltage_v < DM_UV_MIN_ALLOWED_V) ||
	    (voltage_v > DM_UV_MAX_ALLOWED_V))
		return false;

	index = motor_array_index(m);
	if ((index < Motor1) || (index > Motor4))
		return false;

	mask = (uint8_t)(1U << (uint8_t)index);
	motor_uv_valid_mask &= (uint8_t)~mask;
	value.f_val = voltage_v;

	/* 只写 RAM；DM3520 掉电后恢复原值，本函数禁止保存到 Flash。 */
	write_motor_data(m->id, RID_UV_VALUE,
	                 value.b_val[0], value.b_val[1],
	                 value.b_val[2], value.b_val[3]);
	HAL_Delay(5U);

	/* 清除写响应标记，再主动读取一次，以读回值作为最终校验依据。 */
	motor_register_response_rid[index] = DM_REGISTER_RESPONSE_NONE;
	read_motor_data(m->id, RID_UV_VALUE);
	if (!wait_motor_register_response(m, RID_UV_VALUE,
	                                  DM_REGISTER_RESPONSE_TIMEOUT_MS))
		return false;

	error = m->tmp.UV_Value - voltage_v;
	if (error < 0.0f)
		error = -error;
	if (error > DM_UV_VERIFY_TOLERANCE_V)
		return false;

	motor_uv_valid_mask |= mask;
	return true;
}

/**
 * @brief dm_motor_get_uv_valid_mask：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t dm_motor_get_uv_valid_mask(void)
{
	return motor_uv_valid_mask;
}

/**
 * @brief dm_motor_get_undervoltage_latched_mask：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 本函数是模块对外入口；参数单位、有效范围、超时处理和硬件副作用在函数体关键分支处标明。
 */
uint8_t dm_motor_get_undervoltage_latched_mask(void)
{
	return motor_undervoltage_latched_mask;
}

/**
 * @brief dm_motor_get_feedback_fresh_mask：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
uint8_t dm_motor_get_feedback_fresh_mask(uint32_t now_ms, uint32_t timeout_ms)
{
	uint8_t fresh_mask = 0U;

	for (uint8_t index = Motor1; index <= Motor4; index++)
	{
		uint8_t motor_bit = (uint8_t)(1U << index);
		if (((motor_feedback_seen_mask & motor_bit) != 0U) &&
		    ((now_ms - motor_last_feedback_tick[index]) <= timeout_ms))
		{
			fresh_mask |= motor_bit;
		}
	}

	return fresh_mask;
}

bool dm_motor_get_sample_tick(uint8_t index, uint32_t *tick_ms)
{
    if (tick_ms == NULL || index >= num ||
        (motor_feedback_seen_mask & (1U << index)) == 0U) return false;
    *tick_ms = motor_last_feedback_tick[index];
    return true;
}

/**
 * @brief dm_motor_configure_speed_limits：达妙电机对象、反馈和诊断管理层中的专用函数。
 * @details 对外行为以对应头文件声明为准；参数单位、边界条件和硬件副作用在函数体关键分支处继续说明。
 */
bool dm_motor_configure_speed_limits(motor_t *m)
{
	/*
	 * DM-S2325/DM-S3519 均使用 DM3520 驱动器：
	 * 手册中的 MAX_SPD(0x06) 是驱动器最大速度，VMAX(0x16) 是速度映射范围。
	 * 本工程只读取 MAX_SPD 保存到 motor->tmp.MAX_SPD 供诊断，不用它限速，
	 * 也不在启动时写入它。VMAX 只用于反馈解码，底盘控制限幅由
	 * chassis_motor.c 按车型独立处理。
	 */
	if (m == NULL) {
		return false;
	}

	m->tmp.VMAX = DM_FEEDBACK_VMAX_RAD_S;
	/* 读取驱动器当前 MAX_SPD；返回值只保存，不参与控制。 */
	read_motor_data(m->id, RID_MAX_SPD);
	return true;
}

/**
************************************************************************
* @brief:       read_all_motor_data: 读取电机寄存器参数
* @param:       motor: 电机结构体指针
* @retval:      void
* @details:     按 read_flag 顺序读取达妙电机寄存器，用于同步电机配置参数。
************************************************************************
**/
void read_all_motor_data(motor_t *motor)
{
    switch (motor->tmp.read_flag)
    {
		case 1:  read_motor_data(motor->id, RID_UV_VALUE);  break; // UV_Value
		case 2:  read_motor_data(motor->id, RID_KT_VALUE);  break; // KT_Value
		case 3:  read_motor_data(motor->id, RID_OT_VALUE);  break; // OT_Value
		case 4:  read_motor_data(motor->id, RID_OC_VALUE);  break; // OC_Value
		case 5:  read_motor_data(motor->id, RID_ACC);       break; // ACC
		case 6:  read_motor_data(motor->id, RID_DEC);       break; // DEC
		case 7:  read_motor_data(motor->id, RID_MAX_SPD);   break; // MAX_SPD
		case 8:  read_motor_data(motor->id, RID_MST_ID);    break; // MST_ID
		case 9:  read_motor_data(motor->id, RID_ESC_ID);    break; // ESC_ID
		case 10: read_motor_data(motor->id, RID_TIMEOUT);   break; // TIMEOUT
		case 11: read_motor_data(motor->id, RID_CMODE);     break; // CTRL_MODE
		case 12: read_motor_data(motor->id, RID_DAMP);      break; // Damp
		case 13: read_motor_data(motor->id, RID_INERTIA);   break; // Inertia
		case 14: read_motor_data(motor->id, RID_HW_VER);    break; // Rsv1
		case 15: read_motor_data(motor->id, RID_SW_VER);    break; // sw_ver
		case 16: read_motor_data(motor->id, RID_SN);        break; // Rsv2
		case 17: read_motor_data(motor->id, RID_NPP);       break; // NPP
		case 18: read_motor_data(motor->id, RID_RS);        break; // Rs
		case 19: read_motor_data(motor->id, RID_LS);        break; // Ls
		case 20: read_motor_data(motor->id, RID_FLUX);      break; // Flux
		case 21: read_motor_data(motor->id, RID_GR);        break; // Gr
		case 22: read_motor_data(motor->id, RID_PMAX);      break; // PMAX
		case 23: read_motor_data(motor->id, RID_VMAX);      break; // VMAX
		case 24: read_motor_data(motor->id, RID_TMAX);      break; // TMAX
		case 25: read_motor_data(motor->id, RID_I_BW);      break; // I_BW
		case 26: read_motor_data(motor->id, RID_KP_ASR);    break; // KP_ASR
		case 27: read_motor_data(motor->id, RID_KI_ASR);    break; // KI_ASR
		case 28: read_motor_data(motor->id, RID_KP_APR);    break; // KP_APR
		case 29: read_motor_data(motor->id, RID_KI_APR);    break; // KI_APR
		case 30: read_motor_data(motor->id, RID_OV_VALUE);  break; // OV_Value
		case 31: read_motor_data(motor->id, RID_GREF);      break; // GREF
		case 32: read_motor_data(motor->id, RID_DETA);      break; // Deta
		case 33: read_motor_data(motor->id, RID_V_BW);      break; // V_BW
		case 34: read_motor_data(motor->id, RID_IQ_CL);     break; // IQ_c1
		case 35: read_motor_data(motor->id, RID_VL_CL);     break; // VL_c1
		case 36: read_motor_data(motor->id, RID_CAN_BR);    break; // can_br
		case 37: read_motor_data(motor->id, RID_SUB_VER);   break; // sub_ver
		case 38: read_motor_data(motor->id, RID_U_OFF);     break; // u_off
		case 39: read_motor_data(motor->id, RID_V_OFF);     break; // v_off
		case 40: read_motor_data(motor->id, RID_K1);        break; // k1
		case 41: read_motor_data(motor->id, RID_K2);        break; // k2
		case 42: read_motor_data(motor->id, RID_M_OFF);     break; // m_off
		case 43: read_motor_data(motor->id, RID_DIR);       break; // dir
		case 44: read_motor_data(motor->id, RID_P_M);       break; // pm
		case 45: read_motor_data(motor->id, RID_X_OUT);     break; // xout
    }
}

/**
************************************************************************
* @brief:       receive_motor_data: 解析电机寄存器返回数据
* @param:       motor: 电机结构体指针
* @param:       data:  FDCAN 接收数据
* @retval:      void
* @details:     根据寄存器 ID 保存对应参数，并推进下一项读取标志。
************************************************************************
**/
void receive_motor_data(motor_t *motor, uint8_t *data)
{
	float_type_u y;
	
	if(data[2] == 0x33)
	{
		uint16_t rid_value = data[3];
		y.b_val[0] = data[4];
		y.b_val[1] = data[5];
		y.b_val[2] = data[6];
		y.b_val[3] = data[7];
		
		switch (rid_value)
		{
			case RID_UV_VALUE: motor->tmp.UV_Value = y.f_val; motor->tmp.read_flag =  2; break;
			case RID_KT_VALUE: motor->tmp.KT_Value = y.f_val; motor->tmp.read_flag =  3; break;
			case RID_OT_VALUE: motor->tmp.OT_Value = y.f_val; motor->tmp.read_flag =  4; break;
			case RID_OC_VALUE: motor->tmp.OC_Value = y.f_val; motor->tmp.read_flag =  5; break;
			case RID_ACC:      motor->tmp.ACC      = y.f_val; motor->tmp.read_flag =  6; break;
			case RID_DEC:      motor->tmp.DEC      = y.f_val; motor->tmp.read_flag =  7; break;
			case RID_MAX_SPD:  motor->tmp.MAX_SPD  = y.f_val; motor->tmp.read_flag =  8; break;
			case RID_MST_ID:   motor->tmp.MST_ID   = y.u_val; motor->tmp.read_flag =  9; break;
			case RID_ESC_ID:   motor->tmp.ESC_ID   = y.u_val; motor->tmp.read_flag = 10; break;
			case RID_TIMEOUT:  motor->tmp.TIMEOUT  = y.u_val; motor->tmp.read_flag = 11; break;
			case RID_CMODE:    motor->tmp.cmode    = y.u_val; motor->tmp.read_flag = 12; break;
			case RID_DAMP:     motor->tmp.Damp     = y.f_val; motor->tmp.read_flag = 13; break;
			case RID_INERTIA:  motor->tmp.Inertia  = y.f_val; motor->tmp.read_flag = 14; break;
			case RID_HW_VER:   motor->tmp.hw_ver   = y.u_val; motor->tmp.read_flag = 15; break;
			case RID_SW_VER:   motor->tmp.sw_ver   = y.u_val; motor->tmp.read_flag = 16; break;
			case RID_SN:       motor->tmp.SN       = y.u_val; motor->tmp.read_flag = 17; break;
			case RID_NPP:      motor->tmp.NPP      = y.u_val; motor->tmp.read_flag = 18; break;
			case RID_RS:       motor->tmp.Rs       = y.f_val; motor->tmp.read_flag = 19; break;
			case RID_LS:       motor->tmp.Ls       = y.f_val; motor->tmp.read_flag = 20; break;
			case RID_FLUX:     motor->tmp.Flux     = y.f_val; motor->tmp.read_flag = 21; break;
			case RID_GR:       motor->tmp.Gr       = y.f_val; motor->tmp.read_flag = 22; break;
			case RID_PMAX:     motor->tmp.PMAX     = y.f_val; motor->tmp.read_flag = 23; break;
			case RID_VMAX:     motor->tmp.VMAX     = y.f_val; motor->tmp.read_flag = 24; break;
			case RID_TMAX:     motor->tmp.TMAX     = y.f_val; motor->tmp.read_flag = 25; break;
			case RID_I_BW:     motor->tmp.I_BW     = y.f_val; motor->tmp.read_flag = 26; break;
			case RID_KP_ASR:   motor->tmp.KP_ASR   = y.f_val; motor->tmp.read_flag = 27; break;
			case RID_KI_ASR:   motor->tmp.KI_ASR   = y.f_val; motor->tmp.read_flag = 28; break;
			case RID_KP_APR:   motor->tmp.KP_APR   = y.f_val; motor->tmp.read_flag = 29; break;
			case RID_KI_APR:   motor->tmp.KI_APR   = y.f_val; motor->tmp.read_flag = 30; break;
			case RID_OV_VALUE: motor->tmp.OV_Value = y.f_val; motor->tmp.read_flag = 31; break;
			case RID_GREF:     motor->tmp.GREF     = y.f_val; motor->tmp.read_flag = 32; break;
			case RID_DETA:     motor->tmp.Deta     = y.f_val; motor->tmp.read_flag = 33; break;
			case RID_V_BW:     motor->tmp.V_BW     = y.f_val; motor->tmp.read_flag = 34; break;
			case RID_IQ_CL:    motor->tmp.IQ_cl    = y.f_val; motor->tmp.read_flag = 35; break;
			case RID_VL_CL:    motor->tmp.VL_cl    = y.f_val; motor->tmp.read_flag = 36; break;
			case RID_CAN_BR:   motor->tmp.can_br   = y.u_val; motor->tmp.read_flag = 37; break;
			case RID_SUB_VER:  motor->tmp.sub_ver  = y.u_val; motor->tmp.read_flag = 38; break;
			case RID_U_OFF:    motor->tmp.u_off    = y.f_val; motor->tmp.read_flag = 39; break;
			case RID_V_OFF:    motor->tmp.v_off    = y.f_val; motor->tmp.read_flag = 40; break;
			case RID_K1:       motor->tmp.k1       = y.f_val; motor->tmp.read_flag = 41; break;
			case RID_K2:       motor->tmp.k2       = y.f_val; motor->tmp.read_flag = 42; break;
			case RID_M_OFF:    motor->tmp.m_off    = y.f_val; motor->tmp.read_flag = 43; break;
			case RID_DIR:      motor->tmp.dir      = y.f_val; motor->tmp.read_flag = 44; break;
			case RID_P_M:      motor->tmp.p_m      = y.f_val; motor->tmp.read_flag = 45; break;
			case RID_X_OUT:    motor->tmp.x_out    = y.f_val; motor->tmp.read_flag = 0 ; break;
		}

		int16_t index = motor_array_index(motor);
		if (index >= 0)
		{
			motor_register_response_rid[index] = (uint8_t)rid_value;
			motor_register_feedback.motor_index = (uint8_t)index;
			motor_register_feedback.motor_id = motor->id;
			motor_register_feedback.rid = (uint8_t)rid_value;
			motor_register_feedback.value_type = dm_motor_register_value_type((uint8_t)rid_value);
			motor_register_feedback.value_raw = y.u_val;
			motor_register_feedback.tick_ms = HAL_GetTick();
			motor_register_feedback_pending = 1U;
		}
	}
}

/**
************************************************************************
* @brief:       fdcan1_rx_callback: FDCAN1 接收回调处理
* @param:       void
* @retval:      void
* @details:     达妙默认 master id 为 0，四电机通过反馈数据中的电机 ID 分发。
************************************************************************
**/
void fdcan1_rx_callback(void)
{
	uint16_t rec_id;
	uint8_t rx_data[8] = {0};
	motor_t *m;

	if (fdcanx_receive(&hfdcan1, &rec_id, rx_data) == 0)
		return;

	m = find_motor_by_rx_data(rec_id, rx_data);
	if (m == NULL)
		return;

	if (is_motor_register_data(m, rx_data))
		receive_motor_data(m, rx_data);
	else
	{
		dm_motor_fbdata(m, rx_data);
		int16_t index = motor_array_index(m);
		if ((index >= Motor1) && (index <= Motor4))
		{
			uint8_t motor_bit = (uint8_t)(1U << (uint8_t)index);
			motor_last_feedback_tick[index] = HAL_GetTick();
			motor_feedback_seen_mask |= motor_bit;
		}
		if (m->para.state == 0x09)
		{
			if ((index >= Motor1) && (index <= Motor4))
				motor_undervoltage_latched_mask |=
					(uint8_t)(1U << (uint8_t)index);
		}
	}
}
