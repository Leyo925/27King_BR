/*****************************************************************************
 * bsp_vesc_can.c —— VESC 电调驱动（只管 VESC 协议）
 *
 * 与 bsp_can 的分工（解耦关键）：
 *   bsp_can   ：FDCAN 原语 —— 过滤器/启动/唯一 HAL 收帧回调/发送。
 *   本文件    ：VESC 语义 —— 扩展 ID 编码、大端数据打包、状态报解包、
 *               按「总线号 + 电机 ID」分发到 Vesc_Motor_U8[]。
 *
 *   发送：BSP_CAN_SendExt(bus, (cmd<<8)|id, data8, 8)
 *   接收：本模块【自己不注册中断】。上行统一由 can_router（ser 层）
 *         注册为 bsp_can 的接收者，再把帧交给 VESC_Motor_RxDispatch()，
 *         由它按扩展 ID 找到电机句柄后调用 VESC_Motor_OnCanRx() 解析。
 *         初始化顺序：BSP_CAN_Init(bus) -> VESC_Motor_Struct_Init(...)
 *                     -> VESC_CAN_Router_Init(bus) + CAN_Router_VESC(...)
 *
 * 因此：
 *   · 不会与 C610 重复实现 HAL_FDCAN_RxFifo0Callback（那是全局符号，只能一份）；
 *   · 不会出现两个模块互相 GetRxMessage 抢帧导致丢反馈；
 *   · VESC 只认扩展帧，C610 的标准帧在 can_router 那一层就被过滤掉。
 *
 * 单位约定见 bsp_vesc_can.h 顶部注释（一律"入参 mA，编码一次"，禁止再 ×1000）。
 *****************************************************************************/
#include "bsp_vesc_can.h"

#include <stddef.h>   /* NULL */

/*
 * 4 个电调的电机数组，索引 1~4（索引 0 保留不用）
 */
VESC_Motor Vesc_Motor_U8[5];

/*
 * 发送调试计数（供调试器 Watch 窗口观察，索引 1~4 对应电机 FL/FR/RL/RR）
 */
volatile uint32_t vesc_tx_ok_cnt[5]    = {0};   /* 各电机发送成功次数 */
volatile uint32_t vesc_tx_fail_cnt[5]  = {0};   /* 各电机发送失败次数 */
volatile uint32_t vesc_tx_fail_code[5] = {0};   /* 各电机最近一次失败的错误码（SER_ERR_*） */

/*************************** 编解码（VESC 私有） ***************************/

/*
 * 大端序 int32 解码
 */
static int32_t vesc_decode_int32(const uint8_t *buf)
{
	uint32_t v = ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
	             ((uint32_t)buf[2] << 8)  |  (uint32_t)buf[3];
	return (int32_t)v;
}

/*
 * 大端序 int16 解码
 */
static int16_t vesc_decode_int16(const uint8_t *buf)
{
	return (int16_t)(((uint16_t)buf[0] << 8) | (uint16_t)buf[1]);
}

/*
 * 构造 VESC 扩展 ID（cmd<<8 | 电机ID）并以大端 32 位发送
 * @return SER_OK 表示成功写入 TxFIFO，SER_ERR_BUS 表示发送失败
 */
static int32_t vesc_send(bsp_can_bus_t bus, uint16_t id, uint16_t cmd, int32_t value)
{
	uint8_t  data[8] = {0};
	uint32_t ext_id;

	ext_id = ((uint32_t)cmd << 8) | (uint32_t)id;

	data[0] = (uint8_t)((value >> 24) & 0xFF);
	data[1] = (uint8_t)((value >> 16) & 0xFF);
	data[2] = (uint8_t)((value >> 8)  & 0xFF);
	data[3] = (uint8_t)(value & 0xFF);

	return BSP_CAN_SendExt(bus, ext_id, data, 8u);
}

/*************************** 接收解析（中断上下文） ***************************/

/**
 * @brief   VESC_Motor_OnCanRx：把一帧 VESC 反馈写入指定电机句柄
 * @param   m       目标电机
 * @param   ext_id  29 位扩展 ID（cmd<<8 | motor_id）
 * @param   data    数据区
 * @param   len     实测长度（VESC 反馈固定 8）
 * @return  SER_OK / SER_ERR_PARAM / SER_ERR_NOENT（ID 不匹配或非反馈报文）
 * @note    中断上下文：只做解析，不打印 / 不延时 / 不调 OS API。
 */
int32_t VESC_Motor_OnCanRx(VESC_Motor *m, uint32_t ext_id,
                           const uint8_t *data, uint8_t len)
{
	uint8_t ctrl_id;
	uint8_t packet;

	if ((m == NULL) || (data == NULL) || (len < 8u)) { return SER_ERR_PARAM; }

	ctrl_id = (uint8_t)(ext_id & 0xFFu);          /* bit7~0  ：电调 ID  */
	packet  = (uint8_t)((ext_id >> 8) & 0xFFu);   /* bit15~8 ：指令枚举 */

	if (ctrl_id != (uint8_t)m->Basic_Parameters.ID) { return SER_ERR_NOENT; }

	switch (packet)
	{
		case CAN_PACKET_STATUS:   /* 转速 / 电流 / 占空比 */
		{
			/* 数据布局（VESC COMM_GET_VALUES，大端序）：
			 *  data[0..3] : 电转速 ERPM（int32，可直接为负）
			 *  data[4..5] : 总电流（int16，原始值 ×10，除以 10 得 A）
			 *  data[6..7] : 占空比（int16，原始值 ×1000，除以 1000 得 -1~1）
			 */
			m->RxData.ERpm = (float)vesc_decode_int32(&data[0]);            // 电转速（ERPM）
			m->RxData.Rpm  = m->RxData.ERpm / VESC_PAIRS_OF_POLES;          // 机械转速 = 电转速 / 极对数
			m->RxData.Total_Current = vesc_decode_int16(&data[4]) / 10.0f;  // 总电流（A）
			m->RxData.Duty = vesc_decode_int16(&data[6]) / 1000.0f;         // 占空比（-1 ~ 1）
			break;
		}
		case CAN_PACKET_STATUS_2:  /* 安时消耗 / 回收：暂不解析 */
		case CAN_PACKET_STATUS_3:  /* 瓦时消耗 / 回收：暂不解析 */
		case CAN_PACKET_STATUS_5:  /* 电压 / 里程计：暂不解析 */
			break;

		case CAN_PACKET_STATUS_4:  /* PID 位置（温度 / 输入电流暂不解析） */
		{
			/* 数据布局（大端序）：
			 *  data[0..1] : MOSFET 温度（原始值 ×10，0.1℃）
			 *  data[2..3] : 电机温度（原始值 ×10，0.1℃）
			 *  data[4..5] : 输入电流（原始值 ×10，0.1A）
			 *  data[6..7] : PID 位置（原始值 ×50，即角度×50，除以 50 得度）
			 */
			// 先保存上一次位置，用于跨零判断
			m->RxData.PID_Position_Last = m->RxData.PID_Position_Now;
			// 解析当前 PID 位置（°）
			m->RxData.PID_Position_Now  = vesc_decode_int16(&data[6]) / 50.0f;

			/* 处理 360° 跨零，累计圈数：
			 * 位置从 >180 跳到 <-180（如 270°→90°）视为正转一圈；反之反转一圈 */
			if (m->RxData.PID_Position_Now - m->RxData.PID_Position_Last < -180.0f)
			{
				m->RxData.Cnt++;       // 正向跨零，圈数 +1
			}
			else if (m->RxData.PID_Position_Now - m->RxData.PID_Position_Last > 180.0f)
			{
				m->RxData.Cnt--;       // 反向跨零，圈数 -1
			}
			// 累计总角度 = 圈数 × 360° + 当前角度
			m->RxData.Total_Position = m->RxData.Cnt * 360.0f + m->RxData.PID_Position_Now;
			break;
		}

		default:
			/* 不是反馈报文（也可能是本机刚发出的指令被回环收到），忽略 */
			return SER_ERR_NOENT;
	}

	return SER_OK;
}

/**
 * @brief   VESC_Motor_RxDispatch：在一组电机里按扩展 ID 找目标并解析
 * @note    用于多电机组 / 自测；正常流程走内部 vesc_rx_cb（按总线+ID 查表）。
 */
int32_t VESC_Motor_RxDispatch(VESC_Motor *motors, uint8_t count, uint32_t ext_id,
                              const uint8_t *data, uint8_t len)
{
	uint8_t ctrl_id;
	uint8_t i;

	if ((motors == NULL) || (data == NULL) || (len < 8u)) { return SER_ERR_PARAM; }

	ctrl_id = (uint8_t)(ext_id & 0xFFu);
	for (i = 0u; i < count; i++)
	{
		if ((uint8_t)motors[i].Basic_Parameters.ID == ctrl_id)
		{
			return VESC_Motor_OnCanRx(&motors[i], ext_id, data, len);
		}
	}
	return SER_ERR_NOENT;   /* 没有匹配的电调 ID */
}

/*************************** 初始化 ***************************/

/**
 * @brief   VESC_Motor_Struct_Init：电机结构体初始化
 * @param   vesc_motor: 目标电机结构体指针
 * @param   bus: 绑定的 CAN 总线编号
 * @param   id: 电机 CAN 通信 ID
 */
void VESC_Motor_Struct_Init(VESC_Motor *vesc_motor, bsp_can_bus_t bus, uint16_t id)
{
	if (vesc_motor == NULL) { return; }

	vesc_motor->Basic_Parameters.bus = bus;
	vesc_motor->Basic_Parameters.ID  = id;

	// 关联控制函数指针
	vesc_motor->SetDuty         = VESC_Set_Duty_Struct;
	vesc_motor->SetCurrent      = VESC_Set_Current_Struct;
	vesc_motor->SetCurrentBrake = VESC_Set_Current_Brake_Struct;
	vesc_motor->SetRpm          = VESC_Set_Rpm_Struct;
	vesc_motor->SetPos          = VESC_Set_Pos_Struct;
	vesc_motor->SetHandbrake    = VESC_Set_Handbrake_Struct;
}

/**
 * @brief   VESC_Motors_Init：一键初始化 4 个电机到数组
 * @param   bus: 绑定的 CAN 总线编号
 * @note    数组索引 1~4 对应轮子位置 FL/FR/RL/RR，ID 来自 bsp_vesc_can.h 宏定义：
 *            索引 1 = 前左 FL（ID 121）
 *            索引 2 = 前右 FR（ID 91）
 *            索引 3 = 后左 RL（ID 80）
 *            索引 4 = 后右 RR（ID 103）
 *          调用前需先 VESC_Can_Init(bus) 完成接收注册。
 */
void VESC_Motors_Init(bsp_can_bus_t bus)
{
	VESC_Motor_Struct_Init(&Vesc_Motor_U8[1], bus, VESC_ID_FL);  // 前左
	VESC_Motor_Struct_Init(&Vesc_Motor_U8[2], bus, VESC_ID_FR);  // 前右
	VESC_Motor_Struct_Init(&Vesc_Motor_U8[3], bus, VESC_ID_RL);  // 后左
	VESC_Motor_Struct_Init(&Vesc_Motor_U8[4], bus, VESC_ID_RR);  // 后右
}

/*************************** 控制 ***************************/

/**
 * @brief   VESC_Set_Rpm_Struct：设置转速（结构体封装）
 * @param   vesc_motor: 目标电机结构体指针
 * @param   rpm: 目标机械转速（RPM），内部转换为电角速度
 * @return  SER_OK / SER_ERR_PARAM / SER_ERR_BUS
 */
int32_t VESC_Set_Rpm_Struct(VESC_Motor *vesc_motor, int32_t rpm)
{
	int32_t erpm;
	int32_t st;
	int idx;

	if (vesc_motor == NULL) { return SER_ERR_PARAM; }

	erpm = rpm * VESC_PAIRS_OF_POLES;
	st   = vesc_send(vesc_motor->Basic_Parameters.bus,
	                 vesc_motor->Basic_Parameters.ID,
	                 CAN_PACKET_SET_RPM, erpm);

	/* 按电机记录发送结果，便于调试器观察 */
	idx = (int)(vesc_motor - &Vesc_Motor_U8[0]);
	if (idx >= 1 && idx <= 4)
	{
		if (st == SER_OK)
		{
			vesc_tx_ok_cnt[idx]++;
		}
		else
		{
			vesc_tx_fail_cnt[idx]++;
			vesc_tx_fail_code[idx] = (uint32_t)st;
		}
	}
	return st;
}

/**
 * @brief   VESC_Set_Duty_Struct：占空比开环控制
 * @param   duty  -1.0 ~ 1.0，内部 ×100000 编码（VESC 固件约定）
 * @note    只建议在调试 / 参数辨识时使用，正常底盘控制走 SetRpm。
 */
int32_t VESC_Set_Duty_Struct(VESC_Motor *vesc_motor, float duty)
{
	if (vesc_motor == NULL) { return SER_ERR_PARAM; }

	if (duty >  1.0f) { duty =  1.0f; }
	if (duty < -1.0f) { duty = -1.0f; }

	return vesc_send(vesc_motor->Basic_Parameters.bus,
	                 vesc_motor->Basic_Parameters.ID,
	                 CAN_PACKET_SET_DUTY, (int32_t)(duty * 100000.0f));
}

/**
 * @brief   VESC_Set_Current_Struct：设置电流（结构体封装）
 * @param   current: 目标电流（mA），VESC 内部做电流闭环
 * @note    VESC CAN 协议 COMM_SET_CURRENT 的单位即 mA，直接发送，不要再 ×1000。
 */
int32_t VESC_Set_Current_Struct(VESC_Motor *vesc_motor, int32_t current)
{
	if (vesc_motor == NULL) { return SER_ERR_PARAM; }

	return vesc_send(vesc_motor->Basic_Parameters.bus,
	                 vesc_motor->Basic_Parameters.ID,
	                 CAN_PACKET_SET_CURRENT, current);
}

/**
 * @brief   VESC_Set_Current_Brake_Struct：设置制动电流
 * @param   current: 制动电流（mA），同样直接按 mA 编码
 */
int32_t VESC_Set_Current_Brake_Struct(VESC_Motor *vesc_motor, int32_t current)
{
	if (vesc_motor == NULL) { return SER_ERR_PARAM; }

	return vesc_send(vesc_motor->Basic_Parameters.bus,
	                 vesc_motor->Basic_Parameters.ID,
	                 CAN_PACKET_SET_CURRENT_BRAKE, current);
}

/**
 * @brief   VESC_Set_Pos_Struct：位置控制
 * @param   pos  目标位置，单位 1e-6 度（VESC 内部 /1000000 转成度）
 * @note    例如想转 360°：pos = 360 * 1000000。
 */
int32_t VESC_Set_Pos_Struct(VESC_Motor *vesc_motor, int32_t pos)
{
	if (vesc_motor == NULL) { return SER_ERR_PARAM; }

	return vesc_send(vesc_motor->Basic_Parameters.bus,
	                 vesc_motor->Basic_Parameters.ID,
	                 CAN_PACKET_SET_POS, pos);
}

/**
 * @brief   设置手刹电流（COMM_SET_CURRENT_HANDBRAKE），用于停稳后锁死防溜
 * @param   vesc_motor 电机结构体指针
 * @param   current    手刹电流（mA），固定电流锁死电机
 */
int32_t VESC_Set_Handbrake_Struct(VESC_Motor *vesc_motor, int32_t current)
{
	if (vesc_motor == NULL) { return SER_ERR_PARAM; }

	return vesc_send(vesc_motor->Basic_Parameters.bus,
	                 vesc_motor->Basic_Parameters.ID,
	                 CAN_PACKET_SET_CURRENT_HANDBRAKE, current);
}

/**
 * @brief   VESC 专用底层发送：直接给扩展 ID 与数据
 * @param   bus     总线编号
 * @param   ext_id  29 位扩展 ID（cmd<<8 | motor_id）
 * @param   data    数据区
 * @param   len     数据长度（<= 8）
 * @return  SER_OK / SER_ERR_PARAM / SER_ERR_BUS
 */
int32_t vesc_can_send(bsp_can_bus_t bus, uint32_t ext_id,
                      const uint8_t *data, uint8_t len)
{
	return BSP_CAN_SendExt(bus, ext_id, data, len);
}
