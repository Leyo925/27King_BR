#ifndef __BSP_STRUCTER_H
#define __BSP_STRUCTER_H
#include <stdint.h>
#include "bsp_can.h"   /* bsp_can_bus_t：VESC 只认总线编号，不碰 FDCAN 句柄 */

/*
*********************************************************************
VESC 电调的结构体定义
本文件只放 VESC 相关的数据结构，供 bsp_vesc_can.c 使用。
*********************************************************************
*/

/**
 * @brief VESC 接收数据（运行状态）
 * @note  存放 VESC 通过 CAN 上报的反馈，由 bsp_vesc_can.c 的接收回调解析填充。
 *        - ERpm/Rpm/Duty/Total_Current 来自状态报文 CAN_PACKET_STATUS(9)
 *        - PID_Position_Now/Total_Position/Cnt 来自状态报文 CAN_PACKET_STATUS_4(16)
 */
typedef struct
{
	float ERpm;              // 电角速度（电转速，ERPM）
	float Rpm;               // 机械转速（RPM = ERpm / 极对数）
	float Total_Current;     // 总电流（A）
	float Duty;              // 占空比（-1 ~ 1，正负表示方向）
	float PID_Position_Now;  // 当前 PID 位置（°，0~360）
	float PID_Position_Last; // 上一次 PID 位置（用于跨零判断）
	int   Cnt;               // 圈数计数（跨零累积，正转为 +1）
	float Total_Position;    // 累计位置（° = 圈数×360 + 当前角度）
} VESC_RxData;

/**
 * @brief VESC 基础参数（CAN 总线和电机 ID）
 * @note  初始化时由 VESC_Motor_Struct_Init() 填充，之后只读。
 *        只保存总线编号，不保存 HAL 句柄 —— 换 CAN 外设时不用改上层代码。
 */
typedef struct
{
	bsp_can_bus_t bus;          // 关联的 CAN 总线编号（BSP_CAN_BUS_1 / BSP_CAN_BUS_2）
	uint16_t ID;                // 电机的 CAN 通信 ID（唯一标识，用于收发匹配）
} VESC_Basic_Parameters;

/**
 * @brief VESC 电机结构体（整合数据和控制接口）
 * @note  面向对象风格：每个电机实例包含自己的数据和操作函数。
 *        初始化后可通过 motor.SetRpm(&motor, rpm) 方式调用。
 */
struct VESC_Motor;

typedef struct VESC_Motor
{
	VESC_RxData RxData;                    // 接收数据（运行状态）
	VESC_Basic_Parameters Basic_Parameters; // 基础参数（CAN 配置）

	// 函数指针：电机控制接口（由初始化函数关联具体实现）
	// 统一返回 SER_OK / SER_ERR_BUS，便于上层判断总线是否堵塞 / 未启动
	int32_t (*SetDuty)        (struct VESC_Motor *motor, float duty);          // 占空比开环（-1.0 ~ 1.0）
	int32_t (*SetCurrent)     (struct VESC_Motor *motor, int32_t current);     // 电流环（mA）
	int32_t (*SetCurrentBrake)(struct VESC_Motor *motor, int32_t current);     // 制动电流（mA）
	int32_t (*SetRpm)         (struct VESC_Motor *motor, int32_t rpm);         // 转速环（机械 RPM）
	int32_t (*SetPos)         (struct VESC_Motor *motor, int32_t pos);         // 位置环（1e-6 度）
	int32_t (*SetHandbrake)   (struct VESC_Motor *motor, int32_t current);     // 手刹锁死（mA，停稳防溜）
} VESC_Motor;

/* ==================== 时间结构体 ==================== */
/* 由 DWT_SysTimeUpdate() 刷新，s/ms/us 分别表示秒/毫秒/微秒。
 * 例如 SysTime.s=12, SysTime.ms=345, SysTime.us=678 表示 12.345678 秒。 */
typedef struct {
    uint64_t s;   /* 秒 */
    uint32_t ms;  /* 毫秒（0~999） */
    uint32_t us;  /* 微秒（0~999） */
} DWT_Time_t;

#endif
