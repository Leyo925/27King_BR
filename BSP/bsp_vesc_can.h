#ifndef __BSP_VESC_CAN_H
#define __BSP_VESC_CAN_H

#include <stdint.h>
#include "bsp_can.h"       /* 通用 CAN 原语：发送 / 注册接收 / 总线号 */
#include "bsp_structer.h"  /* VESC_Motor / VESC_RxData */

/*
*********************************************************************
VESC 电调驱动（FDCAN 版）—— 只负责 VESC 协议，不碰 HAL 回调
*********************************************************************

职责边界：
  · 本模块只做 VESC 的"帧编解码 + 电机对象分发"：
        扩展 ID = (cmd << 8) | motor_id，数据大端 32 位。
  · 底层收发与 HAL_FDCAN_RxFifo0Callback 全部由 bsp_can.c 持有：
        发送  -> BSP_CAN_SendExt()
        接收  -> 本模块不注册中断，由 can_router（ser 层）注册并调用
                 VESC_Motor_RxDispatch() -> VESC_Motor_OnCanRx()
    因此本模块不 include fdcan.h，也不导出任何 FDCAN_HandleTypeDef 参数。

使用步骤：
1. main() 里已调用 MX_FDCAN2_Init()（时钟 / GPIO / 位时序）。
2. 任务初始化时（只需一次）：
       VESC_Motors_Init(BSP_CAN_BUS_2);                       // 绑定 4 个电机 ID
       VESC_CAN_Router_Init(BSP_CAN_BUS_2);                   // 启动总线 + 注册上行
       CAN_Router_VESC(&Vesc_Motor_U8[1], 4u);                // 绑定反馈句柄
3. 控制（需要在控制循环中持续发送）：
       Vesc_Motor_U8[1].SetRpm(&Vesc_Motor_U8[1], 1000);
4. 反馈：中断里解析到 motor->RxData（Rpm / Total_Current / Duty / PID 位置）。

单位约定（与 VESC 固件 commands.c 一致，勿凭感觉改）：
    SET_DUTY            : 占空比 ×100000，入参 -1.0~1.0
    SET_CURRENT         : 电流 ×1000，入参即 mA
    SET_CURRENT_BRAKE   : 电流 ×1000，入参即 mA
    SET_RPM             : ERPM，入参机械 RPM，内部 ×极对数
    SET_POS             : 位置 ×1000000，入参单位 1e-6 度
    SET_CURRENT_HANDBRAKE: 电流 ×1000，入参即 mA
  ★ 网上不少例程把 mA 再 ×1000（当成"μA"）是错的，会让 VESC 收到
    1000 倍电流指令；本模块一律"入参 mA，编码一次"。

注意：
- VESC 全部走【扩展帧】；本模块的回调会直接丢弃标准帧，
  所以与大疆 C610 共线时不会误解析对方的帧。
- 极对数 VESC_PAIRS_OF_POLES 需要按实际电机修改。
*********************************************************************
*/

/*
 * 电机极对数：机械转速 = 电转速 / 极对数
 * 作用：发送时把机械 RPM 换算成电角速度 ERPM；接收时把 ERPM 换回机械 RPM。
 */
#define VESC_PAIRS_OF_POLES   21

/*
 * 四个电调的 CAN ID（对应四个轮子位置，俯视车头朝上）。
 * 每个 ID 在 VESC Tool 里配置，需与电调实际设置一致。
 */
#define VESC_ID_FL   91    /* 前左 */
#define VESC_ID_FR   80     /* 前右 */
#define VESC_ID_RL   121    /* 后左 */
#define VESC_ID_RR   103   /* 后右 */

/*
 * VESC CAN 指令枚举（与 VESC 固件 CAN_PACKET_ID 严格一致）。
 * 指令会放到扩展 ID 的高 8 位（bit[15:8]），低 8 位是电机 ID。
 * ★ 序号不能自行简化：漏掉中间的枚举会让后面的值整体错位，
 *   例如把 HANDBRAKE 写成 5 就变成了 FILL_RX_BUFFER（手刹失效、停稳溜坡）。
 */
typedef enum
{
	CAN_PACKET_SET_DUTY = 0,                  // 设置占空比（-1.0~1.0，开环）
	CAN_PACKET_SET_CURRENT = 1,               // 设置电机目标电流
	CAN_PACKET_SET_CURRENT_BRAKE = 2,         // 设置制动电流
	CAN_PACKET_SET_RPM = 3,                   // 设置目标转速
	CAN_PACKET_SET_POS = 4,                   // 设置目标位置
	CAN_PACKET_FILL_RX_BUFFER = 5,            // 填充接收缓冲
	CAN_PACKET_FILL_RX_BUFFER_LONG = 6,       // 填充接收缓冲（长）
	CAN_PACKET_PROCESS_RX_BUFFER = 7,         // 处理接收缓冲
	CAN_PACKET_PROCESS_SHORT_BUFFER = 8,      // 处理短缓冲
	CAN_PACKET_STATUS = 9,                    // 状态报文：转速 / 电流 / 占空比
	CAN_PACKET_SET_CURRENT_REL = 10,          // 相对电流
	CAN_PACKET_SET_CURRENT_BRAKE_REL = 11,    // 相对制动电流
	CAN_PACKET_SET_CURRENT_HANDBRAKE = 12,    // 手刹电流（锁死电机）
	CAN_PACKET_SET_CURRENT_HANDBRAKE_REL = 13,// 相对手刹电流
	CAN_PACKET_STATUS_2 = 14,                 // 安时消耗 / 回收
	CAN_PACKET_STATUS_3 = 15,                 // 瓦时消耗 / 回收
	CAN_PACKET_STATUS_4 = 16,                 // 温度 / 输入电流 / PID 位置
	CAN_PACKET_PING = 17,
	CAN_PACKET_PONG = 18,
	CAN_PACKET_STATUS_5 = 27                  // 电压 / 里程计
} CAN_PACKET_ID;

/*
 * 外部电机数组：索引 1~4 对应 4 个电调（索引 0 保留未使用）。
 * 接收回调按「总线号 + 电机 ID」自动查表分发。
 */
extern VESC_Motor Vesc_Motor_U8[5];

/*
 * 初始化：绑定总线编号和电机 ID，并关联全部控制函数指针。
 * 单个电机实例调用一次。
 */
void VESC_Motor_Struct_Init(VESC_Motor *vesc_motor, bsp_can_bus_t bus, uint16_t id);

/*
 * 一键初始化 4 个电机到 Vesc_Motor_U8[1..4]，按 FL/FR/RL/RR 顺序绑定 ID。
 * 注意：只初始化句柄（总线号 / ID / 函数指针），不注册中断。
 *       上行注册请调用 can_router 的 VESC_CAN_Router_Init() + CAN_Router_VESC()。
 */
void VESC_Motors_Init(bsp_can_bus_t bus);

/*
 * 控制接口（全部返回 SER_OK / SER_ERR_BUS，可忽略返回值当 void 用）：
 *   SetRpm         机械转速 RPM，内部 ×极对数 转 ERPM
 *   SetDuty        占空比 -1.0 ~ 1.0（开环，只在调试/辨识时用）
 *   SetCurrent     电流 mA
 *   SetCurrentBrake 制动电流 mA
 *   SetPos         位置，单位 1e-6 度（VESC 内部 /1e6 转圈）
 *   SetHandbrake   手刹电流 mA，固定电流锁死防溜
 */
int32_t VESC_Set_Rpm_Struct(VESC_Motor *vesc_motor, int32_t rpm);
int32_t VESC_Set_Duty_Struct(VESC_Motor *vesc_motor, float duty);
int32_t VESC_Set_Current_Struct(VESC_Motor *vesc_motor, int32_t current);
int32_t VESC_Set_Current_Brake_Struct(VESC_Motor *vesc_motor, int32_t current);
int32_t VESC_Set_Pos_Struct(VESC_Motor *vesc_motor, int32_t pos);
int32_t VESC_Set_Handbrake_Struct(VESC_Motor *vesc_motor, int32_t current);

/*
 * 反馈解析（中断上下文调用，只解析不阻塞）：
 *   VESC_Motor_OnCanRx  把一帧 VESC 反馈写进指定电机句柄（会校验 ID）
 *   VESC_Motor_RxDispatch 在一组电机里按扩展 ID 低 8 位找目标，再转 OnCanRx
 * 正常流程由本模块内部回调自动完成；这两个接口用于扩展（多电机组 / 自测）。
 */
int32_t VESC_Motor_OnCanRx(VESC_Motor *m, uint32_t ext_id,
                           const uint8_t *data, uint8_t len);
int32_t VESC_Motor_RxDispatch(VESC_Motor *motors, uint8_t count, uint32_t ext_id,
                              const uint8_t *data, uint8_t len);

/*
 * VESC 专用底层发送：扩展 ID 直接下传，数据不足 8 字节由 bsp_can 补 0。
 * 需要发送本头文件未封装的命令（如 COMM_GET_VALUES 轮询）时可用。
 */
int32_t vesc_can_send(bsp_can_bus_t bus, uint32_t ext_id,
                      const uint8_t *data, uint8_t len);

#endif /* __BSP_VESC_CAN_H */
