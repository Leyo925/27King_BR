/*****************************************************************************
 * bsp_can.h —— FDCAN 板级原语接口（bsp 层）
 *
 * 分层位置：bsp —— 只做"外设原语"，不含任何电机协议语义，也不认识上层对象。
 *   允许依赖：HAL / CMSIS / common 公共头
 *   禁止依赖：FreeRTOS、ser 与 app 目录
 *
 * 【唯一的 HAL 回调归属地】
 *   HAL_FDCAN_RxFifo0Callback / HAL_FDCAN_ErrorStatusCallback 是 HAL 的 weak
 *   全局符号，整个工程只能有一份实现。所以：收帧统一在本层 GetRxMessage 取走，
 *   再按【总线编号】分发给各模块注册进来的回调 —— 谁也不会重复读 FIFO、
 *   不会互相吃掉对方的帧。
 *
 * 【使用者分工】
 *   · C610（大疆标准帧）：直接使用本层。BSP_CAN_Init + BSP_CAN_RegisterRx +
 *     BSP_CAN_SendStd，本层不掺任何 C610 语义。
 *   · VESC（扩展帧私有协议）：协议解析全部在 bsp_vesc_can.c，本层只提供
 *     "注册接收 + 扩展帧发送"原语，不出现任何 VESC 字段。
 *
 * 上行（中断 -> 上层）用【注册回调】：本层不知道 motors[] 在哪，
 *   由上层模块在初始化时把自己注册进来 —— 这是切断 "bsp 反向 extern app
 *   全局变量" 的关键。同一条总线允许注册多个接收者（如 C610 与 VESC 共线）。
 * 下行（发送）走 BSP_CAN_SendStd / BSP_CAN_SendExt。
 *
 * 注意：上层只认总线编号与本文件的 BSP_CAN_ID_*，【不暴露 FDCAN_HandleTypeDef*】，
 *   这样换 MCU / 换 CAN 外设时只需改 bsp_can.c。
 *****************************************************************************/
#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include <stdint.h>
#include "return_typedef.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 总线编号：1 = FDCAN1（PD0/PD1），2 = FDCAN2（PB12/PB13） */
typedef uint8_t bsp_can_bus_t;

#define BSP_CAN_BUS_1   0u
#define BSP_CAN_BUS_2   1u
#define BSP_CAN_BUS_NUM 2u

/* 每条总线最多可注册的接收者数量（C610 + VESC + 预留） */
#define BSP_CAN_RX_HANDLERS  4u

/* 帧格式标记：本层自定义的抽象，【与 HAL 的 FDCAN_*_ID 数值无关】，
 * 上层只用这两个宏做区分。 */
#define BSP_CAN_ID_STD  0u
#define BSP_CAN_ID_EXT  1u

/* 接收回调：在【中断上下文】被调用，实现必须轻量
 * （不得打印、不得延时、不得调用 OS API）。
 * 同一条总线上的每个已注册回调都会收到该总线的每一帧，
 * 各模块自行按 id_type / id 过滤（VESC 只认 EXT，C610 只认 STD）。 */
typedef void (*BSP_CAN_RxHandler)(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                                  const uint8_t *data, uint8_t len);

/* 初始化：配置过滤器（标准帧 + 扩展帧全收，按该外设实际配置的滤波器数量决定）、
 *         启动外设、使能 RX FIFO0 与 BUS-OFF 中断。
 * 与 CubeMX 生成的 MX_FDCAN1_Init()/MX_FDCAN2_Init() 配对：先初始化外设，再调本函数。
 * 幂等：同一总线重复调用直接返回 SER_OK，不会重复 Start。
 * 返回 SER_OK / SER_ERR_PARAM / SER_ERR_BUS */
int32_t BSP_CAN_Init(bsp_can_bus_t bus);

/* 注册 / 注销接收回调。
 * 注册：追加到该总线的回调表（同一函数重复注册视为成功，不重复占位）。
 * 注销：清空该总线的全部接收者。 */
int32_t BSP_CAN_RegisterRx(bsp_can_bus_t bus, BSP_CAN_RxHandler handler);
int32_t BSP_CAN_UnregisterRx(bsp_can_bus_t bus);

/* 发送：标准帧 / 扩展帧，经典 CAN、DLC<=8（长度不足补 0） */
int32_t BSP_CAN_SendStd(bsp_can_bus_t bus, uint32_t std_id,
                        const uint8_t *data, uint8_t len);
int32_t BSP_CAN_SendExt(bsp_can_bus_t bus, uint32_t ext_id,
                        const uint8_t *data, uint8_t len);

/* 收到并成功解析的帧总数（上电等待驱动板反馈时用它判断"是否已有通信"） */
uint32_t BSP_CAN_GetRxFrameCount(bsp_can_bus_t bus);

/* 总线是否处于 Bus-Off：1 = 已 Bus-Off（既发不出去也收不到）。
 * 上电握手要连续重发使能，而驱动板没起来时没人 ACK：每发一帧 TEC 就 +8，
 * 连续 32 帧左右会把 FDCAN 打进 Bus-Off；进去之后硬件自锁在 CCCR.INIT，
 * 不做恢复的话后面再怎么发都没用（表现还是"上电后电机一直没反应"）。 */
uint8_t BSP_CAN_IsBusOff(bsp_can_bus_t bus);

/* Bus-Off 恢复（不在 Bus-Off 时什么都不做，可反复调用）：
 * 置 CCCR.INIT 再清掉 —— 硬件随后等 129×11 个隐性位自动重新入网。
 * 过滤器 / 中断使能 / 消息 RAM 配置都不会被这一步清掉。
 * 返回 SER_OK / SER_ERR_PARAM */
int32_t BSP_CAN_RecoverIfBusOff(bsp_can_bus_t bus);

/* 最近一帧的 ID 与数据（调试观测用；data8 传 NULL 表示不要数据） */
void BSP_CAN_GetLastRx(bsp_can_bus_t bus, uint32_t *id, uint8_t *data8);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_CAN_H */
