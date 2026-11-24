/*****************************************************************************
 * can_router.h —— CAN 帧路由（ser/dev）
 *
 * 分层位置：ser/dev —— 把 bsp 的中断上行"翻译"成具体设备的分发。
 *   允许依赖：bsp（注册接收者）、ser/dev 的各驱动（M2006 / VESC）、common
 *   禁止依赖：任何 app 全局变量
 *
 * 上行链路（全工程只有 bsp_can 读 FIFO）：
 *   bsp_can 取帧 -> 本文件按帧格式分流 -> M2006_Motor_RxDispatch /
 *   VESC_Motor_RxDispatch -> 各电机句柄
 *
 * 依赖注入：
 *   M2006_CAN_Router_Init(bus) + CAN_Router_M2006(motors, count)
 *   VESC_CAN_Router_Init(bus)  + CAN_Router_VESC (motors, count)
 *   路由器不认识任何全局数组，句柄由 app 在初始化时交进来。
 *
 * 注意：M2006 与 VESC 各自维护【多段】绑定，可以多次 Add 把多组数组
 *   挂到同一条总线（例如底盘 4 个 ID1~4 + 导向 1 个 ID5）。
 *****************************************************************************/
#ifndef __CAN_ROUTER_H
#define __CAN_ROUTER_H

#include <stdint.h>
#include "bsp_can.h"
#include "M2006_motor.h"
#include "bsp_vesc_can.h"   /* VESC 协议层：VESC_Motor / VESC_Motor_RxDispatch */

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------- M2006（C610，标准帧） ---------------- */

/* 初始化：启动该总线（BSP_CAN_Init，幂等）并注册 M2006 接收者。
 * 同时清空之前的 M2006 绑定，方便重复初始化。 */
int32_t M2006_CAN_Router_Init(bsp_can_bus_t bus);

/* 绑定一组 M2006 句柄（依赖注入）。可以【多次调用】把多组数组绑到同一条总线：
 *     CAN_Router_M2006(chassis_motor, 4);   // ID 1~4
 *     CAN_Router_M2006(guide_motor,   1);   // ID 5
 * 最多 M2006_ROUTER_MAX_SEG 组（can_router.c 里配）。
 * 返回 SER_OK / SER_ERR_PARAM（空指针）/ SER_ERR_LIMIT（组数超上限）。 */
int32_t CAN_Router_M2006(M2006_Motor *motors, uint8_t count);

/* 清空所有 M2006 绑定（一般不需要，Init 里会自动清）。 */
void CAN_Router_M2006_Clear(void);

/* ---------------- VESC（扩展帧） ---------------- */

/* 初始化：启动该总线（BSP_CAN_Init，幂等）并注册 VESC 接收者。
 * 同时清空之前的 VESC 绑定。 */
int32_t VESC_CAN_Router_Init(bsp_can_bus_t bus);

/* 绑定一组 VESC 句柄（依赖注入）。同样支持多段：
 *     CAN_Router_VESC(&Vesc_Motor_U8[1], 4);   // 底盘 4 个轮子
 * 绑定之前收到的帧会被丢弃，仅计数。 */
int32_t CAN_Router_VESC(VESC_Motor *motors, uint8_t count);

/* 清空所有 VESC 绑定。 */
void CAN_Router_VESC_Clear(void);

/* 获取该总线收到并成功解析的帧总数（上电等待驱动板反馈时用它判断"是否已有通信"） */
uint32_t CAN_Router_GetFrameCount(bsp_can_bus_t bus);

/* 接收回调（由 bsp_can 在中断里调用，一般不用直接调） */
void M2006_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                              const uint8_t *data, uint8_t len);

void VESC_CAN_Router_OnFrame(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                             const uint8_t *data, uint8_t len);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_ROUTER_H */
