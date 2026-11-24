/*****************************************************************************
 * bsp_uart.h —— UART 板级驱动接口（bsp 层）—— 适配 Leyo26R2
 *
 * 分层位置：bsp —— 只做"外设原语"：串口接收底座。
 *   允许依赖：HAL / CMSIS
 *   禁止依赖：FreeRTOS、上层服务（Radar_uart 等）
 *
 * ============ 传输机制：单缓冲 + 环形 DMA(CIRC) + 空闲中断 ============
 *   环形 DMA 语义确定：NDTR 由硬件自动重装、流永不停。
 *   每次空闲中断只读 NDTR 算写位置，和上次位置相减得到本帧实测字节数：
 *     空闲中断 -> pos = size - NDTR
 *              -> got = pos - last_pos（回绕则 + size）
 *              -> 交付 &buf[last_pos] 起 got 字节
 *              -> last_pos = pos
 *
 *   ★ 中断里不写任何 DMA 寄存器，规避 STM32H7 Errata 2.22
 *     「UART/USART - DMA transfer lock」。
 *
 *   本工程雷达口 = USART2（PA2/PA3，115200 8N1，RX = DMA1_Stream0）。
 *   遥控器走 USART3（bsp_rc / BSP_Sr），与本模块无关。
 *****************************************************************************/
#ifndef __BSP_UART_H
#define __BSP_UART_H

#include <stdint.h>
#include "return_typedef.h"   /* 全层统一返回码：SER_OK / SER_ERR_*（不要再就地定义） */

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 统一返回码：来自 common/return_typedef.h =====
 * 本工程所有层（bsp / ser / app）共用同一套 SER_OK / SER_ERR_*，
 * 曾在本文件就地定义过一份（数值不同），与 bsp_can.h 同时包含会产生
 * 宏重定义告警，故统一收敛到 common/return_typedef.h。 */

/* 总线编号：本工程只接一个雷达串口，故只有一条总线 */
typedef uint8_t bsp_uart_bus_t;

#define BSP_UART_BUS_2   0u   /* 雷达串口：USART2（PA2/PA3，115200 8N1，DMA1_Stream2 RX）*/
#define BSP_UART_BUS_NUM 1u

/* 接收回调：data 指向本层内部环形缓冲区，len = 本帧实测字节数。
 * 【中断上下文】调用：必须轻量（不打印 / 不延时 / 不调 OS API）。
 *   · 数据在环形缓冲里，下一帧可能覆盖同一片区域 —— 约定"本帧必须在回调内
 *     解析或拷走"，当前 Radar 层是当场解包，单缓冲足够。
 *   · len 是实测值，可能不等于帧长 —— 帧头与校验交给 Radar 层判断。 */
typedef void (*BSP_UART_RxHandler)(bsp_uart_bus_t bus, const uint8_t *data, uint16_t len);

/* 初始化接收：
 *   buf / buf_size：环形缓冲区。要求 buf_size 是帧长的整数倍且 >= 2 倍帧长。
 *   内部动作：使能 CR3.DMAR、使能空闲中断、把 DMA 配成环形（PAR=RDR、
 *             M0AR=buf、NDTR=buf_size、CIRC=1）并启动。
 * 返回 SER_OK / SER_ERR_PARAM / SER_ERR_STATE（该总线未配 DMA 句柄）
 * 【任务上下文调用】：内部有等待 DMA 关闭的阻塞循环，禁止在中断里调。 */
int32_t BSP_UART_Init(bsp_uart_bus_t bus, uint8_t *buf, uint16_t buf_size);

/* 停止接收：关空闲中断与 DMA 流 */
int32_t BSP_UART_Deinit(bsp_uart_bus_t bus);

/* 注册 / 注销接收回调（同一总线只保留一个接收者） */
int32_t BSP_UART_RegisterRx(bsp_uart_bus_t bus, BSP_UART_RxHandler handler);
int32_t BSP_UART_UnregisterRx(bsp_uart_bus_t bus);

/* 统计：交付给上层的帧数 / 异常次数 */
uint32_t BSP_UART_GetRxFrameCount(bsp_uart_bus_t bus);
uint32_t BSP_UART_GetRxErrorCount(bsp_uart_bus_t bus);

/* 中断入口（★ 交付路径）：由 stm32h7xx_it.c 的 USART2_IRQHandler 调用。
 * 只读寄存器，不写任何 DMA 寄存器。 */
void BSP_UART_IRQHandler(bsp_uart_bus_t bus);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_UART_H */
