#ifndef __RADAR_UART_H
#define __RADAR_UART_H

#include <stdint.h>
#include "bsp_uart.h"   /* SER_OK / SER_ERR_* */

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float x;
    float y;
    float z;
    float yaw;
    uint32_t frames;    /* 累计有效帧数（app 用它判在线/离线） */
} Radar_Data;

/* ==================== ② 注册句柄（依赖注入）====================
 * 【任务上下文调用】，必须在 Radar_Init() 之前调用，否则丢最开始几帧。
 * 返回 SER_OK / SER_ERR_PARAM */
int32_t Radar_RegisterHandle(Radar_Data *radar);

/* ==================== ③ 初始化 ====================
 * 启动串口 DMA 接收（USART2）。内部调用 bsp_uart —— app 不需知道串口/DMA。
 * 返回 SER_OK / SER_ERR_STATE（还没注册句柄）/ 其它 bsp 错误码
 * 【任务上下文调用】。 */
int32_t Radar_Init(void);

/* ==================== ④ 获取雷达数据 ====================
 * 返回 Radar_RegisterHandle() 注册进来的指针；未注册时返回 0。
 * 也可以直接用 app 自己那个实例的地址，二者等价。 */
const Radar_Data *Radar_Get(void);

#ifdef __cplusplus
}
#endif

#endif /* __RADAR_UART_H */
