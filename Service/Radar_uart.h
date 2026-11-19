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
    float yaw;
    uint32_t frames;    /* 累计有效帧数（app 用它判在线/离线） */
} Radar_Data;

/* ==================== ② 初始化 ====================
 * 启动串口 DMA 接收（USART2）。内部自持双缓冲，无需 app 注入句柄。
 * 返回 SER_OK / 其它 bsp 错误码。【任务上下文调用】。 */
int32_t Radar_Init(void);

/* ==================== ③ 获取雷达数据 ====================
 * 返回当前已发布（完整一帧）的缓冲指针，app 每次控制循环读一次即可。
 * 中断侧用双缓冲交替写入并原子发布，app 读到的始终是整帧一致数据。 */
const Radar_Data *Radar_Get(void);

#ifdef __cplusplus
}
#endif

#endif /* __RADAR_UART_H */
