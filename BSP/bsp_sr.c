/*****************************************************************************
 * bsp_sr.c —— 大疆 DR16 遥控器（DBUS 协议）接收（BSP 层）
 *
 * 数据流：
 *   USART3（100000bps，9 位 = 8 数据位 + 偶校验，PD8 TX / PD9 RX）
 *     -> USART3_IRQHandler（IDLE 空闲中断触发，本文件实现）
 *       -> DMA1_Stream2 双缓冲交替填充（M0AR/M1AR + CT 位手动切换）
 *         -> sbus_to_rc() 解析 18 字节帧 -> RC_ctrl_t
 *
 * 说明：
 *   - DBUS 每帧 18 字节，帧间约 14ms 空闲，用 IDLE 中断判帧尾。
 *   - 板载 DBUS 接口（USART3，PD9 为 RX）已内置反相器，无需软件反相。
 *   - 已适配 STM32H723：USART 状态寄存器为 ISR、接收数据寄存器为 RDR。
 *   - 接收缓冲必须放在 AXI SRAM（0x24000000），DTCM（0x20000000）不能被
 *     DMA1/DMA2 访问，否则 DMA 会总线错误、收不到数据。
 *   - H7 的 DMA_HandleTypeDef.Instance 是 void*，访问寄存器必须转型（sr_dma）。
 *****************************************************************************/
#include "bsp_sr.h"

#include "main.h"    /* HAL 类型 / 寄存器宏 / HAL_GetTick */
#include "usart.h"   /* huart3 */

extern DMA_HandleTypeDef hdma_usart3_rx;   /* usart.c 定义，usart.h 未导出 */

/* ==================== 全局实例 ==================== */
volatile RC_ctrl_t rc_ctrl;

/* 最后一次成功解码帧的时间戳（ms），用于失联判定 */
static volatile uint32_t rc_last_rx_tick = 0;

/* 双缓冲区：DBM 模式交替填充，每缓冲 36 字节。
 * 固定放在 AXI SRAM 尾部（H723 的 DMA1/DMA2 无法访问 DTCM）。
 * 注：若以后开启 D-Cache，需在读前做 cache 失效（本项目未开启 D-Cache）。 */
static uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM] __attribute__((at(0x24040000)));

static void sbus_to_rc(volatile const uint8_t *sbus_buf, volatile RC_ctrl_t *rc_ctrl);

/* H7 的 DMA_HandleTypeDef.Instance 是 void*，访问寄存器必须显式转型 */
static DMA_Stream_TypeDef *sr_dma(void)
{
    return (DMA_Stream_TypeDef *)hdma_usart3_rx.Instance;
}

/* --------------------------------------------------------------------------
 * 初始化：配置 USART3 的 DMA 双缓冲 + IDLE 中断接收
 * -------------------------------------------------------------------------- */
static void RC_init(uint8_t *rx1_buf, uint8_t *rx2_buf, uint16_t dma_buf_num)
{
    /* 使能 DMA 串口接收请求 */
    SET_BIT(huart3.Instance->CR3, USART_CR3_DMAR);

    /* 使能空闲中断 */
    __HAL_UART_ENABLE_IT(&huart3, UART_IT_IDLE);

    /* 失效 DMA，并等 EN 真正清零（写 NDTR/CT 前必须 EN=0） */
    __HAL_DMA_DISABLE(&hdma_usart3_rx);
    while (sr_dma()->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(&hdma_usart3_rx);
    }

    /* 外设地址：H7 的 USART 接收数据寄存器是 RDR */
    sr_dma()->PAR  = (uint32_t)&(USART3->RDR);

    /* 内存缓冲区 0 / 1 */
    sr_dma()->M0AR = (uint32_t)(rx1_buf);
    sr_dma()->M1AR = (uint32_t)(rx2_buf);

    /* 数据长度 */
    sr_dma()->NDTR = dma_buf_num;

    /* 使能双缓冲区 */
    SET_BIT(sr_dma()->CR, DMA_SxCR_DBM);

    /* 使能 DMA */
    __HAL_DMA_ENABLE(&hdma_usart3_rx);
}

/* --------------------------------------------------------------------------
 * 遥控器初始化
 * -------------------------------------------------------------------------- */
void remote_control_init(void)
{
    RC_init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
}

/* --------------------------------------------------------------------------
 * 获取遥控器数据指针
 * -------------------------------------------------------------------------- */
const volatile RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl;
}

/* --------------------------------------------------------------------------
 * 遥控器失联判定：1 = 失联；0 = 正常
 * 上电后若从未收到过遥控器数据，同样返回 1。
 * 无符号减法比较，天然兼容 HAL_GetTick() 回绕。
 * -------------------------------------------------------------------------- */
uint8_t RC_IsLost(void)
{
    if ((uint32_t)(HAL_GetTick() - rc_last_rx_tick) > RC_LOST_TIMEOUT_MS)
    {
        return 1;
    }
    return 0;
}

/* --------------------------------------------------------------------------
 * USART3 中断：RXNE 清错误标志 / IDLE 判帧尾并切缓冲区
 * -------------------------------------------------------------------------- */
void USART3_IRQHandler(void)
{
    /* RXNE：偶校验错 / 溢出等，写 ICR 清错误标志（数据已由 DMA 取走） */
    if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_RXNE))
    {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
        __HAL_UART_CLEAR_OREFLAG(&huart3);
    }
    /* IDLE：一帧结束 */
    else if (__HAL_UART_GET_FLAG(&huart3, UART_FLAG_IDLE))
    {
        static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_IDLEFLAG(&huart3);

        if ((sr_dma()->CR & DMA_SxCR_CT) == RESET)   /* 当前是 Memory 0 */
        {
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            while (sr_dma()->CR & DMA_SxCR_EN) { }

            /* 本帧长度 = 设定长度 - 剩余长度 */
            this_time_rx_len = SBUS_RX_BUF_NUM - sr_dma()->NDTR;

            /* 重置长度，切到 Memory 1 */
            sr_dma()->NDTR = SBUS_RX_BUF_NUM;
            sr_dma()->CR |= DMA_SxCR_CT;

            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if (this_time_rx_len == RC_FRAME_LENGTH)
            {
                sbus_to_rc(sbus_rx_buf[0], &rc_ctrl);
            }
        }
        else                                                         /* 当前是 Memory 1 */
        {
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            while (sr_dma()->CR & DMA_SxCR_EN) { }

            this_time_rx_len = SBUS_RX_BUF_NUM - sr_dma()->NDTR;

            sr_dma()->NDTR = SBUS_RX_BUF_NUM;
            sr_dma()->CR &= ~(DMA_SxCR_CT);   /* 切回 Memory 0 */

            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if (this_time_rx_len == RC_FRAME_LENGTH)
            {
                sbus_to_rc(sbus_rx_buf[1], &rc_ctrl);
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * 遥控器协议解析（DBUS 18 字节 -> RC_ctrl_t）
 * -------------------------------------------------------------------------- */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, volatile RC_ctrl_t *rc_ctrl)
{
    if (sbus_buf == NULL || rc_ctrl == NULL)
    {
        return;
    }

    rc_last_rx_tick = HAL_GetTick();   /* 记录收到有效帧的时刻 */

    rc_ctrl->rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;        /* Channel 0 */
    rc_ctrl->rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff; /* Channel 1 */
    rc_ctrl->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |          /* Channel 2 */
                         (sbus_buf[4] << 10)) & 0x07ff;
    rc_ctrl->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff; /* Channel 3 */
    rc_ctrl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);                       /* Switch left */
    rc_ctrl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;                  /* Switch right */
    rc_ctrl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);                    /* Mouse X */
    rc_ctrl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);                    /* Mouse Y */
    rc_ctrl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);                  /* Mouse Z */
    rc_ctrl->mouse.press_l = sbus_buf[12];                                  /* Mouse Left */
    rc_ctrl->mouse.press_r = sbus_buf[13];                                  /* Mouse Right */
    rc_ctrl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);                    /* Keyboard */
    rc_ctrl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);                 /* Channel 4 */

    rc_ctrl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
    rc_ctrl->rc.ch[4] -= RC_CH_VALUE_OFFSET;
}
