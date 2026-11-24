/*****************************************************************************
 * bsp_can.c —— FDCAN 板级原语实现（过滤器 / 收发原语 / 上行注册分发）
 *
 * 与 CubeMX 的分工：
 *   Core/Src/fdcan.c 负责 MX_FDCAN1_Init() / MX_FDCAN2_Init()
 *   （时钟 / GPIO / 位时序 / 消息 RAM）；
 *   本文件负责过滤器、启动、接收中断分发与收发原语。
 *
 * 【解耦要点】
 *   1) 本文件是工程内唯一实现 HAL_FDCAN_RxFifo0Callback /
 *      HAL_FDCAN_ErrorStatusCallback 的地方 —— 收帧只在这里 GetRxMessage 一次，
 *      再按总线把 (id, id_type, data, len) 分发给注册者，绝不会重复取帧，
 *      也不会出现"VESC 把 C610 的帧吃掉"或反之。
 *   2) 本层不含任何电机协议语义：C610 直接用，VESC 通过 bsp_vesc_can 复用。
 *****************************************************************************/
#include "bsp_can.h"

#include "fdcan.h"   /* hfdcan1 / hfdcan2、FDCAN_* HAL 定义 */
#include <stddef.h>

/* 总线编号 -> HAL 句柄（HAL 类型只在本文件内出现） */
static FDCAN_HandleTypeDef *const g_bus[BSP_CAN_BUS_NUM] = { &hfdcan1, &hfdcan2 };

/* 上行接收者表：每条总线可挂多个模块（C610 / VESC / 预留） */
static volatile BSP_CAN_RxHandler g_rx_handler[BSP_CAN_BUS_NUM][BSP_CAN_RX_HANDLERS];

/* 统计与调试观测 */
static volatile uint32_t g_rx_frames[BSP_CAN_BUS_NUM];
static volatile uint32_t g_last_id[BSP_CAN_BUS_NUM];
static volatile uint8_t  g_last_data[BSP_CAN_BUS_NUM][8];

/* 已初始化标志：保证重复调用 BSP_CAN_Init() 不会重复 Start / 重复配置滤波器 */
static uint8_t g_inited[BSP_CAN_BUS_NUM];

static int32_t bus_ok(bsp_can_bus_t bus)
{
    return (bus < (bsp_can_bus_t)BSP_CAN_BUS_NUM) ? SER_OK : SER_ERR_PARAM;
}

/* ---------------------------------------------------------------------------
 * 初始化
 * ------------------------------------------------------------------------- */
int32_t BSP_CAN_Init(bsp_can_bus_t bus)
{
    FDCAN_FilterTypeDef f = {0};
    FDCAN_HandleTypeDef *h;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    h = g_bus[bus];

    /* 幂等：已初始化过就直接成功（C610 与 VESC 各自都会调一次） */
    if (g_inited[bus] != 0u) { return SER_OK; }

    /* 标准帧全收（C610 反馈 0x201~0x20B 等）。
     * 只有该外设在 CubeMX 里配了标准滤波器（StdFiltersNbr > 0）才配置，
     * 否则 HAL 会直接返回错误，导致后面 Start 不了。 */
    if (h->Init.StdFiltersNbr > 0u)
    {
        f.IdType       = FDCAN_STANDARD_ID;
        f.FilterIndex  = 0u;
        f.FilterType   = FDCAN_FILTER_MASK;
        f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        f.FilterID1    = 0x00000000u;
        f.FilterID2    = 0x00000000u;   /* 掩码全 0：全部接收 */
        if (HAL_FDCAN_ConfigFilter(h, &f) != HAL_OK) { return SER_ERR_BUS; }
    }

    /* 扩展帧全收（VESC 反馈：cmd<<8 | id） */
    if (h->Init.ExtFiltersNbr > 0u)
    {
        f.IdType       = FDCAN_EXTENDED_ID;
        f.FilterIndex  = 0u;
        f.FilterType   = FDCAN_FILTER_MASK;
        f.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
        f.FilterID1    = 0x00000000u;
        f.FilterID2    = 0x00000000u;
        if (HAL_FDCAN_ConfigFilter(h, &f) != HAL_OK) { return SER_ERR_BUS; }
    }

    /* 不匹配的帧也收进 RX FIFO0（不拒绝）：
     * 某条总线若没配标准/扩展滤波器，该格式的帧仍能收到，不会静默丢帧。 */
    if (HAL_FDCAN_ConfigGlobalFilter(h,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE,
                                     FDCAN_REJECT_REMOTE) != HAL_OK) {
        return SER_ERR_BUS;
    }

    if (HAL_FDCAN_Start(h) != HAL_OK) { return SER_ERR_BUS; }

    /* 收帧中断 + Bus-Off 中断（Bus-Off 由本文件的 ErrorStatusCallback 统一恢复） */
    if (HAL_FDCAN_ActivateNotification(h, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0u) != HAL_OK) {
        return SER_ERR_BUS;
    }
    if (HAL_FDCAN_ActivateNotification(h, FDCAN_IT_BUS_OFF, 0u) != HAL_OK) {
        return SER_ERR_BUS;
    }

    g_inited[bus] = 1u;
    return SER_OK;
}

/* ---------------------------------------------------------------------------
 * 上行：注册 / 注销
 * ------------------------------------------------------------------------- */
int32_t BSP_CAN_RegisterRx(bsp_can_bus_t bus, BSP_CAN_RxHandler handler)
{
    uint8_t i;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    if (handler == 0) { return SER_ERR_PARAM; }

    /* 已注册过同一函数：视为成功，不重复占位 */
    for (i = 0u; i < (uint8_t)BSP_CAN_RX_HANDLERS; i++)
    {
        if (g_rx_handler[bus][i] == handler) { return SER_OK; }
    }
    /* 找空位追加 */
    for (i = 0u; i < (uint8_t)BSP_CAN_RX_HANDLERS; i++)
    {
        if (g_rx_handler[bus][i] == 0) { g_rx_handler[bus][i] = handler; return SER_OK; }
    }
    return SER_ERR_LIMIT;   /* 该总线接收者已满 */
}

int32_t BSP_CAN_UnregisterRx(bsp_can_bus_t bus)
{
    uint8_t i;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    for (i = 0u; i < (uint8_t)BSP_CAN_RX_HANDLERS; i++)
    {
        g_rx_handler[bus][i] = 0;
    }
    return SER_OK;
}

/* ---------------------------------------------------------------------------
 * 下行：发送
 * ------------------------------------------------------------------------- */
static int32_t can_send(bsp_can_bus_t bus, uint32_t id, uint32_t id_type,
                        const uint8_t *data, uint8_t len)
{
    FDCAN_TxHeaderTypeDef tx = {0};
    FDCAN_HandleTypeDef *h;
    uint8_t buf[8];
    uint8_t i;
    uint8_t is_ext;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    if ((data == 0) || (len > 8u)) { return SER_ERR_PARAM; }

    h      = g_bus[bus];
    is_ext = (id_type == (uint32_t)BSP_CAN_ID_EXT) ? 1u : 0u;

    for (i = 0u; i < 8u; i++) { buf[i] = (i < len) ? data[i] : 0u; }

    tx.Identifier          = is_ext ? (id & 0x1FFFFFFFu) : (id & 0x7FFu);
    tx.IdType              = is_ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
    tx.TxFrameType         = FDCAN_DATA_FRAME;
    tx.DataLength          = (uint32_t)len;
    tx.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    tx.BitRateSwitch       = FDCAN_BRS_OFF;
    tx.FDFormat            = FDCAN_CLASSIC_CAN;   /* 经典 CAN，非 FD */

    if (HAL_FDCAN_AddMessageToTxFifoQ(h, &tx, buf) != HAL_OK) { return SER_ERR_BUS; }
    return SER_OK;
}

int32_t BSP_CAN_SendStd(bsp_can_bus_t bus, uint32_t std_id,
                        const uint8_t *data, uint8_t len)
{
    return can_send(bus, std_id, (uint32_t)BSP_CAN_ID_STD, data, len);
}

int32_t BSP_CAN_SendExt(bsp_can_bus_t bus, uint32_t ext_id,
                        const uint8_t *data, uint8_t len)
{
    return can_send(bus, ext_id, (uint32_t)BSP_CAN_ID_EXT, data, len);
}

/* ---------------------------------------------------------------------------
 * 统计 / 观测
 * ------------------------------------------------------------------------- */
uint32_t BSP_CAN_GetRxFrameCount(bsp_can_bus_t bus)
{
    if (bus_ok(bus) != SER_OK) { return 0u; }
    return g_rx_frames[bus];
}

void BSP_CAN_GetLastRx(bsp_can_bus_t bus, uint32_t *id, uint8_t *data8)
{
    uint8_t i;

    if (bus_ok(bus) != SER_OK) { return; }
    if (id != 0) { *id = g_last_id[bus]; }
    if (data8 != 0) {
        for (i = 0u; i < 8u; i++) { data8[i] = g_last_data[bus][i]; }
    }
}

/* ---------------------------------------------------------------------------
 * Bus-Off 检测与恢复（供上电使能握手使用）
 * ------------------------------------------------------------------------- */
uint8_t BSP_CAN_IsBusOff(bsp_can_bus_t bus)
{
    if (bus_ok(bus) != SER_OK) { return 0u; }
    return ((g_bus[bus]->Instance->PSR & FDCAN_PSR_BO) != 0u) ? 1u : 0u;
}

int32_t BSP_CAN_RecoverIfBusOff(bsp_can_bus_t bus)
{
    FDCAN_HandleTypeDef *h;

    if (bus_ok(bus) != SER_OK) { return SER_ERR_PARAM; }
    h = g_bus[bus];
    if ((h->Instance->PSR & FDCAN_PSR_BO) == 0u) { return SER_OK; }

    /* M_CAN 的 Bus-Off 恢复序列：CCCR.INIT 置 1 再清 0。
     * HAL_FDCAN_Stop() 只置 INIT（不动过滤器 / 消息 RAM / 中断使能），
     * HAL_FDCAN_Start() 清 INIT —— 正好是这一对。 */
    (void)HAL_FDCAN_Stop(h);
    (void)HAL_FDCAN_Start(h);
    return SER_OK;
}

/* ---------------------------------------------------------------------------
 * HAL 接收回调（中断上下文）：取一帧 -> 统计 -> 分发给该总线所有注册者
 * 保持轻量：只做取帧与分发，不打印、不延时、不调用 OS API。
 * ------------------------------------------------------------------------- */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    FDCAN_RxHeaderTypeDef rx = {0};
    uint8_t data[8] = {0};
    uint32_t id_type;
    uint8_t len;
    uint8_t i;
    uint8_t bus;

    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u) { return; }

    /* 反查总线编号：bsp 内部事务，不暴露给上层 */
    for (bus = 0u; bus < (uint8_t)BSP_CAN_BUS_NUM; bus++) {
        if (g_bus[bus] == hfdcan) { break; }
    }
    if (bus >= (uint8_t)BSP_CAN_BUS_NUM) { return; }

    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &rx, data) != HAL_OK) { return; }

    len = (uint8_t)(rx.DataLength & 0x0Fu);   /* 经典帧数据长度 0~8 */
    if (len > 8u) { len = 8u; }

    g_rx_frames[bus]++;
    g_last_id[bus] = rx.Identifier;
    for (i = 0u; i < 8u; i++) { g_last_data[bus][i] = data[i]; }

    id_type = (rx.IdType == FDCAN_EXTENDED_ID) ? (uint32_t)BSP_CAN_ID_EXT
                                               : (uint32_t)BSP_CAN_ID_STD;

    /* 广播给该总线的所有接收者：C610 侧只认 STD，VESC 侧只认 EXT */
    for (i = 0u; i < (uint8_t)BSP_CAN_RX_HANDLERS; i++)
    {
        BSP_CAN_RxHandler handler = g_rx_handler[bus][i];
        if (handler != 0) {
            handler((bsp_can_bus_t)bus, rx.Identifier, id_type, data, len);
        }
    }
}

/* ---------------------------------------------------------------------------
 * HAL 错误状态回调（中断上下文）：Bus-Off 自动恢复
 * 总线级事务，与本层注册的协议模块无关，所以归 bsp_can 统一处理。
 * ------------------------------------------------------------------------- */
void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t ErrorStatusITs)
{
    if ((ErrorStatusITs & FDCAN_FLAG_BUS_OFF) != 0U)
    {
        /* Bus-Off 后 FDCAN 会停止收发：Stop/Start 一次，复位错误计数器并回到总线 */
        (void)HAL_FDCAN_Stop(hfdcan);
        (void)HAL_FDCAN_Start(hfdcan);
    }
}
