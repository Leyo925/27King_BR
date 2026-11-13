/*****************************************************************************
 * Radar_uart.c —— 雷达（MID360 上位机）数据接收服务（ser/dev 层）
 *
 * 数据流：
 *   USART2 总线空闲
 *     -> USART2_IRQHandler -> BSP_UART_IRQHandler(BSP_UART_BUS_2)  // bsp：算长度
 *       -> Radar_OnFrame()（static，bsp 通过注册回调调到）
 *         -> radar_parse() 累积 + 重同步 + 校验
 *           -> 写进 app 通过 Radar_RegisterHandle() 注入的 Radar_Data
 *
 * 协议（20 字节一帧，本机小端）：
 *   [0]      0xAA                帧头 1
 *   [1]      0xBB                帧头 2
 *   [2..5]   float  x            单精度，小端
 *   [6..9]   float  y            单精度，小端
 *   [10..13] float  z            单精度，小端
 *   [14..17] float  yaw          单精度，小端
 *   [18]     uint8  校验和       [0..17] 累加和低 8 位
 *   [19]     0xCC                帧尾
 *
 * 本文件是本模块唯一能看到 bsp / HAL 的地方 —— Radar_uart.h 里没有它们。
 *****************************************************************************/
#include "Radar_uart.h"

#include <string.h>     /* memcpy / memmove */

#include "bsp_uart.h"   /* 只有本 .c 看得见 bsp */

/* ==================== 协议常量（私有，app 看不到） ==================== */
#define RADAR_FRAME_LEN   20u   /* 一帧字节数 */
#define RADAR_HDR0        0xAAu /* 帧头 1 */
#define RADAR_HDR1        0xBBu /* 帧头 2 */
#define RADAR_TAIL        0xCCu /* 帧尾 */
#define RADAR_CHK_IDX     18u   /* 校验和所在字节下标 */
#define RADAR_TAIL_IDX    19u   /* 帧尾所在字节下标 */
#define RADAR_DATA_OFS    2u    /* 数据区起始下标 */

/* ==================== 本模块持有的资源 ==================== */
/* 环形接收缓冲：归本模块所有，大小 = 2 倍帧长，一帧始终连续 */
#define RADAR_BUF_SIZE    (2u * RADAR_FRAME_LEN)
static uint8_t  s_radar_buf[RADAR_BUF_SIZE];

/* 解包暂存区：跨"空闲交付"缓存半帧 */
#define RADAR_STAGE_SIZE  (RADAR_BUF_SIZE + RADAR_FRAME_LEN)
static uint8_t  s_radar_stage[RADAR_STAGE_SIZE];
static uint16_t s_radar_stage_len;

/* app 注入的句柄 */
static Radar_Data *s_radar;

/* --------------------------------------------------------------------------
 * 累加和：前 18 字节（下标 0..17）逐字节相加，低 8 位由 uint8 自然截断
 * -------------------------------------------------------------------------- */
static uint8_t radar_sum(const uint8_t *p, uint16_t n)
{
    uint8_t  sum = 0u;
    uint16_t i;

    for (i = 0u; i < n; i++) {
        sum = (uint8_t)(sum + p[i]);
    }
    return sum;
}

/* --------------------------------------------------------------------------
 * 单帧解包：帧头 / 帧尾 / 校验全过才写数据；失败【不碰 out】
 * 返回 SER_OK / SER_ERR_LIMIT
 * -------------------------------------------------------------------------- */
static int32_t radar_frame_decode(const uint8_t *p, Radar_Data *out)
{
    /* ---- 帧头 + 帧尾 ---- */
    if (p[0] != RADAR_HDR0)                { return SER_ERR_LIMIT; }
    if (p[1] != RADAR_HDR1)                { return SER_ERR_LIMIT; }
    if (p[RADAR_TAIL_IDX] != RADAR_TAIL)   { return SER_ERR_LIMIT; }

    /* ---- 校验和：[0..17] 累加和低 8 位 ---- */
    if (radar_sum(p, RADAR_CHK_IDX) != p[RADAR_CHK_IDX]) { return SER_ERR_LIMIT; }

    /* ---- 4 个 float ----
     * 上位机与本机（Cortex-M7，小端）字节序一致，按内存原样拷贝。
     * 用 memcpy 而非指针强转：缓冲区下标（2/6/10/14）不保证 4 字节对齐。 */
    memcpy(&out->x,   &p[RADAR_DATA_OFS + 0u],  sizeof(float));
    memcpy(&out->y,   &p[RADAR_DATA_OFS + 4u],  sizeof(float));
    memcpy(&out->z,   &p[RADAR_DATA_OFS + 8u],  sizeof(float));
    memcpy(&out->yaw, &p[RADAR_DATA_OFS + 12u], sizeof(float));

    out->frames++;      /* 只有整帧通过校验才计数（app 用它判在线） */
    return SER_OK;
}

/* --------------------------------------------------------------------------
 * 累积 + 重同步解包
 *   · 不足一帧  -> 留 s_radar_stage 等下一次交付
 *   · 正好一帧  -> 取走
 *   · 连续多帧  -> while 全部取走
 *   · 错位/残帧 -> 每次丢 1 字节，重新找 0xAA 0xBB
 * 返回 SER_OK / SER_ERR_PARAM
 * -------------------------------------------------------------------------- */
static int32_t radar_parse(const uint8_t *buf, uint16_t len, Radar_Data *out)
{
    uint16_t n;

    if ((buf == 0) || (out == 0)) { return SER_ERR_PARAM; }
    if (len == 0u)                { return SER_ERR_PARAM; }

    /* 暂存区装不下：之前积压残帧已无解，清掉重新同步 */
    if (len > (uint16_t)(RADAR_STAGE_SIZE - s_radar_stage_len)) {
        s_radar_stage_len = 0u;
    }
    if (len > (uint16_t)RADAR_STAGE_SIZE) { len = (uint16_t)RADAR_STAGE_SIZE; }

    memcpy(&s_radar_stage[s_radar_stage_len], buf, len);
    s_radar_stage_len = (uint16_t)(s_radar_stage_len + len);

    /* 只要还够一帧就尝试取；校验不过就丢 1 字节重新对齐 */
    while (s_radar_stage_len >= RADAR_FRAME_LEN) {
        n = (radar_frame_decode(&s_radar_stage[0], out) == SER_OK)
              ? (uint16_t)RADAR_FRAME_LEN
              : (uint16_t)1u;

        s_radar_stage_len = (uint16_t)(s_radar_stage_len - n);
        if (s_radar_stage_len > 0u) {
            memmove(&s_radar_stage[0], &s_radar_stage[n], s_radar_stage_len);
        }
    }
    return SER_OK;
}

/* --------------------------------------------------------------------------
 * bsp_uart 的接收回调 —— static：app 看不到
 * 中断上下文：只做解包，不打印 / 不延时 / 不调 OS API
 * -------------------------------------------------------------------------- */
static void Radar_OnFrame(bsp_uart_bus_t bus, const uint8_t *data, uint16_t len)
{
    (void)bus;

    if (s_radar == 0) { return; }          /* 还没注册句柄：丢弃 */

    (void)radar_parse(data, len, s_radar);  /* 不合格帧返回错误码，直接忽略 */
}

/* ==================== APP 接口 ==================== */

/* ② 注册句柄 */
int32_t Radar_RegisterHandle(Radar_Data *radar)
{
    if (radar == 0) { return SER_ERR_PARAM; }

    /* 清零，避免上电瞬间读到脏数据 */
    radar->x = 0.0f; radar->y = 0.0f; radar->z = 0.0f;
    radar->yaw = 0.0f;
    radar->frames = 0u;

    s_radar = radar;
    return SER_OK;
}

/* ③ 初始化：启动接收。注意第 2 个参数是【接收环形缓冲大小】，不是帧长。 */
int32_t Radar_Init(void)
{
    int32_t ret;

    if (s_radar == 0) { return SER_ERR_STATE; }   /* 必须先注册句柄 */

    /* 顺序很重要：先注册回调，再启动接收 —— 反了会丢最开始几帧 */
    ret = BSP_UART_RegisterRx(BSP_UART_BUS_2, Radar_OnFrame);
    if (ret != SER_OK) { return ret; }

    s_radar_stage_len = 0u;                       /* 重新开始，别留上次残帧 */

    return BSP_UART_Init(BSP_UART_BUS_2, s_radar_buf, RADAR_BUF_SIZE);
}

/* ④ 获取雷达数据 */
const Radar_Data *Radar_Get(void)
{
    return s_radar;    /* 未注册时为 0 */
}