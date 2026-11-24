/*****************************************************************************
 * Radar_uart.c —— 雷达（MID360 上位机）数据接收服务（ser/dev 层）
 *
 * 数据流：
 *   USART2 总线空闲
 *     -> USART2_IRQHandler -> BSP_UART_IRQHandler(BSP_UART_BUS_2)  // bsp：算长度
 *       -> Radar_OnFrame()（static，bsp 通过注册回调调到）
 *         -> radar_parse() 累积 + 重同步 + 校验
 *           -> 写满一帧后原子发布（双缓冲交换指针），app 经 Radar_Get() 读取
 *
 * 协议（15 字节一帧，本机小端，无帧尾）：
 *   [0]      0xAA                帧头 1
 *   [1]      0x55                帧头 2
 *   [2..5]   float  x            单精度，小端（米，世界坐标系 X）
 *   [6..9]   float  y            单精度，小端（米，世界坐标系 Y）
 *   [10..13] float  yaw          单精度，小端（弧度，-pi ~ pi）
 *   [14]     uint8  校验和       [0..13] 累加和低 8 位
 *
 * 本文件是本模块唯一能看到 bsp / HAL 的地方 —— Radar_uart.h 里没有它们。
 *****************************************************************************/
#include "Radar_uart.h"

#include "main.h"       /* __DMB()：中断发布 / 任务读取之间加屏障 */
#include <string.h>     /* memcpy / memmove */

#include "bsp_uart.h"   /* 只有本 .c 看得见 bsp */

/* ==================== 协议常量（私有，app 看不到） ==================== */
#define RADAR_FRAME_LEN   15u   /* 一帧字节数 */
#define RADAR_HDR0        0xAAu /* 帧头 1 */
#define RADAR_HDR1        0x55u /* 帧头 2 */
#define RADAR_CHK_IDX     14u   /* 校验和所在字节下标（无帧尾） */
#define RADAR_DATA_OFS    2u    /* 数据区起始下标 */

/* ==================== 本模块持有的资源 ==================== */
/* 环形接收缓冲：归本模块所有，大小 = 2 倍帧长，一帧始终连续。
 * ★ 必须放在 DMA1 可访问的内存：H7 的 DMA1/DMA2 访问不到 DTCM（0x20000000）。
 *   本工程 .bss 实际落在 AXI SRAM（RW_IRAM2 = 0x24000000），DMA 可达；
 *   这里仍用绝对地址钉在 AXI 末尾（0x2404F000），避免以后 .bss 增长后重叠，
 *   也避免有人把 .bss 挪回 DTCM 时雷达突然收不到（bsp_sr.c 已踩过这个坑）。
 *   AXI SRAM 范围 0x24000000~0x2404FFFF，当前链接用量到 0x24040048 左右。 */
#define RADAR_BUF_SIZE    (2u * RADAR_FRAME_LEN)
static uint8_t  s_radar_buf[RADAR_BUF_SIZE] __attribute__((at(0x2404F000)));

/* 解包暂存区：跨"空闲交付"缓存半帧 */
#define RADAR_STAGE_SIZE  (RADAR_BUF_SIZE + RADAR_FRAME_LEN)
static uint8_t  s_radar_stage[RADAR_STAGE_SIZE];
static uint16_t s_radar_stage_len;

/* 双缓冲：中断只写 s_radar_work，一帧校验通过后原子发布指针给 app 读。
 * app 通过 Radar_Get() 拿到的始终是完整一帧，不会读到半新半旧的撕裂数据。 */
static Radar_Data            s_radar_data[2];
/* 指针本身必须 volatile：中断里改、任务里读，否则编译器可能缓存旧指针 */
static Radar_Data * volatile  s_radar_pub;   /* 已发布缓冲（app 只读） */
static Radar_Data           *s_radar_work;   /* 中断正在写的缓冲 */

/* --------------------------------------------------------------------------
 * 累加和：前 14 字节（下标 0..13）逐字节相加，低 8 位由 uint8 自然截断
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
    /* ---- 帧头 ---- */
    if (p[0] != RADAR_HDR0)                { return SER_ERR_LIMIT; }
    if (p[1] != RADAR_HDR1)                { return SER_ERR_LIMIT; }

    /* ---- 校验和：[0..13] 累加和低 8 位 ---- */
    if (radar_sum(p, RADAR_CHK_IDX) != p[RADAR_CHK_IDX]) { return SER_ERR_LIMIT; }

    /* ---- 3 个 float ----
     * 上位机与本机（Cortex-M7，小端）字节序一致，按内存原样拷贝。
     * 用 memcpy 而非指针强转：缓冲区下标（2/6/10）不保证 4 字节对齐。 */
    memcpy(&out->x,   &p[RADAR_DATA_OFS + 0u],  sizeof(float));
    memcpy(&out->y,   &p[RADAR_DATA_OFS + 4u],  sizeof(float));
    memcpy(&out->yaw, &p[RADAR_DATA_OFS + 8u],  sizeof(float));

    /* ---- 数值有效性（NaN/Inf/荒谬值一律判错帧）----
     * NaN 与任何数比较都为假，所以写成"必须落在区间内"的取反形式也能拦住 NaN。
     * 量程放得很宽，只做保护，不做坐标/单位换算：协议约定 x/y 为米、yaw 为弧度。 */
    if (!((out->x > -1.0e4f) && (out->x < 1.0e4f)))       { return SER_ERR_LIMIT; }
    if (!((out->y > -1.0e4f) && (out->y < 1.0e4f)))       { return SER_ERR_LIMIT; }
    if (!((out->yaw > -1.0e4f) && (out->yaw < 1.0e4f)))   { return SER_ERR_LIMIT; }

    /* frames 不在此自增：由 radar_parse 在整帧通过后统一续接发布，保证计数连续 */
    return SER_OK;
}

/* --------------------------------------------------------------------------
 * 累积 + 重同步解包
 *   · 不足一帧  -> 留 s_radar_stage 等下一次交付
 *   · 正好一帧  -> 取走
 *   · 连续多帧  -> while 全部取走
 *   · 错位/残帧 -> 每次丢 1 字节，重新找 0xAA 0x55
 * 返回 SER_OK / SER_ERR_PARAM
 * -------------------------------------------------------------------------- */
static int32_t radar_parse(const uint8_t *buf, uint16_t len)
{
    uint16_t n;

    if (buf == 0) { return SER_ERR_PARAM; }
    if (len == 0u) { return SER_ERR_PARAM; }

    /* 暂存区装不下：之前积压残帧已无解，清掉重新同步 */
    if (len > (uint16_t)(RADAR_STAGE_SIZE - s_radar_stage_len)) {
        s_radar_stage_len = 0u;
    }
    if (len > (uint16_t)RADAR_STAGE_SIZE) { len = (uint16_t)RADAR_STAGE_SIZE; }

    memcpy(&s_radar_stage[s_radar_stage_len], buf, len);
    s_radar_stage_len = (uint16_t)(s_radar_stage_len + len);

    /* 只要还够一帧就尝试取；校验不过就丢 1 字节重新对齐 */
    while (s_radar_stage_len >= RADAR_FRAME_LEN) {
        n = (radar_frame_decode(&s_radar_stage[0], s_radar_work) == SER_OK)
              ? (uint16_t)RADAR_FRAME_LEN
              : (uint16_t)1u;

        if (n == (uint16_t)RADAR_FRAME_LEN) {
            /* 整帧校验通过：续接帧计数，然后原子发布（交换双缓冲指针） */
            s_radar_work->frames = s_radar_pub->frames + 1u;
            __DMB();   /* 先写完数据，再切指针，防止重排 */
            {
                Radar_Data *old_pub = (Radar_Data *)s_radar_pub;
                s_radar_pub  = s_radar_work;
                s_radar_work = old_pub;
            }
        }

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

    (void)radar_parse(data, len);  /* 不合格帧返回错误码，直接忽略 */
}

/* ==================== APP 接口 ==================== */

/* ② 初始化：启动接收（内部自持双缓冲，无需 app 注入句柄）。
 * 注意第 2 个参数是【接收环形缓冲大小】，不是帧长。 */
int32_t Radar_Init(void)
{
    int32_t ret;

    /* 双缓冲清零 + 指向初始化，避免上电读到脏数据 */
    s_radar_data[0].x = 0.0f; s_radar_data[0].y = 0.0f;
    s_radar_data[0].yaw = 0.0f; s_radar_data[0].frames = 0u;
    s_radar_data[1].x = 0.0f; s_radar_data[1].y = 0.0f;
    s_radar_data[1].yaw = 0.0f; s_radar_data[1].frames = 0u;
    s_radar_pub  = &s_radar_data[0];
    s_radar_work = &s_radar_data[1];

    s_radar_stage_len = 0u;                       /* 重新开始，别留上次残帧 */

    /* 顺序很重要：先注册回调，再启动接收 —— 反了会丢最开始几帧 */
    ret = BSP_UART_RegisterRx(BSP_UART_BUS_2, Radar_OnFrame);
    if (ret != SER_OK) { return ret; }

    return BSP_UART_Init(BSP_UART_BUS_2, s_radar_buf, RADAR_BUF_SIZE);
}

/* ③ 获取雷达数据：返回当前已发布的完整一帧（app 只读，勿改） */
const Radar_Data *Radar_Get(void)
{
    const Radar_Data *p = (const Radar_Data *)s_radar_pub;
    __DMB();   /* 先取指针再读结构体，防止重排 */
    return p;
}
