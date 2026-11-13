#ifndef __BSP_SR_H
#define __BSP_SR_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==================== DBUS 接收参数 ==================== */
#define SBUS_RX_BUF_NUM    36u   /* 每缓冲 36 字节（2 倍帧长，防 DMA 越界）*/
#define RC_FRAME_LENGTH    18u   /* DBUS 一帧字节数 */

/* 失联判定阈值（ms）：接收机约 14ms 一帧，超过该值没新帧即失联 */
#define RC_LOST_TIMEOUT_MS 500u

/* 摇杆通道值域（DBUS 11bit，中值 1024） */
#define RC_CH_VALUE_MIN      ((uint16_t)364)
#define RC_CH_VALUE_OFFSET   ((uint16_t)1024)
#define RC_CH_VALUE_MAX      ((uint16_t)1684)

/* ----------------------- 拨杆开关 ----------------------- */
#define RC_SW_UP    ((uint16_t)1)
#define RC_SW_MID   ((uint16_t)3)
#define RC_SW_DOWN  ((uint16_t)2)
#define switch_is_down(s)   (s == RC_SW_DOWN)
#define switch_is_mid(s)    (s == RC_SW_MID)
#define switch_is_up(s)     (s == RC_SW_UP)

/* ----------------------- 键盘按键 ----------------------- */
#define KEY_PRESSED_OFFSET_W       ((uint16_t)1 << 0)
#define KEY_PRESSED_OFFSET_S       ((uint16_t)1 << 1)
#define KEY_PRESSED_OFFSET_A       ((uint16_t)1 << 2)
#define KEY_PRESSED_OFFSET_D       ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT   ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL    ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q       ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E       ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R       ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F       ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G       ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z       ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X       ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C       ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V       ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B       ((uint16_t)1 << 15)

/* ----------------------- 数据结构 ----------------------- */
typedef __packed struct
{
    __packed struct
    {
        int16_t ch[5];
        char    s[2];
    } rc;
    __packed struct
    {
        int16_t x;
        int16_t y;
        int16_t z;
        uint8_t press_l;
        uint8_t press_r;
    } mouse;
    __packed struct
    {
        uint16_t v;
    } key;
} RC_ctrl_t;

/* ----------------------- 接口 ----------------------- */
void remote_control_init(void);
const volatile RC_ctrl_t *get_remote_control_point(void);
uint8_t RC_IsLost(void);

#ifdef __cplusplus
}
#endif

#endif /* __BSP_SR_H */
