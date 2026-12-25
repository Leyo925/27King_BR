#ifndef __CHASSIS_RISE_H
#define __CHASSIS_RISE_H

#include <stdint.h>
#include "M2006_motor.h"
#include "pid.h"
#include "vofaprint.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 抬升（C610 / M2006）：四腿 + 导向电机，电流环由 chassis_pid / guide_pid 每拍调用 */
void chassis_rise_init(void);

void chassis_up_all(void);
void chassis_up_1_2(void);
void chassis_up_3_4(void);

void chassis_down_all(void);
void chassis_down_1_2(void);
void chassis_down_3_4(void);

void chassis_reset_all(void);   /* 四条腿回零位 */

/* ==================== 按高度控制（mm） ====================
 * 遥控可调范围 10 ~ 310 mm（摇杆压到底 = 10 mm，不再降到机械底 4 mm）：
 *   · 310 mm 的对应角度仍由 chassis_rise.c 的 RISE_ANGLE 定义（内容不改），
 *     机械底 4 mm 仍由 DOWN_ANGLE 定义，chassis_down_all() 行为不变；
 *     本接口只是把 10~310 之间按同一换算线性插值，并限幅在 10~310；
 *   · 四条腿按安装镜像给目标（腿 1、4 反向，腿 2、3 正向），与 up_xxx 一致；
 *   · 非手动摇操、也不在抬升流程时，上层默认请求 LIFT_HEIGHT_IDLE_MM（10 mm）。
 * 注意：只写目标角度，真正出力由 chassis_pid() 每拍下发。 */
#define LIFT_HEIGHT_MIN_MM     10.0f   /* 遥控/高度接口的最低高度 */
#define LIFT_HEIGHT_MAX_MM     310.0f
#define LIFT_HEIGHT_IDLE_MM    10.0f

/* 设置抬升高度（mm），四腿同高；内部限幅到 [LIFT_HEIGHT_MIN_MM, LIFT_HEIGHT_MAX_MM] */
void  chassis_rise_set_height(float mm);

/* 分前后设置高度（mm）：
 *   front_mm → 前腿（chassis_motor[2]、[3]，即电调 ID3/ID4）
 *   rear_mm  → 后腿（chassis_motor[0]、[1]，即电调 ID1/ID2）
 * 用于上斜坡姿态（后腿比前腿高）。内部同样限幅到 [10, 310]。 */
void  chassis_rise_set_height_fr(float front_mm, float rear_mm);

/* 逐腿定高（mm）：mm_in[i] 对应 chassis_motor[i]，
 *   下标 0/1/2/3 = 电调 ID1/ID2/ID3/ID4（ID1/ID2 后腿，ID3/ID4 前腿）。
 * 每项单独限幅到 [10, 310]；用于"某一条腿单独定高"的场合。 */
void  chassis_rise_set_height_all(const float mm_in[4]);

/* 当前请求高度（mm），调试观察用 */
float chassis_rise_get_height(void);

/* 调试观察（Watch 直接看，单位 mm）：
 *   g_lift_height_each[0..3] 逐腿高度，下标 = 电调 ID1~ID4
 *   g_lift_height_mm         前腿（ID3/ID4）平均
 *   g_lift_height_rear_mm    后腿（ID1/ID2）平均 */
extern volatile float g_lift_height_each[4];
extern volatile float g_lift_height_mm;
extern volatile float g_lift_height_rear_mm;

void chassis_pid(void);

void guide_forward(void);
void guide_backward(void);
void guide_reset(void);

void guide_pid(void);

#ifdef __cplusplus
}
#endif

#endif /* __CHASSIS_RISE_H */
