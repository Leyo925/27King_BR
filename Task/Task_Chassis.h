#ifndef __TASK_CHASSIS_H
#define __TASK_CHASSIS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 底盘控制任务（1 kHz）：遥控摇操 / 点表跟随 / 位姿闭环 */
void Task_Chassis(void *argument);

/* ==================== 底盘接管（供 Task_Lift 等上层任务使用） ====================
 * 底盘速度只能由 Task_Chassis 下发（1 kHz 刷新），其它任务不要直接调
 * Chassis_Move()，否则两个任务会互相覆盖电机指令。
 *
 *   Chassis_Takeover_Set(vx,vy,wz)：请求底盘按车体系速度运动并接管底盘，
 *                                    接管期间底盘任务不再执行遥控 / 点表逻辑；
 *   Chassis_Takeover_Release()     ：交还底盘，恢复遥控 / 点表逻辑；
 *   Chassis_Takeover_Active()      ：当前是否被接管（1 = 是）。
 *
 * 注意：遥控器失联时，即使处于接管状态也强制输出 0 速度（急停优先）。 */
void    Chassis_Takeover_Set(float vx, float vy, float wz);
void    Chassis_Takeover_Release(void);
uint8_t Chassis_Takeover_Active(void);

#ifdef __cplusplus
}
#endif

#endif /* __TASK_CHASSIS_H */
