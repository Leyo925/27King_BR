#ifndef __ODOM_H
#define __ODOM_H

#include "Motor_vesc.h"   /* Chassis_TypeDef / Chassis_Speed_Compose / Chassis_Rpm_To_WheelVel */

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 里程计模块
 *
 * 基于 4 个 VESC 电机的转速反馈（RxData.Rpm），正解出车体速度，再积分得到
 * 世界位姿 (x, y, yaw)。
 *
 * 用途：
 *   - 雷达在线时：里程计在后台积分，但位姿输出被雷达位姿校准覆盖，不参与动作；
 *   - 雷达离线时：使用里程计位姿继续跑点（从最后一次雷达校准点开始积分）。
 * ============================================================================
 */

typedef struct {
    float x, y, yaw;                 /* 世界位姿（米 / 弧度） */
    const Chassis_TypeDef *chassis;  /* 绑定的底盘（用于取安装方向 dir） */
} Odom_t;

/* 初始化：绑定底盘，位姿归零 */
void Odom_Init(Odom_t *o, const Chassis_TypeDef *chassis);

/* 每周期更新：读 4 个电机 Rpm -> 正解车体速度 -> 积分位姿 */
void Odom_Update(Odom_t *o, float dt);

/* 用外部位姿（雷达）覆盖里程计，用于在线校准 */
void Odom_SetPose(Odom_t *o, float x, float y, float yaw);

#ifdef __cplusplus
}
#endif

#endif /* __ODOM_H */
