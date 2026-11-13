#include "odom.h"

#include "bsp_vesc_can.h"   /* Vesc_Motor_U8 */

#include <math.h>

/* --------------------------------------------------------------------------
 * 初始化：绑定底盘，位姿归零
 * -------------------------------------------------------------------------- */
void Odom_Init(Odom_t *o, const Chassis_TypeDef *chassis)
{
    if (o == NULL) { return; }

    o->x = 0.0f;
    o->y = 0.0f;
    o->yaw = 0.0f;
    o->chassis = chassis;
}

/* --------------------------------------------------------------------------
 * 用外部位姿覆盖里程计（雷达在线校准）
 * -------------------------------------------------------------------------- */
void Odom_SetPose(Odom_t *o, float x, float y, float yaw)
{
    if (o == NULL) { return; }

    o->x = x;
    o->y = y;
    o->yaw = yaw;
}

/* --------------------------------------------------------------------------
 * 每周期更新：
 *   1) 4 个电机机械转速 Rpm -> 轮线速度（乘安装方向 dir 还原）；
 *   2) Chassis_Speed_Compose 正解 -> 车体速度 (vx, vy, wz)；
 *   3) 车体系速度旋转到世界系，积分得到位姿。
 * -------------------------------------------------------------------------- */
void Odom_Update(Odom_t *o, float dt)
{
    float wheel_vel[WHEEL_NUM];
    Chassis_Velocity vel;
    float c, s;
    int i;

    if ((o == NULL) || (o->chassis == NULL)) { return; }
    if (dt <= 0.0f) { dt = 0.001f; }

    /* 电机转速 -> 轮线速度（Rpm 可正负，乘 dir 还原驱动方向） */
    for (i = 0; i < WHEEL_NUM; i++)
    {
        wheel_vel[i] = Chassis_Rpm_To_WheelVel(Vesc_Motor_U8[i + 1].RxData.Rpm)
                       * (float)o->chassis->dir[i];
    }

    /* 正解：轮速 -> 车体速度 */
    Chassis_Speed_Compose(wheel_vel, &vel);

    /* 车体系 -> 世界系，积分 */
    c = cosf(o->yaw);
    s = sinf(o->yaw);
    o->x   += (vel.vx * c - vel.vy * s) * dt;
    o->y   += (vel.vx * s + vel.vy * c) * dt;
    o->yaw += vel.wz * dt;
}
