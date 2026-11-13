#ifndef __VELOCITY_PLAN_H
#define __VELOCITY_PLAN_H

#include "path_plan.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 速度规划模块（梯形速度规划）
 *
 * 给定一段路径（from -> to），用梯形速度曲线（0 -> vmax -> 0）规划沿运动方向
 * 的速度标量 v_des，再结合当前航向分解成车体系期望速度 (vx_des, vy_des)。
 *
 * 期望航向 yaw_des 由朝向模式决定：
 *   - 模式一（约束朝向）  ：车头始终对准运动方向 theta
 *   - 模式二（不约束朝向）：车头转到目标点的 yaw
 *
 * wz 的期望值：直线跑点恒为 0，转向由 path_tracking 的航向 PD 完成。
 * ============================================================================
 */

/* 朝向模式 */
typedef enum {
    YAW_MODE_FOLLOW_DIR = 0,   /* 模式一：约束朝向，车头始终朝运动方向 */
    YAW_MODE_TARGET_YAW,       /* 模式二：不约束朝向，车头转到目标点 yaw */
} YawMode;

/* 梯形速度规划配置 */
typedef struct {
    float vmax;   /* 最大线速度 (m/s) */
    float acc;    /* 加速度 (m/s^2) */
    float dec;    /* 减速度 (m/s^2) */
} VelPlan_Cfg;

/* 速度规划器状态 */
typedef struct {
    /* 段几何 */
    float x0, y0;      /* 段起点（世界系） */
    float x1, y1;      /* 段终点（世界系） */
    float L;           /* 段长 (m) */
    float theta;       /* 运动方向角 (rad) */

    /* 梯形参数（VelPlan_Start 计算好，Update 使用） */
    float v_peak;      /* 峰值速度 */
    float s_acc;       /* 加速段距离 */
    float s_dec;       /* 减速段距离 */
    float vmax, acc, dec;

    /* 朝向 */
    YawMode mode;      /* 朝向模式 */
    float target_yaw;  /* 模式二的目标朝向 (rad) */

    uint8_t active;    /* 是否已开始一段 */
} VelPlan_t;

/* 默认参数（可修改） */
#define VEL_DEFAULT_VMAX   1.0f   /* 最大线速度 (m/s) */
#define VEL_DEFAULT_ACC    1.0f   /* 加速度 (m/s^2) */
#define VEL_DEFAULT_DEC    1.0f   /* 减速度 (m/s^2) */
#define VEL_ARRIVE_TOL     0.05f  /* 到达判定距离阈值 (m) */

/* 开始一段：from -> to，计算梯形参数与运动方向 */
void    VelPlan_Start (VelPlan_t *vp, const PathPoint *from, const PathPoint *to,
                       const VelPlan_Cfg *cfg, YawMode mode);

/* 每周期更新：输入当前位姿，输出期望车体系速度 (vx_des, vy_des) 与期望航向 yaw_des */
void    VelPlan_Update(VelPlan_t *vp, float x, float y, float yaw,
                       float *vx_des, float *vy_des, float *yaw_des);

/* 是否到达本段终点（剩余距离 < VEL_ARRIVE_TOL） */
uint8_t VelPlan_Done (const VelPlan_t *vp, float x, float y);

#ifdef __cplusplus
}
#endif

#endif /* __VELOCITY_PLAN_H */
