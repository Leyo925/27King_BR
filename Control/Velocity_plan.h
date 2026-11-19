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
 * 给定一段路径（from -> to），用时间前馈的梯形速度曲线（0 -> vmax -> 0）规划沿
 * 运动方向的速度标量 v_des，再结合当前航向分解成车体系期望速度 (vx_des, vy_des)。
 * 前馈速度由时间积分驱动（起步自行加速），按剩余距离触发减速；位姿纠偏由 PD 叠加。
 *
 * 期望航向 yaw_des 由朝向模式决定：
 *   - 模式一（YAW_MODE_NONE）     ：不控制 yaw，纯位置控制（wz=0）
 *   - 模式二（YAW_MODE_TARGET_YAW）：车头转到目标点 yaw（当前 yaw + dyaw）并锁死
 *
 * wz 的期望值：直线跑点恒为 0，转向由 path_tracking 的航向 PD 完成。
 * ============================================================================
 */

/* 朝向模式 */
typedef enum {
    YAW_MODE_NONE = 0,         /* 模式一：不控制 yaw（纯位置控制，wz=0） */
    YAW_MODE_TARGET_YAW,       /* 模式二：转到目标 yaw（=当前 yaw + dyaw）并锁死 */
} YawMode;

/* 执行阶段 */
typedef enum {
    PHASE_MOVE_RUN = 0,  /* 位移-前馈跑：纯速度规划，不用位置 PD，不旋转 */
    PHASE_MOVE_CORRECT,  /* 位移-修正：用位置 PD 补到位，不旋转 */
    PHASE_TURN,          /* 旋转：位置到位后，航向 PD 转 dyaw */
} PlanPhase;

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

    /* 纯时间前馈梯形参数（Start 一次性算好，Update 按时间查表，不依赖位置） */
    float vmax, acc, dec;  /* 限速 / 加速度 / 减速度 */
    float v_peak;          /* 峰值速度 (m/s) */
    float t_acc;           /* 加速段时间 (s) */
    float t_cruise;        /* 匀速段时间 (s) */
    float t_total;         /* 总时长 (s) */
    float t_elapsed;       /* 已运行时间 (s)，每周期累加 */

    /* 朝向 */
    YawMode mode;      /* 朝向模式 */
    float target_yaw;  /* 模式二的目标朝向 (rad)：进入旋转阶段时按「当前 yaw + delta_yaw」重算 */
    float delta_yaw;   /* 模式二的旋转增量 (rad)：触发时保存，进入旋转阶段时生效 */
    uint8_t yaw_done;  /* 模式二：航向是否已转到位（到位后释放，不再控 yaw） */

    uint8_t phase;     /* 执行阶段：见 PlanPhase（位移前馈 / 位移修正 / 旋转） */
    uint8_t active;    /* 是否已开始一段 */
} VelPlan_t;

/* 默认参数（可修改） */
#define VEL_DEFAULT_VMAX   2.0f   /* 最大线速度 (m/s) */
#define VEL_DEFAULT_ACC    1.0f   /* 加速度 (m/s^2) */
#define VEL_DEFAULT_DEC    1.0f   /* 减速度 (m/s^2) */
#define VEL_ARRIVE_TOL     0.05f  /* 到达判定距离阈值 (m) */
#define VEL_YAW_ARRIVE_TOL 0.05f  /* 到达判定航向阈值 (rad) */

/* 开始一段：from -> to，计算梯形参数与运动方向 */
void    VelPlan_Start (VelPlan_t *vp, const PathPoint *from, const PathPoint *to,
                       const VelPlan_Cfg *cfg, YawMode mode);

/* 每周期更新：输入当前航向 + dt，按时间查表输出期望车体系速度与期望航向（不依赖位置） */
void    VelPlan_Update(VelPlan_t *vp, float yaw, float dt,
                       float *vx_des, float *vy_des, float *yaw_des);

/* 位置是否到位（r < VEL_ARRIVE_TOL） */
uint8_t VelPlan_PositionDone (const VelPlan_t *vp, float x, float y);

/* 模式二转向阶段：更新 yaw_done，返回 1=继续控 yaw（转向中），0=释放/不控 */
uint8_t VelPlan_YawControl (VelPlan_t *vp, float yaw);

/* 进入旋转阶段：以当前 yaw 为基准，目标 = 当前 yaw + delta_yaw，返回目标 yaw */
float   VelPlan_BeginTurn (VelPlan_t *vp, float yaw);

/* 前馈速度规划是否走完（t_elapsed >= t_total），走完即进入修正阶段 */
uint8_t VelPlan_FeedforwardDone (const VelPlan_t *vp);

#ifdef __cplusplus
}
#endif

#endif /* __VELOCITY_PLAN_H */
