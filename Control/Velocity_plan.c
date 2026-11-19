#include "velocity_plan.h"

#include <stddef.h>   /* NULL */
#include <math.h>

#define VEL_PI  3.14159265358979f

/* 角度归一化到 [-pi, pi] */
static float wrap_pi(float a)
{
    while (a >  VEL_PI) { a -= 2.0f * VEL_PI; }
    while (a < -VEL_PI) { a += 2.0f * VEL_PI; }
    return a;
}

/* --------------------------------------------------------------------------
 * 开始一段：from -> to
 * 计算段长 L、运动方向 theta，并按梯形曲线算出峰值速度与加/减速段距离。
 * -------------------------------------------------------------------------- */
void VelPlan_Start(VelPlan_t *vp, const PathPoint *from, const PathPoint *to,
                   const VelPlan_Cfg *cfg, YawMode mode)
{
    float dx, dy;

    if ((vp == NULL) || (from == NULL) || (to == NULL) || (cfg == NULL))
    {
        if (vp != NULL) { vp->active = 0u; }
        return;
    }

    vp->x0 = from->x;
    vp->y0 = from->y;
    vp->x1 = to->x;
    vp->y1 = to->y;

    dx = to->x - from->x;
    dy = to->y - from->y;

    vp->L     = sqrtf(dx * dx + dy * dy);
    vp->theta = atan2f(dy, dx);

    vp->vmax = cfg->vmax;
    vp->acc  = cfg->acc;
    vp->dec  = cfg->dec;

    /* 纯时间前馈梯形参数（一次性算好，Update 按时间查表） */
    {
        float s_acc = vp->vmax * vp->vmax / (2.0f * vp->acc);
        float s_dec = vp->vmax * vp->vmax / (2.0f * vp->dec);

        if (vp->L >= (s_acc + s_dec))
        {
            vp->v_peak   = vp->vmax;
            vp->t_acc    = vp->v_peak / vp->acc;
            vp->t_cruise = (vp->L - s_acc - s_dec) / vp->v_peak;
        }
        else
        {
            vp->v_peak   = sqrtf(2.0f * vp->L * vp->acc * vp->dec / (vp->acc + vp->dec));
            vp->t_acc    = vp->v_peak / vp->acc;
            vp->t_cruise = 0.0f;
        }
        vp->t_total   = vp->t_acc + vp->t_cruise + vp->v_peak / vp->dec;
        vp->t_elapsed = 0.0f;
    }

    vp->mode       = mode;
    vp->target_yaw = wrap_pi(to->yaw);                       /* 初值，进入旋转阶段会被 VelPlan_BeginTurn 重算 */
    vp->delta_yaw  = wrap_pi(to->yaw - from->yaw);           /* 旋转增量：触发时保存，进入旋转阶段时以当前 yaw 重算 */
    vp->yaw_done   = 0u;   /* 每次触发重新进入转向阶段 */
    /* 有位移先走位移阶段，纯旋转（L≈0）直接进旋转阶段 */
    vp->phase      = (vp->L > 0.001f) ? PHASE_MOVE_RUN : PHASE_TURN;

    vp->active = 1u;
}

/* --------------------------------------------------------------------------
 * 每周期更新（纯时间前馈，不依赖位置）：
 *   1) 按已运行时间 t_elapsed 查梯形曲线得速度标量 v_des；
 *   2) 世界系期望速度 v_des*(cosθ, sinθ) 旋转到车体系得 (vx_des, vy_des)；
 *   3) 按朝向模式给出期望航向 yaw_des。
 * -------------------------------------------------------------------------- */
void VelPlan_Update(VelPlan_t *vp, float yaw, float dt,
                    float *vx_des, float *vy_des, float *yaw_des)
{
    float v_des, dtheta;

    if ((vp == NULL) || (vp->active == 0u))
    {
        if (vx_des  != NULL) { *vx_des  = 0.0f; }
        if (vy_des  != NULL) { *vy_des  = 0.0f; }
        if (yaw_des != NULL) { *yaw_des = yaw; }
        return;
    }

    if (dt <= 0.0f) { dt = 0.001f; }   /* 防御除零 */

    /* 纯时间前馈：按已运行时间查梯形曲线，不依赖位置 */
    vp->t_elapsed += dt;

    if (vp->t_elapsed < vp->t_acc)
    {
        v_des = vp->acc * vp->t_elapsed;                       /* 加速 */
    }
    else if (vp->t_elapsed < (vp->t_acc + vp->t_cruise))
    {
        v_des = vp->v_peak;                                    /* 匀速 */
    }
    else if (vp->t_elapsed < vp->t_total)
    {
        v_des = vp->v_peak - vp->dec * (vp->t_elapsed - vp->t_acc - vp->t_cruise);  /* 减速 */
    }
    else
    {
        v_des = 0.0f;                                          /* 时间走完，前馈归 0 */
    }

    /* 世界系期望速度 v_des*(cosθ, sinθ) -> 车体系（只需 yaw 做坐标旋转） */
    dtheta = vp->theta - yaw;
    if (vx_des != NULL) { *vx_des = v_des * cosf(dtheta); }
    if (vy_des != NULL) { *vy_des = v_des * sinf(dtheta); }

    /* 期望航向 */
    if (yaw_des != NULL)
    {
        /* 模式一不控 yaw：期望航向=当前航向（不转）；模式二转到目标 yaw 锁死 */
        *yaw_des = (vp->mode == YAW_MODE_TARGET_YAW) ? vp->target_yaw : yaw;
    }
}

/* --------------------------------------------------------------------------
 * 是否到达本段终点（剩余距离 < VEL_ARRIVE_TOL）
 * -------------------------------------------------------------------------- */
uint8_t VelPlan_PositionDone(const VelPlan_t *vp, float x, float y)
{
    float dx, dy, r;

    if ((vp == NULL) || (vp->active == 0u)) { return 1u; }

    dx = vp->x1 - x;
    dy = vp->y1 - y;
    r  = sqrtf(dx * dx + dy * dy);

    return (r < VEL_ARRIVE_TOL) ? 1u : 0u;
}

/* --------------------------------------------------------------------------
 * 进入旋转阶段：以「当前 yaw」为基准，目标 = 当前 yaw + delta_yaw
 * 每次触发旋转时都重新计算，保证每次都从当前位置再转 delta_yaw，
 * 不受触发目标点那一刻的 yaw 影响（解决第二次触发不转的问题）。
 * 返回：本次旋转的目标 yaw。
 * -------------------------------------------------------------------------- */
float VelPlan_BeginTurn(VelPlan_t *vp, float yaw)
{
    if (vp == NULL) { return yaw; }

    vp->target_yaw = wrap_pi(yaw + vp->delta_yaw);
    return vp->target_yaw;
}

/* --------------------------------------------------------------------------
 * 模式二转向阶段控制：转到 target_yaw 后释放 yaw（不再锁死）
 * 返回：1 = 还需继续控 yaw（转向中）；0 = 释放 / 不控
 * -------------------------------------------------------------------------- */
uint8_t VelPlan_YawControl(VelPlan_t *vp, float yaw)
{
    if ((vp == NULL) || (vp->active == 0u)) { return 0u; }
    if (vp->mode != YAW_MODE_TARGET_YAW)   { return 0u; }
    if (vp->yaw_done != 0u)                { return 0u; }

    /* 还没转到位：判断是否已到 */
    {
        float e_yaw = wrap_pi(vp->target_yaw - yaw);
        if (fabsf(e_yaw) < VEL_YAW_ARRIVE_TOL)
        {
            vp->yaw_done = 1u;   /* 转到位，释放 yaw */
            return 0u;
        }
    }
    return 1u;   /* 继续转向 */
}

/* --------------------------------------------------------------------------
 * 前馈速度规划是否走完（t_elapsed >= t_total）
 * -------------------------------------------------------------------------- */
uint8_t VelPlan_FeedforwardDone(const VelPlan_t *vp)
{
    if ((vp == NULL) || (vp->active == 0u)) { return 1u; }
    return (vp->t_elapsed >= vp->t_total) ? 1u : 0u;
}
