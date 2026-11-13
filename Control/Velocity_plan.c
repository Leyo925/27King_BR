#include "velocity_plan.h"

#include <stddef.h>   /* NULL */
#include <math.h>

#define VEL_PI  3.14159265358979f

/* 数值限幅 */
static float clampf(float v, float lo, float hi)
{
    if (v > hi) { return hi; }
    if (v < lo) { return lo; }
    return v;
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

    vp->mode       = mode;
    vp->target_yaw = to->yaw;

    /* 梯形规划：判断能否达到 vmax */
    vp->s_acc = cfg->vmax * cfg->vmax / (2.0f * cfg->acc);
    vp->s_dec = cfg->vmax * cfg->vmax / (2.0f * cfg->dec);

    if (vp->L >= (vp->s_acc + vp->s_dec))
    {
        /* 有匀速段 */
        vp->v_peak = cfg->vmax;
    }
    else
    {
        /* 达不到 vmax，退化成三角形曲线 */
        vp->v_peak = sqrtf(2.0f * vp->L * cfg->acc * cfg->dec / (cfg->acc + cfg->dec));
        vp->s_acc  = vp->v_peak * vp->v_peak / (2.0f * cfg->acc);
        vp->s_dec  = vp->v_peak * vp->v_peak / (2.0f * cfg->dec);
    }

    vp->active = 1u;
}

/* --------------------------------------------------------------------------
 * 每周期更新：
 *   1) 由剩余距离反推已走距离 s，查梯形曲线得速度标量 v_des；
 *   2) 世界系期望速度 v_des*(cosθ, sinθ) 旋转到车体系得 (vx_des, vy_des)；
 *   3) 按朝向模式给出期望航向 yaw_des。
 * -------------------------------------------------------------------------- */
void VelPlan_Update(VelPlan_t *vp, float x, float y, float yaw,
                    float *vx_des, float *vy_des, float *yaw_des)
{
    float dx, dy, s_remain, s, v_des, dtheta;

    if ((vp == NULL) || (vp->active == 0u))
    {
        if (vx_des  != NULL) { *vx_des  = 0.0f; }
        if (vy_des  != NULL) { *vy_des  = 0.0f; }
        if (yaw_des != NULL) { *yaw_des = yaw; }
        return;
    }

    /* 剩余距离（已走距离 s = L - 剩余距离，不靠积分，更稳） */
    dx = vp->x1 - x;
    dy = vp->y1 - y;
    s_remain = sqrtf(dx * dx + dy * dy);
    if (s_remain > vp->L) { s_remain = vp->L; }

    s = vp->L - s_remain;
    if (s < 0.0f) { s = 0.0f; }

    /* 梯形：加速段 / 匀速段 / 减速段 */
    if (s < vp->s_acc)
    {
        v_des = sqrtf(2.0f * vp->acc * s);          /* 加速 */
    }
    else if (s < (vp->L - vp->s_dec))
    {
        v_des = vp->v_peak;                          /* 匀速 */
    }
    else
    {
        v_des = sqrtf(2.0f * vp->dec * s_remain);    /* 减速 */
    }
    v_des = clampf(v_des, 0.0f, vp->vmax);

    /* 世界系期望速度 v_des*(cosθ, sinθ) -> 车体系 */
    dtheta = vp->theta - yaw;
    if (vx_des != NULL) { *vx_des = v_des * cosf(dtheta); }
    if (vy_des != NULL) { *vy_des = v_des * sinf(dtheta); }

    /* 期望航向 */
    if (yaw_des != NULL)
    {
        *yaw_des = (vp->mode == YAW_MODE_TARGET_YAW) ? vp->target_yaw : vp->theta;
    }
}

/* --------------------------------------------------------------------------
 * 是否到达本段终点（剩余距离 < VEL_ARRIVE_TOL）
 * -------------------------------------------------------------------------- */
uint8_t VelPlan_Done(const VelPlan_t *vp, float x, float y)
{
    float dx, dy, r;

    if ((vp == NULL) || (vp->active == 0u)) { return 1u; }

    dx = vp->x1 - x;
    dy = vp->y1 - y;
    r  = sqrtf(dx * dx + dy * dy);

    return (r < VEL_ARRIVE_TOL) ? 1u : 0u;
}
