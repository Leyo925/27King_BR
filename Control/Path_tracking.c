#include "path_tracking.h"

#include <stddef.h>   /* NULL */
#include <math.h>

#define TRK_PI  3.14159265358979f

/*
 * ============================================================================
 * 方向符号集中区（调试方向时改这里，不用满文件找）
 *
 *   YAW_ERR_SIGN：航向误差符号。e_yaw = (yaw_des - yaw) * YAW_ERR_SIGN。
 *                 若车转向反了，改成 -1。
 *   POS_X_SIGN / POS_Y_SIGN：位置误差在 x/y 方向上的符号，方向反了改成 -1。
 * ============================================================================
 */
#define YAW_ERR_SIGN   (1.0f)
#define POS_X_SIGN     (1.0f)
#define POS_Y_SIGN     (1.0f)

/* 数值限幅 */
static float clampf(float v, float lo, float hi)
{
    if (v > hi) { return hi; }
    if (v < lo) { return lo; }
    return v;
}

/* 角度归一化到 [-pi, pi] */
static float wrap_pi(float a)
{
    while (a >  TRK_PI) { a -= 2.0f * TRK_PI; }
    while (a < -TRK_PI) { a += 2.0f * TRK_PI; }
    return a;
}

/* --------------------------------------------------------------------------
 * 初始化
 * -------------------------------------------------------------------------- */
void Tracking_Init(Tracking_t *tr, const Tracking_Cfg *cfg)
{
    if ((tr == NULL) || (cfg == NULL)) { return; }

    tr->kp_pos = cfg->kp_pos;
    tr->kd_pos = cfg->kd_pos;
    tr->kp_yaw = cfg->kp_yaw;
    tr->kd_yaw = cfg->kd_yaw;
    tr->v_max  = cfg->v_max;
    tr->w_max  = cfg->w_max;

    tr->ex_b_prev  = 0.0f;
    tr->ey_b_prev  = 0.0f;
    tr->e_yaw_prev = 0.0f;
    tr->has_prev   = 0u;
}

/* --------------------------------------------------------------------------
 * 每周期更新
 * -------------------------------------------------------------------------- */
void Tracking_Update(Tracking_t *tr,
                     float vx_des, float vy_des, float yaw_des,
                     float x, float y, float yaw,
                     float x_t, float y_t,
                     uint8_t enable_pos,
                     uint8_t enable_yaw,
                     float dt,
                     float *vx, float *vy, float *wz)
{
    float ex, ey, ex_b, ey_b, e_yaw;
    float dex_b, dey_b, de_yaw;
    float dvx, dvy, dwz;
    float sin_yaw, cos_yaw;

    if (dt <= 0.0f) { dt = 0.001f; }   /* 防御除零 */

    /* ---- 世界系位置误差 ---- */
    ex = POS_X_SIGN * (x_t - x);
    ey = POS_Y_SIGN * (y_t - y);

    /* ---- 世界系 -> 车体系 ---- */
    sin_yaw = sinf(yaw);
    cos_yaw = cosf(yaw);
    ex_b =  cos_yaw * ex + sin_yaw * ey;
    ey_b = -sin_yaw * ex + cos_yaw * ey;

    /* ---- 航向误差（归一化到 [-pi, pi]） ---- */
    e_yaw = wrap_pi(YAW_ERR_SIGN * (yaw_des - yaw));

    /* ---- D 项：误差差分 ---- */
    if (tr->has_prev != 0u)
    {
        dex_b  = (ex_b  - tr->ex_b_prev)  / dt;
        dey_b  = (ey_b  - tr->ey_b_prev)  / dt;
        de_yaw = wrap_pi(e_yaw - tr->e_yaw_prev) / dt;   /* wrap 后差分，消除 ±π 跳变尖峰 */
    }
    else
    {
        dex_b = 0.0f; dey_b = 0.0f; de_yaw = 0.0f;
        tr->has_prev = 1u;
    }

    /* 更新历史误差 */
    tr->ex_b_prev  = ex_b;
    tr->ey_b_prev  = ey_b;
    tr->e_yaw_prev = e_yaw;

    /* ---- PD 纠偏量 ---- */
    /* 前馈跑阶段（enable_pos=0）不用位置 PD；修正阶段才启用 */
    if (enable_pos != 0u)
    {
        dvx = tr->kp_pos * ex_b + tr->kd_pos * dex_b;
        dvy = tr->kp_pos * ey_b + tr->kd_pos * dey_b;
    }
    else
    {
        dvx = 0.0f;
        dvy = 0.0f;
    }

    /* 模式一（不控 yaw）时 wz=0，完全不干预航向 */
    if (enable_yaw != 0u)
    {
        dwz = tr->kp_yaw * e_yaw + tr->kd_yaw * de_yaw;
    }
    else
    {
        dwz = 0.0f;
    }

    /* ---- 合成（前馈 + 反馈）并限幅 ---- */
    if (vx != NULL) { *vx = clampf(vx_des + dvx, -tr->v_max, tr->v_max); }
    if (vy != NULL) { *vy = clampf(vy_des + dvy, -tr->v_max, tr->v_max); }
    if (wz != NULL) { *wz = clampf(dwz, -tr->w_max, tr->w_max); }
}
