#ifndef __PATH_TRACKING_H
#define __PATH_TRACKING_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * ============================================================================
 * 路径跟随模块（PD 纠偏）
 *
 * 在速度规划给出的期望速度 (vx_des, vy_des) 与期望航向 yaw_des 基础上，
 * 用位置误差和航向误差做 PD 纠偏，输出最终下发到底盘的速度 (vx, vy, wz)。
 *
 *   最终速度 = 期望速度（前馈） + PD 纠偏（反馈）
 *
 * 坐标：vx/vy 为车体系（前/左），wz 逆时针为正。
 * ============================================================================
 */

/* PD 配置 */
typedef struct {
    float kp_pos, kd_pos;   /* 位置误差 PD */
    float kp_yaw, kd_yaw;   /* 航向误差 PD */
    float v_max, w_max;     /* 输出限幅 */
} Tracking_Cfg;

/* 跟踪器状态 */
typedef struct {
    float kp_pos, kd_pos;
    float kp_yaw, kd_yaw;
    float v_max, w_max;

    /* 上一周期误差（D 项差分用） */
    float ex_b_prev, ey_b_prev;
    float e_yaw_prev;
    uint8_t has_prev;   /* 首帧无历史误差 */
} Tracking_t;

/* 默认参数（可修改） */
#define TRK_DEFAULT_KP_POS   1.0f
#define TRK_DEFAULT_KD_POS   0.1f
#define TRK_DEFAULT_KP_YAW   1.5f
#define TRK_DEFAULT_KD_YAW   0.05f
#define TRK_DEFAULT_V_MAX    1.5f
#define TRK_DEFAULT_W_MAX    3.0f

/* 初始化 */
void Tracking_Init(Tracking_t *tr, const Tracking_Cfg *cfg);

/* 每周期更新：期望速度 + 实际位姿 + 目标点 -> 最终速度 */
void Tracking_Update(Tracking_t *tr,
                     float vx_des, float vy_des, float yaw_des,  /* 来自速度规划 */
                     float x, float y, float yaw,                /* 雷达实际位姿 */
                     float x_t, float y_t,                       /* 目标点 */
                     float dt,
                     float *vx, float *vy, float *wz);           /* 最终下发 */

#ifdef __cplusplus
}
#endif

#endif /* __PATH_TRACKING_H */
