/*****************************************************************************
 * Task_Chassis.c —— 底盘控制任务
 *
 * 模式（由遥控器左上拨杆 S1 = rc.s[1] 切换，1/2/3 三档）：
 *   S1 = RC_SW_DOWN(2)  手动摇操：左摇杆平移、右摇杆左右旋转
 *   S1 = RC_SW_UP(1)    自动跑点：增量目标点 -> 速度规划 -> 位姿 PD -> 下发
 *   S1 = RC_SW_MID(3)   待机：停车保持
 *   遥控器失联           急停
 *
 * 自动跑点闭环：
 *   拨杆拨到自动档(1)的上升沿触发一次增量目标点
 *     -> 梯形速度规划(期望速度 vx_des/vy_des/yaw_des)
 *     -> 位姿 PD 纠偏(位置+航向) -> 麦轮逆解下发
 *     -> 电机 rpm 反馈 -> 正解+积分(里程计) -> 位姿闭环
 *   位姿来源：雷达在线用雷达(含偏移)，雷达离线用里程计。
 *****************************************************************************/
#include "Task_Chassis.h"

#include "cmsis_os2.h"

#include "main.h"
#include "fdcan.h"

#include "bsp_sr.h"
#include "bsp_dwt.h"
#include "bsp_vesc_can.h"

#include "Motor_vesc.h"
#include "Radar_uart.h"
#include "odom.h"

#include "path_plan.h"
#include "velocity_plan.h"
#include "path_tracking.h"

#include <math.h>

/* ==================== 自动跑点目标接口（改这里 = 改目标点）==================== */
#define TARGET_DX     3.0f   /* 每次触发 x 方向增量 (m) */
#define TARGET_DY     0.0f   /* 每次触发 y 方向增量 (m) */
#define TARGET_DYAW   0.0f   /* 每次触发 yaw 增量 (rad) */

/* 自动模式朝向：YAW_MODE_FOLLOW_DIR=约束朝向 / YAW_MODE_TARGET_YAW=不约束朝向 */
#define AUTO_YAW_MODE  YAW_MODE_FOLLOW_DIR

/* 雷达相对车体中心的偏移（车体系，m），后续按实际安装位置填 */
#define RADAR_OFFSET_X  0.0f
#define RADAR_OFFSET_Y  0.0f

/* 雷达离线判定超时 (ms) */
#define RADAR_LOST_TIMEOUT_MS  500u

/* 手动摇杆速度量程 */
#define MANUAL_V_MAX  1.5f   /* 最大线速度 (m/s) */
#define MANUAL_W_MAX  3.0f   /* 最大角速度 (rad/s) */
#define RC_RANGE      660.0f /* 摇杆满量程（|ch| 最大值，DBUS 11bit 减中值 1024） */

/* ==================== 全局对象 ==================== */
static Chassis_TypeDef chassis;
static VelPlan_t       vel_plan;
static Tracking_t      tracking;
static Odom_t          odom;
static Radar_Data      radar;

/* 融合位姿：雷达在线=雷达位姿(含偏移)，离线=里程计位姿 */
static float pose_x, pose_y, pose_yaw;

/* 雷达状态机 */
static uint8_t  radar_online      = 0u;
static uint32_t radar_last_frames = 0u;
static uint32_t radar_last_tick   = 0u;

/* 自动跑点运行标志 */
static uint8_t auto_running = 0u;
static uint8_t prev_s1      = RC_SW_UP;   /* 初始视为已在自动档，避免上电误触发 */

/* --------------------------------------------------------------------------
 * 应用初始化（任务启动时执行一次）
 * -------------------------------------------------------------------------- */
static void chassis_app_init(void)
{
    Tracking_Cfg tcfg;

    /* 高精度时钟 */
    DWT_Init(480);

    /* 遥控器 */
    remote_control_init();

    /* 电机：FDCAN2 已在 main() 里 MX_FDCAN2_Init */
    VESC_Can_Init(&hfdcan2);
    VESC_Motors_Init(&hfdcan2);
    Chassis_Init(&chassis, &Vesc_Motor_U8[1], &Vesc_Motor_U8[2],
                 &Vesc_Motor_U8[3], &Vesc_Motor_U8[4]);

    /* 雷达 */
    Radar_RegisterHandle(&radar);
    Radar_Init();

    /* 里程计（绑定底盘，取安装方向 dir） */
    Odom_Init(&odom, &chassis);

    /* 路径跟随 PD */
    tcfg.kp_pos = TRK_DEFAULT_KP_POS;
    tcfg.kd_pos = TRK_DEFAULT_KD_POS;
    tcfg.kp_yaw = TRK_DEFAULT_KP_YAW;
    tcfg.kd_yaw = TRK_DEFAULT_KD_YAW;
    tcfg.v_max  = TRK_DEFAULT_V_MAX;
    tcfg.w_max  = TRK_DEFAULT_W_MAX;
    Tracking_Init(&tracking, &tcfg);
}

/* --------------------------------------------------------------------------
 * 雷达在线/离线判断：frames 持续增长=在线，超时不变=离线
 * -------------------------------------------------------------------------- */
static void update_radar_state(void)
{
    uint32_t now = HAL_GetTick();

    if (radar.frames != radar_last_frames)
    {
        radar_last_frames = radar.frames;
        radar_last_tick   = now;
        radar_online      = 1u;
    }
    else if ((uint32_t)(now - radar_last_tick) > RADAR_LOST_TIMEOUT_MS)
    {
        radar_online = 0u;
    }
}

/* --------------------------------------------------------------------------
 * 融合位姿：雷达在线用雷达(含偏移)并校准里程计，离线用里程计
 * -------------------------------------------------------------------------- */
static void update_fused_pose(void)
{
    if (radar_online != 0u)
    {
        float c = cosf(radar.yaw);
        float s = sinf(radar.yaw);

        /* 雷达安装点 -> 车体中心（减偏移在车体系的旋转） */
        pose_x   = radar.x - (RADAR_OFFSET_X * c - RADAR_OFFSET_Y * s);
        pose_y   = radar.y - (RADAR_OFFSET_X * s + RADAR_OFFSET_Y * c);
        pose_yaw = radar.yaw;

        /* 用雷达位姿校准里程计，离线切换时从该点继续积分 */
        Odom_SetPose(&odom, pose_x, pose_y, pose_yaw);
    }
    else
    {
        pose_x   = odom.x;
        pose_y   = odom.y;
        pose_yaw = odom.yaw;
    }
}

/* --------------------------------------------------------------------------
 * 触发一次增量目标点
 * -------------------------------------------------------------------------- */
static void trigger_target(void)
{
    PathPoint   from, to;
    VelPlan_Cfg cfg;

    from.x = pose_x;   from.y = pose_y;   from.yaw = pose_yaw;
    to.x   = pose_x + TARGET_DX;
    to.y   = pose_y + TARGET_DY;
    to.yaw = pose_yaw + TARGET_DYAW;

    cfg.vmax = VEL_DEFAULT_VMAX;
    cfg.acc  = VEL_DEFAULT_ACC;
    cfg.dec  = VEL_DEFAULT_DEC;

    VelPlan_Start(&vel_plan, &from, &to, &cfg, AUTO_YAW_MODE);
    auto_running = 1u;
}

/* --------------------------------------------------------------------------
 * 手动摇操
 *   vx = ch[3]（左摇杆上下，上推正=前进）
 *   vy = -ch[2]（左摇杆左右，左推负->正=左移）
 *   wz = -ch[0]（右摇杆左右，左推负->正=逆时针）
 * -------------------------------------------------------------------------- */
static void manual_mode(const RC_ctrl_t *rc)
{
    float vx =  (float)rc->rc.ch[3] / RC_RANGE * MANUAL_V_MAX;
    float vy = -(float)rc->rc.ch[2] / RC_RANGE * MANUAL_V_MAX;
    float wz = -(float)rc->rc.ch[0] / RC_RANGE * MANUAL_W_MAX;

    Chassis_Move(&chassis, vx, vy, wz);
}

/* --------------------------------------------------------------------------
 * 自动跑点执行：速度规划 -> PD 纠偏 -> 下发；到达 -> 刹车
 * -------------------------------------------------------------------------- */
static void auto_execute(float dt)
{
    float vx_des, vy_des, yaw_des;
    float vx, vy, wz;

    /* 速度规划：期望速度 */
    VelPlan_Update(&vel_plan, pose_x, pose_y, pose_yaw,
                   &vx_des, &vy_des, &yaw_des);

    /* 到达判定 -> 刹车停止 */
    if (VelPlan_Done(&vel_plan, pose_x, pose_y))
    {
        auto_running = 0u;
        Chassis_Move(&chassis, 0.0f, 0.0f, 0.0f);
        return;
    }

    /* 位姿 PD 纠偏 -> 最终速度 */
    Tracking_Update(&tracking,
                    vx_des, vy_des, yaw_des,
                    pose_x, pose_y, pose_yaw,
                    vel_plan.x1, vel_plan.y1,
                    dt, &vx, &vy, &wz);

    Chassis_Move(&chassis, vx, vy, wz);
}

/* --------------------------------------------------------------------------
 * 底盘任务主循环
 * -------------------------------------------------------------------------- */
void Task_Chassis(void *argument)
{
    uint32_t dwt_last;
    (void)argument;

    chassis_app_init();
    dwt_last = DWT->CYCCNT;

    for (;;)
    {
        const RC_ctrl_t *rc;
        uint8_t          s1;
        float            dt = DWT_GetDeltaT(&dwt_last);

        if (dt > 0.05f) { dt = 0.05f; }   /* 防御：任务卡顿 */

        rc = get_remote_control_point();
        s1 = (uint8_t)rc->rc.s[1];

        /* 雷达状态 + 融合位姿 */
        update_radar_state();
        Odom_Update(&odom, dt);
        update_fused_pose();

        /* S1 拨到自动档(1)的上升沿触发一次目标点 */
        if ((prev_s1 != RC_SW_UP) && (s1 == RC_SW_UP))
        {
            trigger_target();
        }
        prev_s1 = s1;

        /* 模式分发 */
        if (RC_IsLost() != 0u)
        {
            auto_running = 0u;
            Chassis_Move(&chassis, 0.0f, 0.0f, 0.0f);   /* 失联急停 */
        }
        else if (s1 == RC_SW_DOWN)
        {
            auto_running = 0u;
            manual_mode(rc);                              /* 手动摇操 */
        }
        else if (s1 == RC_SW_UP)
        {
            if (auto_running != 0u)
            {
                auto_execute(dt);                         /* 自动跑点 */
            }
            else
            {
                Chassis_Move(&chassis, 0.0f, 0.0f, 0.0f); /* 等待触发 */
            }
        }
        else
        {
            auto_running = 0u;
            Chassis_Move(&chassis, 0.0f, 0.0f, 0.0f);     /* 中间档待机 */
        }

        osDelay(1);
    }
}
