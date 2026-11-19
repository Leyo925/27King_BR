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

/* 自动模式朝向：YAW_MODE_NONE=不控 yaw（纯位置）/ YAW_MODE_TARGET_YAW=转到增量 yaw 并锁死 */
#define AUTO_YAW_MODE  YAW_MODE_TARGET_YAW

/* 雷达相对车体中心的偏移（车体系，m），后续按实际安装位置填 */
#define RADAR_OFFSET_X  0.273f
#define RADAR_OFFSET_Y  0.0f

/* 雷达离线判定超时 (ms) */
#define RADAR_LOST_TIMEOUT_MS  500u

/* 手动摇杆速度量程 */
#define MANUAL_V_MAX  3.0f   /* 最大线速度 (m/s) */
#define MANUAL_W_MAX  3.14f   /* 最大角速度 (rad/s) */
#define RC_RANGE      660.0f /* 摇杆满量程（|ch| 最大值，DBUS 11bit 减中值 1024） */

/* 底盘控制固定周期（us）：主循环用 DWT 忙等补齐到该周期，替代 osDelay 的调度抖动 */
#define CHASSIS_CTRL_PERIOD_US  1000u

/* ==================== 全局对象 ==================== */
static Chassis_TypeDef chassis;
static VelPlan_t       vel_plan;
static Tracking_t      tracking;
static Odom_t          odom;

/* 融合位姿：雷达在线=雷达位姿(含偏移)，离线=里程计位姿 */
static float pose_x, pose_y, pose_yaw;

/* 雷达状态机 */
static uint8_t  radar_online      = 0u;
static uint32_t radar_last_frames = 0u;
static uint32_t radar_last_tick   = 0u;

/* 自动跑点运行标志 */
static uint8_t auto_running = 0u;
static uint8_t prev_s1      = RC_SW_DOWN;   /* 初始视为已在自动档，避免上电误触发 */

/* 法向 PD 状态（运动方向法向纠偏） */
static float   lat_e_n_prev = 0.0f;
static uint8_t lat_has_prev = 0u;

/* 最终下发速度（调试观察用，Watch 里看 g_cmd_vx/vy/wz） */
volatile float g_cmd_vx = 0.0f;
volatile float g_cmd_vy = 0.0f;
volatile float g_cmd_wz = 0.0f;

/* ==================== 调参结构体（Watch 里只加这两个名字即可改全部） ==================== */
/* 位姿 PD 与输出限幅调参 */
typedef struct {
    float kp_pos;   /* 位置误差 P */
    float kd_pos;   /* 位置误差 D */
    float kp_yaw;   /* 航向误差 P */
    float kd_yaw;   /* 航向误差 D */
    float kp_n;     /* 法向误差 P（运动方向法向纠偏） */
    float kd_n;     /* 法向误差 D */
    float v_max;    /* 线速度输出限幅 (m/s) */
    float w_max;    /* 角速度输出限幅 (rad/s) */
} Tune_Track_t;

/* 目标点增量调参 */
typedef struct {
    float dx;    /* 每次触发 x 方向增量 (m) */
    float dy;    /* 每次触发 y 方向增量 (m) */
    float dyaw;  /* 每次触发 yaw 增量 (rad) */
} Tune_Target_t;

volatile Tune_Track_t  g_tune_track  = { 4.5f, 0.25f, 2.0f, 0.1f, 1.5f, 0.05f, 3.0f, 6.28f };
volatile Tune_Target_t g_tune_target = { 5.0f, 0.0f, 3.1415926f };

/* 本段速度规划总时长（Watch 观察用，触发目标点后更新） */
volatile float g_plan_t_total = 0.0f;

/* 跑点起止位姿记录（Watch 观察：验证实际位移 vs 期望 dx/dy/dyaw） */
volatile float g_start_x = 0.0f, g_start_y = 0.0f, g_start_yaw = 0.0f;
volatile float g_end_x   = 0.0f, g_end_y   = 0.0f, g_end_yaw   = 0.0f;

/* --------------------------------------------------------------------------
 * 统一下发：记录最终速度供 Watch 观察
 * -------------------------------------------------------------------------- */
static void chassis_move(float vx, float vy, float wz, float dt)
{
    g_cmd_vx = vx;
    g_cmd_vy = vy;
    g_cmd_wz = wz;
    Chassis_Move(&chassis, vx, vy, wz, dt);
}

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
    Radar_Init();

    /* 里程计（绑定底盘，取安装方向 dir） */
    Odom_Init(&odom, &chassis);

    /* 路径跟随 PD（初值来自 Watch 可改的 g_tune_track 结构体） */
    tcfg.kp_pos = g_tune_track.kp_pos;
    tcfg.kd_pos = g_tune_track.kd_pos;
    tcfg.kp_yaw = g_tune_track.kp_yaw;
    tcfg.kd_yaw = g_tune_track.kd_yaw;
    tcfg.v_max  = g_tune_track.v_max;
    tcfg.w_max  = g_tune_track.w_max;
    Tracking_Init(&tracking, &tcfg);
}

/* --------------------------------------------------------------------------
 * 雷达在线/离线判断：frames 持续增长=在线，超时不变=离线
 * -------------------------------------------------------------------------- */
static void update_radar_state(void)
{
    const Radar_Data *r = Radar_Get();
    uint32_t now = HAL_GetTick();

    if (r->frames != radar_last_frames)
    {
        radar_last_frames = r->frames;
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
        const Radar_Data *r = Radar_Get();
        float c = cosf(r->yaw);
        float s = sinf(r->yaw);

        /* 雷达安装点 -> 车体中心（减偏移在车体系的旋转） */
        pose_x   = r->x - (RADAR_OFFSET_X * c - RADAR_OFFSET_Y * s);
        pose_y   = r->y - (RADAR_OFFSET_X * s + RADAR_OFFSET_Y * c);
        pose_yaw = r->yaw;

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
    const float PI = 3.14159265358979f;
    PathPoint   from, to;
    VelPlan_Cfg cfg;
    float       dyaw;

    /* dyaw 归一化到 [-pi, pi]，避免增量本身超过 ±pi */
    dyaw = g_tune_target.dyaw;
    while (dyaw >  PI) { dyaw -= 2.0f * PI; }
    while (dyaw < -PI) { dyaw += 2.0f * PI; }

    from.x = pose_x;   from.y = pose_y;   from.yaw = pose_yaw;
    to.x   = pose_x + g_tune_target.dx;
    to.y   = pose_y + g_tune_target.dy;
    to.yaw = pose_yaw + dyaw;

    cfg.vmax = VEL_DEFAULT_VMAX;
    cfg.acc  = VEL_DEFAULT_ACC;
    cfg.dec  = VEL_DEFAULT_DEC;

    VelPlan_Start(&vel_plan, &from, &to, &cfg, AUTO_YAW_MODE);
    g_plan_t_total = vel_plan.t_total;   /* 暴露总时长供 Watch 观察 */

    /* 复位跟踪器历史误差，避免第二次触发首帧 D 项尖峰 */
    tracking.has_prev   = 0u;
    tracking.ex_b_prev  = 0.0f;
    tracking.ey_b_prev  = 0.0f;
    tracking.e_yaw_prev = 0.0f;

    /* 复位法向 PD 历史误差 */
    lat_e_n_prev = 0.0f;
    lat_has_prev = 0u;

    /* 记录起点（验证实际位移 vs 期望 dx/dy/dyaw 用） */
    g_start_x   = pose_x;
    g_start_y   = pose_y;
    g_start_yaw = pose_yaw;

    auto_running = 1u;
}

/* --------------------------------------------------------------------------
 * 算增量：输入雷达/世界目标点 (x, y, yaw)，输出相对当前位姿的增量
 *   dx/dy  = 目标 - 当前（位置增量）
 *   dyaw    = 目标 yaw - 当前 yaw（航向增量，已归一化到 [-pi, pi]）
 * 用法：
 *   calc_target_delta(x, y, yaw, &dx, &dy, &dyaw);
 *   g_tune_target.dx = dx; g_tune_target.dy = dy; g_tune_target.dyaw = dyaw;
 *   trigger_target();   // 之后走现有增量逻辑，完全一致
 * -------------------------------------------------------------------------- */
static void calc_target_delta(float x, float y, float yaw,
                              float *dx, float *dy, float *dyaw)
{
    const float PI = 3.14159265358979f;
    float d;

    *dx = x - pose_x;
    *dy = y - pose_y;

    d = yaw - pose_yaw;
    while (d >  PI) { d -= 2.0f * PI; }
    while (d < -PI) { d += 2.0f * PI; }
    *dyaw = d;
}

/* --------------------------------------------------------------------------
 * 手动摇操
 *   vx = ch[3]（左摇杆上下，上推正=前进）
 *   vy = -ch[2]（左摇杆左右，左推负->正=左移）
 *   wz = -ch[0]（右摇杆左右，左推负->正=逆时针）
 * -------------------------------------------------------------------------- */
static void manual_mode(const RC_ctrl_t *rc, float dt)
{
    float vx =  (float)rc->rc.ch[3] / RC_RANGE * MANUAL_V_MAX;
    float vy = -(float)rc->rc.ch[2] / RC_RANGE * MANUAL_V_MAX;
    float wz = -(float)rc->rc.ch[0] / RC_RANGE * MANUAL_W_MAX;

    chassis_move(vx, vy, wz, dt);
}

/* --------------------------------------------------------------------------
 * 法向 PD：在运动方向 theta 的法向上做纠偏，保证车不偏离运动方向
 * 输出法向速度 v_n（世界系，左为正），由调用方叠加到下发速度上
 * -------------------------------------------------------------------------- */
static void lateral_pd(float theta, float x, float y, float x_t, float y_t,
                       float dt, float *v_n)
{
    float ex  = x_t - x;
    float ey  = y_t - y;
    float e_n = -ex * sinf(theta) + ey * cosf(theta);
    float de_n;

    if (dt <= 0.0f) { dt = 0.001f; }

    if (lat_has_prev != 0u)
    {
        de_n = (e_n - lat_e_n_prev) / dt;
    }
    else
    {
        de_n = 0.0f;
        lat_has_prev = 1u;
    }
    lat_e_n_prev = e_n;

    *v_n = g_tune_track.kp_n * e_n + g_tune_track.kd_n * de_n;
}

/* --------------------------------------------------------------------------
 * 自动跑点执行：速度规划 -> PD 纠偏 -> 下发；到达 -> 刹车
 * -------------------------------------------------------------------------- */
static void auto_execute(float dt)
{
    float vx_des, vy_des, yaw_des;
    float vx, vy, wz;
    uint8_t enable_pos = 0u;
    uint8_t enable_yaw = 0u;

    /* 速度规划：期望速度（纯时间前馈，只看航向做坐标旋转） */
    VelPlan_Update(&vel_plan, pose_yaw, dt,
                   &vx_des, &vy_des, &yaw_des);

    switch (vel_plan.phase)
    {
    case PHASE_MOVE_RUN:
        /* 位移-前馈跑：纯速度规划，不用位置 PD，不旋转 */
        enable_pos = 0u;
        enable_yaw = 0u;
        if (VelPlan_FeedforwardDone(&vel_plan))
        {
            vel_plan.phase = PHASE_MOVE_CORRECT;
            g_end_x   = pose_x;
            g_end_y   = pose_y;
            g_end_yaw = pose_yaw;
        }
        break;

    case PHASE_MOVE_CORRECT:
        /* 位移-修正：不旋转；位置 PD 暂不使用（enable_pos 保持 0），
         * Tracking_Update 里的位置 PD 实现保留，后续别处传 enable_pos=1 即可用 */
        enable_yaw = 0u;
        if (VelPlan_PositionDone(&vel_plan, pose_x, pose_y))
        {
            if (vel_plan.mode == YAW_MODE_TARGET_YAW)
            {
                vel_plan.phase = PHASE_TURN;   /* 位置到位，再旋转 dyaw */
                VelPlan_BeginTurn(&vel_plan, pose_yaw);   /* 以到位时的 yaw 为基准，目标 = yaw + delta_yaw */
            }
            else
            {
                auto_running = 0u;
                chassis_move(0.0f, 0.0f, 0.0f, dt);
                return;
            }
        }
        break;

    case PHASE_TURN:
        /* 旋转：航向 PD 转 dyaw，转到位后结束 */
        enable_pos = 0u;
        if (VelPlan_YawControl(&vel_plan, pose_yaw) == 0u)
        {
            auto_running = 0u;
            chassis_move(0.0f, 0.0f, 0.0f, dt);
            return;
        }
        enable_yaw = 1u;
        break;
    }

    /* 位姿 PD 纠偏 -> 最终速度 */
    Tracking_Update(&tracking,
                    vx_des, vy_des, yaw_des,
                    pose_x, pose_y, pose_yaw,
                    vel_plan.x1, vel_plan.y1,
                    enable_pos, enable_yaw,
                    dt, &vx, &vy, &wz);

    /* 法向 PD：运动方向法向纠偏（RUN/CORRECT 全程生效，TURN 阶段跳过） */
    if (vel_plan.phase != PHASE_TURN)
    {
        float v_n    = 0.0f;
        float dtheta = vel_plan.theta - pose_yaw;
        lateral_pd(vel_plan.theta, pose_x, pose_y,
                   vel_plan.x1, vel_plan.y1, dt, &v_n);
        vx -= v_n * sinf(dtheta);
        vy += v_n * cosf(dtheta);
    }

    chassis_move(vx, vy, wz, dt);
}

/* --------------------------------------------------------------------------
 * 底盘任务主循环
 * -------------------------------------------------------------------------- */
void Task_Chassis(void *argument)
{
    uint32_t dwt_last;
    uint64_t period_next;   /* 下一固定周期目标时刻（us） */
    (void)argument;

    chassis_app_init();
    dwt_last    = DWT->CYCCNT;
    period_next = DWT_GetTimeline_us();

    for (;;)
    {
        const volatile RC_ctrl_t *rc;
        uint8_t s1;
        float   dt;

        /* 固定节拍：忙等补齐到 CHASSIS_CTRL_PERIOD_US，替代 osDelay（调度抖动不影响周期） */
        uint64_t now_us;
        period_next += CHASSIS_CTRL_PERIOD_US;
        now_us = DWT_GetTimeline_us();
        if (now_us < period_next)
        {
            DWT_Delay_us((uint32_t)(period_next - now_us));
        }
        else
        {
            period_next = now_us;   /* 处理超时，重新锚定避免追赶 */
        }

        dt = DWT_GetDeltaT(&dwt_last);
        if (dt > 0.05f) { dt = 0.05f; }   /* 防御：任务卡顿 */

        /* 把 Watch 改的调参值实时刷到跟踪器（PD / 限幅） */
        tracking.kp_pos = g_tune_track.kp_pos;
        tracking.kd_pos = g_tune_track.kd_pos;
        tracking.kp_yaw = g_tune_track.kp_yaw;
        tracking.kd_yaw = g_tune_track.kd_yaw;
        tracking.v_max  = g_tune_track.v_max;
        tracking.w_max  = g_tune_track.w_max;

        rc = get_remote_control_point();
        s1 = (uint8_t)rc->rc.s[1];

        /* 雷达状态 + 融合位姿 */
        update_radar_state();
        Odom_Update(&odom, dt);
        update_fused_pose();

        /* S1 拨到自动档(2)的上升沿触发一次目标点 */
        if ((prev_s1 != RC_SW_DOWN) && (s1 == RC_SW_DOWN))
        {
            trigger_target();
        }
        prev_s1 = s1;

        /* 模式分发 */
        if (RC_IsLost() != 0u)
        {
            auto_running = 0u;
            chassis_move(0.0f, 0.0f, 0.0f, dt);   /* 失联急停 */
        }
        else if (s1 == RC_SW_UP)
        {
            auto_running = 0u;
            manual_mode(rc, dt);                /* 手动摇操 */
        }
				
        else if (s1 == RC_SW_DOWN)
        {
            if (auto_running != 0u)
            {
                auto_execute(dt);               /* 自动跑点 */
            }
            else
            {
                chassis_move(0.0f, 0.0f, 0.0f, dt); /* 等待触发 */
            }
        }
        else
        {
            auto_running = 0u;
            chassis_move(0.0f, 0.0f, 0.0f, dt);     /* 中间档待机 */
        }
    }
}
