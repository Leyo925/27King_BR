/*****************************************************************************
 * Task_Chassis.c —— 底盘控制任务
 *
 * 模式（由遥控器左上拨杆 S1 = rc.s[1] 切换，1/2/3 三档）：
 *   S1 = RC_SW_UP(1)    手动摇操：左摇杆平移、右摇杆左右旋转
 *   S1 = RC_SW_DOWN(2)  全自动跟随点表（g_route_enable = 1 时）
 *   S1 = RC_SW_MID(3)   待机：停车保持
 *   遥控器失联           急停
 *
 * 抬升（Task_Lift）：四个 M2006 始终 30 mm，与拨杆 / 摇杆无关。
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
#include "can_router.h"   /* 上行路由：VESC / M2006 反馈统一在这里分发 */

#include "path_plan.h"
#include "velocity_plan.h"
#include "path_tracking.h"
#include "route_table.h"

#include <math.h>

/* 自动模式朝向：YAW_MODE_NONE=不控 yaw（纯位置）/ YAW_MODE_TARGET_YAW=转到增量 yaw 并锁死 */
#define AUTO_YAW_MODE  YAW_MODE_TARGET_YAW

/* 点表单位换算：毫米 -> 米 */
#define MM2M           0.001f

/* 前馈速度加速度限幅 (m/s²)，防止速度突变，取点表 amax=1.5 */
#define ROUTE_ACC       1.5f

/* 雷达相对车体中心的偏移（车体系，m），后续按实际安装位置填 */
#define RADAR_OFFSET_X  (-0.122665f)   /* 雷达在车体中心后方 122.665 mm（车体系 x 向前，故为负） */
#define RADAR_OFFSET_Y  0.0f

/* 雷达离线判定超时 (ms) */
#define RADAR_LOST_TIMEOUT_MS  500u

/* 雷达位姿保护：雷达是低频阶跃数据，若原样进 1kHz 位置/航向 PD，
 * 每帧跳变会被 1ms 差分放大成一次速度冲击（里程计每周期连续更新所以没有这问题）。
 *   - 单帧跳变超限：判异常帧丢弃（定位跳变/错误帧）
 *   - 连续丢帧超限：强制接受（防止丢帧后永远拒绝）
 *   - 一阶低通：把帧阶跃摊成连续小步；帧更新当周期跳过 D 项 */
#define RADAR_POSE_MAX_JUMP_M     0.20f   /* 单帧位移跳变上限 (m) */
#define RADAR_POSE_MAX_JUMP_RAD   0.35f   /* 单帧航向跳变上限 (rad) */
#define RADAR_POSE_MAX_REJECT     5u      /* 连续丢帧上限，超过强制接受 */

#define RADAR_POSE_LPF_TAU_S      0.05f   /* 位姿一阶低通时间常数 (s) */
/* A 阶段（前往起点）参数：
 * 雷达位姿是低频阶跃数据，若按 1.5m/s 上限冲向起点，会在目标附近大范围来回冲，
 * 因此 A 阶段单独限速，并放宽到位阈值（进入跟随后法向/航向 PD 会继续纠偏） */
#define ROUTE_START_YAW_TOL       0.15f   /* 航向到位阈值 (rad)，雷达 yaw 噪声大，2.9° 过严 */
#define ROUTE_START_VMAX          0.60f   /* A 阶段限速 (m/s)，抑制低频位姿下的来回冲 */
#define ROUTE_START_ARRIVE_TOL    0.08f   /* A 阶段到位距离 (m) */
#define ROUTE_START_TIMEOUT_S     20.0f   /* A 阶段超时 (s)：兜底，防止永远卡在前往起点 */

/* 跟随阶段点推进条件（缺一不可的"到点"改成三选一，避免单点卡死拖垮整条轨迹）：
 *   ① 到点：离目标点 < VEL_ARRIVE_TOL
 *   ② 越过：沿"上一点->当前点"段方向已超过当前点 ROUTE_PASS_MARGIN_M（横向偏差交给法向 PD）
 *   ③ 停滞超时：单点超过 ROUTE_STALL_TIMEOUT_S 仍未推进，强制推进 */
#define ROUTE_PASS_MARGIN_M       0.02f   /* 越过判定余量 (m) */
#define ROUTE_PASS_MAX_DIST_M     0.50f   /* 越过判定最大距离 (m)，防止远处斜穿误判 */
#define ROUTE_STALL_TIMEOUT_S     3.0f    /* 单点停滞超时 (s) */

/* 手动摇杆速度量程 */
#define MANUAL_V_MAX  3.0f   /* 最大线速度 (m/s) */
#define MANUAL_W_MAX  3.14f   /* 最大角速度 (rad/s) */
#define RC_RANGE      660.0f /* 摇杆满量程（|ch| 最大值，DBUS 11bit 减中值 1024） */

/* 底盘控制固定周期（us）：主循环用 DWT 忙等补齐到该周期，替代 osDelay 的调度抖动 */
#define CHASSIS_CTRL_PERIOD_US  1000u

/* 摇杆死区（DBUS 计数，满量程 ±660）：回中残留一般 ±10~30。
 * 死区内一律输出 0；出死区后按 (|ch| - 死区) 重新映射到 0~1，
 * 所以刚出死区时是从 0 连续增长，不会有台阶跳变。
 * 现象对应：以前 ch[0] 回中残留会让 wz 有个小值，横移时与 vy 叠加，
 * 把被抵消那一侧的轮子压进 CHASSIS_STOP_RPM(5 rpm) 死区 → 那个轮子不转。 */
#define RC_STICK_DEADZONE       30.0f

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

/* 雷达位姿保护状态 */
static float    fuse_raw_x        = 0.0f;  /* 上一有效雷达原始位姿（含偏移，m） */
static float    fuse_raw_y        = 0.0f;
static float    fuse_raw_yaw      = 0.0f;  /* rad */
static uint8_t  fuse_valid        = 0u;    /* 1=已有有效原始位姿 */
static uint8_t  fuse_reject_cnt   = 0u;    /* 连续丢帧计数 */
static uint32_t fuse_last_frames  = 0u;    /* 上次用于位姿的帧号 */

/* 雷达原始数据（volatile 全局，供 Watch 观察） */
volatile float    g_radar_x      = 0.0f;
volatile float    g_radar_y      = 0.0f;
volatile float    g_radar_yaw    = 0.0f;
volatile uint32_t g_radar_frames = 0u;

/* 实际进入控制闭环的位姿（雷达在线时=含偏移+滤波的雷达位姿，离线时=里程计） */
volatile float    g_pose_x   = 0.0f;
volatile float    g_pose_y   = 0.0f;
volatile float    g_pose_yaw = 0.0f;

/* 自动跑点运行标志 */
static uint8_t auto_running = 0u;
static uint8_t prev_s1      = RC_SW_DOWN;   /* 初始视为已在自动档，避免上电误触发 */

/* 法向 PD 状态（运动方向法向纠偏） */
static float   lat_e_n_prev = 0.0f;
static uint8_t lat_has_prev = 0u;

/* ==================== 点表跟随状态 ==================== */
typedef enum {
    ROUTE_GOTO_START = 0,   /* 前往离线规划起点 */
    ROUTE_FOLLOW,           /* 跟随点表 */
    ROUTE_FINAL_CORRECT,    /* 末点位置 PD 校准（第三阶段） */
    ROUTE_DONE,             /* 完成 */
} RoutePhase;

/* 末点校准（第三阶段）参数 */
#define ROUTE_FINAL_ARRIVE_TOL   0.02f   /* 校准到位判定距离 (m) */
#define ROUTE_FINAL_YAW_TOL      0.02f   /* 校准到位判定航向 (rad) */
#define ROUTE_FINAL_TIMEOUT_S    3.0f    /* 校准超时 (s)：低速进死区时可能到不了，超时强制完成 */

/* 点表注册表：一个入口对应一个点表，后续加新点表在此追加一行 */
typedef struct {
    float (*pts)[5];   /* 点表数组（route_tables.c 里是非 const 定义） */
    uint16_t num;
} RouteEntry_t;

static const RouteEntry_t route_table_list[] = {
    { TR_route_01_seg01, TR_ROUTE_01_SEG01_NUM },
    { TR_route_01_seg02, TR_ROUTE_01_SEG02_NUM },
    { TR_route_01_seg03, TR_ROUTE_01_SEG03_NUM },
    { TR_route_01_seg04, TR_ROUTE_01_SEG04_NUM },
};
#define ROUTE_TABLE_COUNT  (sizeof(route_table_list) / sizeof(route_table_list[0]))

static float (*route_pts)[5] = NULL;                /* 当前点表（运行时指向注册表某条） */
static uint16_t route_num = 0u;                     /* 当前点表点数 */
static uint16_t route_cur = 0u;                     /* 当前点表在注册表的索引 */
volatile uint16_t g_route_idx = 0u;                   /* 当前目标点索引（供 Watch 观察） */
volatile uint8_t  g_route_phase = ROUTE_GOTO_START;   /* 阶段（供 Watch）：0=前往起点 1=跟随 2=末点校准 3=完成 */

/* 末点校准目标（第三阶段用，进入校准时记录点表末点） */
static float final_x   = 0.0f;
static float final_y   = 0.0f;
static float final_yaw = 0.0f;
static float final_timer = 0.0f;                     /* 校准已运行时间 (s)，超时保护用 */

/* 前馈平滑速度（世界系 m/s，跨周期保存，加速度限幅用） */
static float route_fvx = 0.0f;
static float route_fvy = 0.0f;
static uint8_t  route_running = 0u;                 /* 是否运行 */
volatile uint8_t g_route_at_start = 0u;             /* 标志位：1=已到达离线规划起点 */

/* A 阶段调试量（Watch 观察：卡在 A 阶段时看这两个数） */
volatile float g_start_dist = 0.0f;                 /* 到点表起点的距离 (m) */
volatile float g_start_eyaw = 0.0f;                 /* 到点表起点的航向误差 (rad) */
static float   route_start_timer = 0.0f;            /* A 阶段已用时间 (s) */

/* 跟随阶段调试量（Watch 观察：idx 卡住时看这两个数） */
volatile float g_follow_dist  = 0.0f;               /* 到当前目标点的距离 (m) */
volatile float g_follow_stall = 0.0f;               /* 当前点已停滞时间 (s) */
static float   route_stall_timer = 0.0f;            /* 单点停滞计时 */

/* 角度归一化到 [-pi, pi] */
static float wrap_pi(float a)
{
    while (a >   3.14159265358979f) { a -= 6.283185307179586f; }
    while (a <  -3.14159265358979f) { a += 6.283185307179586f; }
    return a;
}

/* 最终下发速度（调试观察用，Watch 里看 g_cmd_vx/vy/wz） */
volatile float g_cmd_vx = 0.0f;
volatile float g_cmd_vy = 0.0f;
volatile float g_cmd_wz = 0.0f;

/* 控制周期（秒），每拍刷新；抬升模块（chassis_rise）调试时一并观察 */
volatile float g_chassis_dt_s = 0.001f;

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

volatile Tune_Track_t  g_tune_track  = { 3.0f, 0.4f, 3.0f, 0.5f, 3.0f, 0.4f, 1.5f, 3.14f };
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

/* 自动跑点使能：1 = 开启（S1 拨到下档的上升沿触发一次点表跟随）。
 * 想临时停掉跑点：Watch 里改成 0，不用重新编译。 */
volatile uint8_t g_route_enable = 1u;

/* --------------------------------------------------------------------------
 * 底盘接管：给上层任务（抬升 / 标定等）用
 *   底盘速度只能由本任务 1 kHz 下发，其它任务通过下面三个接口"借"底盘，
 *   避免两个任务同时写 VESC 转速导致指令互相覆盖。
 * -------------------------------------------------------------------------- */
static volatile uint8_t g_takeover    = 0u;    /* 1 = 被接管 */
static volatile float   g_takeover_vx = 0.0f;
static volatile float   g_takeover_vy = 0.0f;
static volatile float   g_takeover_wz = 0.0f;

void Chassis_Takeover_Set(float vx, float vy, float wz)
{
    g_takeover_vx = vx;
    g_takeover_vy = vy;
    g_takeover_wz = wz;
    g_takeover    = 1u;
}

void Chassis_Takeover_Release(void)
{
    g_takeover_vx = 0.0f;
    g_takeover_vy = 0.0f;
    g_takeover_wz = 0.0f;
    g_takeover    = 0u;
}

uint8_t Chassis_Takeover_Active(void)
{
    return g_takeover;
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

    /* 电机：FDCAN2 已在 main() 里 MX_FDCAN2_Init()。
     * 句柄初始化在 bsp_vesc_can，上行注册与分发在 can_router，
     * HAL 收帧回调与发送原语统一由 bsp_can 持有。 */
    VESC_Motors_Init(BSP_CAN_BUS_2);
    (void)VESC_CAN_Router_Init(BSP_CAN_BUS_2);
    (void)CAN_Router_VESC(&Vesc_Motor_U8[1], 4u);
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
 *   雷达位姿做三步保护：异常帧拒绝 -> 一阶低通 -> 帧更新周期跳过 D 项
 * -------------------------------------------------------------------------- */
static void update_fused_pose(float dt)
{
    const Radar_Data *r = Radar_Get();

    /* 暴露雷达原始数据供 Watch 观察 */
    g_radar_x      = r->x;
    g_radar_y      = r->y;
    g_radar_yaw    = r->yaw;
    g_radar_frames = r->frames;

    if (dt <= 0.0f) { dt = 0.001f; }

    if (radar_online != 0u)
    {
        float c = cosf(r->yaw);
        float s = sinf(r->yaw);
        float raw_x;
        float raw_y;
        float raw_yaw;
        uint8_t accept     = 1u;
        uint8_t force_jump = 0u;

        /* 雷达安装点 -> 车体中心（减偏移在车体系的旋转） */
        raw_x   = r->x - (RADAR_OFFSET_X * c - RADAR_OFFSET_Y * s);
        raw_y   = r->y - (RADAR_OFFSET_X * s + RADAR_OFFSET_Y * c);
        raw_yaw = wrap_pi(r->yaw);

        /* 跳变拒绝：超限帧丢弃，本周期维持上位姿 */
        if (fuse_valid != 0u)
        {
            float ddx  = raw_x - fuse_raw_x;
            float ddy  = raw_y - fuse_raw_y;
            float dyaw = fabsf(wrap_pi(raw_yaw - fuse_raw_yaw));

            if ((sqrtf(ddx * ddx + ddy * ddy) > RADAR_POSE_MAX_JUMP_M) ||
                (dyaw > RADAR_POSE_MAX_JUMP_RAD))
            {
                accept = 0u;
                if (fuse_reject_cnt < 255u) { fuse_reject_cnt++; }

                /* 连续异常 = 定位真的重跳了，强制接受（直接落位）并复位 D 项 */
                if (fuse_reject_cnt >= RADAR_POSE_MAX_REJECT)
                {
                    accept          = 1u;
                    force_jump      = 1u;
                    fuse_reject_cnt = 0u;
                    tracking.has_prev = 0u;
                }
            }
            else
            {
                fuse_reject_cnt = 0u;
            }
        }

        if (accept != 0u)
        {
            if ((fuse_valid == 0u) || (force_jump != 0u))
            {
                /* 首帧 / 离线恢复 / 重定位重跳：直接落到雷达位姿，避免缓慢爬升 */
                pose_x   = raw_x;
                pose_y   = raw_y;
                pose_yaw = raw_yaw;
                fuse_valid = 1u;
                tracking.has_prev = 0u;
            }
            else
            {
                /* 一阶低通：把帧阶跃摊成连续小步，抑制 PD 微分项冲击 */
                float a = dt / (RADAR_POSE_LPF_TAU_S + dt);

                pose_x  += a * (raw_x - pose_x);
                pose_y  += a * (raw_y - pose_y);
                pose_yaw = wrap_pi(pose_yaw + a * wrap_pi(raw_yaw - pose_yaw));
            }

            fuse_raw_x   = raw_x;
            fuse_raw_y   = raw_y;
            fuse_raw_yaw = raw_yaw;

            /* 用雷达位姿校准里程计，离线切换时从该点继续积分 */
            Odom_SetPose(&odom, pose_x, pose_y, pose_yaw);
        }
    }
    else
    {

        /* 雷达帧更新当周期跳过 D 项：新帧位姿阶跃，1ms 差分会放大成速度冲击 */
        if (r->frames != fuse_last_frames)
        {
            fuse_last_frames  = r->frames;
            tracking.has_prev = 0u;
        }
        fuse_valid      = 0u;
        fuse_reject_cnt = 0u;
        pose_x   = odom.x;
        pose_y   = odom.y;
        pose_yaw = odom.yaw;
    }

    /* 暴露真正进入控制闭环的位姿：雷达在线时 g_pose_* 应跟随 g_radar_*（差 0.273m 偏移），
     * 离线时应跟随里程计。对比这两组 Watch 变量即可确认雷达数据确实被使用。 */
    g_pose_x   = pose_x;
    g_pose_y   = pose_y;
    g_pose_yaw = pose_yaw;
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
 * 摇杆归一化（带死区）
 *   输入：DBUS 原始通道值，范围约 ±660（中值已在 bsp_sr 里减掉）
 *   输出：-1.0 ~ +1.0
 *   |ch| <= RC_STICK_DEADZONE  → 0（彻底消掉回中残留）
 *   出死区后按 (|ch| - 死区) / (满量程 - 死区) 重映射，从 0 连续增长
 * -------------------------------------------------------------------------- */
static float rc_stick_norm(int16_t ch)
{
    float v = (float)ch;

    if (v > RC_STICK_DEADZONE)
    {
        v -= RC_STICK_DEADZONE;
    }
    else if (v < -RC_STICK_DEADZONE)
    {
        v += RC_STICK_DEADZONE;
    }
    else
    {
        return 0.0f;
    }

    if (v >  RC_RANGE) { v =  RC_RANGE; }
    if (v < -RC_RANGE) { v = -RC_RANGE; }

    return v / (RC_RANGE - RC_STICK_DEADZONE);
}

/* --------------------------------------------------------------------------
 * 手动摇操
 *   vx = ch[3]（左摇杆上下，上推正=前进）
 *   vy = -ch[2]（左摇杆左右，左推负->正=左移）
 *   wz = -ch[0]（右摇杆左右，左推负->正=逆时针）
 * -------------------------------------------------------------------------- */
static void manual_mode(const volatile RC_ctrl_t *rc, float dt)
{
    float vx =  rc_stick_norm(rc->rc.ch[3]) * MANUAL_V_MAX;
    float vy = -rc_stick_norm(rc->rc.ch[2]) * MANUAL_V_MAX;
    float wz = -rc_stick_norm(rc->rc.ch[0]) * MANUAL_W_MAX;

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
 * 点表跟随：开始（从当前位置前往离线规划起点）
 * -------------------------------------------------------------------------- */
static void route_start(void)
{
    route_cur    = 0u;
    route_pts    = route_table_list[0].pts;
    route_num    = route_table_list[0].num;
    g_route_idx    = 0u;
    g_route_phase  = ROUTE_GOTO_START;
    route_running       = 1u;
    g_route_at_start    = 0u;
    route_start_timer   = 0.0f;
    route_stall_timer   = 0.0f;
    g_start_dist        = 0.0f;
    g_start_eyaw        = 0.0f;
    g_follow_dist       = 0.0f;
    g_follow_stall      = 0.0f;

    /* 复位 PD 历史误差，避免跨段 D 项尖峰 */
    tracking.has_prev   = 0u;
    tracking.ex_b_prev  = 0.0f;
    tracking.ey_b_prev  = 0.0f;
    tracking.e_yaw_prev = 0.0f;
    lat_e_n_prev = 0.0f;
    lat_has_prev = 0u;
    route_fvx = 0.0f;
    route_fvy = 0.0f;
}

/* --------------------------------------------------------------------------
 * 是否还有可跟随的下一个点表（保护：点数 < 2 或指针为空的表跳过）
 * -------------------------------------------------------------------------- */
static uint8_t route_has_next(void)
{
    uint16_t i;

    for (i = (uint16_t)(route_cur + 1u); i < (uint16_t)ROUTE_TABLE_COUNT; i++)
    {
        if ((route_table_list[i].pts != NULL) && (route_table_list[i].num >= 2u))
        {
            return 1u;
        }
    }
    return 0u;
}

/* --------------------------------------------------------------------------
 * 当前点表走完后，切到注册表里的下一个点表；没有下一个则置为完成
 * 保护：跟随从点表[1] 开始，故点数 < 2（或指针为空）的点表无法跟随，直接跳过
 * -------------------------------------------------------------------------- */
static void route_switch_next(void)
{
    do
    {
        route_cur++;
    } while (route_cur < ROUTE_TABLE_COUNT &&
             ((route_table_list[route_cur].pts == NULL) ||
              (route_table_list[route_cur].num < 2u)));

    if (route_cur >= ROUTE_TABLE_COUNT)
    {
        g_route_phase = ROUTE_DONE;   /* 所有点表跑完 */
        return;
    }

    route_pts   = route_table_list[route_cur].pts;
    route_num   = route_table_list[route_cur].num;
    g_route_idx   = 1u;               /* 点表[0] 是衔接点，直接从 [1] 开始 */
    g_route_phase = ROUTE_FOLLOW;     /* 不进入前往起点 */
    route_stall_timer = 0.0f;         /* 新点表重新计时，避免带着上一表的停滞时间 */

    /* 复位 PD 历史误差 */
    tracking.has_prev   = 0u;
    tracking.ex_b_prev  = 0.0f;
    tracking.ey_b_prev  = 0.0f;
    tracking.e_yaw_prev = 0.0f;
    lat_e_n_prev = 0.0f;
    lat_has_prev = 0u;
    route_fvx = 0.0f;
    route_fvy = 0.0f;
}

/* --------------------------------------------------------------------------
 * 全部点表跟随完毕、已到末点：记录末点位姿，进入第三阶段（位置 PD 校准）
 * -------------------------------------------------------------------------- */
static void route_begin_final(void)
{
    if ((route_pts == NULL) || (route_num == 0u))
    {
        g_route_phase = ROUTE_DONE;
        return;
    }

    {
        uint16_t last = (uint16_t)(route_num - 1u);

        final_x   = route_pts[last][2] * MM2M;
        final_y   = route_pts[last][3] * MM2M;
        final_yaw = route_pts[last][4];
    }

    final_timer   = 0.0f;
    g_route_phase = ROUTE_FINAL_CORRECT;

    /* 复位 PD 历史误差，避免从跟随切到校准首帧 D 项尖峰 */
    tracking.has_prev   = 0u;
    tracking.ex_b_prev  = 0.0f;
    tracking.ey_b_prev  = 0.0f;
    tracking.e_yaw_prev = 0.0f;
    lat_e_n_prev = 0.0f;
    lat_has_prev = 0u;
    route_fvx = 0.0f;
    route_fvy = 0.0f;
}

/* --------------------------------------------------------------------------
 * 点表跟随：每周期执行
 *   阶段 A：位置 PD + 航向 PD 前往点表[0]（离线规划起点），到位置标志位
 *   阶段 B：从点表[1] 起，用点表 vx/vy 做前馈（相邻点线性插值平滑），
 *           法向 PD + 航向 PD 纠偏，到达推进
 *   阶段 C：全部点表走完且到达末点后，位置 PD + 航向 PD 精确校准到末点，
 *           满足 ROUTE_FINAL_ARRIVE_TOL 或超时后完成
 * -------------------------------------------------------------------------- */
static void route_execute(float dt)
{
    float vx, vy, wz;

    if (dt <= 0.0f) { dt = 0.001f; }

    if (g_route_phase == ROUTE_GOTO_START)
    {
        /* ---- 阶段 A：前往起点（点表[0]），位置 PD + 航向 PD ---- */
        float tx   = route_pts[0][2] * MM2M;
        float ty   = route_pts[0][3] * MM2M;
        float tyaw = route_pts[0][4];
        float ex, ey, eyaw;

        Tracking_Update(&tracking,
                        0.0f, 0.0f, tyaw,        /* 前馈 0 */
                        pose_x, pose_y, pose_yaw,
                        tx, ty,
                        1u, 1u,                  /* 位置 PD + 航向 PD */
                        dt, &vx, &vy, &wz);

        /* A 阶段单独限速：雷达位姿低频更新，按 v_max 冲会在起点附近来回冲 */
        if (vx >  ROUTE_START_VMAX) { vx =  ROUTE_START_VMAX; }
        if (vx < -ROUTE_START_VMAX) { vx = -ROUTE_START_VMAX; }
        if (vy >  ROUTE_START_VMAX) { vy =  ROUTE_START_VMAX; }
        if (vy < -ROUTE_START_VMAX) { vy = -ROUTE_START_VMAX; }
        chassis_move(vx, vy, wz, dt);

        /* 到位判断：位置 + 航向都满足才进入跟随；超时兜底强制进入跟随 */
        ex   = tx - pose_x;
        ey   = ty - pose_y;
        eyaw = wrap_pi(tyaw - pose_yaw);
        g_start_dist       = sqrtf(ex * ex + ey * ey);
        g_start_eyaw       = eyaw;
        route_start_timer += dt;

        if ((g_start_dist < ROUTE_START_ARRIVE_TOL) &&
            (fabsf(eyaw) < ROUTE_START_YAW_TOL))
        {
            g_route_phase     = ROUTE_FOLLOW;
            g_route_idx       = 1u;
            g_route_at_start  = 1u;   /* 标志位：已到达离线规划起点 */
            route_stall_timer = 0.0f;
        }
        else if (route_start_timer > ROUTE_START_TIMEOUT_S)
        {
            /* 超时没到起点（雷达原点/坐标不匹配、位姿抖动等）：先进跟随，
             * 跟随阶段法向 PD 会继续把车拉向轨迹，避免永远卡在 A 阶段 */
            g_route_phase     = ROUTE_FOLLOW;
            g_route_idx       = 1u;
            g_route_at_start  = 0u;
            route_stall_timer = 0.0f;
        }
        return;
    }

    if (g_route_phase == ROUTE_FOLLOW)
    {
        /* ---- 阶段 B：跟随点表 ---- */
        float cur_vx  = route_pts[g_route_idx][0] * MM2M;
        float cur_vy  = route_pts[g_route_idx][1] * MM2M;
        float cur_x   = route_pts[g_route_idx][2] * MM2M;
        float cur_y   = route_pts[g_route_idx][3] * MM2M;
        float cur_yaw = route_pts[g_route_idx][4];

        float prev_x  = route_pts[g_route_idx - 1u][2] * MM2M;
        float prev_y  = route_pts[g_route_idx - 1u][3] * MM2M;

        /* 1. 前馈速度：向目标点速度做加速度限幅平滑
         *    （不依赖位置进度，避免在速度=0 的起点因 t=0 导致起步死锁） */
        {
            float max_dv = ROUTE_ACC * dt;
            float dvx = cur_vx - route_fvx;
            float dvy = cur_vy - route_fvy;
            if (dvx >  max_dv) { dvx =  max_dv; }
            if (dvx < -max_dv) { dvx = -max_dv; }
            if (dvy >  max_dv) { dvy =  max_dv; }
            if (dvy < -max_dv) { dvy = -max_dv; }
            route_fvx += dvx;
            route_fvy += dvy;
        }
        float fvx = route_fvx;
        float fvy = route_fvy;

        /* 2. 法向 PD：法向 = 目标点速度方向（末点速度 0 时用位移方向兜底） */
        float theta_v;
        if (fabsf(cur_vx) < 1e-3f && fabsf(cur_vy) < 1e-3f)
        {
            theta_v = atan2f(cur_y - prev_y, cur_x - prev_x);
        }
        else
        {
            theta_v = atan2f(cur_vy, cur_vx);
        }
        float ex = cur_x - pose_x;
        float ey = cur_y - pose_y;
        float e_n = -ex * sinf(theta_v) + ey * cosf(theta_v);
        float de_n = 0.0f;
        if (lat_has_prev != 0u) { de_n = (e_n - lat_e_n_prev) / dt; }
        else { lat_has_prev = 1u; }
        lat_e_n_prev = e_n;
        float v_n = g_tune_track.kp_n * e_n + g_tune_track.kd_n * de_n;

        /* 3. 世界系总速度 = 前馈 + 法向纠偏 */
        float Wx = fvx + v_n * (-sinf(theta_v));
        float Wy = fvy + v_n * cosf(theta_v);

        /* 4. 旋转到车体系 */
        float c = cosf(pose_yaw), s = sinf(pose_yaw);
        float vx_des =  c * Wx + s * Wy;
        float vy_des = -s * Wx + c * Wy;

        /* 5. 航向 PD（复用 Tracking_Update，enable_yaw=1，位置 PD 关闭） */
        Tracking_Update(&tracking,
                        vx_des, vy_des, cur_yaw,
                        pose_x, pose_y, pose_yaw,
                        cur_x, cur_y,
                        0u, 1u,
                        dt, &vx, &vy, &wz);
        chassis_move(vx, vy, wz, dt);

        /* 6. 推进：到点 / 沿段方向已越过 / 停滞超时 -> 下一个点。
         *   只靠"离点 < 5cm"会在位姿偏差、低速死区时永远满足不了，
         *   导致 idx 卡死、后续所有点都失效，所以改三选一并加停滞兜底。 */
        {
            float dxc     = cur_x - pose_x;
            float dyc     = cur_y - pose_y;
            float dist    = sqrtf(dxc * dxc + dyc * dyc);
            float seg_x   = cur_x - prev_x;
            float seg_y   = cur_y - prev_y;
            float seg_len = sqrtf(seg_x * seg_x + seg_y * seg_y);
            uint8_t passed = 0u;

            /* 沿"上一点 -> 当前点"方向的投影：dxc 与段方向反向 => 已越过当前点 */
            if (seg_len > 1e-3f)
            {
                float proj = (dxc * seg_x + dyc * seg_y) / seg_len;

                if ((proj < -ROUTE_PASS_MARGIN_M) && (dist < ROUTE_PASS_MAX_DIST_M))
                {
                    passed = 1u;
                }
            }

            route_stall_timer += dt;
            g_follow_dist  = dist;
            g_follow_stall = route_stall_timer;

            if ((dist < VEL_ARRIVE_TOL) || (passed != 0u) ||
                (route_stall_timer > ROUTE_STALL_TIMEOUT_S))
            {
                route_stall_timer = 0.0f;

                if (g_route_idx + 1u < route_num)
                {
                    g_route_idx++;
                    lat_has_prev = 0u;     /* 切点复位：新点法向不同，避免 D 项尖峰 */
                }
                else if (route_has_next())
                {
                    route_switch_next();   /* 当前点表走完，接下一个点表 */
                }
                else
                {
                    route_begin_final();   /* 全部点表走完，进入末点位置 PD 校准 */
                }
            }
        }
        return;
    }

    if (g_route_phase == ROUTE_FINAL_CORRECT)
    {
        /* ---- 阶段 C：末点位置 PD 校准 ----
         * 前馈已无（末点速度 0），用位置 PD 把纵向/横向残差一起拉回，解决
         * "末点过冲后只有法向纠偏、纵向无收敛力导致永远到不了 5cm" 的问题 */
        float ex   = final_x - pose_x;
        float ey   = final_y - pose_y;
        float eyaw = wrap_pi(final_yaw - pose_yaw);
        float dist = sqrtf(ex * ex + ey * ey);

        final_timer += dt;

        /* 到位（位置+航向）或超时兜底 -> 完成停车 */
        if (((dist < ROUTE_FINAL_ARRIVE_TOL) && (fabsf(eyaw) < ROUTE_FINAL_YAW_TOL)) ||
            (final_timer > ROUTE_FINAL_TIMEOUT_S))
        {
            g_route_phase = ROUTE_DONE;
            chassis_move(0.0f, 0.0f, 0.0f, dt);
            return;
        }

        Tracking_Update(&tracking,
                        0.0f, 0.0f, final_yaw,
                        pose_x, pose_y, pose_yaw,
                        final_x, final_y,
                        1u, 1u,                  /* 位置 PD + 航向 PD */
                        dt, &vx, &vy, &wz);
        chassis_move(vx, vy, wz, dt);
        return;
    }

    /* ROUTE_DONE：完成停车 */
    route_running = 0u;
    chassis_move(0.0f, 0.0f, 0.0f, dt);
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
        g_chassis_dt_s = dt;              /* 供抬升等模块调试观察 */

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
        update_fused_pose(dt);

        /* S1 拨到自动档(2)的上升沿触发一次目标点（接管期间不触发）。
         * g_route_enable = 0 时完全不跑点，S1 下档只做待机
         * （可随时在 Watch 里把它改成 1 恢复跑点，不用重新编译）。 */
        if ((g_route_enable != 0u) && (g_takeover == 0u) &&
            (prev_s1 != RC_SW_DOWN) && (s1 == RC_SW_DOWN))
        {
            route_start();
        }
        prev_s1 = s1;

        /* 模式分发 */
        if (g_takeover != 0u)
        {
            /* 被上层任务接管（如抬升）：只按它给的速度下发，遥控 / 跑点全部让位。
             * 失联仍然急停 —— 甩遥控的时候不能继续按最后的速度走。 */
            route_running = 0u;
            if (RC_IsLost() != 0u)
            {
                chassis_move(0.0f, 0.0f, 0.0f, dt);
            }
            else
            {
                chassis_move(g_takeover_vx, g_takeover_vy, g_takeover_wz, dt);
            }
        }
        else if (RC_IsLost() != 0u)
        {
            route_running = 0u;
            chassis_move(0.0f, 0.0f, 0.0f, dt);   /* 失联急停 */
        }
        else if (s1 == RC_SW_UP)
        {
            route_running = 0u;
            manual_mode(rc, dt);                /* 手动摇操 */
        }
				
        else if (s1 == RC_SW_DOWN)
        {
            if ((g_route_enable != 0u) && (route_running != 0u))
            {
                route_execute(dt);              /* 全自动跟随点表 */
            }
            else
            {
                chassis_move(0.0f, 0.0f, 0.0f, dt); /* 等待触发 / 跑点已关闭 */
            }
        }
        else
        {
            route_running = 0u;
            chassis_move(0.0f, 0.0f, 0.0f, dt);     /* 中间档待机 */
        }
    }
}
