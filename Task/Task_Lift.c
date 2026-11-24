/*****************************************************************************
 * Task_Lift.c —— 底盘抬升任务（1 kHz）
 *
 * ============================ 当前接入状态 ============================
 *   LIFT_ENABLE          = 1  → 抬升任务正常运行：初始化 C610、每 1 ms 刷新电流环，
 *                               四条腿按目标高度主动闭环保持。
 *   LIFT_STAIR_ENABLE    = 0  → 上台阶流程暂不接入（它的触发用右上拨杆 s[0]，
 *                               该拨杆目前坏了），自动跑点逻辑完全不受影响。
 *
 *   高度不再由摇杆控制，只跟左上拨杆三档走：
 *     最上方 → 四腿 30 mm（遥控摇操）
 *     最下方 → 前腿 30 mm、后腿 102 mm（上斜坡，后比前高 72 mm）
 *     中位   → 四腿 10 mm（待机）
 *
 * ============================ 目标行为 ============================
 *   遥控器分配（与 bsp_sr.c 的解析一致）：
 *     ch[3] 左摇杆上下（上 +）   ch[2] 左摇杆左右（右 +）
 *     ch[1] 右摇杆上下（上 +）   ch[0] 右摇杆左右（右 +）
 *     s[1]  左上拨杆             s[0]  右上拨杆
 *
 *   · 左上拨杆最上方（RC_SW_UP）= 遥控摇操模式（底盘仍由 Task_Chassis 手动摇操），
 *     此时四腿固定在 30 mm，不再接摇杆；
 *   · 左上拨杆最下方（RC_SW_DOWN）= 上斜坡姿态：前腿 30 mm、后腿 102 mm；
 *   · 左上拨杆中位 / 其余情况 → 四腿回到 10 mm；
 *   · 310 mm / 4 mm 的角度仍由 chassis_rise.c 的 RISE_ANGLE / DOWN_ANGLE 定义，
 *     本文件只按高度插值，不改那两个常量。
 *
 * ============================ 底盘归属 ============================
 *   上台阶流程需要底盘按指定速度前进，而底盘速度由 Task_Chassis 每 1 ms 下发。
 *   两个任务同时写 VESC 会互相覆盖，所以流程里不直接调 Chassis_Move，
 *   而是 Chassis_Takeover_Set() 把速度交给底盘任务；
 *   流程结束 / 松手立刻 Chassis_Takeover_Release() 交还。
 *****************************************************************************/
#include "Task_Lift.h"

#include "main.h"
#include "cmsis_os2.h"

#include "bsp_sr.h"        /* 遥控器：rc.s[0]/s[1]、ch[0..3] */
#include "M2006_motor.h"   /* 抬升：C610 电调 + M2006 电机 */
#include "can_router.h"    /* C610 反馈走这里分发给 M2006 句柄 */
#include "chassis_rise.h"  /* 抬升动作 / 高度接口 / 双环 PID */
#include "light_signal.h"  /* 4 路光电信号（PG7/PG4/PD15/PD12） */
#include "Task_Chassis.h"  /* Chassis_Takeover_Set / Release */

/* ==================== 接入开关（改这里，别改下面的逻辑） ==================== */
#define LIFT_ENABLE           1   /* 1 = 抬升任务运行（四腿按目标高度出力） */
#define LIFT_STAIR_ENABLE     0   /* 0 = 上台阶流程暂不接入（触发用 s[0]，该拨杆坏） */

/* 各档位固定高度（左上拨杆 s[1]）：
 *   最上方 RC_SW_UP   → 四腿 30 mm（遥控摇操）
 *   最下方 RC_SW_DOWN → 前腿 30 mm、后腿 30+72 = 102 mm（上斜坡姿态）
 *   中位   RC_SW_MID  → 四腿 10 mm（待机）
 *   前腿 = chassis_motor[2]/[3]（电调 ID3/ID4），后腿 = chassis_motor[0]/[1]（ID1/ID2）。 */
#define LIFT_HEIGHT_MANUAL_MM   30.0f    /* 摇操档四腿高度 */
#define LIFT_HEIGHT_SLOPE_F_MM  30.0f    /* 最下档：前腿高度 */
#define LIFT_HEIGHT_SLOPE_R_MM  (LIFT_HEIGHT_SLOPE_F_MM + 72.0f)  /* 最下档：后腿比前腿高 72 mm */

#define LIFT_PERIOD_MS        1u        /* 控制周期：1 ms（tick = 1 ms） */

/* 调试心跳（Watch 里看）：
 *   g_lift_loop_cnt   不涨 = 任务根本没被调度（优先级被 CubeMX 改回 Low 会这样）
 *   g_lift_init_done  为 0 = chassis_rise_init() 没跑完（C610 句柄 ID 还是 0） */
volatile uint32_t g_lift_loop_cnt  = 0u;
volatile uint8_t  g_lift_init_done = 0u;

#if ((LIFT_ENABLE != 0) && (LIFT_STAIR_ENABLE != 0))
#define FORWARD_SPEED         0.30f     /* 爬台阶时的前进速度 (m/s) */

/* 每个"死等"循环体末尾让出一次 CPU */
#define STEP_LOOP_DELAY()     osDelay(LIFT_PERIOD_MS)

/* 1 = 已上膛（右上拨杆拨到 UP），再拨到 DOWN 开始走流程 */
static uint8_t task_sign = 0u;

/* 抬升 / 导向电机句柄在 chassis_rise.c 中定义 */
extern M2006_Motor chassis_motor[4];
extern M2006_Motor guide_motor[1];

/* 底盘速度请求：转交给底盘任务（本任务不发 VESC 指令） */
static void chassis_speedset(float x, float y, float yaw)
{
    Chassis_Takeover_Set(x, y, yaw);
}
#endif /* 上台阶流程 */

#if (LIFT_ENABLE != 0)
/* ==================== 高度切换的限速 ====================
 * 高度现在是固定值（摇操档 LIFT_HEIGHT_MANUAL_MM / 其余 LIFT_HEIGHT_IDLE_MM），
 * 切换时按固定速率爬升、下降，避免目标一步跳过去把腿顿一下。
 * dt 固定取控制周期：本任务用 osDelay(1) 跑在 1 kHz tick 上；
 * 也不用 DWT —— DWT 由 Task_Chassis 初始化，本任务可能先启动，取到未初始化的
 * 主频会除零。 */
#define LIFT_DT_S              ((float)LIFT_PERIOD_MS / 1000.0f)
#define LIFT_RATE_MAX_MM_S     240.0f   /* 高度切换速率 (mm/s) */

static float s_height_f_cmd = LIFT_HEIGHT_IDLE_MM;   /* 前腿当前请求高度（带限速） */
static float s_height_r_cmd = LIFT_HEIGHT_IDLE_MM;   /* 后腿当前请求高度（带限速） */

/* 以固定速率把 cur 往 target 靠 */
static float lift_ramp_to(float cur, float target, float rate)
{
    float d    = target - cur;
    float step = rate * LIFT_DT_S;

    if (d >  step) { d =  step; }
    if (d < -step) { d = -step; }
    return cur + d;
}
#endif /* LIFT_ENABLE */

/* --------------------------------------------------------------------------
 * 任务主循环
 * -------------------------------------------------------------------------- */
void Task_Lift(void *argument)
{
    (void)argument;

#if (LIFT_ENABLE == 0)
    /* ---------------- 抬升未接入 ----------------
     * 什么都不做：不 chassis_rise_init()、不 chassis_pid()，
     * 这样 C610 收不到任何电流指令，四条腿不会被驱动。 */
    for (;;)
    {
        osDelay(LIFT_PERIOD_MS);
    }
#else
    const volatile RC_ctrl_t *rc;
    uint8_t s1;             /* 左上拨杆：底盘模式 / 是否摇操 */
    float   tgt_f;          /* 本拍目标：前腿高度 */
    float   tgt_r;          /* 本拍目标：后腿高度 */
#if (LIFT_STAIR_ENABLE != 0)
    uint8_t s0;             /* 右上拨杆：上台阶流程用 */
#endif

    /* 抬升初始化：C610/M2006 句柄、总线、上行路由、双环 PID 初值 */
    chassis_rise_init();
    g_lift_init_done = 1u;

    /* 光电信号（4 路，内部绑定 PG7/PG4/PD15/PD12） */
    (void)Light_Signal_Init();

    for (;;)
    {
        g_lift_loop_cnt++;

        rc = get_remote_control_point();
        s1 = (uint8_t)rc->rc.s[1];      /* 左上拨杆 */
#if (LIFT_STAIR_ENABLE != 0)
        s0 = (uint8_t)rc->rc.s[0];      /* 右上拨杆 */
#endif

#if (LIFT_STAIR_ENABLE != 0)
        /* ------------- 上台阶流程 -------------
         * 右上拨杆 UP   = 上膛
         * 右上拨杆 DOWN = 执行（执行期间接管底盘）
         * 其余          = 不接管，自动跑点不受影响 */
        if (s0 == RC_SW_UP)
        {
            task_sign = 1u;
        }
        else if (s0 == RC_SW_DOWN)
        {
            if (task_sign == 1u)
            {
                Chassis_Takeover_Set(0.0f, 0.0f, 0.0f);

                /* ------ 阶段 1：四条腿抬升到位 ------ */
                while (1)
                {
                    chassis_up_all();
                    chassis_pid();
                    guide_pid();
                    STEP_LOOP_DELAY();
                    if (chassis_motor[0].RxData.Total_Output_Angle_Deg < -700.0f)
                    {
                        break;
                    }
                }

                /* ------ 阶段 2：前进 + 光电信号分段下降 ------ */
                while (1)
                {
                    guide_forward();
                    guide_pid();
                    chassis_pid();
                    Light_Signal_Update();
                    chassis_speedset(FORWARD_SPEED, 0.0f, 0.0f);

                    /* CH1：三、四号腿先落地，车往前冲 */
                    while ((Light_Signal_Get(LIGHT_SIGNAL_CH1) == 0u) &&
                           (guide_motor[0].RxData.Total_Output_Angle_Deg < -180.0f))
                    {
                        chassis_down_3_4();
                        guide_pid();
                        chassis_pid();
                        chassis_speedset(0.8f, 0.0f, 0.0f);
                        Light_Signal_Update();
                        STEP_LOOP_DELAY();

                        /* CH2：导向电机回收 */
                        while (Light_Signal_Get(LIGHT_SIGNAL_CH2) == 0u)
                        {
                            guide_backward();
                            guide_pid();
                            chassis_pid();
                            chassis_speedset(FORWARD_SPEED, 0.0f, 0.0f);
                            Light_Signal_Update();
                            STEP_LOOP_DELAY();

                            /* CH3：一、二号腿落地 */
                            while (Light_Signal_Get(LIGHT_SIGNAL_CH3) == 0u)
                            {
                                chassis_down_1_2();
                                chassis_speedset(0.4f, 0.0f, 0.0f);
                                guide_pid();
                                chassis_pid();
                                Light_Signal_Update();
                                STEP_LOOP_DELAY();

                                /* CH4：导向回中，流程结束 */
                                while (Light_Signal_Get(LIGHT_SIGNAL_CH4) == 0u)
                                {
                                    guide_reset();
                                    guide_pid();
                                    chassis_pid();
                                    chassis_speedset(0.0f, 0.0f, 0.0f);
                                    STEP_LOOP_DELAY();
                                    task_sign = 0u;   /* 完成，退膛 */
                                    break;
                                }

                                if (task_sign == 0u) { break; }
                            }

                            if (task_sign == 0u) { break; }
                        }

                        if (task_sign == 0u) { break; }
                    }

                    if (task_sign == 0u) { break; }

                    STEP_LOOP_DELAY();   /* CH1 已满足时这层也会空转，必须让出 CPU */
                }

                /* 流程结束，交还底盘（由 Task_Chassis 恢复遥控 / 点表） */
                Chassis_Takeover_Release();
            }
        }
        else
        {
            task_sign = 0u;
        }
#endif /* LIFT_STAIR_ENABLE */

        /* ------------- 抬升高度请求（按左上拨杆三档，固定值）-------------
         * 最上方 RC_SW_UP  → 四腿 30 mm（遥控摇操）
         * 最下方 RC_SW_DOWN→ 前腿 30 mm、后腿 102 mm（上斜坡姿态，后比前高 72 mm）
         * 中位   RC_SW_MID → 四腿 10 mm（待机）
         * 前/后腿各自按 LIFT_RATE_MAX_MM_S 限速过渡，不会一步跳。 */
        switch (s1)
        {
        case RC_SW_UP:
            tgt_f = LIFT_HEIGHT_MANUAL_MM;
            tgt_r = LIFT_HEIGHT_MANUAL_MM;
            break;

        case RC_SW_DOWN:
            tgt_f = LIFT_HEIGHT_SLOPE_F_MM;
            tgt_r = LIFT_HEIGHT_SLOPE_R_MM;
            break;

        default:                       /* RC_SW_MID / 异常值：待机高度 */
            tgt_f = LIFT_HEIGHT_IDLE_MM;
            tgt_r = LIFT_HEIGHT_IDLE_MM;
            break;
        }

        s_height_f_cmd = lift_ramp_to(s_height_f_cmd, tgt_f, LIFT_RATE_MAX_MM_S);
        s_height_r_cmd = lift_ramp_to(s_height_r_cmd, tgt_r, LIFT_RATE_MAX_MM_S);

        if (s_height_f_cmd > LIFT_HEIGHT_MAX_MM) { s_height_f_cmd = LIFT_HEIGHT_MAX_MM; }
        if (s_height_f_cmd < LIFT_HEIGHT_MIN_MM) { s_height_f_cmd = LIFT_HEIGHT_MIN_MM; }
        if (s_height_r_cmd > LIFT_HEIGHT_MAX_MM) { s_height_r_cmd = LIFT_HEIGHT_MAX_MM; }
        if (s_height_r_cmd < LIFT_HEIGHT_MIN_MM) { s_height_r_cmd = LIFT_HEIGHT_MIN_MM; }

        chassis_rise_set_height_fr(s_height_f_cmd, s_height_r_cmd);

        /* C610 只在收到新指令时改变输出：每拍都要刷新一次电流环 */
        chassis_pid();
        guide_pid();

        osDelay(LIFT_PERIOD_MS);
    }
#endif /* LIFT_ENABLE */
}
