#include "chassis_rise.h"
#include "can_router.h"

#define APP_M2006_NUM         4u        //电机数量

/* M2006 / C610 所在总线：换线只改这一处。
 * 现在按 PD0/PD1（FDCAN1，BSP_CAN_BUS_1）接线；
 * 如果 C610 实际和 VESC 挂在同一条 PB12/PB13（FDCAN2），改成 BSP_CAN_BUS_2 即可
 * —— 两者 ID 空间不冲突：C610 走标准帧 0x200/0x1FF，VESC 走扩展帧。 */
#define APP_M2006_BUS         BSP_CAN_BUS_1

/* 调试波形（VOFA+）：vofaprint.c 目前整份注释掉，
 * 想开波形先把 vofaprint.c 打开，再把这个宏置 1。 */
#define CHASSIS_RISE_VOFA     0

/* ==================== 开环测试（排查"电机不动"用） ====================
 * 置 1 → chassis_pid() 跳过 PID，四条腿固定给 M2006_OPENLOOP_CURRENT_MA：
 *    · 电机转   → 总线 / 电调 ID / 接线 / 供电都没问题，问题在闭环（反馈或 PID）
 *    · 电机不转 → 总线没通（BusOff）、电调 ID 不对、线序或供电问题
 * 开环没有限位保护，测完必须立刻改回 0。 */
#define M2006_OPENLOOP_TEST        0
#define M2006_OPENLOOP_CURRENT_MA  2000

#define RATIO 36.0f
#define GEAR_D 48.0f



#define RISE_ANGLE1  (310.0f / (3.141592f * GEAR_D) * 360.0f)
#define RISE_ANGLE2  (310.0f / (3.141592f * GEAR_D) * 360.0f)
#define RISE_ANGLE3  (310.0f / (3.141592f * GEAR_D) * 360.0f)
#define RISE_ANGLE4  (310.0f / (3.141592f * GEAR_D) * 360.0f)

#define DOWN_ANGLE1  (4.0f / (3.141592f * GEAR_D) * 360.0f)
#define DOWN_ANGLE2  (4.0f / (3.141592f * GEAR_D) * 360.0f)
#define DOWN_ANGLE3  (4.0f / (3.141592f * GEAR_D) * 360.0f)
#define DOWN_ANGLE4  (4.0f / (3.141592f * GEAR_D) * 360.0f)

#define RESET_ANGLE  (20.0f / (3.141592f * GEAR_D) * 360.0f)

#define GUIDE_FORWARD_ANGLE -85.0f / (3.141592f * GEAR_D) * 360.0f
#define GUIDE_BACKWARD_ANGLE 75.0f / (3.141592f * GEAR_D) * 360.0f

/* 电流指令变化率限制：每周期（1 ms）最多变化多少 mA，上升 / 下降分开给。
 *   上升 500 mA/ms ：0 → 7 A 约 14 ms，起动力矩是斜着加上去的，不顿；
 *   下降 1500 mA/ms：7 A → 0 约 4.7 ms，松手 / 换向时电流退得快，安全优先。
 * 调参：想更"软"就调小，想更"跟手"就调大；
 *       把 CURRENT_SLEW_DOWN_MA 设成很大的值（如 100000）等于不限制下降。 */
#define CURRENT_SLEW_UP_MA     2000
#define CURRENT_SLEW_DOWN_MA   1500

/* 目标角度分段逼近（防止 up/down 一键把目标从 0 跳到 ±两万多转子度）：
 *   POS_SLEW_FULL_STROKE_MS —— 走完整段行程（RISE_ANGLE = 300 mm）用多少 ms；
 *   POS_SLEW_STEP_DEG       —— 换算成"每 1 ms 目标最多前进多少转子度"。
 * 四个电机每拍用同一个步长，所以四路目标的绝对值始终相等，
 * 只有方向按安装镜像（1、4 反向），四条腿就能一直保持同一角度。
 * 想整体快/慢，只改 POS_SLEW_FULL_STROKE_MS 一个数即可。 */
#define POS_SLEW_FULL_STROKE_MS   500.0f
#define POS_SLEW_STEP_DEG         ((float)(RISE_ANGLE1 * RATIO) / POS_SLEW_FULL_STROKE_MS)

M2006_Motor chassis_motor[APP_M2006_NUM]={0};
M2006_Motor guide_motor[1]={0};
extern volatile float g_chassis_dt_s;   /* 周期，单位 秒   */

static pid_type chassis_out_pid[APP_M2006_NUM]={0};
static pid_type chassis_in_pid[APP_M2006_NUM]={0};

static pid_type guide_out_pid[1]={0};
static pid_type guide_in_pid[1]={0};

/* 上一拍真正下发的电流指令（mA），变化率限制的基准 */
static int32_t chassis_current_cmd[APP_M2006_NUM]={0};

/* 目标角度：req = 上层请求的最终目标，cmd = 本拍实际下发的目标（分段逼近 req） */
static float chassis_target_req[APP_M2006_NUM]={0};
static float chassis_target_cmd[APP_M2006_NUM]={0};

/* ==================== 按高度控制（mm） ====================
 * 高度 -> 输出轴角度：h / (π·D) · 360，再 × 减速比 RATIO 得到转子角度；
 * 310 mm / 4 mm 两端的角度仍由上面的 RISE_ANGLE / DOWN_ANGLE 定义（数值不动），
 * 中间高度用同一换算线性插值，所以 310/4 两处行为与 up_xxx/down_xxx 完全一致。
 * 四条腿安装镜像：索引 0、3 反向，1、2 正向（与 up_one/up_two 一致）。 */
static const float s_lift_sign[APP_M2006_NUM] =
{
    -1.0f,   /* 腿 1 */
     1.0f,   /* 腿 2 */
     1.0f,   /* 腿 3 */
    -1.0f    /* 腿 4 */
};

static float s_lift_height_mm = LIFT_HEIGHT_IDLE_MM;   /* 当前请求高度（前腿） */

/* 调试观察用：Watch 里直接看这几个数（单位 mm） */
volatile float g_lift_height_mm      = LIFT_HEIGHT_IDLE_MM;   /* 前腿（ID3/ID4 平均） */
volatile float g_lift_height_rear_mm = LIFT_HEIGHT_IDLE_MM;   /* 后腿（ID1/ID2 平均） */
volatile float g_lift_slope_mm       = 0.0f;                  /* 后腿 - 前腿 */
volatile float g_lift_height_each[APP_M2006_NUM] =            /* 逐腿：下标 0~3 = ID1~ID4 */
{
    LIFT_HEIGHT_IDLE_MM, LIFT_HEIGHT_IDLE_MM,
    LIFT_HEIGHT_IDLE_MM, LIFT_HEIGHT_IDLE_MM
};

/* mm -> 转子角度（带该腿的镜像符号） */
static float lift_height_to_angle(uint8_t idx, float mm)
{
    return s_lift_sign[idx] * (mm / (3.141592f * GEAR_D) * 360.0f) * RATIO;
}

static float lift_clamp_height(float mm)
{
    if (mm > LIFT_HEIGHT_MAX_MM) { mm = LIFT_HEIGHT_MAX_MM; }
    if (mm < LIFT_HEIGHT_MIN_MM) { mm = LIFT_HEIGHT_MIN_MM; }
    return mm;
}

/* 逐腿定高：mm_in[i] 对应 chassis_motor[i]（ID1/ID2/ID3/ID4） */
void chassis_rise_set_height_all(const float mm_in[4])
{
    float   mm[APP_M2006_NUM];
    uint8_t i;

    if (mm_in == 0) { return; }

    for (i = 0u; i < (uint8_t)APP_M2006_NUM; i++)
    {
        mm[i] = lift_clamp_height(mm_in[i]);

        chassis_target_req[i] = lift_height_to_angle(i, mm[i]);
        g_lift_height_each[i] = mm[i];
    }

    /* 前腿 = ID3/ID4（下标 2、3），后腿 = ID1/ID2（下标 0、1），取平均供观察 */
    g_lift_height_mm      = 0.5f * (mm[2] + mm[3]);
    g_lift_height_rear_mm = 0.5f * (mm[0] + mm[1]);
    g_lift_slope_mm       = g_lift_height_rear_mm - g_lift_height_mm;
    s_lift_height_mm      = g_lift_height_mm;
}

/* 四腿同高 */
void chassis_rise_set_height(float mm)
{
    float v[APP_M2006_NUM] = { mm, mm, mm, mm };

    chassis_rise_set_height_all(v);
}

/* 前/后腿分别定高：
 *   chassis_motor[0]、[1] = 电调 ID1、ID2 = 【后腿】 → rear_mm
 *   chassis_motor[2]、[3] = 电调 ID3、ID4 = 【前腿】 → front_mm */
void chassis_rise_set_height_fr(float front_mm, float rear_mm)
{
    float v[APP_M2006_NUM] = { rear_mm, rear_mm, front_mm, front_mm };

    chassis_rise_set_height_all(v);
}

float chassis_rise_get_height(void)
{
    return s_lift_height_mm;
}

void chassis_rise_init(){
    BSP_CAN_Init(APP_M2006_BUS);
    BSP_CAN_Init(BSP_CAN_BUS_2);
	M2006_Motor_Struct_Init(&chassis_motor[0], APP_M2006_BUS, 1);
	M2006_Motor_Struct_Init(&chassis_motor[1], APP_M2006_BUS, 2);
	M2006_Motor_Struct_Init(&chassis_motor[2], APP_M2006_BUS, 3);
	M2006_Motor_Struct_Init(&chassis_motor[3], APP_M2006_BUS, 4);
	M2006_Motor_Struct_Init(&guide_motor[0], APP_M2006_BUS, 5);




    PID_init(&chassis_out_pid[0], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[0], 2.5f, 0.20f, 0.0f);

    PID_init(&chassis_out_pid[1], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[1], 3.0f, 0.20f, 0.0f);

    PID_init(&chassis_out_pid[2], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[2], 3.0f, 0.20f, 0.0f);

	PID_init(&chassis_out_pid[3], 10.55f,0.0f, 0.0f);
    PID_init(&chassis_in_pid[3], 2.5f, 0.30f, 0.0f);
//----------------------------------------------------------
    PID_init(&guide_out_pid[0], 10.0f,0.0f, 0.0f);
    PID_init(&guide_in_pid[0], 4.0f, 0.1f, 0.0f);

    /* 上电 / 重新初始化：电流与目标基准清零，从当前位置平滑起步 */
    for (uint8_t i = 0u; i < (uint8_t)APP_M2006_NUM; i++)
    {
        chassis_current_cmd[i] = 0;
        chassis_target_req[i]  = 0.0f;
        chassis_target_cmd[i]  = 0.0f;
    }

    M2006_CAN_Router_Init(APP_M2006_BUS);
    CAN_Router_M2006(chassis_motor, APP_M2006_NUM);   /* 底盘 4 个：ID 1~4 */
    CAN_Router_M2006(guide_motor,   1u);              /* 导向 1 个：ID 5   */

    /* VESC 反馈由 Task_Chassis 初始化时绑定（CAN_Router_VESC(&Vesc_Motor_U8[1], 4)）。
     * 这里【不要】再调 VESC_CAN_Router_Init()：它会清空绑定表，
     * 导致底盘/里程计用的 Vesc_Motor_U8 再也收不到反馈。 */
}

/* 上层只"请求"目标：写进 chassis_target_req[]，
 * 真正送给 PID 的目标由 chassis_target_cmd[] 分段逼近（见 M2006_angle_set），
 * 这样 up/down 一键不会把目标从 0 直接跳到两万多转子度。 */
static void set_angle(uint8_t idx, float target_angle){
    if (idx >= (uint8_t)APP_M2006_NUM) { return; }
    chassis_target_req[idx] = target_angle;
}

static void up_one(){
   set_angle(0u, -RISE_ANGLE1 * RATIO);
}

static void up_two(){
   set_angle(1u, RISE_ANGLE2 * RATIO);
}

static void up_three(){
   set_angle(2u, RISE_ANGLE3 * RATIO);
}

static void up_four(){
   set_angle(3u, -RISE_ANGLE4 * RATIO);
}

static void down_one(){
   set_angle(0u, -DOWN_ANGLE1 * RATIO);
}

static void down_two(){
   set_angle(1u, DOWN_ANGLE2 * RATIO);
}

static void down_three(){
   set_angle(2u, DOWN_ANGLE3 * RATIO);
}

static void down_four(){
   set_angle(3u, -DOWN_ANGLE4 * RATIO);
}

static void reset_one(){
   set_angle(0u, -RESET_ANGLE * RATIO);
}

static void reset_two(){
   set_angle(1u, RESET_ANGLE * RATIO);
}

static void reset_three(){
   set_angle(2u, RESET_ANGLE * RATIO);
}

static void reset_four(){
   set_angle(3u, -RESET_ANGLE * RATIO);
}

static void M2006_angle_set(uint8_t idx, M2006_Motor *motor, pid_type *out_pid, pid_type *in_pid)
{
    int32_t target;
    int32_t cmd;
    float   req;
    float   now;

    if ((motor == 0) || (out_pid == 0) || (in_pid == 0) || (idx >= (uint8_t)APP_M2006_NUM)) { return; }

    /* 目标分段逼近：本拍目标最多朝 req 走 POS_SLEW_STEP_DEG，
     * 四路用同一个步长 => 目标绝对值一直相等，四条腿同步升降。 */
    now = chassis_target_cmd[idx];
    req = chassis_target_req[idx];

    if (req > (now + POS_SLEW_STEP_DEG))
    {
        now += POS_SLEW_STEP_DEG;
    }
    else if (req < (now - POS_SLEW_STEP_DEG))
    {
        now -= POS_SLEW_STEP_DEG;
    }
    else
    {
        now = req;                      /* 一步之内：直接到位 */
    }

    chassis_target_cmd[idx] = now;
    out_pid->target_val     = now;

    /* 外环：转子角度 -> 速度指令；内环：转子转速 -> 电流指令 */
    in_pid->target_val = PID_realize(out_pid, motor->RxData.Total_Rotor_Angle_Deg);
    in_pid->pidoutput = PID_realize(in_pid, (float)motor->RxData.Speed_Rpm);

    target = (int32_t)in_pid->pidoutput;

    /* 变化率限制：上升最多 +CURRENT_SLEW_UP_MA，下降最多 -CURRENT_SLEW_DOWN_MA */
    cmd = chassis_current_cmd[idx];

    if (target > cmd)
    {
        /* 要往上：离得远就迈一步，一步之内直接到位（避免永远差一点） */
        cmd = ((target - cmd) > (int32_t)CURRENT_SLEW_UP_MA)
              ? (cmd + (int32_t)CURRENT_SLEW_UP_MA)
              : target;
    }
    else if (target < cmd)
    {
        /* 要往下：步长单独给，通常比上升大，退电流更快更安全 */
        cmd = ((cmd - target) > (int32_t)CURRENT_SLEW_DOWN_MA)
              ? (cmd - (int32_t)CURRENT_SLEW_DOWN_MA)
              : target;
    }
    else
    {
        cmd = target;                   /* 目标没变 */
    }

    chassis_current_cmd[idx] = cmd;
    M2006_Motor_SetCurrent(motor, cmd);
}

void chassis_up_all(){
    up_one();
    up_two();
    up_three();
    up_four();

}

void chassis_up_1_2(){
    up_two();
    up_one();
}

void chassis_up_3_4(){      
    up_three();
    up_four();
}


void chassis_down_all(){
    down_one();
    down_two();
    down_three();
    down_four();
}

void chassis_down_1_2(){
    down_two();
    down_one();
}

void chassis_down_3_4(){      
    down_three();
    down_four();
}

void chassis_reset_all(){
    reset_one();
    reset_two();
    reset_three();
    reset_four();
}



void chassis_pid(){
#if (M2006_OPENLOOP_TEST != 0)
    /* 开环测试：跳过 PID，四条腿固定给 M2006_OPENLOOP_CURRENT_MA */
    for (uint8_t i = 0u; i < (uint8_t)APP_M2006_NUM; i++)
    {
        M2006_Motor_SetCurrent(&chassis_motor[i], M2006_OPENLOOP_CURRENT_MA);
    }
    (void)M2006_Motor_SendCurrents(chassis_motor, APP_M2006_NUM);
    return;
#else
    float values[17]={0};                                   /* 16 路电机 + 1 路 dt */
    for(uint8_t i=0;i<APP_M2006_NUM;i++){
        M2006_angle_set(i, &chassis_motor[i], &chassis_out_pid[i], &chassis_in_pid[i]);
        values[i] = chassis_motor[i].RxData.Current_mA/1000.0f;
        values[i+4] = chassis_in_pid[i].pidoutput/1000.0f;   /* 变化率限制后的实际指令 */
        values[i+8] = chassis_out_pid[i].target_val/RATIO;
        values[i+12] = chassis_motor[i].RxData.Total_Output_Angle_Deg;
    }
    values[16] = g_chassis_dt_s;
#if (CHASSIS_RISE_VOFA != 0)
    VOFA_Print_Csv(values, 17);
#else
    (void)values;                       /* 波形未开：避免未使用告警 */
#endif
    (void)M2006_Motor_SendCurrents(chassis_motor, APP_M2006_NUM);
#endif /* M2006_OPENLOOP_TEST */
}

static void guide_angle_set(float target_angle){
    guide_out_pid[0].target_val     = target_angle * RATIO;
}

void guide_forward(){
    guide_angle_set(GUIDE_FORWARD_ANGLE);
}

void guide_backward(){
    guide_angle_set(GUIDE_BACKWARD_ANGLE);
}

void guide_reset(){
    guide_angle_set(0.0f);
}

void guide_pid(){
    guide_in_pid[0].target_val = PID_realize(&guide_out_pid[0], guide_motor[0].RxData.Total_Rotor_Angle_Deg);
    guide_in_pid[0].pidoutput = PID_realize(&guide_in_pid[0], (float)guide_motor[0].RxData.Speed_Rpm);

    int32_t target = (int32_t)guide_in_pid[0].pidoutput;
    M2006_Motor_SetCurrent(&guide_motor[0], target);

    /* 导向电机是 ID 5，属于 0x1FF 那一帧（ID 5~8）；
     * 底盘 1~4 走的是 0x200，所以这里必须单独发一次，否则它的电流永远出不去 */
    (void)M2006_Motor_SendCurrents(guide_motor, 1u);
}
