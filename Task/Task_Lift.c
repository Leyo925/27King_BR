/*****************************************************************************
 * Task_Lift.c ���� ����̧������1 kHz��
 *
 * ============================ ��ǰ��Ϊ ============================
 *   �� �ĸ� M2006��C610����ʼ��̧�� 30 mm������ң���������ˡ�ҡ����ȫ�޹أ�
 *   �� �ϵ��ʼ��һ�Σ�֮��ÿ 1 ms ˢ��һ�ε������������������ջ����� 30 mm��
 *   �� �󲦸��µ���"�Զ�������"�� Task_Chassis �����뱾�����޹أ�
 *   �� ��̨�����̣�LIFT_STAIR_ENABLE���ݲ����롣
 *   �� ����̧����ȫ���������� LIFT_ENABLE �� 0�������κ� C610 ָ���
 *
 * ============================ ���̹��� ============================
 *   ��̨��������Ҫ���̰�ָ���ٶ�ǰ�����������ٶ��� Task_Chassis ÿ 1 ms �·���
 *   ��������ͬʱд VESC �ụ�า�ǣ����������ﲻֱ�ӵ� Chassis_Move��
 *   ���� Chassis_Takeover_Set() ���ٶȽ�����������
 *   ���̽��� / �������� Chassis_Takeover_Release() ������
 *****************************************************************************/
#include "Task_Lift.h"

#include "main.h"
#include "cmsis_os2.h"

#include "bsp_sr.h"        /* ң������rc.s[0]/s[1]����̨�����̲��ã� */
#include "M2006_motor.h"   /* ̧����C610 ��� + M2006 ��� */
#include "can_router.h"    /* C610 ����������ַ��� M2006 ��� */
#include "chassis_rise.h"  /* ̧������ / �߶Ƚӿ� / ˫�� PID */
#include "light_signal.h"  /* 4 ·����źţ�PG7/PG4/PD15/PD12�� */
#include "Task_Chassis.h"  /* Chassis_Takeover_Set / Release */

/* ==================== ���뿪�أ���������������߼��� ==================== */
#define LIFT_ENABLE           1   /* 1 = ���ȹ̶� 30 mm �ջ�����ǰ����0 = ȫ�̲��� M2006 */
#define LIFT_STAIR_ENABLE     0   /* 0 = ��̨�������ݲ����루������ s[0]���ò��˻��� */

/* ���ȹ̶�̧���߶ȣ�mm�������ȸ����������κ�ң������ҹ���
 * �±� = ��� ID1~ID4��ID1/ID2 ���ȣ�ID3/ID4 ǰ�ȣ���
 * ��ǰ��ID1 = 40 mm��ID2/ID3/ID4 = 30 mm�� */
#define LIFT_HEIGHT_MM_ID1    30.0f     /* ���� 1������ 40 mm */
#define LIFT_HEIGHT_MM_ID2    30.0f     /* ���� 2 */
#define LIFT_HEIGHT_MM_ID3    30.0f     /* ǰ�� 1 */
#define LIFT_HEIGHT_MM_ID4    30.0f     /* ǰ�� 2 */

#if (LIFT_ENABLE != 0)
static const float s_lift_height_mm[4] =
{
    LIFT_HEIGHT_MM_ID1, LIFT_HEIGHT_MM_ID2, LIFT_HEIGHT_MM_ID3, LIFT_HEIGHT_MM_ID4
};
#endif

#define LIFT_PERIOD_MS        1u        /* �������ڣ�1 ms��tick = 1 ms�� */

/* ����������Watch �￴����
 *   g_lift_loop_cnt   ���� = ����û�����ȣ����ȼ��� CubeMX �Ļ� Low ��������
 *   g_lift_init_done  Ϊ 0 = chassis_rise_init() û���꣨C610 ��� ID ���� 0�� */
volatile uint32_t g_lift_loop_cnt  = 0u;
volatile uint8_t  g_lift_init_done = 0u;

#if ((LIFT_ENABLE != 0) && (LIFT_STAIR_ENABLE != 0))
#define FORWARD_SPEED         0.30f     /* ��̨��ʱ��ǰ���ٶ� (m/s) */

/* ÿ��"����"ѭ����ĩβ�ó�һ�� CPU */
#define STEP_LOOP_DELAY()     osDelay(LIFT_PERIOD_MS)

/* 1 = �����ţ����ϲ��˲��� UP�����ٲ��� DOWN ��ʼ������ */
static uint8_t task_sign = 0u;

/* ̧�� / ����������� chassis_rise.c �ж��� */
extern M2006_Motor chassis_motor[4];
extern M2006_Motor guide_motor[1];

/* �����ٶ�����ת�����������񣨱����񲻷� VESC ָ� */
static void chassis_speedset(float x, float y, float yaw)
{
    Chassis_Takeover_Set(x, y, yaw);
}
#endif /* ��̨������ */

/* --------------------------------------------------------------------------
 * ������ѭ��
 * -------------------------------------------------------------------------- */
void Task_Lift(void *argument)
{
    (void)argument;

#if (LIFT_ENABLE == 0)
    /* ---------------- ̧��δ���� ----------------
     * ʲô���������� chassis_rise_init()���� chassis_pid()��
     * ���� C610 �ղ����κε���ָ������Ȳ��ᱻ������ */
    for (;;)
    {
        osDelay(LIFT_PERIOD_MS);
    }
#else
    /* ̧����ʼ����C610/M2006 ��������ߡ�����·�ɡ�˫�� PID ��ֵ */
    chassis_rise_init();
    g_lift_init_done = 1u;

    /* ����źţ�4 ·���ڲ��� PG7/PG4/PD15/PD12����̨�����̲��ã� */
    (void)Light_Signal_Init();

    for (;;)
    {
        g_lift_loop_cnt++;

#if (LIFT_STAIR_ENABLE != 0)
        /* ------------- ��̨�����̣��ݲ����룩-------------
         * ���ϲ��� UP   = ����
         * ���ϲ��� DOWN = ִ�У�ִ���ڼ�ӹܵ��̣�
         * ע�⣺��δ򿪺����ȸ߶��� chassis_up_all / down_xxx ������
         *       �Ḳ������Ĺ̶� 30 mm�� */
        {
            const volatile RC_ctrl_t *rc = get_remote_control_point();
            uint8_t s0 = (uint8_t)rc->rc.s[0];      /* ���ϲ��� */

            if (s0 == RC_SW_UP)
            {
                task_sign = 1u;
            }
            else if (s0 == RC_SW_DOWN)
            {
                if (task_sign == 1u)
                {
                    Chassis_Takeover_Set(0.0f, 0.0f, 0.0f);

                    /* ------ �׶� 1��������̧����λ ------ */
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

                    /* ------ �׶� 2��ǰ�� + ����źŷֶ��½� ------ */
                    while (1)
                    {
                        guide_forward();
                        guide_pid();
                        chassis_pid();
                        Light_Signal_Update();
                        chassis_speedset(FORWARD_SPEED, 0.0f, 0.0f);

                        /* CH1�������ĺ�������أ�����ǰ�� */
                        while ((Light_Signal_Get(LIGHT_SIGNAL_CH1) == 0u) &&
                               (guide_motor[0].RxData.Total_Output_Angle_Deg < -180.0f))
                        {
                            chassis_down_3_4();
                            guide_pid();
                            chassis_pid();
                            chassis_speedset(0.8f, 0.0f, 0.0f);
                            Light_Signal_Update();
                            STEP_LOOP_DELAY();

                            /* CH2������������ */
                            while (Light_Signal_Get(LIGHT_SIGNAL_CH2) == 0u)
                            {
                                guide_backward();
                                guide_pid();
                                chassis_pid();
                                chassis_speedset(FORWARD_SPEED, 0.0f, 0.0f);
                                Light_Signal_Update();
                                STEP_LOOP_DELAY();

                                /* CH3��һ����������� */
                                while (Light_Signal_Get(LIGHT_SIGNAL_CH3) == 0u)
                                {
                                    chassis_down_1_2();
                                    chassis_speedset(0.4f, 0.0f, 0.0f);
                                    guide_pid();
                                    chassis_pid();
                                    Light_Signal_Update();
                                    STEP_LOOP_DELAY();

                                    /* CH4��������У����̽��� */
                                    while (Light_Signal_Get(LIGHT_SIGNAL_CH4) == 0u)
                                    {
                                        guide_reset();
                                        guide_pid();
                                        chassis_pid();
                                        chassis_speedset(0.0f, 0.0f, 0.0f);
                                        STEP_LOOP_DELAY();
                                        task_sign = 0u;   /* ��ɣ����� */
                                        break;
                                    }

                                    if (task_sign == 0u) { break; }
                                }

                                if (task_sign == 0u) { break; }
                            }

                            if (task_sign == 0u) { break; }
                        }

                        if (task_sign == 0u) { break; }

                        STEP_LOOP_DELAY();   /* CH1 ������ʱ���Ҳ���ת�������ó� CPU */
                    }

                    /* ���̽������������̣��� Task_Chassis �ָ�ң�� / ����� */
                    Chassis_Takeover_Release();
                }
            }
            else
            {
                task_sign = 0u;
            }
        }
#endif /* LIFT_STAIR_ENABLE */

        /* ------------- ���ȹ̶� 30 mm -------------
         * ����ң�أ������󲦸�����һ����ҡ����ô���������ȶ�����ͬһ�߶� 30 mm��
         * Ŀ��Ƕȵ������� chassis_rise �ڲ��� POS_SLEW ���ƣ�����һ������ */
        chassis_rise_set_height_all(s_lift_height_mm);

        /* C610 ֻ���յ���ָ��ʱ�ı������ÿ�Ķ�Ҫˢ��һ�ε����� */
        chassis_pid();
        guide_pid();

        osDelay(LIFT_PERIOD_MS);
    }
#endif /* LIFT_ENABLE */
}
