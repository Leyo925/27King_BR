#ifndef __TASK_LIFT_H
#define __TASK_LIFT_H

#ifdef __cplusplus
extern "C" {
#endif

/* 抬升 / 上台阶任务：
 *   左拨杆 S0 = DOWN          → 本任务接管底盘（底盘任务让位，不再跑遥控/跑点）
 *   右拨杆 S1 = UP            → 上膛（task_sign = 1）
 *   右拨杆 S1 = DOWN          → 执行上台阶流程（需先上膛）
 *   其余状态                  → 四腿回零 + 持续刷新 C610 电流环 */
void Task_Lift(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* __TASK_LIFT_H */
