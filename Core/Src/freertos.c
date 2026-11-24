/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
typedef StaticTask_t osStaticThreadDef_t;
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
/* Definitions for Chassis */
osThreadId_t ChassisHandle;
uint32_t ChassisBuffer[ 512 ];
osStaticThreadDef_t ChassisControlBlock;
const osThreadAttr_t Chassis_attributes = {
  .name = "Chassis",
  .cb_mem = &ChassisControlBlock,
  .cb_size = sizeof(ChassisControlBlock),
  .stack_mem = &ChassisBuffer[0],
  .stack_size = sizeof(ChassisBuffer),
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Lift
 * ★ 优先级必须高于 Chassis（osPriorityAboveNormal）：
 *   Chassis 用 DWT 忙等补齐 1 ms 周期，从不主动阻塞，优先级 <= 它的任务
 *   会被永久饿死（抬升任务不跑、C610 收不到指令）。
 *   CubeMX 默认给的是 osPriorityLow，重新生成会改回去，
 *   所以下面 USER CODE 段还有一次运行期强制设置（osThreadSetPriority）。 */
osThreadId_t LiftHandle;
uint32_t LiftBuffer[ 512 ];
osStaticThreadDef_t LiftControlBlock;
const osThreadAttr_t Lift_attributes = {
  .name = "Lift",
  .cb_mem = &LiftControlBlock,
  .cb_size = sizeof(LiftControlBlock),
  .stack_mem = &LiftBuffer[0],
  .stack_size = sizeof(LiftBuffer),
  .priority = (osPriority_t) osPriorityAboveNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void Task_Chassis(void *argument);
void Task_Lift(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of Chassis */
  ChassisHandle = osThreadNew(Task_Chassis, NULL, &Chassis_attributes);

  /* creation of Lift */
  LiftHandle = osThreadNew(Task_Lift, NULL, &Lift_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* 抬升任务优先级兜底：CubeMX 生成的属性可能被改回 osPriorityLow，
   * 而底盘任务是"忙等 1 ms、从不阻塞"，低优先级任务会被饿死。
   * 放在 USER CODE 段，重新生成代码也不会被覆盖。 */
  if (LiftHandle != NULL)
  {
    (void)osThreadSetPriority(LiftHandle, osPriorityAboveNormal);
  }
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_Task_Chassis */
/**
  * @brief  Function implementing the Chassis thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_Task_Chassis */
__weak void Task_Chassis(void *argument)
{
  /* USER CODE BEGIN Task_Chassis */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_Chassis */
}

/* USER CODE BEGIN Header_Task_Lift */
/**
* @brief Function implementing the Lift thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_Lift */
__weak void Task_Lift(void *argument)
{
  /* USER CODE BEGIN Task_Lift */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_Lift */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

