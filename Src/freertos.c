/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2019 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_can.h"
#include "control_logic.h"
#include "DJI_Motor.h"
#include "gun.h"
#include "cloud.h"
#include "imu.h"
#include "bsp_uart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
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
#ifdef ActiveCPURunTimeCollect
osThreadId CPUTaskHandle;
#endif
/* USER CODE END Variables */
osThreadId CloudTaskHandle;
osThreadId CanTransmitTaskHandle;
osThreadId GUNTaskHandle;
osThreadId ControlLogicHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
#ifdef ActiveCPURunTimeCollect
void StartCPUStatePrint(void const * argument);
#endif
/* USER CODE END FunctionPrototypes */

void StartCloudTask(void const * argument);
void StartCanTransmitTask(void const * argument);
void StartGUNTask(void const * argument);
void StartControlLogic(void const * argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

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
  /* definition and creation of CloudTask */
  osThreadDef(CloudTask, StartCloudTask, osPriorityNormal, 0, 128);
  CloudTaskHandle = osThreadCreate(osThread(CloudTask), NULL);

  /* definition and creation of CanTransmitTask */
  osThreadDef(CanTransmitTask, StartCanTransmitTask, osPriorityNormal, 0, 128);
  CanTransmitTaskHandle = osThreadCreate(osThread(CanTransmitTask), NULL);

  /* definition and creation of GUNTask */
  osThreadDef(GUNTask, StartGUNTask, osPriorityNormal, 0, 128);
  GUNTaskHandle = osThreadCreate(osThread(GUNTask), NULL);

  /* definition and creation of ControlLogic */
  osThreadDef(ControlLogic, StartControlLogic, osPriorityNormal, 0, 256);
  ControlLogicHandle = osThreadCreate(osThread(ControlLogic), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
#ifdef ActiveCPURunTimeCollect
  osThreadDef(CPUTask, StartCPUStatePrint, osPriorityIdle, 0, 128);
  CPUTaskHandle = osThreadCreate(osThread(CPUTask), NULL);
#endif
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartCloudTask */
/**
  * @brief  Function implementing the CloudTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartCloudTask */
void StartCloudTask(void const * argument)
{
  /* USER CODE BEGIN StartCloudTask */
  //云台控制任务

  CloudInit();

  /* Infinite loop */
  for(;;)
  {
    ExecCloudControl();
    osDelay(10);
  }
  /* USER CODE END StartCloudTask */
}

/* USER CODE BEGIN Header_StartCanTransmitTask */
/**
* @brief Function implementing the CanTransmitTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartCanTransmitTask */
void StartCanTransmitTask(void const * argument)
{
  /* USER CODE BEGIN StartCanTransmitTask */
  //CAN传输任务
	CanUserInit(CAN2);
  CanUserInit(CAN1);
  DJICloudMotorInit();
  /* Infinite loop */
  for(;;)
  {
    DJIMotorControl();
    osDelay(2);
  }
  /* USER CODE END StartCanTransmitTask */
}

/* USER CODE BEGIN Header_StartGUNTask */
/**
* @brief Function implementing the GUNTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartGUNTask */
void StartGUNTask(void const * argument)
{
  /* USER CODE BEGIN StartGUNTask */
  //炮台控制任务
  GunInit();
  /* Infinite loop */
  for(;;)
  {
    ExecGunControl();
    osDelay(10);
  }
  /* USER CODE END StartGUNTask */
}

/* USER CODE BEGIN Header_StartControlLogic */
/**
* @brief Function implementing the ControlLogic thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlLogic */
void StartControlLogic(void const * argument)
{
  /* USER CODE BEGIN StartControlLogic */
  //整体控制逻辑
  ControlLogicInit();
  osDelay(100);
  /* Infinite loop */
  for(;;)
  {
    ExecControlLogic();
    osDelay(10);
  }
  /* USER CODE END StartControlLogic */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
#ifdef ActiveCPURunTimeCollect
void StartCPUStatePrint(void const * argument)
{
  osDelay(1000);
  for(;;)
  {
    PrintCPUstatus();
    osDelay(1000);
  }
}
#endif
/* USER CODE END Application */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
