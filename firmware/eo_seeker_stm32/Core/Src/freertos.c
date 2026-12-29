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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "queue.h"
#include "tim.h"
#include "servo_cmd.h"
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
/* D4: 크기 1 명령 큐 — 최신 명령 1개만 유지 */
static QueueHandle_t s_cmd_queue;

/* 단독 시험용 명령 주입 태스크 (EO-23에서 CommTask로 대체) */
osThreadId_t TestCmdTaskHandle;
static const osThreadAttr_t TestCmdTask_attributes = {
  .name = "TestCmdTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* USER CODE END Variables */
/* Definitions for LedTask */
osThreadId_t LedTaskHandle;
const osThreadAttr_t LedTask_attributes = {
  .name = "LedTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for UartTask */
osThreadId_t UartTaskHandle;
const osThreadAttr_t UartTask_attributes = {
  .name = "UartTask",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for ControlTask */
osThreadId_t ControlTaskHandle;
const osThreadAttr_t ControlTask_attributes = {
  .name = "ControlTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void StartTestCmdTask(void *argument);
/* USER CODE END FunctionPrototypes */

void StartLedTask(void *argument);
void StartUartTask(void *argument);
void StartControlTask(void *argument);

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
  s_cmd_queue = xQueueCreate(1, sizeof(ServoCmd));
  configASSERT(s_cmd_queue != NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of LedTask */
  LedTaskHandle = osThreadNew(StartLedTask, NULL, &LedTask_attributes);

  /* creation of UartTask */
  UartTaskHandle = osThreadNew(StartUartTask, NULL, &UartTask_attributes);

  /* creation of ControlTask */
  ControlTaskHandle = osThreadNew(StartControlTask, NULL, &ControlTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  TestCmdTaskHandle = osThreadNew(StartTestCmdTask, NULL, &TestCmdTask_attributes);
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartLedTask */
/**
  * @brief  Function implementing the LedTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartLedTask */
void StartLedTask(void *argument)
{
  /* USER CODE BEGIN StartLedTask */
  /* Infinite loop */
  for(;;)
  {
	HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
	HAL_GPIO_TogglePin(LED_TICK_GPIO_Port, LED_TICK_Pin);
    osDelay(500);
  }
  /* USER CODE END StartLedTask */
}

/* USER CODE BEGIN Header_StartUartTask */
/**
* @brief Function implementing the UartTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartUartTask */
void StartUartTask(void *argument)
{
  /* USER CODE BEGIN StartUartTask */
  /* Infinite loop */
  int cnt = 0;
  for(;;)
  {
	printf("%d\r\n", cnt);
	cnt++;
    osDelay(1000);
  }
  /* USER CODE END StartUartTask */
}

/* USER CODE BEGIN Header_StartControlTask */
/**
* @brief Function implementing the ControlTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartControlTask */
void StartControlTask(void *argument)
{
  /* USER CODE BEGIN StartControlTask */
  const TickType_t kPeriod = pdMS_TO_TICKS(10);
  TickType_t last_wake = xTaskGetTickCount();
  ServoCmd cmd;
  /* Infinite loop */
  for(;;)
  {
    vTaskDelayUntil(&last_wake, kPeriod);
    HAL_GPIO_TogglePin(CTRL_TICK_GPIO_Port, CTRL_TICK_Pin);

    /* TODO(직접) ① 큐에서 최신 명령 읽기 — 꺼내지 않고 들여다보기, 대기 시간 0 (D4)
     *   - 명령이 아직 한 번도 없으면 이번 주기는 아무것도 하지 않음 → 부팅 중립 유지 */

    /* TODO(직접) ② 팬·틸트 각도를 µs로 변환 (ServoCmd_PanToUs / ServoCmd_TiltToUs) */

    /* TODO(직접) ③ 변환한 µs를 TIM3 CH1(팬)·CH2(틸트) CCR에 기록 */
  }
  /* USER CODE END StartControlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void StartTestCmdTask(void *argument)
{
  /* {팬, 틸트} 0.01° 단위, 각 1초 유지. 모두 기계 한계 안쪽 */
  static const struct { int32_t pan; int32_t tilt; } kSeq[] = {
    {  9000,  9000 },   /* 중립                       → 1540 / 1755us */
    {  7000,  9000 },   /* 팬 -20° (왼쪽)             → 약 1757us */
    { 11000,  9000 },   /* 팬 +20° (오른쪽)           → 약 1323us */
    {  9000,  9000 },
    {  9000,  8000 },   /* 틸트 -10° (위쪽)           → 약 1647us */
    {  9000, 10000 },   /* 틸트 +10° (아래쪽)         → 약 1863us */
  };
  const size_t kN = sizeof(kSeq) / sizeof(kSeq[0]);
  size_t i = 0;
  ServoCmd cmd;

  for(;;)
  {
    /* TODO(직접) ④ cmd에 kSeq[i]의 팬·틸트 각도와 현재 tick(수신 시각) 채우기 */

    /* TODO(직접) ⑤ 큐에 넣기 — 크기 1 큐에 덮어쓰기, 송신 측이 절대 막히지 않게 (D4) */

    i = (i + 1) % kN;
    osDelay(1000);
  }
}
/* USER CODE END Application */

