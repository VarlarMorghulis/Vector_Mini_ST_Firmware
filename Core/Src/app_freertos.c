/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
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
#include "common_inc.h"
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

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId LEDHandle;
osThreadId RGBHandle;
osThreadId FlashHandle;
osThreadId InitHandle;
osThreadId Encoder_CalibHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void Task_LED(void const * argument);
void Task_RGB(void const * argument);
void Task_Flash(void const * argument);
void Task_Init(void const * argument);
void Task_Encoder_Calib(void const * argument);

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
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 64);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* definition and creation of LED */
  osThreadDef(LED, Task_LED, osPriorityLow, 0, 64);
  LEDHandle = osThreadCreate(osThread(LED), NULL);

  /* definition and creation of RGB */
  osThreadDef(RGB, Task_RGB, osPriorityLow, 0, 64);
  RGBHandle = osThreadCreate(osThread(RGB), NULL);

  /* definition and creation of Flash */
  osThreadDef(Flash, Task_Flash, osPriorityIdle, 0, 128);
  FlashHandle = osThreadCreate(osThread(Flash), NULL);

  /* definition and creation of Init */
  osThreadDef(Init, Task_Init, osPriorityIdle, 0, 256);
  InitHandle = osThreadCreate(osThread(Init), NULL);

  /* definition and creation of Encoder_Calib */
  osThreadDef(Encoder_Calib, Task_Encoder_Calib, osPriorityNormal, 0, 128);
  Encoder_CalibHandle = osThreadCreate(osThread(Encoder_Calib), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* init code for USB_Device */
  MX_USB_Device_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Task_LED */
/**
* @brief Function implementing the LED thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_LED */
void Task_LED(void const * argument)
{
  /* USER CODE BEGIN Task_LED */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_LED */
}

/* USER CODE BEGIN Header_Task_RGB */
/**
* @brief Function implementing the RGB thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_RGB */
void Task_RGB(void const * argument)
{
  /* USER CODE BEGIN Task_RGB */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Task_RGB */
}

/* USER CODE BEGIN Header_Task_Flash */
/**
* @brief Function implementing the Flash thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_Flash */
void Task_Flash(void const * argument)
{
  /* USER CODE BEGIN Task_Flash */
  vTaskSuspend(NULL);

  /* Infinite loop */
  for(;;)
  {
    Task_Flash_SaveParam();
    vTaskSuspend(NULL);
  }
  /* USER CODE END Task_Flash */
}

/* USER CODE BEGIN Header_Task_Init */
/**
* @brief Function implementing the Init thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_Init */
void Task_Init(void const * argument)
{
  /* USER CODE BEGIN Task_Init */
  Task_Board_Init();
  vTaskDelete(NULL);
  /* USER CODE END Task_Init */
}

/* USER CODE BEGIN Header_Task_Encoder_Calib */
/**
* @brief Function implementing the Encoder_Calib thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_Encoder_Calib */
void Task_Encoder_Calib(void const * argument)
{
  /* USER CODE BEGIN Task_Encoder_Calib */
  /* Infinite loop */
  for(;;)
  {
    Calib_Encoder_Service();
    osDelay(1);
  }
  /* USER CODE END Task_Encoder_Calib */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

