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
StreamBufferHandle_t UART_RxStreamBufferHandle;
StreamBufferHandle_t USB_RxStreamBufferHandle;
extern FOC_TypeDef FOC;

/* USER CODE END Variables */
osThreadId defaultTaskHandle;
osThreadId LEDHandle;
osThreadId RGBHandle;
osThreadId FlashHandle;
osThreadId InitHandle;
osThreadId Encoder_CalibHandle;
osThreadId TemperatureHandle;
osThreadId Encoder_ServiceHandle;
osThreadId CAN_ServiceHandle;
osThreadId CAN_MessageHandle;
osThreadId USB_TxHandle;
osThreadId UART_RxHandle;
osThreadId UART_TxHandle;
osThreadId USB_RxHandle;
osThreadId USB_SafetyHandle;
osMessageQId CANMsg_QueueHandle;
osMessageQId USB_TxEvent_QueueHandle;
osMessageQId UART_TxEvent_QueueHandle;
osMessageQId USB_ControlTxQueueHandle;
osSemaphoreId UART_TxDone_SemaphoreHandle;
osSemaphoreId USB_TxDone_SemaphoreHandle;

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void const * argument);
void Task_LED(void const * argument);
void Task_RGB(void const * argument);
void Task_Flash(void const * argument);
void Task_Init(void const * argument);
void Task_Encoder_Calib(void const * argument);
void Task_Temperature(void const * argument);
void Task_Encoder_Service(void const * argument);
void Task_CAN_Service(void const * argument);
void Task_CAN_Message(void const * argument);
void Task_USB_Tx(void const * argument);
extern void Task_UART_Rx(void const * argument);
extern void Task_UART_Tx(void const * argument);
extern void Task_USB_Rx(void const * argument);
extern void USB_DisconnectSafetyTask(void const * argument);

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

  /* Create the semaphores(s) */
  /* definition and creation of UART_TxDone_Semaphore */
  osSemaphoreDef(UART_TxDone_Semaphore);
  UART_TxDone_SemaphoreHandle = osSemaphoreCreate(osSemaphore(UART_TxDone_Semaphore), 1);

  /* definition and creation of USB_TxDone_Semaphore */
  osSemaphoreDef(USB_TxDone_Semaphore);
  USB_TxDone_SemaphoreHandle = osSemaphoreCreate(osSemaphore(USB_TxDone_Semaphore), 1);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  osSemaphoreWait(USB_TxDone_SemaphoreHandle, 0);

  osSemaphoreWait(UART_TxDone_SemaphoreHandle, 0);
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* definition and creation of CANMsg_Queue */
  osMessageQDef(CANMsg_Queue, 5, CANRx_Msg_TypeDef);
  CANMsg_QueueHandle = osMessageCreate(osMessageQ(CANMsg_Queue), NULL);

  /* definition and creation of USB_TxEvent_Queue */
  osMessageQDef(USB_TxEvent_Queue, 8, uint32_t);
  USB_TxEvent_QueueHandle = osMessageCreate(osMessageQ(USB_TxEvent_Queue), NULL);

  /* definition and creation of UART_TxEvent_Queue */
  osMessageQDef(UART_TxEvent_Queue, 8, uint32_t);
  UART_TxEvent_QueueHandle = osMessageCreate(osMessageQ(UART_TxEvent_Queue), NULL);

  /* definition and creation of USB_ControlTxQueue */
  osMessageQDef(USB_ControlTxQueue, 16, USBControlFrame_TypeDef);
  USB_ControlTxQueueHandle = osMessageCreate(osMessageQ(USB_ControlTxQueue), NULL);

  /* USER CODE BEGIN RTOS_QUEUES */
  UART_RxStreamBufferHandle = xStreamBufferCreate(128, 1);
  USB_RxStreamBufferHandle = xStreamBufferCreate(512, 1);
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

  /* definition and creation of Temperature */
  osThreadDef(Temperature, Task_Temperature, osPriorityNormal, 0, 128);
  TemperatureHandle = osThreadCreate(osThread(Temperature), NULL);

  /* definition and creation of Encoder_Service */
  osThreadDef(Encoder_Service, Task_Encoder_Service, osPriorityLow, 0, 64);
  Encoder_ServiceHandle = osThreadCreate(osThread(Encoder_Service), NULL);

  /* definition and creation of CAN_Service */
  osThreadDef(CAN_Service, Task_CAN_Service, osPriorityLow, 0, 64);
  CAN_ServiceHandle = osThreadCreate(osThread(CAN_Service), NULL);

  /* definition and creation of CAN_Message */
  osThreadDef(CAN_Message, Task_CAN_Message, osPriorityAboveNormal, 0, 128);
  CAN_MessageHandle = osThreadCreate(osThread(CAN_Message), NULL);

  /* definition and creation of USB_Tx */
  osThreadDef(USB_Tx, Task_USB_Tx, osPriorityAboveNormal, 0, 192);
  USB_TxHandle = osThreadCreate(osThread(USB_Tx), NULL);

  /* definition and creation of UART_Rx */
  osThreadDef(UART_Rx, Task_UART_Rx, osPriorityAboveNormal, 0, 160);
  UART_RxHandle = osThreadCreate(osThread(UART_Rx), NULL);

  /* definition and creation of UART_Tx */
  osThreadDef(UART_Tx, Task_UART_Tx, osPriorityAboveNormal, 0, 128);
  UART_TxHandle = osThreadCreate(osThread(UART_Tx), NULL);

  /* definition and creation of USB_Rx */
  osThreadDef(USB_Rx, Task_USB_Rx, osPriorityAboveNormal, 0, 192);
  USB_RxHandle = osThreadCreate(osThread(USB_Rx), NULL);

  /* definition and creation of USB_Safety */
  osThreadDef(USB_Safety, USB_DisconnectSafetyTask, osPriorityAboveNormal, 0, 128);
  USB_SafetyHandle = osThreadCreate(osThread(USB_Safety), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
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
    Task_LED_ModeSetting();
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
    Task_RGB_ModeSetting();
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

/* USER CODE BEGIN Header_Task_Temperature */
/**
* @brief Function implementing the Temperature thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_Temperature */
void Task_Temperature(void const * argument)
{
  for(;;)
  {
    Temperature_Update(&FOC);
    osDelay(10U);
  }
  /* USER CODE END Task_Temperature */
}

/* USER CODE BEGIN Header_Task_Encoder_Service */
/**
* @brief Function implementing the Encoder_Service thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_Encoder_Service */
void Task_Encoder_Service(void const * argument)
{
  /* USER CODE BEGIN Task_Encoder_Service */
  /* Infinite loop */
  for(;;)
  {
    Task_Encoder_ServiceLoop();
  }
  /* USER CODE END Task_Encoder_Service */
}

/* USER CODE BEGIN Header_Task_CAN_Service */
/**
* @brief Function implementing the CAN_Service thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_CAN_Service */
void Task_CAN_Service(void const * argument)
{
  /* USER CODE BEGIN Task_CAN_Service */
  /* Infinite loop */
  for(;;)
  {
    Task_CAN_ServiceLoop();
  }
  /* USER CODE END Task_CAN_Service */
}

/* USER CODE BEGIN Header_Task_CAN_Message */
/**
* @brief Function implementing the CAN_Message thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_CAN_Message */
void Task_CAN_Message(void const * argument)
{
  /* USER CODE BEGIN Task_CAN_Message */
  /* Infinite loop */
  for(;;)
  {
    Task_CAN_SendMessage();
  }
  /* USER CODE END Task_CAN_Message */
}

/* USER CODE BEGIN Header_Task_USB_Tx */
/**
* @brief Function implementing the USB_Tx thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Task_USB_Tx */
void Task_USB_Tx(void const * argument)
{
  /* USER CODE BEGIN Task_USB_Tx */
  /* Infinite loop */
  for(;;)
  {
    Task_USB_TxLoop();
  }
  /* USER CODE END Task_USB_Tx */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
void Task_UART_Rx(void const * argument)
{
  for(;;)
  {
    Task_UART_RxLoop();
  }
}

void Task_UART_Tx(void const * argument)
{
  for(;;)
  {
    Task_UART_TxLoop();
  }
}

void Task_USB_Rx(void const * argument)
{
  for(;;)
  {
    Task_USB_RxLoop();
  }
}

/* USER CODE END Application */

