#ifndef __BSP_TASK_H__
#define __BSP_TASK_H__

#include "common_inc.h"

extern osMessageQId CANMsg_QueueHandle;
extern osMessageQId USB_TxEvent_QueueHandle;

void BSP1kHzIRQHandler(void);

void Task_LED_ModeSetting(void);
void Task_RGB_ModeSetting(void);
void Task_Encoder_ServiceLoop(void);
void Task_CAN_ServiceLoop(void);
void Task_CAN_SendMessage(void);
void Task_USB_TxLoop(void);
void Task_Board_Init(void);
void Task_Flash_SaveParam(void);

#endif
