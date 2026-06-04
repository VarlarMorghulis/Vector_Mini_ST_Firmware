#ifndef __BSP_TASK_H__
#define __BSP_TASK_H__

#include "common_inc.h"

void BSP1kHzIRQHandler(void);

void Task_Board_Init(void);
void Task_Flash_SaveParam(void);

#endif