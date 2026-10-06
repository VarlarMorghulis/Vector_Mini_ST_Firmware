#include "board_config.h"

/**
	* @brief  Initialize board peripherals and application modules
 **/
void Board_Init(void)
{
	/*read parameters from flash*/
	taskENTER_CRITICAL();
	flash_read_param();
	taskEXIT_CRITICAL();
	
	/*motor control related parameters initialize*/
	MotorControl_Init();
	
	/*ADC inner calibration*/
	HAL_ADCEx_Calibration_Start(&hadc1,ADC_SINGLE_ENDED);
	HAL_ADCEx_Calibration_Start(&hadc2,ADC_SINGLE_ENDED);
	
	/*enable three phase PWM output*/
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
	
	HAL_TIMEx_OCN_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_OCN_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_OCN_Start(&htim1, TIM_CHANNEL_3);

	/*enable channel 4 PWM to trigger ADC conversion*/
	HAL_TIM_PWM_Start(&htim1,TIM_CHANNEL_4);
	
	/*enable ADC1 ADC 2 injection mode sampling*/
	HAL_ADCEx_InjectedStart(&hadc1);
	HAL_ADCEx_InjectedStart(&hadc2);
	
	__HAL_ADC_ENABLE_IT(&hadc2, ADC_IT_JEOS);
	
	/*CAN1 filter init*/
	FDCAN1_Param_Init();

	/*UART service goes last: UART_Rx/UART_Tx run at AboveNormal and preempt this
	  Idle-priority task, so the RX DMA must not be armed until every parameter a
	  command can touch has been initialized above.*/
	UART_ServiceInit();
}
