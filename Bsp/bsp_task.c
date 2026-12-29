#include "bsp_task.h"

extern MotorControl_TypeDef MotorControl;
extern Encoder_TypeDef OnBoard_Encoder, External_Encoder;

void Task_LED_ModeSetting(void)
{
	/*no error*/
	if(MotorControl.ErrorNow == No_Error)
	{
		LED_SetState(0, (uint8_t)MotorControl.ModeNow);
	}
	/*error*/
	else
	{
		LED_SetState(1, (uint8_t)MotorControl.ErrorNow);
	}
	
	LED_ModeSetting();
	osDelay(200);
}

void Task_RGB_ModeSetting(void)
{
	switch(MotorControl.ModeNow)
	{
		case Current_Mode:
			Set_RGB_BreathingColor(GREEN);
		break;

		case Speed_Mode:
			Set_RGB_BreathingColor(CYAN);
		break;

		case Position_Mode:
			Set_RGB_BreathingColor(BLUE);
		break;

		case Calib_Motor_R_L_Flux:
			Set_RGB_BreathingColor(PURPLE);
		break;

		case Calib_EncoderOffset:
		case Calib_Anticogging:
			Set_RGB_BreathingColor(PURPLE);
		break;

		default:
			Set_RGB_BreathingColor(COLOR_NULL);
		break;
	}

	osDelay(50);
}

void Task_CAN_ServiceLoop(void)
{
	static uint16_t can_param_change_count;

	CAN_DisConnect_Handle();

	if(++can_param_change_count >= 100)
	{
		CAN_ParamChange();
		can_param_change_count = 0;
	}

	osDelay(1);
}

void Task_CAN_SendMessage(void)
{
	CAN_SendMessage();
}

void Task_UART_RxLoop(void)
{
	UART_RxTaskLoop();
}

void Task_UART_TxLoop(void)
{
	UART_TxTaskLoop();
}

void Task_USB_RxLoop(void)
{
	USB_RxTaskLoop();
}

void Task_USB_TxLoop(void)
{
	uint32_t usb_tx_event = USB_TX_EVT_NONE;
	BaseType_t event_received = xQueueReceive(USB_TxEvent_QueueHandle, &usb_tx_event, 0U);

	if(event_received == pdPASS)
	{
		if(usb_tx_event == USB_TX_EVT_ENTER_BOOT)
		{
			USB_EnterBootloader();
		}
	}

	if(Return_Mode_Error_Change())
	{
		Clear_Mode_Error_Change();
		if(USB_IsApplicationActive())
			USB_SendStatusEvent((uint8_t)MotorControl.ModeNow, (uint8_t)MotorControl.ErrorNow);
	}

	if(!USB_TxTaskService())
		osDelay(1);
}

void Task_Board_Init(void)
{
	Board_Init();
}

void Task_Flash_SaveParam(void)
{
	taskENTER_CRITICAL();
	if(MotorControl.ModeNow == Default_Param)
	{
		Param_Return_Default();
		Encoder_ParamInit(&OnBoard_Encoder);
		Encoder_ParamInit(&External_Encoder);
	}
	if(MotorControl.ModeNow == Save_Param)
	{
		if(AntiCogging.state == COG_SAVING)
			AntiCogging_Save();
		else
			flash_write_param();
		Set_ModeNow(Motor_Disable);
	}
	taskEXIT_CRITICAL();
}
