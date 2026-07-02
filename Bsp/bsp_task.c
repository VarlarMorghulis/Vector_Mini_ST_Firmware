#include "bsp_task.h"

extern MotorControl_TypeDef MotorControl;
extern Encoder_TypeDef OnBoard_Encoder,External_Encoder;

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
		/*tolerant when writing paramters to flash*/
		if(MotorControl.ModeNow != Save_Param && MotorControl.ModeNow != Default_Param)
			MotorControl.ModeNow = Motor_Disable;
		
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
			Set_RGB_BreathingColor(PURPLE);
		break;

		default:
			Set_RGB_BreathingColor(COLOR_NULL);
		break;
	}

	osDelay(50);
}

void Task_Encoder_ServiceLoop(void)
{
	Encoder_ChangeDetect(&OnBoard_Encoder, &External_Encoder);
	osDelay(100);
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

void Task_USB_TxLoop(void)
{
	static bool profile_active = false;
	uint32_t usb_tx_event = USB_TX_EVT_NONE;
	BaseType_t event_received;

	if(profile_active && !USBMsg.print_en)
	{
		profile_active = false;
	}

	if(profile_active)
	{
		event_received = xQueueReceive(USB_TxEvent_QueueHandle, &usb_tx_event, 0);
	}
	else
	{
		event_received = xQueueReceive(USB_TxEvent_QueueHandle, &usb_tx_event, portMAX_DELAY);
	}

	if(event_received == pdPASS)
	{
		if(usb_tx_event == USB_TX_EVT_MESSAGE)
		{
			USB_SendMessage();

			if(profile_active)
			{
				osDelay(1);
			}

			return;
		}
		else if(usb_tx_event == USB_TX_EVT_PROFILE_START)
		{
			USBMsg.print_en = 1;
			profile_active = true;
		}
		else if(usb_tx_event == USB_TX_EVT_PROFILE_STOP)
		{
			USBMsg.print_en = 0;
			profile_active = false;
			return;
		}
		else if(usb_tx_event == USB_TX_EVT_ENTER_BOOT)
		{
			USB_EnterBootloader();
			return;
		}
	}

	if(profile_active && USBMsg.print_en)
	{
		USB_PrintProfile();
		osDelay(1);
	}
}

void Task_Board_Init(void)
{
	Board_Init();
}

void Task_Flash_SaveParam(void)
{
	taskENTER_CRITICAL();
	flash_write_param();
	taskEXIT_CRITICAL();
}
