#include "bsp_task.h"

extern MotorControl_TypeDef MotorControl;
extern Encoder_TypeDef OnBoard_Encoder,External_Encoder;

void BSP1kHzIRQHandler(void)
{
}

void Task_LED_ModeSetting(void)
{
	LED_Task();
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
	static uint16_t baudrate_switching_count;

	CAN_DisConnect_Handle();

	if(++baudrate_switching_count >= 100)
	{
		CAN_BaudRateSwitching();
		baudrate_switching_count = 0;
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
