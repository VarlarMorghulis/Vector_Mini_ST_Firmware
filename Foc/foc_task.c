#include "foc_task.h"

#include "common_inc.h"

MotorControl_TypeDef MotorControl;
MotorLimit_TypeDef MotorLimit;
FOC_TypeDef FOC;
PID_TypeDef PID_Speed;
Encoder_TypeDef OnBoard_Encoder,External_Encoder;
Fluxobserver_TypeDef Fluxobserver;

ModeNow_TypeDef  ModeLast  = Motor_Disable;
ErrorNow_TypeDef ErrorLast = No_Error;
extern osThreadId FlashHandle;

/**
	* @brief  Initialize motor control parameters
 **/
void MotorControl_Init(void)
{
	External_Encoder.source = EXTERNAL;
	Encoder_ParamInit(&External_Encoder);
	OnBoard_Encoder.source = ON_BOARD;
	Encoder_ParamInit(&OnBoard_Encoder);
	
	Fluxobserver_ParamInit(&Fluxobserver);
	
	MotorControl.posTrajUpdated = true;
	MotorControl.pos_error_window = 0.001f;
	MotorControl.pos_Kp = 0.0f;
	MotorControl.pos_Kd = 0.0f;
}

/**
	* @brief  FOC task, motor control related
			  use finite state machine
 **/
void FOC20kHzIRQHandler(void)
{
	Vbus_Update(&FOC, &MotorControl);
	
	Current_Cal(&FOC, &MotorControl);
	
	/*clarke transform*/
	Clarke_Transform(FOC.Ia, FOC.Ib, FOC.Ic, &FOC.Ialpha, &FOC.Ibeta);
	
	/*park transform*/
	Park_Transform(FOC.Ialpha, FOC.Ibeta, FOC.theta_e, &FOC.Id, &FOC.Iq);
	
	Temperature_Update(&FOC);
	
	if(MotorControl.isUseSensorless == true)
	{
		Fluxobserver_Update(&FOC, &MotorControl, &Fluxobserver);
	}
	else
	{
		Sensored_StateUpdate(&FOC, &MotorControl, &OnBoard_Encoder, &External_Encoder);
		if(External_Encoder.vel_mech > MotorLimit.max_speed)
		{
			Set_ErrorNow(Over_Speed);
		}
	}

	switch(MotorControl.ModeNow)
	{
		case Motor_Disable:
			PWM_TurnOnHighSides();
		break;
		
		case Current_Mode:
			Task_Current_Mode(&FOC, &MotorControl, &External_Encoder, &Fluxobserver);
		break;
		
		case Speed_Mode:
			Task_Speed_Mode(&FOC, &MotorControl, &PID_Speed, &External_Encoder);
		break;
		
		case Position_Mode:
			Task_Position_Mode(&FOC, &MotorControl, &PID_Speed, &External_Encoder);
		break;
		
		case Calib_Motor_R_L_Flux:
			Task_Calib_R_L_Flux(&FOC, &MotorControl, &MotorLimit);
		break;
		
		case Calib_EncoderOffset:
			Task_Calib_Encoder(&FOC, &MotorControl, &External_Encoder);
		break;
		
		case Set_ZeroPosition:
			Task_Set_ZeroPosition(&MotorControl, &External_Encoder);
		break;
		
		case Default_Param:
			Param_Return_Default();
		
		case Save_Param:
			Set_ModeNow(Motor_Disable);
			xTaskResumeFromISR(FlashHandle);
		break;
		
		case Clear_Error:
			Set_ErrorNow(No_Error);
		default:break;
	}
	
	if(ModeLast != Motor_Disable && MotorControl.ModeNow == Motor_Disable) 
	{
		Clear_RunningData();
		Stop_PWM_Generate();
	}
	
	if(ModeLast == Motor_Disable && MotorControl.ModeNow != Motor_Disable)
	{
		Start_PWM_Generate();
	}
	
	Detect_Mode_Error_Change();
	
	ModeLast  = MotorControl.ModeNow;
	ErrorLast = MotorControl.ErrorNow;
	
	MotorControl.ModeNow_f = MotorControl.ModeNow;
	MotorControl.ErrorNow_f = MotorControl.ErrorNow;

	/* Capture one coherent Vector Link waveform sample every 20 FOC cycles. */
	USB_StreamCaptureIRQ();
}
