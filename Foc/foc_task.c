#include "foc_task.h"

#include "common_inc.h"

MotorControl_TypeDef MotorControl;
MotorLimit_TypeDef MotorLimit;
FOC_TypeDef FOC;
PID_TypeDef PID_Speed;
Encoder_TypeDef OnBoard_Encoder,External_Encoder;
Fluxobserver_TypeDef Fluxobserver;
Sensorless_TypeDef Sensorless;
FOC_Profile_TypeDef FOC_Profile;

ModeNow_TypeDef  ModeLast  = Motor_Disable;
ErrorNow_TypeDef ErrorLast = No_Error;
extern osThreadId FlashHandle;

#define FOC_CYCLES_TO_US       (1.0e6f / (float)PWM_TIM_CLOCK)
#define FOC_CYCLES_TO_LOAD_PCT (100.0f * (float)FOC_FREQ / (float)PWM_TIM_CLOCK)

/**
	* @brief  Enable Cortex-M4 DWT CYCCNT hardware cycle counter
 **/
static void DWT_CycleCounter_Init(void)
{
	CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
	DWT->CYCCNT = 0U;
	DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
	* @brief  Reset FOC20kHzIRQHandler min/max DWT profile statistics
 **/
void FOC_Profile_Reset(void)
{
	FOC_Profile.cycles_last  = 0U;
	FOC_Profile.cycles_max   = 0U;
	FOC_Profile.cycles_min   = 0xFFFFFFFFU;
	FOC_Profile.time_us      = 0.0f;
	FOC_Profile.time_max_us  = 0.0f;
	FOC_Profile.cpu_load_pct = 0.0f;
	FOC_Profile.reset        = 0U;
}

/**
	* @brief  Initialize motor control parameters
 **/
void MotorControl_Init(void)
{
	DWT_CycleCounter_Init();
	FOC_Profile_Reset();
	CORDIC_SinCos_Init();

	MotorControl.A_Offset = 2048.0f;
	MotorControl.B_Offset = 2048.0f;
	MotorControl.C_Offset = 2048.0f;

	External_Encoder.source = EXTERNAL;
	Encoder_ParamInit(&External_Encoder);
	OnBoard_Encoder.source = ON_BOARD;
	Encoder_ParamInit(&OnBoard_Encoder);
	
	Sensorless_ParamInit(&Fluxobserver, &Sensorless);
	
	MotorControl.posTrajUpdated = true;
	Encoder_SyncPosErrorWindow(&MotorControl, &OnBoard_Encoder, &External_Encoder);
}

/**
	* @brief  FOC task, motor control related
			  use finite state machine
 **/
void FOC20kHzIRQHandler(void)
{
	const uint32_t dwt_start = DWT->CYCCNT;
	Encoder_TypeDef *primary_enc = Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder);

	Vbus_Update(&FOC, &MotorControl);
	
	Current_Cal(&FOC, &MotorControl);
	
	/*clarke transform*/
	Clarke_Transform(FOC.Ia, FOC.Ib, FOC.Ic, &FOC.Ialpha, &FOC.Ibeta);
	
	if(MotorControl.isUseSensorless == true)
	{
		Sensorless_Update(&FOC, &MotorControl, &Fluxobserver, &Sensorless);
	}
	else
	{
		Sensored_StateUpdate(&FOC, &MotorControl, &OnBoard_Encoder, &External_Encoder, primary_enc);
	}

	/*park transform consuming Window 2 pre-launched CORDIC cos/sin for current-cycle theta_e*/
	CORDIC_Park_Transform(FOC.Ialpha, FOC.Ibeta, &FOC.Id, &FOC.Iq);

	switch(MotorControl.ModeNow)
	{
		case Motor_Disable:
			PWM_TurnOnHighSides();
		break;
		
		case Current_Mode:
			Task_Current_Mode(&FOC, &MotorControl);
		break;
		
		case Speed_Mode:
			Task_Speed_Mode(&FOC, &MotorControl, &PID_Speed, primary_enc);
		break;
		
		case Position_Mode:
			Task_Position_Mode(&FOC, &MotorControl, &PID_Speed, primary_enc);
		break;
		
		case Calib_Motor_R_L_Flux:
			Task_Calib_R_L_Flux(&FOC, &MotorControl, &MotorLimit);
		break;
		
		case Calib_EncoderOffset:
			if(MotorControl.isUseSensorless || primary_enc == NULL)
			{
				Set_ErrorNow(Encoder_Error);
			}
			else
			{
				Task_Calib_Encoder(&FOC, &MotorControl, primary_enc);
			}
		break;
		
		case Set_ZeroPosition:
			if(!MotorControl.isUseSensorless && primary_enc != NULL)
			{
				Task_Set_ZeroPosition(&MotorControl, primary_enc);
			}
			else
			{
				Set_ModeNow(Motor_Disable);
			}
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
		Sweep_Abort(SWEEP_DONE_FAULT);
		Clear_RunningData();
		Stop_PWM_Generate();
	}
	
	if(ModeLast == Motor_Disable && MotorControl.ModeNow != Motor_Disable)
	{
		Start_PWM_Generate();
	}
	
	Detect_Mode_Error_Change();
	
	/*Any fault must drop the excitation immediately, not at the next host poll.*/
	if(MotorControl.ErrorNow != No_Error && Sweep.active)
		Sweep_Abort(SWEEP_DONE_FAULT);
	
	ModeLast  = MotorControl.ModeNow;
	ErrorLast = MotorControl.ErrorNow;
	
	MotorControl.ModeNow_f = MotorControl.ModeNow;
	MotorControl.ErrorNow_f = MotorControl.ErrorNow;

	/* Capture one coherent Vector Link waveform sample every 20 FOC cycles. */
	USB_StreamCaptureIRQ();

	{
		uint32_t elapsed = DWT->CYCCNT - dwt_start;

		if(FOC_Profile.reset != 0U)
		{
			FOC_Profile.cycles_max  = 0U;
			FOC_Profile.cycles_min  = 0xFFFFFFFFU;
			FOC_Profile.time_max_us = 0.0f;
			FOC_Profile.reset       = 0U;
		}

		FOC_Profile.cycles_last  = elapsed;
		FOC_Profile.time_us      = (float)elapsed * FOC_CYCLES_TO_US;
		FOC_Profile.cpu_load_pct = (float)elapsed * FOC_CYCLES_TO_LOAD_PCT;

		if(elapsed > FOC_Profile.cycles_max)
		{
			FOC_Profile.cycles_max  = elapsed;
			FOC_Profile.time_max_us = FOC_Profile.time_us;
		}
		if(elapsed < FOC_Profile.cycles_min)
		{
			FOC_Profile.cycles_min = elapsed;
		}
	}
}
