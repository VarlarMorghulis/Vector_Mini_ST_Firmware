#include "foc_task.h"

#include "common_inc.h"

MotorControl_TypeDef MotorControl;
MotorLimit_TypeDef MotorLimit;
FOC_TypeDef FOC;
PID_TypeDef PID_Speed;
Encoder_TypeDef OnBoard_Encoder,External_Encoder;
Fluxobserver_TypeDef Fluxobserver;
Sensorless_TypeDef Sensorless;

volatile ModeNow_TypeDef ModeLast = Motor_Disable;
ErrorNow_TypeDef ErrorLast = No_Error;
extern osThreadId FlashHandle;

/**
	* @brief  Initialize motor control parameters
 **/
void MotorControl_Init(void)
{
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
	AntiCogging_Init(Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder));
}

static void FOC_ControlStep(void)
{
	Encoder_TypeDef *primary_enc = Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder);

	AntiCogging_CheckEncoder(primary_enc);
	Vbus_Update(&FOC, &MotorControl);
	
	Current_Cal(&FOC, &MotorControl);
	/* A pending trip must not wait for two SPI transactions. */
	if(MotorControl.ErrorNow != No_Error && (ModeLast != Motor_Disable || MotorControl.ModeNow != Motor_Disable))
		return;
	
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

	if(MotorControl.ErrorNow != No_Error)
		return;

	switch(MotorControl.ModeNow)
	{
		case Current_Mode:
			Task_Current_Mode(&FOC, &MotorControl, primary_enc);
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
		
		case Calib_Anticogging:
			Task_Calib_AntiCogging(&FOC, &MotorControl, &PID_Speed, primary_enc);
		break;

		case Set_ZeroPosition:
			if(!MotorControl.isUseSensorless && primary_enc != NULL && primary_enc->count_in_cpr_prev >= 0)
			{
				Task_Set_ZeroPosition(&MotorControl, primary_enc);
			}
			else
			{
				Set_ModeNow(Motor_Disable);
			}
		break;
		
		default:break;
	}
}

void FOC20kHzIRQHandler(void)
{
	static bool pwm_requested;
	if(ModeLast == Calib_Anticogging && MotorControl.ModeNow != Calib_Anticogging)
		Set_ModeNow(Motor_Disable);
	if(AntiCogging.state == COG_SAVING && MotorControl.ModeNow != Save_Param)
		AntiCogging_Stop();
	FOC_ControlStep();

	/* Include faults raised inside a control/calibration step, even on entry. */
	const bool trip = MotorControl.ErrorNow != No_Error &&
	                  (MotorControl.ModeNow != Motor_Disable || ErrorLast == No_Error);
	if(trip)
	{
		if(MotorControl.ModeNow == Position_Mode)
			MotorControl.pos_ref = FOC.theta_m;
		Set_ModeNow(Motor_Disable);
	}

	/* Keep the phase outputs gated until the calibration task has provided RAM. */
	const bool driving = ModeUsesPWM(MotorControl.ModeNow);
	const bool run = driving && !(MotorControl.ModeNow == Calib_Anticogging && AntiCogging.state == COG_PREPARE);
	if(trip || (ModeUsesPWM(ModeLast) && !driving))
	{
		Stop_PWM_Generate();
		PWM_TurnOnHighSides(); /* Preload the idle sampling window with outputs gated. */
		Sweep_Abort(SWEEP_DONE_FAULT);
		AntiCogging_Stop();
		Clear_RunningData();
	}
	else if(!pwm_requested && run)
		Start_PWM_Generate();
	pwm_requested = run;

	/* Keep the non-driving mode until the Flash task has finished. */
	if((MotorControl.ModeNow == Save_Param || MotorControl.ModeNow == Default_Param) &&
	   ModeLast != MotorControl.ModeNow)
		vTaskNotifyGiveFromISR(FlashHandle, NULL);

	Detect_Mode_Error_Change();
	ModeLast  = MotorControl.ModeNow;
	ErrorLast = MotorControl.ErrorNow;

	/* Capture one coherent Vector Link waveform sample every 20 FOC cycles. */
	USB_StreamCaptureIRQ();
}
