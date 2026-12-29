#include "foc_errhandle.h"

#include "tim.h"
#include "foc_algorithm.h"
#include "foc_mtpa_fw.h"
#include "foc_calibration.h"
#include "foc_pid.h"
#include "encoder.h"

extern MotorControl_TypeDef MotorControl;
extern FOC_TypeDef FOC;
extern PID_TypeDef PID_Speed;
extern Encoder_TypeDef OnBoard_Encoder, External_Encoder;
extern volatile ModeNow_TypeDef ModeLast;
extern ErrorNow_TypeDef ErrorLast;
extern CalibStep_TyepeDef CalibStep;

static volatile bool is_Mode_Error_Change;

/**
	* @brief  Set current motor mode
	* @param  tModeNow: mode to set
 **/
void Set_ModeNow(ModeNow_TypeDef tModeNow)
{
	if(tModeNow == Motor_Disable)
		Calib_Abort();

	MotorControl.ModeNow = tModeNow;
}

/**
	* @brief  Clear running control data
 **/
void Clear_RunningData(void)
{
	MotorControl.id_ref		 = 0.0f;
	MotorControl.iq_ref		 = 0.0f;
	MotorControl.is_ref		 = 0.0f;
	MotorControl.speed_ref    = 0.0f;
	MotorControl.speed_Shadow = 0.0f;
	MotorControl.pos_Shadow   = 0.0f;
	MotorControl.posTrajUpdated = true;
	MotorControl.isReachTargetPos = false;

	FOC.Id     = 0.0f;
	FOC.Iq     = 0.0f;
	FOC.Vd     = 0.0f;
	FOC.Vq     = 0.0f;
	FOC.Vd_int = 0.0f;
	FOC.Vq_int = 0.0f;

	MTPA_FW_Reset();

	PID_Speed.error		   = 0.0f;
	PID_Speed.error_sum    = 0.0f;

	CalibStep = CS_NULL;
}

/**
	* @brief  Handle motor mode switching
	* @param  mode_set: target mode
 **/
void ModeSwitch_Handle(ModeNow_TypeDef mode_set)
{
	/* Clear is a command. Never enter it as a motor state. */
	if(mode_set == Clear_Error)
	{
		if(MotorControl.ErrorNow != No_Error && MotorControl.ModeNow == Motor_Disable && ModeLast == Motor_Disable)
			Set_ErrorNow(No_Error);
		return;
	}

	if(MotorControl.ModeNow == Motor_Disable && ModeLast == Motor_Disable && MotorControl.ErrorNow == No_Error)
	{
		Encoder_TypeDef *primary_enc = Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder);
		if((mode_set == Calib_EncoderOffset || mode_set == Calib_Anticogging ||
		    mode_set == Position_Mode || mode_set == Set_ZeroPosition) &&
		   (MotorControl.isUseSensorless || primary_enc == NULL))
		{
			return;
		}
		if((mode_set == Current_Mode || mode_set == Speed_Mode) &&
		   (!MotorControl.isUseSensorless && primary_enc == NULL))
		{
			return;
		}
		Set_ModeNow(mode_set);
		return;
	}

	if(mode_set == Motor_Disable)
	{
		if(MotorControl.ModeNow == Current_Mode)
			MotorControl.is_ref = 0.0f;
		else if(MotorControl.ModeNow == Speed_Mode)
			MotorControl.speed_ref = 0.0f;
		Set_ModeNow(Motor_Disable);
	}
}

/**
	* @brief  Detect mode or error state change
 **/
void Detect_Mode_Error_Change(void)
{
	if(ModeLast != MotorControl.ModeNow || ErrorLast != MotorControl.ErrorNow)
		is_Mode_Error_Change = true;
}

/**
	* @brief  Return mode or error change flag
	* @retval change flag
 **/
bool Return_Mode_Error_Change(void)
{
	return is_Mode_Error_Change;
}

/**
	* @brief  Clear mode or error change flag
 **/
void Clear_Mode_Error_Change(void)
{
	is_Mode_Error_Change = false;
}

/* CH4 keeps TIM1 and MOE running for ADC triggers. Switch all three
   complementary pairs together without touching the sampling channel. */
static const uint32_t phase_outputs = TIM_CCER_CC1E | TIM_CCER_CC1NE |
                                      TIM_CCER_CC2E | TIM_CCER_CC2NE |
                                      TIM_CCER_CC3E | TIM_CCER_CC3NE;

void Stop_PWM_Generate(void)
{
	CLEAR_BIT(TIM1->CCER, phase_outputs);
}

void Start_PWM_Generate(void)
{
	SET_BIT(TIM1->CCER, phase_outputs);
}
