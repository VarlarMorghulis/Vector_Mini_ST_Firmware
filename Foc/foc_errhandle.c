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
extern PID_TypeDef PID_Position;
extern Encoder_TypeDef OnBoard_Encoder, External_Encoder;
extern ModeNow_TypeDef  ModeLast;
extern ErrorNow_TypeDef ErrorLast;
extern CalibStep_TyepeDef CalibStep;

bool is_Mode_Error_Change;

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
	if(MotorControl.ModeNow == Motor_Disable && MotorControl.ErrorNow == No_Error)
	{
		Encoder_TypeDef *primary_enc = Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder);
		if((mode_set == Calib_EncoderOffset || mode_set == Position_Mode || mode_set == Set_ZeroPosition) &&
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
	}

	if((MotorControl.ModeNow  == Current_Mode ||
	    MotorControl.ModeNow  == Speed_Mode   ||
	    MotorControl.ModeNow  == Position_Mode ||
	    MotorControl.ModeNow == Calib_Motor_R_L_Flux ||
	    MotorControl.ModeNow == Calib_EncoderOffset) &&
	    MotorControl.ErrorNow == No_Error)
	{
		if(mode_set == Motor_Disable)
		{
			if(MotorControl.ModeNow == Current_Mode)
				MotorControl.iq_ref = 0.0f;
			else if(MotorControl.ModeNow == Speed_Mode)
				MotorControl.speed_ref = 0.0f;

			Set_ModeNow(mode_set);
		}
	}

	if(mode_set == Clear_Error)
	{
		if(MotorControl.ErrorNow != No_Error)
		{
			MotorControl.ErrorNow = No_Error;
			Set_ModeNow(Motor_Disable);
		}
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

/**
	* @brief  Stop PWM generation
 **/
void Stop_PWM_Generate(void)
{
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_3);

	HAL_TIMEx_OCN_Stop(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_OCN_Stop(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_OCN_Stop(&htim1, TIM_CHANNEL_3);

}

/**
	* @brief  Start PWM generation
 **/
void Start_PWM_Generate(void)
{
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

	HAL_TIMEx_OCN_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIMEx_OCN_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIMEx_OCN_Start(&htim1, TIM_CHANNEL_3);
}
