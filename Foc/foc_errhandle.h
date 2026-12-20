#ifndef __FOC_ERRHANDLE_H__
#define __FOC_ERRHANDLE_H__

#include "data_type.h"
#include "utils.h"

extern MotorControl_TypeDef MotorControl;

FOC_INLINE bool ModeUsesPWM(ModeNow_TypeDef mode)
{
	return mode == Current_Mode || mode == Speed_Mode || mode == Position_Mode ||
	       mode == Calib_Motor_R_L_Flux || mode == Calib_EncoderOffset;
}

FOC_INLINE ModeNow_TypeDef Get_ModeNow(void)
{
	return MotorControl.ModeNow;
}

FOC_INLINE ErrorNow_TypeDef Get_ErroNow(void)
{
	return MotorControl.ErrorNow;
}

FOC_INLINE void Set_ErrorNow(ErrorNow_TypeDef tErrorNow)
{
	MotorControl.ErrorNow = tErrorNow;
}

void Set_ModeNow(ModeNow_TypeDef tModeNow);
void Clear_RunningData(void);
void ModeSwitch_Handle(ModeNow_TypeDef mode_set);
void Detect_Mode_Error_Change(void);
bool Return_Mode_Error_Change(void);
void Clear_Mode_Error_Change(void);
void Stop_PWM_Generate(void);
void Start_PWM_Generate(void);

#endif
