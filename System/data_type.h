#ifndef __DATA_TYPE_H__
#define __DATA_TYPE_H__

#include "main.h"
#include <stdbool.h>

typedef enum
{
	Motor_Disable = 0,
	Current_Mode,
	Speed_Mode,
	Position_Mode,
	Calib_Motor_R_L_Flux,
	Calib_EncoderOffset,
	Calib_Anticogging,
	Set_ZeroPosition,
	Default_Param,
	Save_Param,
	Clear_Error,
	MODE_NUM
}ModeNow_TypeDef; 

typedef enum
{
	No_Error = 0,
	CurrentOffset_Error,
	Encoder_Error,
	PolePairs_Error,
	CAN_DisConnect,
	Large_Phase_Resistance,
	Large_Phase_Inductance,
	Large_Flux,
	Over_Current,
	Over_Voltage,
	Under_Voltage,
	Over_Speed,
	High_Temprature,
}ErrorNow_TypeDef;

typedef struct
{
	ModeNow_TypeDef  ModeNow;
	ErrorNow_TypeDef ErrorNow;
	
	float ModeNow_f;
	float ErrorNow_f;
	
	uint16_t A_Offset;
	uint16_t B_Offset;
	uint16_t C_Offset;

	int32_t motor_pole_pairs;
	float motor_phase_resistance;
	float motor_d_inductance;
	float motor_q_inductance;
	float motor_flux;

	float calib_current;
	
	bool isUseSensorless;
	
	bool isUseCurrentDecoupling;
	float current_bandwidth;
	float idRef;
	float id_Kp;
	float id_Ki;
	float iqRef;
	float iq_Kp;
	float iq_Ki;
	
	bool isUseSpeedRamp;
	float speedAcc;
	float speedDec;
	float speedRef;
	float speedShadow;
	float speed_Kp;
	float speed_Ki;
	float current_output_limit;
	
	bool posTrajUpdated;
	bool isReachTargetPos;
	float pos_error_window;
	float posAcc;
	float posDec;
	float posRef;
	float posShadow;
	float pos_Kp;
	float pos_Kd;
	float speed_output_limit;
}MotorControl_TypeDef;

typedef struct
{
	float max_calib_duty;
	float max_phase_resistance;
	float max_phase_inductance;
	
	float max_flux;
	
	float max_phase_current;
	
	float min_vbus;
	float max_vbus;
	
	float max_speed;
	
	float max_temp;
	
	uint32_t can_hb_timeout;
}MotorLimit_TypeDef;

#endif