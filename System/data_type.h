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
	volatile ModeNow_TypeDef  ModeNow;
	volatile ErrorNow_TypeDef ErrorNow;
	
	/*current zero offsets, kept fractional: they are subtracted from a raw ADC
	  code on every FOC cycle, so truncating them biases Ia/Ib/Ic*/
	float A_Offset;
	float B_Offset;
	float C_Offset;

	int32_t motor_pole_pairs;
	float motor_phase_resistance;
	float motor_d_inductance;
	float motor_q_inductance;
	float motor_flux;

	float calib_current;

	/*sensorless low-speed chain: IF drag -> flux observer, thresholds in
	  electrical rad/s (the observer's omega convention, see foc_sensorless.c).
	  sl_if_speed is the one exception on the wire: the host sends it as
	  mechanical Turns/s and protocol.c converts with 2*pi*pole_pairs*/
	float sl_if_speed;		/*IF drag-out target speed, handover to the observer here (electrical rad/s)*/
	float sl_if_lock;		/*IF hold-at-zero alignment time (s)*/
	float sl_if_ramp;		/*IF speed ramp time 0 -> sl_if_speed (s)*/
	float sl_redrag_hyst;	/*re-drag hysteresis time below the mapped speed (s)*/

	bool isUseSensorless;
	bool isUseMTPA_FW;
	
	bool isUseCurrentDecoupling;
	bool isUseAnticogging;
	float current_bandwidth;

	/*stator current magnitude command (A, signed for torque direction), split
	  into id_ref/iq_ref by the MTPA/FW allocator, or passed through as iq_ref*/
	float is_ref;
	
	float id_ref;
	float id_Kp;
	float id_Ki;
	float iq_ref;
	float iq_Kp;
	float iq_Ki;

	/*field weakening: umax = fw_margin * Vbus / sqrt(3), kept below the 0.95
	  modulation limit of FOC_Current so the current PI keeps headroom;
	  fw_bw is the voltage-loop bandwidth (rad/s), gain scheduled by 1/(we*Ld);
	  fw_max_current (>= 0, A) caps |did| (0 disables FW while keeping MTPA)*/
	float fw_margin;
	float fw_bw;
	float fw_max_current;
	
	bool isUseSpeedRamp;
	float speed_Acc;
	float speed_Dec;
	float speed_ref;
	float speed_Shadow;
	float speed_Kp;
	float speed_Ki;
	float current_output_limit;
	
	bool posTrajUpdated;
	bool isReachTargetPos;
	float pos_error_window;
	float pos_Acc;
	float pos_Dec;
	float pos_ref;
	float pos_Shadow;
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