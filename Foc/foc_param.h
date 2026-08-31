#ifndef __FOC_PARAM_H__
#define __FOC_PARAM_H__

#include "main.h"

typedef struct
{
	float node_id;
	
	float currentoffset_a,currentoffset_b,currentoffset_c;
	
	float motor_pole_pairs;
	float motor_phase_resistance;
	float motor_d_inductance;
	float motor_q_inductance;
	float motor_flux;
	
	float encoder_type[2];
	float encoder_enable[2];
	float encoder_dir[2];
	float encoder_offset[2];
	float encoder_zero_count[2];
	float offset_lut[256];
	
	float current_bandwidth;
	float id_kp;
	float id_ki;
	float iq_kp;
	float iq_ki;
	
	float speedAcc;
	float speedDec;
	float speed_kp;
	float speed_ki;
	float current_output_limit;
	
	float posAcc;
	float posDec;
	float pos_kp;
	float pos_kd;
	float speed_output_limit;
	
	float calib_current;
	float limit_max_calib_duty;
	float limit_max_phase_resistance;
	float limit_max_phase_inductance;
	float limit_max_flux;
	float limit_max_phase_current;
	float limit_min_vbus;
	float limit_max_vbus;
	float limit_max_speed;
	float limit_max_temp;

	float can_hb_timeout;
	
	uint32_t magic_word;
}InterfaceParam_TypeDef;

/**
  * @brief  Handle t.
  **/
void Param_Return_Default(void);
void Param_Upload(void);
void Param_Download(void);

#endif
