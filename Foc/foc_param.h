#ifndef __FOC_PARAM_H__
#define __FOC_PARAM_H__

#include "main.h"

typedef struct
{
	uint32_t version;
	uint32_t payload_size;
	float node_id;
	float can_baudrate;
	/*Reserved slots preserve the v6 Flash layout; offsets are RAM-only now.*/
	uint32_t reserved_current_offset[2];
	float is_use_anticogging;
	
	float motor_pole_pairs;
	float motor_phase_resistance;
	float motor_d_inductance;
	float motor_q_inductance;
	float motor_flux;
	
	float encoder_type[2];
	float encoder_enable[2];
	float encoder_spi_baudrate[2];
	float encoder_dir[2];
	float encoder_offset[2];
	float encoder_zero_count[2];
	float offset_lut[256];
	
	float current_bandwidth;
	float is_use_sensorless;
	float is_use_current_decoupling;
	float is_use_mtpa_fw;
	float is_use_speed_ramp;
	float current_ref;
	float is_ref;
	float speed_ref;
	float pos_ref;
	float id_kp;
	float id_ki;
	float iq_kp;
	float iq_ki;

	float fw_margin;
	float fw_max_current;
	float fw_bw;
	
	float speed_Acc;
	float speed_Dec;
	float speed_kp;
	float speed_ki;
	float reserved_speed_pi_rate;
	float current_output_limit;
	
	float pos_Acc;
	float pos_Dec;
	float pos_kp;
	float pos_kd;
	float speed_output_limit;
	
	float calib_current;

	float sl_if_speed;
	float sl_if_lock;
	float sl_if_ramp;
	float sl_redrag_hyst;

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
	uint32_t crc32;
}InterfaceParam_TypeDef;

#define PARAM_FLASH_VERSION 7U

/**
  * @brief  Handle t.
  **/
void Param_Return_Default(void);
void Param_Upload(void);
void Param_Download(void);

#endif
