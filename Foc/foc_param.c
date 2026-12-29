#include "foc_param.h"

#include "common_inc.h"

InterfaceParam_TypeDef InterfaceParam;

extern MotorControl_TypeDef MotorControl;
extern MotorLimit_TypeDef MotorLimit;
extern Encoder_TypeDef OnBoard_Encoder,External_Encoder;
extern CANMsg_TypeDef CANMsg;

/**
	* @brief  Return parameters to default value
 **/
void Param_Return_Default(void)
{
	CANMsg.node_id 						= 0x00;
	CANMsg.baudrate					= 1000U;
	
	MotorControl.motor_pole_pairs 		= 7;
	
	OnBoard_Encoder.type		   		= TLE5012B;
	OnBoard_Encoder.enable				= ENCODER_DISABLE;
	OnBoard_Encoder.spi_baudrate		= SPI_5_31_Mbps;
	OnBoard_Encoder.dir       			= 1;
	OnBoard_Encoder.offset    			= 0;
	OnBoard_Encoder.zero_count			= 0;
	memset(&OnBoard_Encoder.offset_lut, 0, 128 * 4);
	
	External_Encoder.type		   		= TLE5012B;
	External_Encoder.enable				= ENCODER_ENABLE;
	External_Encoder.spi_baudrate		= SPI_5_31_Mbps;
	External_Encoder.dir       			= 1;
	External_Encoder.offset    			= 0;
	External_Encoder.zero_count			= 0;
	memset(&External_Encoder.offset_lut, 0, 128 * 4);
	
	MotorControl.current_bandwidth		= 100.0f;
	MotorControl.isUseSensorless		= false;
	MotorControl.isUseCurrentDecoupling = false;
	MotorControl.isUseAnticogging		= false;
	MotorControl.isUseMTPA_FW			= false;
	MotorControl.isUseSpeedRamp			= true;
	MotorControl.iq_ref					= 0.0f;
	MotorControl.is_ref					= 0.0f;
	MotorControl.fw_margin				= 0.90f;
	MotorControl.fw_bw					= 20.0f;
	MotorControl.fw_max_current			= 5.0f;
	MotorControl.speed_ref				= 0.0f;
	MotorControl.pos_ref				= 0.0f;
	MotorControl.motor_phase_resistance	= 0.0f;
	MotorControl.motor_d_inductance		= 0.0f;
	MotorControl.motor_q_inductance		= 0.0f;
	MotorControl.motor_flux				= 0.0f;
	MotorControl.calib_current 			= 5.0f;
	/*Sensorless IF chain defaults follow the Vector Link parameter table
	  (E:/Vector_Mini/Vector_Link_param_table.xlsx, sheet "param"):
	  IF Speed 10 / IF Lock Time 0.05 / IF Ramp Time 0.5 / IF Redrag Hyst 0.1.
	  The IF Speed default above is in the host unit (mechanical Turns/s); the
	  protocol boundary converts it to the stored electrical rad/s with
	  2*pi*pole_pairs. sl_if_lock/ramp/redrag_hyst are seconds on both sides.*/
	MotorControl.sl_if_speed			= 10.0f * _2PI * (float)MotorControl.motor_pole_pairs;
	MotorControl.sl_if_lock				= 0.05f;
	MotorControl.sl_if_ramp				= 0.5f;
	MotorControl.sl_redrag_hyst			= 0.1f;
	MotorControl.current_output_limit 	= 5.0f;
	MotorControl.speed_Acc      			= 50.0f * _2PI;
	MotorControl.speed_Dec      			= 50.0f * _2PI;
	MotorControl.speed_Kp 				= 0.25f;
	MotorControl.speed_Ki 				= 2.5f;
	MotorControl.pos_Acc      			= 10.0f * _2PI;
	MotorControl.pos_Dec      			= 10.0f * _2PI;
	MotorControl.speed_output_limit   	= 10.0f * _2PI;
	MotorControl.pos_Kp 				= 0.1f;
	MotorControl.pos_Kd 				= 0.0f;
	
	MotorLimit.max_calib_duty			= 0.3f;
	MotorLimit.max_phase_resistance 	= 0.5f;
	MotorLimit.max_phase_inductance 	= 0.002f;
	MotorLimit.max_flux 				= 0.1f;
	MotorLimit.max_phase_current 		= 10.0f;
	MotorLimit.min_vbus 				= 13.0f;
	MotorLimit.max_vbus 				= 45.0f;	/*parameter table default for Max DC Input*/
	MotorLimit.max_speed 				= 200.0f * _2PI;
	MotorLimit.max_temp 				= 90.0f;
	MotorLimit.can_hb_timeout 			= 0;

	/*closed-loop bandwidth sweep settings; RAM only, mirroring the analysis
	  section of the Vector Link parameter table*/
	Sweep.id_dc							= 0.0f;
	Sweep.id_amp						= 1.0f;
	Sweep.iq_dc							= 0.0f;
	Sweep.iq_amp						= 1.0f;
	Sweep.spd_dc						= 0.0f;
	Sweep.spd_amp						= 0.0f;
	Sweep.cur_f_start					= 1.0f;
	Sweep.cur_f_end						= 1000.0f;
	Sweep.cur_points					= 30U;
	Sweep.cur_settle					= 5U;
	Sweep.cur_integ						= 10U;
	Sweep.spd_f_start					= 0.5f;
	Sweep.spd_f_end						= 200.0f;
	Sweep.spd_points					= 20U;
	Sweep.spd_settle					= 5U;
	Sweep.spd_integ						= 10U;

	FOC_UpdateCurrentPI(&MotorControl);
	Encoder_SyncPosErrorWindow(&MotorControl, &OnBoard_Encoder, &External_Encoder);

	MotorControl.ModeNow = Save_Param;
}

/**
	* @brief  Pack parameters in float format,ready to upload to flash
 **/
void Param_Upload(void)
{
	InterfaceParam.version = PARAM_FLASH_VERSION;
	InterfaceParam.payload_size = sizeof(InterfaceParam_TypeDef);
	InterfaceParam.node_id				  = (float)CANMsg.node_id;
	InterfaceParam.can_baudrate		  = (float)CANMsg.baudrate;
	InterfaceParam.reserved_current_offset[0] = 0U;
	InterfaceParam.reserved_current_offset[1] = 0U;
	InterfaceParam.is_use_anticogging	  = MotorControl.isUseAnticogging ? 1.0f : 0.0f;
	
	InterfaceParam.motor_pole_pairs 	  = (float)MotorControl.motor_pole_pairs;
	InterfaceParam.motor_phase_resistance = MotorControl.motor_phase_resistance;
	InterfaceParam.motor_d_inductance 	  = MotorControl.motor_d_inductance;
	InterfaceParam.motor_q_inductance 	  = MotorControl.motor_q_inductance;
	InterfaceParam.motor_flux 			  = MotorControl.motor_flux;
	
	InterfaceParam.encoder_type[0] 		  = (float)OnBoard_Encoder.type;
	InterfaceParam.encoder_enable[0]	  = (float)OnBoard_Encoder.enable;
	InterfaceParam.encoder_spi_baudrate[0] = (float)OnBoard_Encoder.spi_baudrate;
	InterfaceParam.encoder_dir[0] 		  = (float)OnBoard_Encoder.dir;
	InterfaceParam.encoder_offset[0] 	  = (float)OnBoard_Encoder.offset;
	InterfaceParam.encoder_zero_count[0]  = (float)OnBoard_Encoder.zero_count;
	for(int i = 0; i < 128; i++)
	InterfaceParam.offset_lut[i] 		  = (float)OnBoard_Encoder.offset_lut[i];

	InterfaceParam.encoder_type[1] 		  = (float)External_Encoder.type;
	InterfaceParam.encoder_enable[1]	  = (float)External_Encoder.enable;
	InterfaceParam.encoder_spi_baudrate[1] = (float)External_Encoder.spi_baudrate;
	InterfaceParam.encoder_dir[1] 		  = (float)External_Encoder.dir;
	InterfaceParam.encoder_offset[1] 	  = (float)External_Encoder.offset;
	InterfaceParam.encoder_zero_count[1]  = (float)External_Encoder.zero_count;
	for(int i = 0; i < 128; i++)
	InterfaceParam.offset_lut[i + 128] 	  = (float)External_Encoder.offset_lut[i];
	
	InterfaceParam.calib_current 		  = MotorControl.calib_current;
	InterfaceParam.sl_if_speed			  = MotorControl.sl_if_speed;
	InterfaceParam.sl_if_lock			  = MotorControl.sl_if_lock;
	InterfaceParam.sl_if_ramp			  = MotorControl.sl_if_ramp;
	InterfaceParam.sl_redrag_hyst		  = MotorControl.sl_redrag_hyst;
	InterfaceParam.current_output_limit   = MotorControl.current_output_limit;
	InterfaceParam.limit_max_calib_duty	  = MotorLimit.max_calib_duty;
	InterfaceParam.limit_max_phase_resistance = MotorLimit.max_phase_resistance;
	InterfaceParam.limit_max_phase_inductance = MotorLimit.max_phase_inductance;
	InterfaceParam.limit_max_flux 		  = MotorLimit.max_flux;
	InterfaceParam.limit_max_phase_current= MotorLimit.max_phase_current;
	InterfaceParam.current_bandwidth	  = MotorControl.current_bandwidth;
	InterfaceParam.is_use_sensorless	  = MotorControl.isUseSensorless ? 1.0f : 0.0f;
	InterfaceParam.is_use_current_decoupling = MotorControl.isUseCurrentDecoupling ? 1.0f : 0.0f;
	InterfaceParam.is_use_mtpa_fw		  = MotorControl.isUseMTPA_FW ? 1.0f : 0.0f;
	InterfaceParam.is_use_speed_ramp	  = MotorControl.isUseSpeedRamp ? 1.0f : 0.0f;
	InterfaceParam.current_ref			  = MotorControl.iq_ref;
	InterfaceParam.is_ref				  = MotorControl.is_ref;
	InterfaceParam.speed_ref			  = MotorControl.speed_ref;
	InterfaceParam.pos_ref				  = MotorControl.pos_ref;
	InterfaceParam.id_kp 				  = MotorControl.id_Kp;
	InterfaceParam.id_ki 				  = MotorControl.id_Ki;
	InterfaceParam.iq_kp 				  = MotorControl.iq_Kp;
	InterfaceParam.iq_ki 				  = MotorControl.iq_Ki;

	InterfaceParam.fw_margin			  = MotorControl.fw_margin;
	InterfaceParam.fw_max_current		  = MotorControl.fw_max_current;
	InterfaceParam.fw_bw				  = MotorControl.fw_bw;
	
	InterfaceParam.limit_min_vbus 		  = MotorLimit.min_vbus;
	InterfaceParam.limit_max_vbus 		  = MotorLimit.max_vbus;
	InterfaceParam.limit_max_speed 		  = MotorLimit.max_speed;
	InterfaceParam.limit_max_temp 		  = MotorLimit.max_temp;
	InterfaceParam.speed_Acc 			  = MotorControl.speed_Acc;
	InterfaceParam.speed_Dec 			  = MotorControl.speed_Dec;
	InterfaceParam.speed_kp 			  = MotorControl.speed_Kp;
	InterfaceParam.speed_ki 			  = MotorControl.speed_Ki;
	InterfaceParam.reserved_speed_pi_rate = 1.0f;
	
	InterfaceParam.pos_Acc				  = MotorControl.pos_Acc;
	InterfaceParam.pos_Dec				  = MotorControl.pos_Dec;
	InterfaceParam.speed_output_limit 	  = MotorControl.speed_output_limit;
	InterfaceParam.pos_kp 				  = MotorControl.pos_Kp;
	InterfaceParam.pos_kd 				  = MotorControl.pos_Kd ;
	
	InterfaceParam.can_hb_timeout 		  = (float)MotorLimit.can_hb_timeout;
}

/**
	* @brief  Unpack downloaded parameters in flash, transform to respective formats
 **/
void Param_Download(void)
{
	/*check if the flash is already written*/
	/*if magic word not detected, return parameters to default value*/
	if(InterfaceParam.version != PARAM_FLASH_VERSION ||
	   InterfaceParam.payload_size != sizeof(InterfaceParam_TypeDef))
	{
		Param_Return_Default();
	}
	else
	{
		CANMsg.node_id 						= (uint8_t)InterfaceParam.node_id;
		CANMsg.baudrate					= (uint32_t)InterfaceParam.can_baudrate;
		
		MotorControl.motor_pole_pairs 		= (int32_t)InterfaceParam.motor_pole_pairs;
		MotorControl.motor_phase_resistance = InterfaceParam.motor_phase_resistance;
		MotorControl.motor_d_inductance 	= InterfaceParam.motor_d_inductance;
		MotorControl.motor_q_inductance 	= InterfaceParam.motor_q_inductance;
		MotorControl.motor_flux 			= InterfaceParam.motor_flux;
		
		OnBoard_Encoder.type		   		= (Encoder_Type)InterfaceParam.encoder_type[0];
		OnBoard_Encoder.enable				= (Encoder_Enable)InterfaceParam.encoder_enable[0];
		OnBoard_Encoder.spi_baudrate		= (SPI_BaudRate)InterfaceParam.encoder_spi_baudrate[0];
		OnBoard_Encoder.dir       			= (int32_t)InterfaceParam.encoder_dir[0];
		OnBoard_Encoder.offset    			= (int32_t)InterfaceParam.encoder_offset[0];
		OnBoard_Encoder.zero_count			= (int32_t)InterfaceParam.encoder_zero_count[0];
		for(int i = 0; i < 128; i++)
		OnBoard_Encoder.offset_lut[i] 		= (int32_t)InterfaceParam.offset_lut[i];
		
		External_Encoder.type		   		= (Encoder_Type)InterfaceParam.encoder_type[1];
		External_Encoder.enable				= (Encoder_Enable)InterfaceParam.encoder_enable[1];
		External_Encoder.spi_baudrate		= (SPI_BaudRate)InterfaceParam.encoder_spi_baudrate[1];
		External_Encoder.dir       			= (int32_t)InterfaceParam.encoder_dir[1];
		External_Encoder.offset    			= (int32_t)InterfaceParam.encoder_offset[1];
		External_Encoder.zero_count			= (int32_t)InterfaceParam.encoder_zero_count[1];
		for(int i = 0; i < 128; i++)
		External_Encoder.offset_lut[i] 		= (int32_t)InterfaceParam.offset_lut[i + 128];
		
		MotorControl.calib_current 			= InterfaceParam.calib_current;
		MotorControl.sl_if_speed			= InterfaceParam.sl_if_speed;
		MotorControl.sl_if_lock				= InterfaceParam.sl_if_lock;
		MotorControl.sl_if_ramp				= InterfaceParam.sl_if_ramp;
		MotorControl.sl_redrag_hyst			= InterfaceParam.sl_redrag_hyst;
		MotorControl.current_output_limit 	= InterfaceParam.current_output_limit;
		MotorLimit.max_calib_duty			= InterfaceParam.limit_max_calib_duty;
		MotorLimit.max_phase_resistance 	= InterfaceParam.limit_max_phase_resistance;
		MotorLimit.max_phase_inductance 	= InterfaceParam.limit_max_phase_inductance;
		MotorLimit.max_flux 				= InterfaceParam.limit_max_flux;
		MotorLimit.max_phase_current 		= InterfaceParam.limit_max_phase_current;
		MotorControl.current_bandwidth		= InterfaceParam.current_bandwidth;
		MotorControl.isUseSensorless		= InterfaceParam.is_use_sensorless != 0.0f;
		MotorControl.isUseCurrentDecoupling = InterfaceParam.is_use_current_decoupling != 0.0f;
		MotorControl.isUseAnticogging		= InterfaceParam.is_use_anticogging != 0.0f;
		MotorControl.isUseMTPA_FW			= InterfaceParam.is_use_mtpa_fw != 0.0f;
		if(MotorControl.isUseSensorless)
		{
			MotorControl.isUseMTPA_FW = false;
			MotorControl.isUseAnticogging = false;
		}
		MotorControl.isUseSpeedRamp			= InterfaceParam.is_use_speed_ramp != 0.0f;
		MotorControl.iq_ref					= InterfaceParam.current_ref;
		MotorControl.is_ref					= InterfaceParam.is_ref;
		MotorControl.speed_ref				= InterfaceParam.speed_ref;
		MotorControl.pos_ref				= InterfaceParam.pos_ref;
		MotorControl.id_Kp 					= InterfaceParam.id_kp;
		MotorControl.id_Ki 					= InterfaceParam.id_ki;
		MotorControl.iq_Kp 					= InterfaceParam.iq_kp;
		MotorControl.iq_Ki 					= InterfaceParam.iq_ki;

		MotorControl.fw_margin				= InterfaceParam.fw_margin;
		MotorControl.fw_bw					= InterfaceParam.fw_bw;
		MotorControl.fw_max_current			=
			(InterfaceParam.fw_max_current >= 0.0f && InterfaceParam.fw_max_current <= 40.0f)
			? InterfaceParam.fw_max_current : 5.0f;

		MotorLimit.min_vbus 				= InterfaceParam.limit_min_vbus;
		MotorLimit.max_vbus 				= InterfaceParam.limit_max_vbus;
		MotorLimit.max_speed 				= InterfaceParam.limit_max_speed;
		MotorLimit.max_temp 				= InterfaceParam.limit_max_temp;
		MotorControl.speed_Acc      			= InterfaceParam.speed_Acc;
		MotorControl.speed_Dec      			= InterfaceParam.speed_Dec;
		MotorControl.speed_Kp 				= InterfaceParam.speed_kp;
		MotorControl.speed_Ki 				= InterfaceParam.speed_ki;
		
		MotorControl.pos_Acc					= InterfaceParam.pos_Acc;
		MotorControl.pos_Dec					= InterfaceParam.pos_Dec;
		MotorControl.speed_output_limit   	= InterfaceParam.speed_output_limit;
		MotorControl.pos_Kp 				= InterfaceParam.pos_kp;
		MotorControl.pos_Kd 				= InterfaceParam.pos_kd;
			
		MotorLimit.can_hb_timeout 			= (int32_t)InterfaceParam.can_hb_timeout;

		if(MotorControl.id_Kp <= 0.0f && MotorControl.id_Ki <= 0.0f &&
		   MotorControl.iq_Kp <= 0.0f && MotorControl.iq_Ki <= 0.0f)
		{
			FOC_UpdateCurrentPI(&MotorControl);
		}
		Encoder_SyncPosErrorWindow(&MotorControl, &OnBoard_Encoder, &External_Encoder);
	}
}
