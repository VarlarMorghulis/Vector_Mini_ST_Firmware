#include "protocol.h"
#include "parameter_catalog.h"

#include "data_type.h"
#include "encoder.h"
#include "foc_algorithm.h"
#include "foc_calibration.h"
#include "foc_mtpa_fw.h"
#include "foc_errhandle.h"
#include "foc_sweep.h"
#include "interface_can.h"
#include "utils.h"
#include <string.h>

#define VL_SOF0                  0xA5U
#define VL_SOF1                  0x5AU
#define VL_HEADER_FIELD          0x18U
#define VL_HEADER_CRC_LEN        6U
#define VL_MIN_FRAME_LEN         10U
#define VL_MAX_PAYLOAD_LEN       52U
#define VL_RX_BUFFER_LEN         128U

#define VL_FLAG_IS_RESP          0x04U
#define VL_FLAG_ERROR            0x02U
#define VL_FLAG_ACK_REQ          0x08U

#define VL_TYPE_PARAM            0x10U
#define VL_TYPE_STREAM_CFG       0x20U
#define VL_TYPE_FW_UPDATE        0x50U

#define VL_OP_PARAM_READ_ONE     0x01U
#define VL_OP_PARAM_READ_ONE_RESP 0x02U
#define VL_OP_PARAM_WRITE_ONE    0x03U
#define VL_OP_PARAM_WRITE_ONE_RESP 0x04U
#define VL_OP_PARAM_SAVE         0x07U
#define VL_OP_PARAM_SAVE_RESP    0x08U
#define VL_OP_FW_ENTER_BOOT      0x36U

static uint8_t VL_RxBuffer[VL_RX_BUFFER_LEN];
static uint16_t VL_RxLen;
static VL_EnterBootCallback VL_EnterBoot;
static VL_SendParamValueCallback VL_SendParamValue;
static VL_SendParamStatusCallback VL_SendParamStatus;
static VL_StreamRequestCallback VL_StreamRequest;
static VL_SweepRequestCallback VL_SweepRequest;

extern MotorControl_TypeDef MotorControl;
extern MotorLimit_TypeDef MotorLimit;
extern Encoder_TypeDef OnBoard_Encoder;
extern Encoder_TypeDef External_Encoder;
extern CANMsg_TypeDef CANMsg;

/**
	* @brief  Calculate CRC-16/CCITT-FALSE for a Vector Link frame segment
	* @param  data: pointer to the first byte included in the CRC
	* @param  len: number of bytes included in the CRC
	* @retval CRC value, little-endian when written to the frame
 **/
uint16_t VectorLink_Crc16Ccitt(const uint8_t *data, uint16_t len)
{
	uint16_t crc = 0xFFFFU;

	if(data == NULL)
		return crc;

	for(uint16_t i = 0; i < len; i++)
	{
		/* CCITT-FALSE starts by XORing the byte into the high CRC byte. */
		crc ^= ((uint16_t)data[i] << 8);
		for(uint8_t bit = 0; bit < 8; bit++)
		{
			if((crc & 0x8000U) != 0U)
				crc = (uint16_t)((crc << 1) ^ 0x1021U);
			else
				crc <<= 1;
		}
	}

	return crc;
}

/**
	* @brief  Initialize Vector Link parser callbacks and receive state
	* @param  enter_boot: callback used when FW_ENTER_BOOT is received
	* @param  send_param_value: callback used to return PARAM values
	* @param  send_param_status: callback used to return PARAM status-only responses
 **/
void VectorLink_Init(VL_EnterBootCallback enter_boot,
					 VL_SendParamValueCallback send_param_value,
					 VL_SendParamStatusCallback send_param_status,
					 VL_StreamRequestCallback stream_request,
					 VL_SweepRequestCallback sweep_request)
{
	VL_EnterBoot = enter_boot;
	VL_SendParamValue = send_param_value;
	VL_SendParamStatus = send_param_status;
	VL_StreamRequest = stream_request;
	VL_SweepRequest = sweep_request;
	VL_RxLen = 0U;
}

/**
	* @brief  Convert a float protocol value to an exact signed integer
	* @param  value: float32 value received from the host
	* @param  out: converted integer output
	* @retval true when the float has no fractional part
 **/
static bool VL_ToInt(float value, int32_t *out)
{
	int32_t int_value;

	if(out == NULL || value != value)
		return false;

	int_value = (int32_t)value;
	if((float)int_value != value)
		return false;

	*out = int_value;
	return true;
}

/**
	* @brief  Check whether the motor is currently in a closed-loop running mode
	* @retval true when encoder structural parameters must not be changed
 **/
static bool VL_IsRunningMode(void)
{
	return MotorControl.ModeNow == Current_Mode ||
		   MotorControl.ModeNow == Speed_Mode ||
		   MotorControl.ModeNow == Position_Mode;
}

/**
	* @brief  Apply one PARAM/WRITE_ONE value to the runtime control structures
	* @param  param_id: Vector Link parameter ID
	* @param  value: float32 value in UI units
	* @retval Vector Link write status
 **/
static VL_Status_TypeDef VL_WriteParam(uint16_t param_id, float value)
{
	int32_t int_value;
	if(value != value) return VL_STATUS_OUT_OF_RANGE;
	if(MotorControl.ModeNow == Calib_Anticogging && param_id != VL_PARAM_MODE)
		return VL_STATUS_BUSY;

	switch(param_id)
	{
		case VL_PARAM_MODE:
			if(!VL_ToInt(value, &int_value) || int_value < (int32_t)Motor_Disable || int_value >= (int32_t)MODE_NUM) return VL_STATUS_OUT_OF_RANGE;
			if(int_value != Motor_Disable && int_value != Current_Mode && int_value != Speed_Mode && int_value != Position_Mode &&
			   int_value != Calib_Motor_R_L_Flux && int_value != Calib_EncoderOffset && int_value != Calib_Anticogging &&
			   int_value != Set_ZeroPosition && int_value != Default_Param && int_value != Save_Param && int_value != Clear_Error) return VL_STATUS_OUT_OF_RANGE;
			if((int_value == Calib_EncoderOffset || int_value == Calib_Anticogging || int_value == Position_Mode || int_value == Set_ZeroPosition) &&
			   (MotorControl.isUseSensorless || Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder) == NULL))
				return VL_STATUS_WRITE_DENIED;
			if((int_value == Current_Mode || int_value == Speed_Mode) &&
			   (!MotorControl.isUseSensorless && Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder) == NULL))
				return VL_STATUS_WRITE_DENIED;
			if((int_value == Set_ZeroPosition || int_value == Default_Param || int_value == Save_Param) &&
			   MotorControl.ModeNow != Motor_Disable)
				return VL_STATUS_BUSY;
			ModeSwitch_Handle((ModeNow_TypeDef)int_value);
			if(int_value == Clear_Error) return MotorControl.ErrorNow == No_Error ? VL_STATUS_OK : VL_STATUS_BUSY;
			if(int_value == Motor_Disable) return MotorControl.ModeNow == Motor_Disable ? VL_STATUS_OK : VL_STATUS_BUSY;
			return MotorControl.ModeNow == (ModeNow_TypeDef)int_value ? VL_STATUS_OK : VL_STATUS_BUSY;
		case VL_PARAM_ERROR: return VL_STATUS_WRITE_DENIED;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_POLE_PAIRS:
			/*The upper bound is 21 because of the encoder calibration buffer, not
			  the motor: it is pole_pairs * 128 samples * sizeof(int16_t), so 21
			  pole pairs need 5376 B and still fit the FreeRTOS heap.*/
			if(!VL_ToInt(value,&int_value) || int_value < 2 || int_value > 21) return VL_STATUS_OUT_OF_RANGE;
			/*Keep the configured mechanical IF speed when changing the motor.*/
			if(int_value != MotorControl.motor_pole_pairs)
			{
				uint32_t primask = __get_PRIMASK();
				__disable_irq();
				if(MotorControl.motor_pole_pairs > 0)
					MotorControl.sl_if_speed *= (float)int_value / (float)MotorControl.motor_pole_pairs;
				MotorControl.motor_pole_pairs = int_value;
				if(primask == 0U)
					__enable_irq();
			}
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_PHASE_RESISTANCE:
			if(value<0.0f) return VL_STATUS_OUT_OF_RANGE;
			if(fast_abs(value - MotorControl.motor_phase_resistance*1000.0f) > 1e-4f)
			{
				MotorControl.motor_phase_resistance=value*0.001f;
				FOC_UpdateCurrentPI(&MotorControl);
			}
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_D_INDUCTANCE:
			if(value<0.0f) return VL_STATUS_OUT_OF_RANGE;
			if(fast_abs(value - MotorControl.motor_d_inductance*1000000.0f) > 1e-4f)
			{
				MotorControl.motor_d_inductance=value*0.000001f;
				FOC_UpdateCurrentPI(&MotorControl);
			}
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_Q_INDUCTANCE:
			if(value<0.0f) return VL_STATUS_OUT_OF_RANGE;
			if(fast_abs(value - MotorControl.motor_q_inductance*1000000.0f) > 1e-4f)
			{
				MotorControl.motor_q_inductance=value*0.000001f;
				FOC_UpdateCurrentPI(&MotorControl);
			}
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_FLUX: if(value<0.0f) return VL_STATUS_OUT_OF_RANGE; MotorControl.motor_flux=value*0.001f; return VL_STATUS_OK;
		case VL_PARAM_ON_BOARD_ENCODER_TYPE: return VL_STATUS_WRITE_DENIED;
		case VL_PARAM_ON_BOARD_ENCODER_ENABLE: case VL_PARAM_EXTERNAL_ENCODER_ENABLE:
		case VL_PARAM_EXTERNAL_ENCODER_TYPE:
		case VL_PARAM_ON_BOARD_ENCODER_SPI_BAUDRATE: case VL_PARAM_EXTERNAL_ENCODER_SPI_BAUDRATE:
		case VL_PARAM_ON_BOARD_ENCODER_DIR: case VL_PARAM_EXTERNAL_ENCODER_DIR:
		{
			Encoder_TypeDef *enc = (param_id == VL_PARAM_ON_BOARD_ENCODER_ENABLE ||
				param_id == VL_PARAM_ON_BOARD_ENCODER_SPI_BAUDRATE || param_id == VL_PARAM_ON_BOARD_ENCODER_DIR)
				? &OnBoard_Encoder : &External_Encoder;
			Encoder_Type type = enc->type;
			SPI_BaudRate baud = enc->spi_baudrate;
			Encoder_Enable enable = enc->enable;
			int dir = enc->dir;
			if(!VL_ToInt(value, &int_value)) return VL_STATUS_OUT_OF_RANGE;
			if(param_id == VL_PARAM_ON_BOARD_ENCODER_DIR || param_id == VL_PARAM_EXTERNAL_ENCODER_DIR)
			{
				if(int_value != 1 && int_value != -1) return VL_STATUS_OUT_OF_RANGE;
				dir = int_value;
			}
			else if(param_id == VL_PARAM_ON_BOARD_ENCODER_ENABLE || param_id == VL_PARAM_EXTERNAL_ENCODER_ENABLE)
			{
				if(int_value < 0 || int_value > 1) return VL_STATUS_OUT_OF_RANGE;
				enable = (Encoder_Enable)int_value;
			}
			else
			{
				if(int_value < 0 || int_value > 2) return VL_STATUS_OUT_OF_RANGE;
				if(param_id == VL_PARAM_EXTERNAL_ENCODER_TYPE) type = (Encoder_Type)int_value;
				else baud = (SPI_BaudRate)int_value;
			}
			return Encoder_Configure(enc, type, baud, enable, dir) ? VL_STATUS_OK : VL_STATUS_BUSY;
		}
		case VL_PARAM_ON_BOARD_ENCODER_OFFSET: case VL_PARAM_EXTERNAL_ENCODER_OFFSET:
			if(VL_IsRunningMode()) return VL_STATUS_BUSY;
			if(!VL_ToInt(value,&int_value) || int_value < -32768 || int_value > 32768) return VL_STATUS_OUT_OF_RANGE;
			if(param_id==VL_PARAM_ON_BOARD_ENCODER_OFFSET) OnBoard_Encoder.offset=int_value; else External_Encoder.offset=int_value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IS_USE_SENSORLESS: case VL_PARAM_MOTOR_CONTROL_IS_USE_CURRENT_DECOUPLING:
		case VL_PARAM_MOTOR_CONTROL_IS_USE_ANTICOGGING:
		case VL_PARAM_MOTOR_CONTROL_IS_USE_MTPA_FW: case VL_PARAM_MOTOR_CONTROL_IS_USE_SPEED_RAMP:
			if(!VL_ToInt(value,&int_value) || (int_value!=0 && int_value!=1)) return VL_STATUS_OUT_OF_RANGE;
			if(param_id==VL_PARAM_MOTOR_CONTROL_IS_USE_SENSORLESS)
			{
				if(VL_IsRunningMode() || MotorControl.ModeNow == Calib_EncoderOffset || MotorControl.ModeNow == Calib_Anticogging) return VL_STATUS_BUSY;
				if(int_value != 0 && (MotorControl.isUseMTPA_FW || MotorControl.isUseAnticogging)) return VL_STATUS_WRITE_DENIED;
				MotorControl.isUseSensorless=(int_value!=0);
			}
			else if(param_id==VL_PARAM_MOTOR_CONTROL_IS_USE_CURRENT_DECOUPLING) MotorControl.isUseCurrentDecoupling=(int_value!=0);
			else if(param_id==VL_PARAM_MOTOR_CONTROL_IS_USE_ANTICOGGING)
			{
				if(int_value != 0 && MotorControl.isUseSensorless) return VL_STATUS_WRITE_DENIED;
				MotorControl.isUseAnticogging=(int_value!=0);
			}
			else if(param_id==VL_PARAM_MOTOR_CONTROL_IS_USE_MTPA_FW)
			{
				/*toggling mid-run steps id_ref; the disable path resets the allocator*/
				if(VL_IsRunningMode()) return VL_STATUS_BUSY;
				if(int_value != 0 && MotorControl.isUseSensorless) return VL_STATUS_WRITE_DENIED;
				MotorControl.isUseMTPA_FW=(int_value!=0);
			}
			else MotorControl.isUseSpeedRamp=(int_value!=0); return VL_STATUS_OK;
		case VL_PARAM_ANTICOGGING_VALID: return VL_STATUS_WRITE_DENIED;
		case VL_PARAM_MOTOR_CONTROL_CALIB_CURRENT: if(value<1 || value>30) return VL_STATUS_OUT_OF_RANGE; MotorControl.calib_current=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_PHASE_RESISTANCE: if(value<200 || value>5000) return VL_STATUS_OUT_OF_RANGE; MotorLimit.max_phase_resistance=value*0.001f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_PHASE_INDUCTANCE: if(value<1000 || value>10000) return VL_STATUS_OUT_OF_RANGE; MotorLimit.max_phase_inductance=value*0.000001f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_CALIB_DUTY: if(value<0.1f || value>0.5f) return VL_STATUS_OUT_OF_RANGE; MotorLimit.max_calib_duty=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_CURRENT_OUTPUT_LIMIT:
			if(value < 0.1f || value > 40.0f) return VL_STATUS_OUT_OF_RANGE;
			MotorControl.current_output_limit = value;
			MotorControl.is_ref = constrain(MotorControl.is_ref, -value, value);
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_PHASE_CURRENT: if(value<5 || value>75) return VL_STATUS_OUT_OF_RANGE; MotorLimit.max_phase_current=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MIN_VBUS: if(value<10 || value>16) return VL_STATUS_OUT_OF_RANGE; MotorLimit.min_vbus=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_VBUS: if(value<40 || value>50) return VL_STATUS_OUT_OF_RANGE; MotorLimit.max_vbus=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_OUTPUT_LIMIT:
			if(value < 0.0f || value > 400.0f) return VL_STATUS_OUT_OF_RANGE;
			MotorControl.speed_output_limit = value * _2PI;
			MotorControl.speed_ref = constrain(MotorControl.speed_ref, -MotorControl.speed_output_limit, MotorControl.speed_output_limit);
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_SPEED: if(value<10 || value>400) return VL_STATUS_OUT_OF_RANGE; MotorLimit.max_speed=value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_TEMP: if(value<60 || value>120) return VL_STATUS_OUT_OF_RANGE; MotorLimit.max_temp=value; return VL_STATUS_OK;
		case VL_PARAM_CANMSG_NODE_ID:
			if(!VL_ToInt(value,&int_value) || int_value<0 || int_value>7) return VL_STATUS_OUT_OF_RANGE; CANMsg.node_id=(uint8_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_CANMSG_BAUDRATE:
			if(!VL_ToInt(value,&int_value) || (int_value!=100 && int_value!=125 && int_value!=200 && int_value!=250 && int_value!=500 && int_value!=1000 && int_value!=2000 && int_value!=2500 && int_value!=5000)) return VL_STATUS_OUT_OF_RANGE;
			CANMsg.baudrate=(uint32_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_CAN_HB_TIMEOUT:
			if(!VL_ToInt(value,&int_value) || (int_value!=0 && (int_value<50 || int_value>1000))) return VL_STATUS_OUT_OF_RANGE; MotorLimit.can_hb_timeout=(uint32_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IQ_REF:
		case VL_PARAM_MOTOR_CONTROL_IS_REF:
			if(fast_abs(value) > MotorControl.current_output_limit ||
			   fast_abs(value) > MotorLimit.max_phase_current) return VL_STATUS_OUT_OF_RANGE;
			MotorControl.is_ref = value;
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_FW_MARGIN: if(value<0.80f || value>0.93f) return VL_STATUS_OUT_OF_RANGE; MotorControl.fw_margin=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_FW_BW: if(value<1.0f || value>100.0f) return VL_STATUS_OUT_OF_RANGE; MotorControl.fw_bw=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_FW_MAX_CURRENT: if(value<0.0f || value>40.0f) return VL_STATUS_OUT_OF_RANGE; MotorControl.fw_max_current=value; return VL_STATUS_OK;
		/*sensorless low-speed chain: sl_if_speed is stored as electrical
		  angular speed (rad/s) while the host works in mechanical Turns/s, so
		  only this one needs the 2*pi*pole_pairs conversion; the three times
		  below are seconds on both sides*/
		case VL_PARAM_MOTOR_CONTROL_SL_IF_SPEED:
		{
			float turns_to_elec = _2PI * (float)MotorControl.motor_pole_pairs;
			if(value<0.5f || value>30.0f) return VL_STATUS_OUT_OF_RANGE;
			MotorControl.sl_if_speed=value*turns_to_elec; return VL_STATUS_OK;
		}
		case VL_PARAM_MOTOR_CONTROL_SL_IF_LOCK: if(value<0.0f || value>1.0f) return VL_STATUS_OUT_OF_RANGE; MotorControl.sl_if_lock=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SL_IF_RAMP: if(value<0.01f || value>10.0f) return VL_STATUS_OUT_OF_RANGE; MotorControl.sl_if_ramp=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SL_REDRAG_HYST: if(value<0.0f || value>2.0f) return VL_STATUS_OUT_OF_RANGE; MotorControl.sl_redrag_hyst=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_REF:
			/* Compare in internal units so an exact endpoint survives float rounding. */
			value *= _2PI;
			if(fast_abs(value) > MotorControl.speed_output_limit ||
			   fast_abs(value) > MotorLimit.max_speed) return VL_STATUS_OUT_OF_RANGE;
			MotorControl.speed_ref = value;
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_REF: MotorControl.pos_ref=value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_ID_KP: MotorControl.id_Kp=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_ID_KI: MotorControl.id_Ki=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IQ_KP: MotorControl.iq_Kp=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IQ_KI: MotorControl.iq_Ki=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_CURRENT_BANDWIDTH:
			if(value<10 || value>1500) return VL_STATUS_OUT_OF_RANGE;
			if(value != MotorControl.current_bandwidth)
			{
				MotorControl.current_bandwidth=value;
				FOC_UpdateCurrentPI(&MotorControl);
			}
			return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_KP: if(value<0.001f || value>80) return VL_STATUS_OUT_OF_RANGE; MotorControl.speed_Kp=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_KI: if(value<0 || value>80) return VL_STATUS_OUT_OF_RANGE; MotorControl.speed_Ki=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_ACC: if(value<0 || value>1000) return VL_STATUS_OUT_OF_RANGE; MotorControl.speed_Acc=value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_DEC: if(value<0 || value>1000) return VL_STATUS_OUT_OF_RANGE; MotorControl.speed_Dec=value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_KP: if(value<0.01f || value>100) return VL_STATUS_OUT_OF_RANGE; MotorControl.pos_Kp=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_KD: if(value<0 || value>5) return VL_STATUS_OUT_OF_RANGE; MotorControl.pos_Kd=value; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_ACC: if(value<0 || value>200) return VL_STATUS_OUT_OF_RANGE; MotorControl.pos_Acc=value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_DEC: if(value<0 || value>200) return VL_STATUS_OUT_OF_RANGE; MotorControl.pos_Dec=value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_EXTERNAL_ENCODER_ZERO_COUNT:
		{
			Encoder_TypeDef *primary_enc = Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder);
			if(VL_IsRunningMode()) return VL_STATUS_BUSY;
			if(primary_enc == NULL) return VL_STATUS_WRITE_DENIED;
			if(primary_enc->one_by_cpr<=0 || primary_enc->cpr<=0) return VL_STATUS_OUT_OF_RANGE;
			int_value=(int32_t)(value/primary_enc->one_by_cpr + ((value>=0)?0.5f:-0.5f));
			if(int_value < -primary_enc->cpr || int_value > primary_enc->cpr) return VL_STATUS_OUT_OF_RANGE;
			primary_enc->zero_count=int_value;
			return VL_STATUS_OK;
		}
		/*closed-loop bandwidth sweep configuration; kept in RAM, so it may be
		  prepared while the motor is already running*/
		case VL_PARAM_ANALYSIS_IQ_REF_DC:
			if(value < 0.0f || value > 25.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.iq_dc = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_IQ_REF_SIN:
			if(value < 0.0f || value > 5.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.iq_amp = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_ID_REF_DC:
			if(value < -25.0f || value > 25.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.id_dc = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_ID_REF_SIN:
			if(value < 0.0f || value > 5.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.id_amp = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_REF_DC:
			if(fast_abs(value) > MotorLimit.max_speed*ONE_BY_2PI) return VL_STATUS_OUT_OF_RANGE;
			Sweep.spd_dc = value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_REF_SIN:
			if(value < 0.0f || value > MotorLimit.max_speed*ONE_BY_2PI) return VL_STATUS_OUT_OF_RANGE;
			Sweep.spd_amp = value*_2PI; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_F_START:
			if(value < 1.0f || value > 4000.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.cur_f_start = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_F_END:
			if(value < 1.0f || value > 4000.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.cur_f_end = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_POINTS:
			if(!VL_ToInt(value,&int_value) || int_value < 2 || int_value > (int32_t)SWEEP_MAX_POINTS) return VL_STATUS_OUT_OF_RANGE;
			Sweep.cur_points=(uint16_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_SETTLE:
			if(!VL_ToInt(value,&int_value) || int_value < 1 || int_value > 200) return VL_STATUS_OUT_OF_RANGE;
			Sweep.cur_settle=(uint16_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_INTEG:
			if(!VL_ToInt(value,&int_value) || int_value < 1 || int_value > 500) return VL_STATUS_OUT_OF_RANGE;
			Sweep.cur_integ=(uint16_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_F_START:
			if(value < 0.1f || value > 1000.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.spd_f_start = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_F_END:
			if(value < 0.1f || value > 1000.0f) return VL_STATUS_OUT_OF_RANGE;
			Sweep.spd_f_end = value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_POINTS:
			if(!VL_ToInt(value,&int_value) || int_value < 2 || int_value > (int32_t)SWEEP_MAX_POINTS) return VL_STATUS_OUT_OF_RANGE;
			Sweep.spd_points=(uint16_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_SETTLE:
			if(!VL_ToInt(value,&int_value) || int_value < 1 || int_value > 200) return VL_STATUS_OUT_OF_RANGE;
			Sweep.spd_settle=(uint16_t)int_value; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_INTEG:
			if(!VL_ToInt(value,&int_value) || int_value < 1 || int_value > 500) return VL_STATUS_OUT_OF_RANGE;
			Sweep.spd_integ=(uint16_t)int_value; return VL_STATUS_OK;
		default: return VL_STATUS_UNKNOWN_PARAM;
	}
}

static VL_Status_TypeDef VL_ReadParam(uint16_t param_id, float *value)
{
	if(value==NULL) return VL_STATUS_BAD_FRAME;
	switch(param_id)
	{
		case VL_PARAM_MODE: *value=(float)MotorControl.ModeNow; return VL_STATUS_OK;
		case VL_PARAM_ERROR: *value=(float)MotorControl.ErrorNow; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_POLE_PAIRS: *value=(float)MotorControl.motor_pole_pairs; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_PHASE_RESISTANCE: *value=MotorControl.motor_phase_resistance*1000.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_D_INDUCTANCE: *value=MotorControl.motor_d_inductance*1000000.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_Q_INDUCTANCE: *value=MotorControl.motor_q_inductance*1000000.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_MOTOR_FLUX: *value=MotorControl.motor_flux*1000.0f; return VL_STATUS_OK;
		case VL_PARAM_ON_BOARD_ENCODER_ENABLE: *value=(float)OnBoard_Encoder.enable; return VL_STATUS_OK;
		case VL_PARAM_ON_BOARD_ENCODER_TYPE: *value=(float)OnBoard_Encoder.type; return VL_STATUS_OK;
		case VL_PARAM_ON_BOARD_ENCODER_SPI_BAUDRATE: *value=(float)OnBoard_Encoder.spi_baudrate; return VL_STATUS_OK;
		case VL_PARAM_ON_BOARD_ENCODER_DIR: *value=(float)OnBoard_Encoder.dir; return VL_STATUS_OK;
		case VL_PARAM_ON_BOARD_ENCODER_OFFSET: *value=(float)OnBoard_Encoder.offset; return VL_STATUS_OK;
		case VL_PARAM_EXTERNAL_ENCODER_ENABLE: *value=(float)External_Encoder.enable; return VL_STATUS_OK;
		case VL_PARAM_EXTERNAL_ENCODER_TYPE: *value=(float)External_Encoder.type; return VL_STATUS_OK;
		case VL_PARAM_EXTERNAL_ENCODER_SPI_BAUDRATE: *value=(float)External_Encoder.spi_baudrate; return VL_STATUS_OK;
		case VL_PARAM_EXTERNAL_ENCODER_DIR: *value=(float)External_Encoder.dir; return VL_STATUS_OK;
		case VL_PARAM_EXTERNAL_ENCODER_OFFSET: *value=(float)External_Encoder.offset; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IS_USE_SENSORLESS: *value=MotorControl.isUseSensorless?1.0f:0.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_CALIB_CURRENT: *value=MotorControl.calib_current; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_PHASE_RESISTANCE: *value=MotorLimit.max_phase_resistance*1000.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_PHASE_INDUCTANCE: *value=MotorLimit.max_phase_inductance*1000000.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_CALIB_DUTY: *value=MotorLimit.max_calib_duty; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_CURRENT_OUTPUT_LIMIT: *value=MotorControl.current_output_limit; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_PHASE_CURRENT: *value=MotorLimit.max_phase_current; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MIN_VBUS: *value=MotorLimit.min_vbus; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_VBUS: *value=MotorLimit.max_vbus; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_OUTPUT_LIMIT: *value=MotorControl.speed_output_limit*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_SPEED: *value=MotorLimit.max_speed*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_MAX_TEMP: *value=MotorLimit.max_temp; return VL_STATUS_OK;
		case VL_PARAM_CANMSG_NODE_ID: *value=(float)CANMsg.node_id; return VL_STATUS_OK;
		case VL_PARAM_CANMSG_BAUDRATE: *value=(float)CANMsg.baudrate; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_LIMIT_CAN_HB_TIMEOUT: *value=(float)MotorLimit.can_hb_timeout; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IS_USE_CURRENT_DECOUPLING: *value=MotorControl.isUseCurrentDecoupling?1.0f:0.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IS_USE_ANTICOGGING: *value=MotorControl.isUseAnticogging?1.0f:0.0f; return VL_STATUS_OK;
		case VL_PARAM_ANTICOGGING_VALID: *value=AntiCogging.valid?1.0f:0.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IS_USE_MTPA_FW: *value=MotorControl.isUseMTPA_FW?1.0f:0.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IQ_REF: *value=MotorControl.iq_ref; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_ID_KP: *value=MotorControl.id_Kp; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_ID_KI: *value=MotorControl.id_Ki; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IQ_KP: *value=MotorControl.iq_Kp; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IQ_KI: *value=MotorControl.iq_Ki; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_CURRENT_BANDWIDTH: *value=MotorControl.current_bandwidth; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_REF: *value=MotorControl.speed_ref*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_KP: *value=MotorControl.speed_Kp; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_KI: *value=MotorControl.speed_Ki; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IS_USE_SPEED_RAMP: *value=MotorControl.isUseSpeedRamp?1.0f:0.0f; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_ACC: *value=MotorControl.speed_Acc*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SPEED_DEC: *value=MotorControl.speed_Dec*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_REF: *value=MotorControl.pos_ref*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_EXTERNAL_ENCODER_ZERO_COUNT:
		{
			Encoder_TypeDef *primary_enc = Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder);
			if(primary_enc == NULL) primary_enc = &External_Encoder;
			*value=(float)primary_enc->zero_count*primary_enc->one_by_cpr;
			return VL_STATUS_OK;
		}
		case VL_PARAM_MOTOR_CONTROL_POS_KP: *value=MotorControl.pos_Kp; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_KD: *value=MotorControl.pos_Kd; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_ACC: *value=MotorControl.pos_Acc*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_POS_DEC: *value=MotorControl.pos_Dec*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_IS_REF: *value=MotorControl.is_ref; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_FW_MARGIN: *value=MotorControl.fw_margin; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_FW_BW: *value=MotorControl.fw_bw; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_FW_MAX_CURRENT: *value=MotorControl.fw_max_current; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SL_IF_SPEED:
		{
			float turns_to_elec = _2PI * (float)MotorControl.motor_pole_pairs;
			*value=MotorControl.sl_if_speed/turns_to_elec; return VL_STATUS_OK;
		}
		case VL_PARAM_MOTOR_CONTROL_SL_IF_LOCK: *value=MotorControl.sl_if_lock; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SL_IF_RAMP: *value=MotorControl.sl_if_ramp; return VL_STATUS_OK;
		case VL_PARAM_MOTOR_CONTROL_SL_REDRAG_HYST: *value=MotorControl.sl_redrag_hyst; return VL_STATUS_OK;
		case VL_PARAM_MTPA_ID_MTPA: *value=MTPA_FW.id_mtpa; return VL_STATUS_OK;
		case VL_PARAM_FW_DID: *value=MTPA_FW.did_out; return VL_STATUS_OK;
		case VL_PARAM_FW_US_MAG: *value=MTPA_FW.us_mag; return VL_STATUS_OK;
		case VL_PARAM_FW_IQ_LIM: *value=MTPA_FW.iq_lim; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_IQ_REF_DC: *value=Sweep.iq_dc; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_IQ_REF_SIN: *value=Sweep.iq_amp; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_ID_REF_DC: *value=Sweep.id_dc; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_ID_REF_SIN: *value=Sweep.id_amp; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_REF_DC: *value=Sweep.spd_dc*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_REF_SIN: *value=Sweep.spd_amp*ONE_BY_2PI; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_F_START: *value=Sweep.cur_f_start; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_F_END: *value=Sweep.cur_f_end; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_POINTS: *value=(float)Sweep.cur_points; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_SETTLE: *value=(float)Sweep.cur_settle; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_CURRENT_INTEG: *value=(float)Sweep.cur_integ; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_F_START: *value=Sweep.spd_f_start; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_F_END: *value=Sweep.spd_f_end; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_POINTS: *value=(float)Sweep.spd_points; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_SETTLE: *value=(float)Sweep.spd_settle; return VL_STATUS_OK;
		case VL_PARAM_ANALYSIS_SPEED_INTEG: *value=(float)Sweep.spd_integ; return VL_STATUS_OK;
		default: *value=0.0f; return VL_STATUS_UNKNOWN_PARAM;
	}
}

VL_Status_TypeDef VectorLink_ReadParameter(uint16_t param_id, float *value)
{
	return VL_ReadParam(param_id, value);
}

VL_Status_TypeDef VectorLink_WriteParameter(uint16_t param_id, float value)
{
	return VL_WriteParam(param_id, value);
}

/**
	* @brief  Read a little-endian uint16 from a payload
	* @param  data: pointer to the first payload byte
	* @retval decoded uint16 value
 **/
static uint16_t VL_ReadU16(const uint8_t *data)
{
	return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

/**
	* @brief  Read a little-endian float32 from a payload
	* @param  data: pointer to the first float byte
	* @retval decoded float32 value
 **/
static float VL_ReadFloat32(const uint8_t *data)
{
	uint32_t raw = (uint32_t)data[0] |
				   ((uint32_t)data[1] << 8) |
				   ((uint32_t)data[2] << 16) |
				   ((uint32_t)data[3] << 24);
	float value;

	memcpy(&value, &raw, sizeof(value));
	return value;
}

/**
	* @brief  Read one runtime parameter and convert it back to UI units
	* @param  param_id: Vector Link parameter ID
	* @param  value: output value sent back to the host
	* @retval Vector Link read status
 **/
static void VL_HandleParamFrame(const uint8_t *frame, uint16_t frame_len)
{
	const uint8_t op = frame[6];
	const uint8_t payload_len = frame[5];
	const uint8_t seq = frame[4];
	const bool ack_req = ((frame[3] & VL_FLAG_ACK_REQ) != 0U);
	VL_Status_TypeDef status;
	uint16_t param_id;
	float value;

	(void)frame_len;

	if(op == VL_OP_PARAM_READ_ONE)
	{
		if(payload_len != 2U)
			return;

		param_id = VL_ReadU16(&frame[8]);
		status = VL_ReadParam(param_id, &value);
		if(VL_SendParamValue != NULL)
			(void)VL_SendParamValue(seq, VL_OP_PARAM_READ_ONE_RESP, param_id, value, (uint8_t)status);
		return;
	}

	if(op == VL_OP_PARAM_WRITE_ONE)
	{
		if(payload_len != 6U)
			return;

		param_id = VL_ReadU16(&frame[8]);
		value = VL_ReadFloat32(&frame[10]);
		status = VL_WriteParam(param_id, value);
		if(status == VL_STATUS_OK)
			status = VL_ReadParam(param_id, &value);
		else if(status != VL_STATUS_UNKNOWN_PARAM)
			(void)VL_ReadParam(param_id, &value);

		if(ack_req && VL_SendParamValue != NULL)
			(void)VL_SendParamValue(seq, VL_OP_PARAM_WRITE_ONE_RESP, param_id, value, (uint8_t)status);
		return;
	}

	if(op == VL_OP_PARAM_SAVE)
	{
		if(payload_len != 0U)
			return;

		status = VL_WriteParam(VL_PARAM_MODE, Save_Param);
		if(VL_SendParamStatus != NULL)
			(void)VL_SendParamStatus(seq, VL_OP_PARAM_SAVE_RESP, (uint8_t)status);
	}
}

/**
	* @brief  Dispatch a validated firmware-control frame
	* @param  frame: complete Vector Link frame
 **/
static void VL_HandleFirmwareFrame(const uint8_t *frame)
{
	const uint8_t seq = frame[4];
	const uint8_t op = frame[6];

	if(op == VL_OP_FW_ENTER_BOOT)
	{
		/* The USB layer performs the ACK and reset outside of parser context. */
		if(VL_EnterBoot != NULL)
			VL_EnterBoot(seq, op);
	}
}

/**
	* @brief  Validate and dispatch one complete Vector Link frame
	* @param  frame: complete frame buffer
	* @param  frame_len: complete frame length in bytes
 **/
static void VL_HandleFrame(const uint8_t *frame, uint16_t frame_len)
{
	const uint8_t type = frame[3] & 0xF0U;
	uint16_t rx_crc;
	uint16_t calc_crc;

	if(frame_len < VL_MIN_FRAME_LEN || frame[2] != VL_HEADER_FIELD)
		return;

	if((frame[3] & (VL_FLAG_IS_RESP | VL_FLAG_ERROR | 0x01U)) != 0U)
		return;

	/* CRC covers header byte through payload end, excluding SOF and CRC bytes. */
	rx_crc = (uint16_t)frame[frame_len - 2U] | ((uint16_t)frame[frame_len - 1U] << 8);
	calc_crc = VectorLink_Crc16Ccitt(&frame[2], (uint16_t)(VL_HEADER_CRC_LEN + frame[5]));
	if(rx_crc != calc_crc)
		return;

	if(type == VL_TYPE_PARAM)
		VL_HandleParamFrame(frame, frame_len);
	else if(type == VL_TYPE_STREAM_CFG)
	{
		if(VL_StreamRequest != NULL)
			VL_StreamRequest(frame[4], frame[6], &frame[8], frame[5]);
	}
	else if(type == VL_TYPE_SWEEP)
	{
		if(VL_SweepRequest != NULL)
			VL_SweepRequest(frame[4], frame[6], &frame[8], frame[5]);
	}
	else if(type == VL_TYPE_FW_UPDATE)
		VL_HandleFirmwareFrame(frame);
}

/**
	* @brief  Parse buffered CDC bytes into complete Vector Link frames
 **/
static void VL_ParseRxBuffer(void)
{
	while(VL_RxLen >= 2U)
	{
		uint16_t sof = 0U;
		uint8_t payload_len;
		uint16_t frame_len;

		while((sof + 1U) < VL_RxLen && (VL_RxBuffer[sof] != VL_SOF0 || VL_RxBuffer[sof + 1U] != VL_SOF1))
			sof++;

		if(sof > 0U)
		{
			/* Drop bytes before SOF so the parser can recover from stream misalignment. */
			VL_RxLen = (uint16_t)(VL_RxLen - sof);
			memmove(VL_RxBuffer, &VL_RxBuffer[sof], VL_RxLen);
		}

		if(VL_RxLen < VL_MIN_FRAME_LEN)
			break;

		payload_len = VL_RxBuffer[5];
		if(payload_len > VL_MAX_PAYLOAD_LEN)
		{
			/* A bad length usually means false SOF; drop SOF and rescan. */
			VL_RxLen = (uint16_t)(VL_RxLen - 2U);
			memmove(VL_RxBuffer, &VL_RxBuffer[2], VL_RxLen);
			continue;
		}

		frame_len = (uint16_t)(VL_MIN_FRAME_LEN + payload_len);
		if(VL_RxLen < frame_len)
			break;

		VL_HandleFrame(VL_RxBuffer, frame_len);
		VL_RxLen = (uint16_t)(VL_RxLen - frame_len);
		memmove(VL_RxBuffer, &VL_RxBuffer[frame_len], VL_RxLen);
	}
}

/**
	* @brief  Feed received transport bytes into the Vector Link stream parser
	* @param  data: received byte buffer
	* @param  length: received byte count
 **/
void VectorLink_ProcessBytes(const uint8_t *data, uint16_t length)
{
	if(data == NULL || length == 0U)
		return;

	if(length > (VL_RX_BUFFER_LEN - VL_RxLen))
		/* Overflow means the partial frame is no longer trustworthy. */
		VL_RxLen = 0U;

	if(length <= VL_RX_BUFFER_LEN)
	{
		memcpy(&VL_RxBuffer[VL_RxLen], data, length);
		VL_RxLen = (uint16_t)(VL_RxLen + length);
		VL_ParseRxBuffer();
	}
}




