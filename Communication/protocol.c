#include "protocol.h"

#include "data_type.h"
#include "encoder.h"
#include "foc_algorithm.h"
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

#define VL_TYPE_PARAM            0x10U
#define VL_TYPE_FW_UPDATE        0x50U

#define VL_OP_PARAM_READ_ONE     0x01U
#define VL_OP_PARAM_WRITE_ONE    0x03U
#define VL_OP_FW_ENTER_BOOT      0x36U

#define VL_PARAM_MOTOR_BASE      0x0100U
#define VL_PARAM_ENCODER_BASE    0x0200U
#define VL_PARAM_CALIB_BASE      0x0300U
#define VL_PARAM_CURRENT_BASE    0x0400U
#define VL_PARAM_VOLTAGE_BASE    0x0500U
#define VL_PARAM_SPEED_BASE      0x0600U
#define VL_PARAM_TEMP_BASE       0x0700U
#define VL_PARAM_CAN_BASE        0x0800U

static uint8_t VL_RxBuffer[VL_RX_BUFFER_LEN];
static uint16_t VL_RxLen;
static VL_EnterBootCallback VL_EnterBoot;
static VL_SendParamReadCallback VL_SendParamRead;

extern MotorControl_TypeDef MotorControl;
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
	* @param  send_param_read: callback used to return PARAM/READ_ONE values
 **/
void VectorLink_Init(VL_EnterBootCallback enter_boot, VL_SendParamReadCallback send_param_read)
{
	VL_EnterBoot = enter_boot;
	VL_SendParamRead = send_param_read;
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
 **/
static void VL_WriteParam(uint16_t param_id, float value)
{
	int32_t int_value;

	switch(param_id)
	{
		case VL_PARAM_MOTOR_BASE + 0U:
			/* Pole pair count is integer-like and still range checked on MCU side. */
			if(VL_ToInt(value, &int_value) && int_value >= 2 && int_value <= 30)
				MotorControl.motor_pole_pairs = int_value;
			return;
		case VL_PARAM_MOTOR_BASE + 1U:
			/* UI uses milliohm, firmware control uses ohm. */
			MotorControl.motor_phase_resistance = value * 0.001f;
			return;
		case VL_PARAM_MOTOR_BASE + 2U:
			/* UI uses microhenry, firmware control uses henry. */
			MotorControl.motor_d_inductance = value * 0.000001f;
			return;
		case VL_PARAM_MOTOR_BASE + 3U:
			MotorControl.motor_q_inductance = value * 0.000001f;
			return;
		case VL_PARAM_MOTOR_BASE + 4U:
			MotorControl.motor_flux = value * 0.001f;
			return;
		case VL_PARAM_ENCODER_BASE + 1U:
		case VL_PARAM_ENCODER_BASE + 2U:
		case VL_PARAM_ENCODER_BASE + 0x10U:
		case VL_PARAM_ENCODER_BASE + 0x11U:
		case VL_PARAM_ENCODER_BASE + 0x12U:
			/* Encoder topology changes are blocked while the motor is running. */
			if(VL_IsRunningMode() || !VL_ToInt(value, &int_value))
				return;
			if(param_id == VL_PARAM_ENCODER_BASE + 1U || param_id == VL_PARAM_ENCODER_BASE + 0x11U)
			{
				if(int_value != 1 && int_value != -1)
					return;
				if(param_id == VL_PARAM_ENCODER_BASE + 1U)
					OnBoard_Encoder.dir = int_value;
				else
					External_Encoder.dir = int_value;
			}
			else if(param_id == VL_PARAM_ENCODER_BASE + 0x10U)
			{
				if(int_value < (int32_t)TLE5012B || int_value > (int32_t)MT6701)
					return;
				External_Encoder.type = (Encoder_Type)int_value;
				/* Encoder resolution and SPI mode depend on the selected model. */
				Encoder_ParamInit(&External_Encoder);
			}
			else
			{
				if(int_value < -32768 || int_value > 32768)
					return;
				if(param_id == VL_PARAM_ENCODER_BASE + 2U)
					OnBoard_Encoder.offset = int_value;
				else
					External_Encoder.offset = int_value;
			}
			return;
		case VL_PARAM_CALIB_BASE + 0U:
			MotorControl.calib_current = value;
			return;
		case VL_PARAM_CURRENT_BASE + 0U:
		case VL_PARAM_CURRENT_BASE + 1U:
		case VL_PARAM_CURRENT_BASE + 2U:
			if(!VL_ToInt(value, &int_value) || int_value < 0 || int_value > 4095)
				return;
			if(param_id == VL_PARAM_CURRENT_BASE + 0U)
				MotorControl.A_Offset = (uint16_t)int_value;
			else if(param_id == VL_PARAM_CURRENT_BASE + 1U)
				MotorControl.B_Offset = (uint16_t)int_value;
			else
				MotorControl.C_Offset = (uint16_t)int_value;
			return;
		case VL_PARAM_CURRENT_BASE + 3U:
			MotorControl.current_output_limit = value;
			return;
		case VL_PARAM_SPEED_BASE + 0U:
			/* UI uses turns/s, firmware speed loop uses rad/s. */
			MotorControl.speed_output_limit = value * _2PI;
			return;
		case VL_PARAM_SPEED_BASE + 1U:
			MotorControl.pos_maxspeed = value * _2PI;
			return;
		case VL_PARAM_CAN_BASE + 0U:
			if(VL_ToInt(value, &int_value) && int_value >= 0 && int_value <= 7)
				CANMsg.node_id = (uint8_t)int_value;
			return;
		case VL_PARAM_CAN_BASE + 1U:
			if(VL_ToInt(value, &int_value))
				CANMsg.baudrate = (uint32_t)int_value;
			return;
		case VL_PARAM_CAN_BASE + 2U:
			if(VL_ToInt(value, &int_value) && (int_value == 0 || (int_value >= 50 && int_value <= 1000)))
				CANMsg.can_hb_set = (uint32_t)int_value;
			return;
		default:
			return;
	}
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
 **/
static void VL_ReadParam(uint16_t param_id, float *value)
{
	switch(param_id)
	{
		case VL_PARAM_MOTOR_BASE + 0U: *value = (float)MotorControl.motor_pole_pairs; return;
		case VL_PARAM_MOTOR_BASE + 1U: *value = MotorControl.motor_phase_resistance * 1000.0f; return;
		case VL_PARAM_MOTOR_BASE + 2U: *value = MotorControl.motor_d_inductance * 1000000.0f; return;
		case VL_PARAM_MOTOR_BASE + 3U: *value = MotorControl.motor_q_inductance * 1000000.0f; return;
		case VL_PARAM_MOTOR_BASE + 4U: *value = MotorControl.motor_flux * 1000.0f; return;
		case VL_PARAM_ENCODER_BASE + 1U: *value = (float)OnBoard_Encoder.dir; return;
		case VL_PARAM_ENCODER_BASE + 2U: *value = (float)OnBoard_Encoder.offset; return;
		case VL_PARAM_ENCODER_BASE + 0x10U: *value = (float)External_Encoder.type; return;
		case VL_PARAM_ENCODER_BASE + 0x11U: *value = (float)External_Encoder.dir; return;
		case VL_PARAM_ENCODER_BASE + 0x12U: *value = (float)External_Encoder.offset; return;
		case VL_PARAM_CALIB_BASE + 0U: *value = MotorControl.calib_current; return;
		case VL_PARAM_CURRENT_BASE + 0U: *value = (float)MotorControl.A_Offset; return;
		case VL_PARAM_CURRENT_BASE + 1U: *value = (float)MotorControl.B_Offset; return;
		case VL_PARAM_CURRENT_BASE + 2U: *value = (float)MotorControl.C_Offset; return;
		case VL_PARAM_CURRENT_BASE + 3U: *value = MotorControl.current_output_limit; return;
		case VL_PARAM_SPEED_BASE + 0U: *value = MotorControl.speed_output_limit / _2PI; return;
		case VL_PARAM_SPEED_BASE + 1U: *value = MotorControl.pos_maxspeed / _2PI; return;
		case VL_PARAM_CAN_BASE + 0U: *value = (float)CANMsg.node_id; return;
		case VL_PARAM_CAN_BASE + 1U: *value = (float)CANMsg.baudrate; return;
		case VL_PARAM_CAN_BASE + 2U: *value = (float)CANMsg.can_hb_set; return;
		/* Parameters not backed by firmware variables are reported as zero for now. */
		default: *value = 0.0f; return;
	}
}

/**
	* @brief  Dispatch a validated PARAM frame
	* @param  frame: complete Vector Link frame
	* @param  frame_len: complete frame length in bytes
 **/
static void VL_HandleParamFrame(const uint8_t *frame, uint16_t frame_len)
{
	const uint8_t op = frame[6];
	const uint8_t payload_len = frame[5];
	const uint8_t seq = frame[4];
	uint16_t param_id;
	float value;

	(void)frame_len;

	if(op == VL_OP_PARAM_READ_ONE)
	{
		if(payload_len != 2U)
			return;

		param_id = VL_ReadU16(&frame[8]);
		VL_ReadParam(param_id, &value);
		/* READ_ONE is the only PARAM op that currently produces an immediate response. */
		if(VL_SendParamRead != NULL)
			(void)VL_SendParamRead(seq, param_id, value);
		return;
	}

	if(op == VL_OP_PARAM_WRITE_ONE)
	{
		if(payload_len != 6U)
			return;

		param_id = VL_ReadU16(&frame[8]);
		value = VL_ReadFloat32(&frame[10]);
		VL_WriteParam(param_id, value);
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
