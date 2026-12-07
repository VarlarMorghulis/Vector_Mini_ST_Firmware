#ifndef __PROTOCOL_H__
#define __PROTOCOL_H__

#include "main.h"
#include <stdbool.h>

/*Closed-loop bandwidth sweep frame type and operations. The value is already
  shifted into the frame's high nibble, matching the other VL_TYPE_* macros.*/
#define VL_TYPE_SWEEP        0x60U
#define VL_OP_SWEEP_START    0x40U
#define VL_OP_SWEEP_STOP     0x41U
#define VL_OP_SWEEP_CFG_RESP 0x42U
#define VL_OP_SWEEP_RESULT   0x43U
#define VL_OP_SWEEP_DONE     0x44U

typedef enum
{
	VL_STATUS_OK = 0x00,
	VL_STATUS_CRC_ERROR = 0x01,
	VL_STATUS_BAD_FRAME = 0x02,
	VL_STATUS_UNKNOWN_OP = 0x03,
	VL_STATUS_UNKNOWN_PARAM = 0x04,
	VL_STATUS_RESERVED_TYPE_ERROR = 0x05,
	VL_STATUS_OUT_OF_RANGE = 0x06,
	VL_STATUS_WRITE_DENIED = 0x07,
	VL_STATUS_BUSY = 0x08,
	VL_STATUS_PAYLOAD_TOO_LONG = 0x09
}VL_Status_TypeDef;

/**
  * @brief  Handle vl enter boot callback.
  **/
typedef void (*VL_EnterBootCallback)(uint8_t seq, uint8_t op);
typedef bool (*VL_SendParamValueCallback)(uint8_t seq, uint8_t op, uint16_t param_id, float value, uint8_t status);
typedef bool (*VL_SendParamStatusCallback)(uint8_t seq, uint8_t op, uint8_t status);
typedef void (*VL_StreamRequestCallback)(uint8_t seq,
                                         uint8_t op,
                                         const uint8_t *payload,
                                         uint8_t payload_len);
typedef void (*VL_SweepRequestCallback)(uint8_t seq,
                                        uint8_t op,
                                        const uint8_t *payload,
                                        uint8_t payload_len);

void VectorLink_Init(VL_EnterBootCallback enter_boot,
					 VL_SendParamValueCallback send_param_value,
					 VL_SendParamStatusCallback send_param_status,
					 VL_StreamRequestCallback stream_request,
					 VL_SweepRequestCallback sweep_request);
void VectorLink_ProcessBytes(const uint8_t *data, uint16_t length);
uint16_t VectorLink_Crc16Ccitt(const uint8_t *data, uint16_t len);
VL_Status_TypeDef VectorLink_ReadParameter(uint16_t param_id, float *value);
VL_Status_TypeDef VectorLink_WriteParameter(uint16_t param_id, float value);

#endif
