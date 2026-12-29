#include "interface_uart.h"

#include "cmsis_os.h"
#include "stream_buffer.h"

#include "encoder.h"
#include "foc_algorithm.h"
#include "foc_errhandle.h"
#include "interface_usb.h"
#include "parameter_catalog.h"
#include "protocol.h"
#include <string.h>

#define UART_RX_DMA_BUFFER_LEN      256U
#define UART_RX_TASK_BUFFER_LEN     64U
#define UART_LINE_BUFFER_LEN        64U
#define UART_TX_BUFFER_LEN          96U
#define UART_TX_MESSAGE_TIMEOUT_MS  20U

typedef struct
{
	UART_PARAM_ID id;
	const char *name;
	const char *unit;
	uint8_t decimals;
	bool writable;
	bool integer_only;
}UART_ParamDesc_TypeDef;

typedef struct
{
	char tx_str[UART_TX_BUFFER_LEN];
	uint16_t tx_len;
	char line[UART_LINE_BUFFER_LEN];
	uint8_t line_len;
}UART_ServiceState_TypeDef;

static UART_ServiceState_TypeDef UART_State;
static uint8_t UART_RxDmaBuffer[UART_RX_DMA_BUFFER_LEN];

extern MotorControl_TypeDef MotorControl;
extern Encoder_TypeDef OnBoard_Encoder;
extern Encoder_TypeDef External_Encoder;
extern FOC_TypeDef FOC;
extern osMessageQId UART_TxEvent_QueueHandle;
extern osSemaphoreId UART_TxDone_SemaphoreHandle;
extern StreamBufferHandle_t UART_RxStreamBufferHandle;

static const UART_ParamDesc_TypeDef UART_ParamTable[] =
{
	{UART_MODE, "mode", "", 0U, true, true},
	{UART_CURRENT_SET, "i_set", "A", 2U, true, false},
	{UART_SPEED_SET, "spd_set", "r/s", 2U, true, false},
	{UART_POS_SET, "pos_set", "r", 2U, true, false},
	{UART_NODE_ID, "can_id", "", 0U, true, true},
	{UART_POLEPARIS, "pol", "", 0U, true, true},
	{UART_CURRENT_CAL, "i_cal", "A", 2U, true, false},
	{UART_CURRENT_LIMIT, "i_out_limit", "A", 2U, true, false},
	{UART_SPEED_LIMIT, "spd_out_limit", "Turns/s", 1U, true, false},
	{UART_SPEED_ACC, "spd_acc", "r/(s*s)", 2U, true, false},
	{UART_SPEED_DEC, "spd_dec", "r/(s*s)", 2U, true, false},
	{UART_SPEED_KP, "spd_kp", "", 3U, true, false},
	{UART_SPEED_KI, "spd_ki", "", 3U, true, false},
	{UART_POS_ACC, "pos_acc", "r/(s*s)", 2U, true, false},
	{UART_POS_DEC, "pos_dec", "r/(s*s)", 2U, true, false},
	{UART_POS_KP, "pos_kp", "", 2U, true, false},
	{UART_POS_KD, "pos_kd", "", 2U, true, false},
	{UART_CAN_BR, "can_br", "kbps", 0U, true, true},
	{UART_CAN_HB, "can_hb", "ms", 0U, true, true},
	{UART_VBUS, "vbus", "V", 2U, false, false},
	{UART_IBUS, "ibus", "A", 2U, false, false},
	{UART_IA, "ia", "A", 2U, false, false},
	{UART_IB, "ib", "A", 2U, false, false},
	{UART_IC, "ic", "A", 2U, false, false},
	{UART_ID, "id", "A", 2U, false, false},
	{UART_IQ, "iq", "A", 2U, false, false},
	{UART_SPEED1_FILT, "spd1_filt", "r/s", 2U, false, false},
	{UART_POS1_FILT, "pos1_filt", "r", 3U, false, false},
	{UART_SPEED2_FILT, "spd2_filt", "r/s", 2U, false, false},
	{UART_POS2_FILT, "pos2_filt", "r", 3U, false, false},
	{UART_TEMP, "temp", "degC", 2U, false, false},
	{UART_RS, "Rs", "mohm", 2U, true, false},
	{UART_LD, "Ld", "uH", 2U, true, false},
	{UART_LQ, "Lq", "uH", 2U, true, false},
	{UART_FLUX, "Flux", "mWb", 2U, true, false},
	{UART_ERROR, "error", "", 0U, false, true},
	{UART_BOARD_ENABLE, "enc1_enable", "", 0U, true, true},
	{UART_BOARD_TYPE, "enc1_type", "", 0U, false, true},
	{UART_BOARD_SPI, "enc1_spi", "", 0U, true, true},
	{UART_BOARD_DIR, "enc1_dir", "", 0U, true, true},
	{UART_BOARD_OFFSET, "enc1_ofs", "", 0U, true, true},
	{UART_EXTERNAL_ENABLE, "enc2_enable", "", 0U, true, true},
	{UART_EXTERNAL_TYPE, "enc2_type", "", 0U, true, true},
	{UART_EXTERNAL_SPI, "enc2_spi", "", 0U, true, true},
	{UART_EXTERNAL_DIR, "enc2_dir", "", 0U, true, true},
	{UART_EXTERNAL_OFFSET, "enc2_ofs", "", 0U, true, true},
	{UART_SENSORLESS_ENABLE, "sensorless", "", 0U, true, true},
	{UART_IF_SPEED, "if_speed", "Turns/s", 1U, true, false},
	{UART_IF_LOCK, "if_lock", "s", 2U, true, false},
	{UART_IF_RAMP, "if_ramp", "s", 1U, true, false},
	{UART_IF_REDRAG, "if_redrag", "s", 2U, true, false},
	{UART_MAX_RESISTANCE, "rs_limit", "mΩ", 1U, true, false},
	{UART_MAX_INDUCTANCE, "l_limit", "μH", 1U, true, false},
	{UART_MAX_CALIB_DUTY, "duty_limit", "", 2U, true, false},
	{UART_MAX_PHASE_CURRENT, "i_max", "A", 1U, true, false},
	{UART_MIN_VBUS, "v_min", "V", 1U, true, false},
	{UART_MAX_VBUS, "v_max", "V", 1U, true, false},
	{UART_MAX_SPEED, "spd_max", "Turns/s", 1U, true, false},
	{UART_MAX_TEMP, "t_max", "degC", 1U, true, false},
	{UART_DQ_DECOUPLING, "dq_decouple", "", 0U, true, true},
	{UART_ANTICOGGING, "anticogging", "", 0U, true, true},
	{UART_MTPA_FW, "mtpa_fw", "", 0U, true, true},
	{UART_ID_KP, "id_kp", "", 2U, true, false},
	{UART_ID_KI, "id_ki", "", 2U, true, false},
	{UART_IQ_KP, "iq_kp", "", 2U, true, false},
	{UART_IQ_KI, "iq_ki", "", 2U, true, false},
	{UART_CURRENT_BANDWIDTH, "current_bw", "Hz", 0U, true, true},
	{UART_SPEED_RAMP_ENABLE, "ramp_en", "", 0U, true, true},
	{UART_POS_ZERO_POINT, "pos_zero", "Turns", 3U, true, false},
	{UART_FW_MAX_CURRENT, "fw_max_current", "A", 1U, true, false},
	{UART_FW_MARGIN, "fw_margin", "", 2U, true, false},
	{UART_FW_BW, "fw_bw", "rad/s", 1U, true, false}
};

static bool UART_VectorLinkParamId(UART_PARAM_ID id, uint16_t *param_id)
{
	if(param_id == NULL)
		return false;
	switch(id)
	{
		case UART_MODE: *param_id = VL_PARAM_MODE; break;
		case UART_CURRENT_SET: *param_id = VL_PARAM_MOTOR_CONTROL_IS_REF; break;
		case UART_SPEED_SET: *param_id = VL_PARAM_MOTOR_CONTROL_SPEED_REF; break;
		case UART_POS_SET: *param_id = VL_PARAM_MOTOR_CONTROL_POS_REF; break;
		case UART_NODE_ID: *param_id = VL_PARAM_CANMSG_NODE_ID; break;
		case UART_POLEPARIS: *param_id = VL_PARAM_MOTOR_CONTROL_MOTOR_POLE_PAIRS; break;
		case UART_CURRENT_CAL: *param_id = VL_PARAM_MOTOR_CONTROL_CALIB_CURRENT; break;
		case UART_CURRENT_LIMIT: *param_id = VL_PARAM_MOTOR_CONTROL_CURRENT_OUTPUT_LIMIT; break;
		case UART_SPEED_LIMIT: *param_id = VL_PARAM_MOTOR_CONTROL_SPEED_OUTPUT_LIMIT; break;
		case UART_SPEED_ACC: *param_id = VL_PARAM_MOTOR_CONTROL_SPEED_ACC; break;
		case UART_SPEED_DEC: *param_id = VL_PARAM_MOTOR_CONTROL_SPEED_DEC; break;
		case UART_SPEED_KP: *param_id = VL_PARAM_MOTOR_CONTROL_SPEED_KP; break;
		case UART_SPEED_KI: *param_id = VL_PARAM_MOTOR_CONTROL_SPEED_KI; break;
		case UART_POS_ACC: *param_id = VL_PARAM_MOTOR_CONTROL_POS_ACC; break;
		case UART_POS_DEC: *param_id = VL_PARAM_MOTOR_CONTROL_POS_DEC; break;
		case UART_POS_KP: *param_id = VL_PARAM_MOTOR_CONTROL_POS_KP; break;
		case UART_POS_KD: *param_id = VL_PARAM_MOTOR_CONTROL_POS_KD; break;
		case UART_CAN_BR: *param_id = VL_PARAM_CANMSG_BAUDRATE; break;
		case UART_CAN_HB: *param_id = VL_PARAM_MOTOR_LIMIT_CAN_HB_TIMEOUT; break;
		case UART_RS: *param_id = VL_PARAM_MOTOR_CONTROL_MOTOR_PHASE_RESISTANCE; break;
		case UART_LD: *param_id = VL_PARAM_MOTOR_CONTROL_MOTOR_D_INDUCTANCE; break;
		case UART_LQ: *param_id = VL_PARAM_MOTOR_CONTROL_MOTOR_Q_INDUCTANCE; break;
		case UART_FLUX: *param_id = VL_PARAM_MOTOR_CONTROL_MOTOR_FLUX; break;
		case UART_BOARD_ENABLE: *param_id = VL_PARAM_ON_BOARD_ENCODER_ENABLE; break;
		case UART_BOARD_TYPE: *param_id = VL_PARAM_ON_BOARD_ENCODER_TYPE; break;
		case UART_BOARD_SPI: *param_id = VL_PARAM_ON_BOARD_ENCODER_SPI_BAUDRATE; break;
		case UART_BOARD_DIR: *param_id = VL_PARAM_ON_BOARD_ENCODER_DIR; break;
		case UART_BOARD_OFFSET: *param_id = VL_PARAM_ON_BOARD_ENCODER_OFFSET; break;
		case UART_EXTERNAL_ENABLE: *param_id = VL_PARAM_EXTERNAL_ENCODER_ENABLE; break;
		case UART_EXTERNAL_TYPE: *param_id = VL_PARAM_EXTERNAL_ENCODER_TYPE; break;
		case UART_EXTERNAL_SPI: *param_id = VL_PARAM_EXTERNAL_ENCODER_SPI_BAUDRATE; break;
		case UART_EXTERNAL_DIR: *param_id = VL_PARAM_EXTERNAL_ENCODER_DIR; break;
		case UART_EXTERNAL_OFFSET: *param_id = VL_PARAM_EXTERNAL_ENCODER_OFFSET; break;
		case UART_SENSORLESS_ENABLE: *param_id = VL_PARAM_MOTOR_CONTROL_IS_USE_SENSORLESS; break;
		case UART_IF_SPEED: *param_id = VL_PARAM_MOTOR_CONTROL_SL_IF_SPEED; break;
		case UART_IF_LOCK: *param_id = VL_PARAM_MOTOR_CONTROL_SL_IF_LOCK; break;
		case UART_IF_RAMP: *param_id = VL_PARAM_MOTOR_CONTROL_SL_IF_RAMP; break;
		case UART_IF_REDRAG: *param_id = VL_PARAM_MOTOR_CONTROL_SL_REDRAG_HYST; break;
		case UART_MAX_RESISTANCE: *param_id = VL_PARAM_MOTOR_LIMIT_MAX_PHASE_RESISTANCE; break;
		case UART_MAX_INDUCTANCE: *param_id = VL_PARAM_MOTOR_LIMIT_MAX_PHASE_INDUCTANCE; break;
		case UART_MAX_CALIB_DUTY: *param_id = VL_PARAM_MOTOR_LIMIT_MAX_CALIB_DUTY; break;
		case UART_MAX_PHASE_CURRENT: *param_id = VL_PARAM_MOTOR_LIMIT_MAX_PHASE_CURRENT; break;
		case UART_MIN_VBUS: *param_id = VL_PARAM_MOTOR_LIMIT_MIN_VBUS; break;
		case UART_MAX_VBUS: *param_id = VL_PARAM_MOTOR_LIMIT_MAX_VBUS; break;
		case UART_MAX_SPEED: *param_id = VL_PARAM_MOTOR_LIMIT_MAX_SPEED; break;
		case UART_MAX_TEMP: *param_id = VL_PARAM_MOTOR_LIMIT_MAX_TEMP; break;
		case UART_DQ_DECOUPLING: *param_id = VL_PARAM_MOTOR_CONTROL_IS_USE_CURRENT_DECOUPLING; break;
		case UART_ANTICOGGING: *param_id = VL_PARAM_MOTOR_CONTROL_IS_USE_ANTICOGGING; break;
		case UART_MTPA_FW: *param_id = VL_PARAM_MOTOR_CONTROL_IS_USE_MTPA_FW; break;
		case UART_ID_KP: *param_id = VL_PARAM_MOTOR_CONTROL_ID_KP; break;
		case UART_ID_KI: *param_id = VL_PARAM_MOTOR_CONTROL_ID_KI; break;
		case UART_IQ_KP: *param_id = VL_PARAM_MOTOR_CONTROL_IQ_KP; break;
		case UART_IQ_KI: *param_id = VL_PARAM_MOTOR_CONTROL_IQ_KI; break;
		case UART_CURRENT_BANDWIDTH: *param_id = VL_PARAM_MOTOR_CONTROL_CURRENT_BANDWIDTH; break;
		case UART_SPEED_RAMP_ENABLE: *param_id = VL_PARAM_MOTOR_CONTROL_IS_USE_SPEED_RAMP; break;
		case UART_FW_MAX_CURRENT: *param_id = VL_PARAM_MOTOR_CONTROL_FW_MAX_CURRENT; break;
		case UART_FW_MARGIN: *param_id = VL_PARAM_MOTOR_CONTROL_FW_MARGIN; break;
		case UART_FW_BW: *param_id = VL_PARAM_MOTOR_CONTROL_FW_BW; break;
		case UART_POS_ZERO_POINT: *param_id = VL_PARAM_EXTERNAL_ENCODER_ZERO_COUNT; break;
		default: return false;
	}
	return true;
}

/**
	* @brief  Find a UART parameter descriptor by its three-character id
	* @param  id: packed three-character parameter id
	* @retval descriptor pointer or NULL when the id is unknown
 **/
static const UART_ParamDesc_TypeDef *UART_FindParam(UART_PARAM_ID id)
{
	for(uint32_t i = 0U; i < (sizeof(UART_ParamTable) / sizeof(UART_ParamTable[0])); i++)
	{
		if(UART_ParamTable[i].id == id)
			return &UART_ParamTable[i];
	}
	return NULL;
}

/**
	* @brief  Post a single UART text response event to the TX task
 **/
static void UART_PostMessage(void)
{
	(void)osMessagePut(UART_TxEvent_QueueHandle, (uint32_t)UART_TX_EVT_MESSAGE, 0);
}

/**
	* @brief  Start one UART DMA transmission and wait for completion
	* @param  buf: transmit buffer pointer
	* @param  len: transmit length in bytes
	* @param  timeout_ms: maximum wait time in milliseconds
	* @retval true when the transfer completed before timeout
 **/
static bool UART_TxWrite(uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
	uint32_t elapsed_ms = 0U;

	if(buf == NULL || len == 0U || USB_IsApplicationActive())
		return true;

	/* Remove stale completion tokens before arming a fresh DMA transfer. */
	while(osSemaphoreWait(UART_TxDone_SemaphoreHandle, 0) == osOK)
	{
	}

	/* HAL returns BUSY while the previous DMA transfer is still being released. */
	while(HAL_UART_Transmit_DMA(&huart1, buf, len) != HAL_OK)
	{
		if(timeout_ms == 0U || elapsed_ms >= timeout_ms || USB_IsApplicationActive())
			return false;

		osDelay(1);
		elapsed_ms++;
	}

	return (osSemaphoreWait(UART_TxDone_SemaphoreHandle, timeout_ms) == osOK);
}

/**
	* @brief  Append one character to the UART TX buffer
	* @param  ch: character to append
 **/
static void uart_append_char(char ch)
{
	if(UART_State.tx_len < (UART_TX_BUFFER_LEN - 1U))
		UART_State.tx_str[UART_State.tx_len++] = ch;
}

/**
	* @brief  Append a null-terminated string to the UART TX buffer
	* @param  text: string pointer
 **/
static void uart_append_str(const char *text)
{
	if(text == NULL)
		return;

	while(*text != '\0')
	{
		uart_append_char(*text);
		text++;
	}
}

/**
	* @brief  Append an unsigned 32-bit integer to the UART TX buffer
	* @param  value: integer value
 **/
static void uart_append_u32(uint32_t value)
{
	char tmp[10];
	uint8_t len = 0U;

	do
	{
		tmp[len++] = (char)('0' + (value % 10U));
		value /= 10U;
	}while(value > 0U && len < sizeof(tmp));

	while(len > 0U)
		uart_append_char(tmp[--len]);
}

/**
	* @brief  Append a signed 32-bit integer to the UART TX buffer
	* @param  value: integer value
 **/
static void uart_append_i32(int32_t value)
{
	if(value < 0)
	{
		uart_append_char('-');
		uart_append_u32((uint32_t)(-value));
	}
	else
	{
		uart_append_u32((uint32_t)value);
	}
}

/**
	* @brief  Calculate 10^decimals for fixed-point text conversion
	* @param  decimals: decimal digit count
	* @retval integer scale
 **/
static uint32_t uart_pow10(uint8_t decimals)
{
	uint32_t scale = 1U;
	while(decimals > 0U)
	{
		scale *= 10U;
		decimals--;
	}
	return scale;
}

/**
	* @brief  Append a float as fixed-point decimal text
	* @param  value: float value
	* @param  decimals: number of digits after decimal point
 **/
static void uart_append_fixed(float value, uint8_t decimals)
{
	uint32_t scale = uart_pow10(decimals);
	int32_t scaled;
	uint32_t frac;

	if(value < 0.0f)
		scaled = (int32_t)(value * (float)scale - 0.5f);
	else
		scaled = (int32_t)(value * (float)scale + 0.5f);

	if(scaled < 0)
	{
		uart_append_char('-');
		scaled = -scaled;
	}

	uart_append_u32((uint32_t)scaled / scale);
	if(decimals == 0U)
		return;

	uart_append_char('.');
	frac = (uint32_t)scaled % scale;
	for(uint8_t div = decimals; div > 0U; div--)
	{
		uint32_t digit_scale = uart_pow10((uint8_t)(div - 1U));
		uart_append_char((char)('0' + (frac / digit_scale)));
		frac %= digit_scale;
	}
}

/**
	* @brief  Queue a constant UART response string
	* @param  text: response text
 **/
static void UART_SetResponse(const char *text)
{
	UART_State.tx_len = 0U;
	UART_State.tx_str[0] = '\0';
	uart_append_str(text);
	UART_State.tx_str[UART_State.tx_len] = '\0';
	UART_PostMessage();
}

/**
	* @brief  Decode one text number without using libc conversion helpers
	* @param  text: first number character
	* @param  value: parsed float output
	* @retval true when the text is a valid decimal number
 **/
static bool UART_ParseNumber(const char *text, float *value)
{
	float result = 0.0f;
	float frac_scale = 0.1f;
	bool negative = false;
	bool have_digit = false;
	bool decimal_seen = false;

	if(text == NULL || value == NULL)
		return false;

	if(*text == '-')
	{
		negative = true;
		text++;
	}
	else if(*text == '+')
	{
		text++;
	}

	while(*text != '\0')
	{
		if(*text >= '0' && *text <= '9')
		{
			have_digit = true;
			if(decimal_seen)
			{
				result += (float)(*text - '0') * frac_scale;
				frac_scale *= 0.1f;
			}
			else
			{
				result = result * 10.0f + (float)(*text - '0');
			}
		}
		else if(*text == '.' && !decimal_seen)
		{
			decimal_seen = true;
		}
		else
		{
			return false;
		}
		text++;
	}

	if(!have_digit)
		return false;

	*value = negative ? -result : result;
	return true;
}

/**
	* @brief  Read one UART text parameter in UI units
	* @param  id: parameter id
	* @param  value: output value
	* @retval UART receive error state
 **/
static UARTRXError_TypeDef UART_ReadValue(UART_PARAM_ID id, float *value)
{
	uint16_t param_id;
	if(value == NULL)
		return UART_DATA_INVALID;
	if(UART_VectorLinkParamId(id, &param_id))
		return VectorLink_ReadParameter(param_id, value) == VL_STATUS_OK ? UART_NO_ERROR : UART_DATA_INVALID;

	switch(id)
	{
		case UART_VBUS: *value = FOC.Vbus_filt; return UART_NO_ERROR;
		case UART_IBUS: *value = FOC.Ibus_filt; return UART_NO_ERROR;
		case UART_IA: *value = FOC.Ia; return UART_NO_ERROR;
		case UART_IB: *value = FOC.Ib; return UART_NO_ERROR;
		case UART_IC: *value = FOC.Ic; return UART_NO_ERROR;
		case UART_ID: *value = FOC.Id; return UART_NO_ERROR;
		case UART_IQ: *value = FOC.Iq; return UART_NO_ERROR;
		case UART_SPEED1_FILT: *value = OnBoard_Encoder.vel; return UART_NO_ERROR;
		case UART_POS1_FILT: *value = OnBoard_Encoder.pos; return UART_NO_ERROR;
		case UART_SPEED2_FILT: *value = External_Encoder.vel; return UART_NO_ERROR;
		case UART_POS2_FILT: *value = External_Encoder.pos; return UART_NO_ERROR;
		case UART_TEMP: *value = FOC.temp; return UART_NO_ERROR;
		case UART_ERROR: *value = (float)MotorControl.ErrorNow; return UART_NO_ERROR;
		default: return UART_UNKNOWNED_PARAM;
	}
}

/**
	* @brief  Write one UART text parameter after validation
	* @param  id: parameter id
	* @param  value: value in UI units
	* @retval UART receive error state
 **/
static UARTRXError_TypeDef UART_WriteValue(UART_PARAM_ID id, float value)
{
	uint16_t param_id;
	if(!UART_VectorLinkParamId(id, &param_id))
		return UART_WRITE_INVALID;
	if(VectorLink_WriteParameter(param_id, value) != VL_STATUS_OK)
		return UART_DATA_OUT_OF_RANGE;
	if(id == UART_CURRENT_SET)
		ModeSwitch_Handle(Current_Mode);
	else if(id == UART_SPEED_SET)
		ModeSwitch_Handle(Speed_Mode);
	else if(id == UART_POS_SET)
		ModeSwitch_Handle(Position_Mode);
	return UART_NO_ERROR;
}

/**
	* @brief  Format one normal read response
	* @param  desc: parameter descriptor
	* @param  value: parameter value in UI units
 **/
static void UART_FormatReadResponse(const UART_ParamDesc_TypeDef *desc, float value)
{
	UART_State.tx_len = 0U;
	uart_append_str(desc->name);
	uart_append_char('=');
	if(desc->integer_only)
		uart_append_i32((int32_t)value);
	else
		uart_append_fixed(value, desc->decimals);
	uart_append_str(desc->unit);
	uart_append_str("\r\n");
	UART_State.tx_str[UART_State.tx_len] = '\0';
}

/**
	* @brief  Translate a parser or parameter error into text
	* @param  error: UART parser error
 **/
static void UART_SetErrorResponse(UARTRXError_TypeDef error)
{
	switch(error)
	{
		case UART_SYNTAX_ERROR: UART_SetResponse("Syntax error!\r\n"); break;
		case UART_WRITE_INVALID: UART_SetResponse("Write invalid!\r\n"); break;
		case UART_UNKNOWNED_PARAM: UART_SetResponse("Unknown parameter!\r\n"); break;
		case UART_DATA_INVALID: UART_SetResponse("Data invalid!\r\n"); break;
		case UART_DATA_OUT_OF_RANGE: UART_SetResponse("Data out of range!\r\n"); break;
		case UART_PRINT_UNSUPPORTED: UART_SetResponse("Print unsupported!\r\n"); break;
		default: UART_SetResponse("Error!\r\n"); break;
	}
}

/**
	* @brief  Execute one complete UART text command line
	* @param  line: null-terminated command line without CR/LF
 **/
static void UART_ProcessLine(char *line)
{
	const UART_ParamDesc_TypeDef *desc;
	UART_PARAM_ID id;
	char op;
	uint8_t pos = 0U;
	char *value_text;
	float value;
	UARTRXError_TypeDef result;

	if(line == NULL || USB_IsApplicationActive())
		return;

	if(line[0] == '\\')
		pos = 1U;

	op = line[pos++];
	if(line[pos++] != '_')
	{
		UART_SetErrorResponse(UART_SYNTAX_ERROR);
		return;
	}

	if(line[pos] == '\0' || line[pos + 1U] == '\0' || line[pos + 2U] == '\0')
	{
		UART_SetErrorResponse(UART_SYNTAX_ERROR);
		return;
	}

	id = (UART_PARAM_ID)(((uint32_t)line[pos] << 16) |
						 ((uint32_t)line[pos + 1U] << 8) |
						 (uint32_t)line[pos + 2U]);
	pos = (uint8_t)(pos + 3U);
	desc = UART_FindParam(id);

	if(desc == NULL)
	{
		UART_SetErrorResponse(UART_UNKNOWNED_PARAM);
		return;
	}

	if(op == 'r')
	{
		if(line[pos] != '\0')
		{
			UART_SetErrorResponse(UART_SYNTAX_ERROR);
			return;
		}
		result = UART_ReadValue(id, &value);
		if(result != UART_NO_ERROR)
		{
			UART_SetErrorResponse(result);
			return;
		}
		UART_FormatReadResponse(desc, value);
		UART_PostMessage();
		return;
	}

	if(op == 'p')
	{
		UART_SetErrorResponse(UART_PRINT_UNSUPPORTED);
		return;
	}

	if(op != 'w')
	{
		UART_SetErrorResponse(UART_SYNTAX_ERROR);
		return;
	}

	if(line[pos++] != '=' || line[pos] == '\0')
	{
		UART_SetErrorResponse(UART_SYNTAX_ERROR);
		return;
	}

	if(!desc->writable)
	{
		UART_SetErrorResponse(UART_WRITE_INVALID);
		return;
	}

	value_text = &line[pos];
	if(!UART_ParseNumber(value_text, &value))
	{
		UART_SetErrorResponse(UART_DATA_INVALID);
		return;
	}

	result = UART_WriteValue(id, value);
	if(result == UART_NO_ERROR)
		UART_SetResponse("Write Success!\r\n");
	else
		UART_SetErrorResponse(result);
}

/**
	* @brief  Parse one received UART byte chunk using a compact line buffer
	* @param  data: received byte buffer pointer
	* @param  length: received byte count
 **/
static void UART_HandleRxChunk(uint8_t *data, uint16_t length)
{
	if(data == NULL || length == 0U)
		return;

	if(USB_IsApplicationActive())
	{
		UART_State.line_len = 0U;
		return;
	}

	for(uint16_t i = 0U; i < length; i++)
	{
		char ch = (char)data[i];

		if(ch == '\r' || ch == '\n')
		{
			if(UART_State.line_len > 0U)
			{
				UART_State.line[UART_State.line_len] = '\0';
				UART_ProcessLine(UART_State.line);
				UART_State.line_len = 0U;
			}
			continue;
		}

		if(UART_State.line_len < (UART_LINE_BUFFER_LEN - 1U))
		{
			UART_State.line[UART_State.line_len++] = ch;
		}
		else
		{
			UART_State.line_len = 0U;
			UART_SetErrorResponse(UART_SYNTAX_ERROR);
		}
	}
}

/**
	* @brief  Initialize UART RX-to-idle DMA service
 **/
void UART_ServiceInit(void)
{
	memset(&UART_State, 0, sizeof(UART_State));
	(void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, UART_RxDmaBuffer, UART_RX_DMA_BUFFER_LEN);
	if(huart1.hdmarx != NULL)
	{
		/* Half-transfer interrupts are not needed because IDLE frames the stream. */
		__HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
	}
}

/**
	* @brief  Run the UART RX task loop and process stream-buffered chunks
 **/
void UART_RxTaskLoop(void)
{
	uint8_t rx_buf[UART_RX_TASK_BUFFER_LEN];

	if(UART_RxStreamBufferHandle == NULL)
	{
		osDelay(1);
		return;
	}

	const size_t rx_len = xStreamBufferReceive(UART_RxStreamBufferHandle,
											 rx_buf,
											 sizeof(rx_buf),
											 portMAX_DELAY);
	if(rx_len > 0U)
	{
		/* Parsing runs in task context so DMA/ISR callbacks stay short. */
		UART_HandleRxChunk(rx_buf, (uint16_t)rx_len);
	}
}

/**
	* @brief  Run the UART TX task loop and service one-shot text output
 **/
void UART_TxTaskLoop(void)
{
	uint32_t uart_tx_event = UART_TX_EVT_NONE;

	if(xQueueReceive(UART_TxEvent_QueueHandle, &uart_tx_event, portMAX_DELAY) != pdPASS)
		return;

	if(uart_tx_event != UART_TX_EVT_MESSAGE || USB_IsApplicationActive())
		return;

	if(UART_State.tx_len > 0U)
	{
		(void)UART_TxWrite((uint8_t *)UART_State.tx_str,
						   UART_State.tx_len,
						   UART_TX_MESSAGE_TIMEOUT_MS);
		UART_State.tx_len = 0U;
		UART_State.tx_str[0] = '\0';
	}
}

/**
	* @brief  Handle HAL UART RX-to-idle callback for USART1
	* @param  huart: HAL UART handle
	* @param  size: number of bytes received into the DMA buffer
 **/
void UART_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	if(huart != &huart1)
		return;

	if(size > 0U && size <= UART_RX_DMA_BUFFER_LEN &&
	   UART_RxStreamBufferHandle != NULL && !USB_IsApplicationActive())
	{
		/* Copy the just-received DMA slice to the FreeRTOS stream buffer. */
		(void)xStreamBufferSendFromISR(UART_RxStreamBufferHandle,
									   UART_RxDmaBuffer,
									   size,
									   &xHigherPriorityTaskWoken);
	}

	(void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, UART_RxDmaBuffer, UART_RX_DMA_BUFFER_LEN);
	if(huart1.hdmarx != NULL)
	{
		/* Keep only transfer-complete/idle behavior after each DMA restart. */
		__HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
	}

	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
	* @brief  Handle HAL UART transmit-complete callback
	* @param  huart: HAL UART handle
 **/
void UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	if(huart != &huart1)
		return;

	(void)xSemaphoreGiveFromISR(UART_TxDone_SemaphoreHandle, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
	* @brief  HAL weak callback bridge for UART RX-to-idle events
	* @param  huart: HAL UART handle
	* @param  Size: number of bytes received
 **/
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	UART_RxEventCallback(huart, Size);
}

/**
	* @brief  HAL weak callback bridge for UART TX completion
	* @param  huart: HAL UART handle
 **/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
	UART_TxCpltCallback(huart);
}

/**
	* @brief  Restart UART RX-to-idle DMA after a HAL UART error
	* @param  huart: HAL UART handle
 **/
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	if(huart == &huart1)
	{
		(void)HAL_UARTEx_ReceiveToIdle_DMA(&huart1, UART_RxDmaBuffer, UART_RX_DMA_BUFFER_LEN);
		if(huart1.hdmarx != NULL)
		{
			__HAL_DMA_DISABLE_IT(huart1.hdmarx, DMA_IT_HT);
		}
	}
}
