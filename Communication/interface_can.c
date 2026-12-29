#include "interface_can.h"

#include <string.h>

#include "cmsis_os.h"
#include "queue.h"
#include "fdcan.h"
#include "utils.h"
#include "foc_algorithm.h"
#include "foc_errhandle.h"
#include "encoder.h"
#include "protocol.h"
#include "parameter_catalog.h"

CANMsg_TypeDef CANMsg;

static uint32_t CAN_BaudrateLast = 1000;
static uint8_t CAN_NodeIdLast = 0x00;

extern osMessageQId CANMsg_QueueHandle;
extern MotorControl_TypeDef MotorControl;
extern MotorLimit_TypeDef MotorLimit;
extern FOC_TypeDef FOC;
extern Encoder_TypeDef OnBoard_Encoder,External_Encoder;

/*Wire IDs are assigned by the user-guide parameter order; each even ID writes
  a value and the following odd ID reads it. Keep this list in that order.*/
static const uint16_t CAN_VectorLinkParamIds[] =
{
	VL_PARAM_MODE, VL_PARAM_MOTOR_CONTROL_IS_REF,
	VL_PARAM_MOTOR_CONTROL_SPEED_REF, VL_PARAM_MOTOR_CONTROL_POS_REF,
	VL_PARAM_MOTOR_CONTROL_MOTOR_POLE_PAIRS,
	VL_PARAM_ON_BOARD_ENCODER_ENABLE, VL_PARAM_ON_BOARD_ENCODER_TYPE,
	VL_PARAM_ON_BOARD_ENCODER_SPI_BAUDRATE, VL_PARAM_ON_BOARD_ENCODER_DIR,
	VL_PARAM_ON_BOARD_ENCODER_OFFSET,
	VL_PARAM_EXTERNAL_ENCODER_ENABLE, VL_PARAM_EXTERNAL_ENCODER_TYPE,
	VL_PARAM_EXTERNAL_ENCODER_SPI_BAUDRATE, VL_PARAM_EXTERNAL_ENCODER_DIR,
	VL_PARAM_EXTERNAL_ENCODER_OFFSET,
	VL_PARAM_MOTOR_CONTROL_IS_USE_SENSORLESS,
	VL_PARAM_MOTOR_CONTROL_SL_IF_SPEED, VL_PARAM_MOTOR_CONTROL_SL_IF_LOCK,
	VL_PARAM_MOTOR_CONTROL_SL_IF_RAMP, VL_PARAM_MOTOR_CONTROL_SL_REDRAG_HYST,
	VL_PARAM_MOTOR_CONTROL_CALIB_CURRENT,
	VL_PARAM_MOTOR_LIMIT_MAX_PHASE_RESISTANCE,
	VL_PARAM_MOTOR_LIMIT_MAX_PHASE_INDUCTANCE,
	VL_PARAM_MOTOR_LIMIT_MAX_CALIB_DUTY,
	VL_PARAM_MOTOR_CONTROL_CURRENT_OUTPUT_LIMIT,
	VL_PARAM_MOTOR_LIMIT_MAX_PHASE_CURRENT,
	VL_PARAM_MOTOR_LIMIT_MIN_VBUS, VL_PARAM_MOTOR_LIMIT_MAX_VBUS,
	VL_PARAM_MOTOR_CONTROL_SPEED_OUTPUT_LIMIT,
	VL_PARAM_MOTOR_LIMIT_MAX_SPEED, VL_PARAM_MOTOR_LIMIT_MAX_TEMP,
	VL_PARAM_CANMSG_NODE_ID, VL_PARAM_CANMSG_BAUDRATE,
	VL_PARAM_MOTOR_LIMIT_CAN_HB_TIMEOUT,
	VL_PARAM_MOTOR_CONTROL_IS_USE_CURRENT_DECOUPLING,
	VL_PARAM_MOTOR_CONTROL_IS_USE_ANTICOGGING,
	VL_PARAM_MOTOR_CONTROL_IS_USE_MTPA_FW,
	VL_PARAM_MOTOR_CONTROL_FW_MAX_CURRENT, VL_PARAM_MOTOR_CONTROL_FW_MARGIN,
	VL_PARAM_MOTOR_CONTROL_FW_BW,
	VL_PARAM_MOTOR_CONTROL_ID_KP, VL_PARAM_MOTOR_CONTROL_ID_KI,
	VL_PARAM_MOTOR_CONTROL_IQ_KP, VL_PARAM_MOTOR_CONTROL_IQ_KI,
	VL_PARAM_MOTOR_CONTROL_CURRENT_BANDWIDTH,
	VL_PARAM_MOTOR_CONTROL_SPEED_KP, VL_PARAM_MOTOR_CONTROL_SPEED_KI,
	VL_PARAM_MOTOR_CONTROL_IS_USE_SPEED_RAMP,
	VL_PARAM_MOTOR_CONTROL_SPEED_ACC, VL_PARAM_MOTOR_CONTROL_SPEED_DEC,
	VL_PARAM_EXTERNAL_ENCODER_ZERO_COUNT,
	VL_PARAM_MOTOR_CONTROL_POS_KP, VL_PARAM_MOTOR_CONTROL_POS_KD,
	VL_PARAM_MOTOR_CONTROL_POS_ACC, VL_PARAM_MOTOR_CONTROL_POS_DEC
};

static bool CAN_ReadStatus(uint8_t param_id, float *value)
{
	if(value == NULL)
		return false;
	switch(param_id)
	{
		case CAN_GET_VBUS: *value = FOC.Vbus_filt; break;
		case CAN_GET_IBUS: *value = FOC.Ibus_filt; break;
		case CAN_GET_IA: *value = FOC.Ia; break;
		case CAN_GET_IB: *value = FOC.Ib; break;
		case CAN_GET_IC: *value = FOC.Ic; break;
		case CAN_GET_ID: *value = FOC.Id; break;
		case CAN_GET_IQ: *value = FOC.Iq; break;
		case CAN_GET_SPEED1_FILT: *value = OnBoard_Encoder.vel; break;
		case CAN_GET_POS1_FILT: *value = OnBoard_Encoder.pos; break;
		case CAN_GET_SPEED2_FILT: *value = External_Encoder.vel; break;
		case CAN_GET_POS2_FILT: *value = External_Encoder.pos; break;
		case CAN_GET_TEMP: *value = FOC.temp; break;
		case CAN_GET_RS: *value = MotorControl.motor_phase_resistance * 1000.0f; break;
		case CAN_GET_LD: *value = MotorControl.motor_d_inductance * 1000000.0f; break;
		case CAN_GET_LQ: *value = MotorControl.motor_q_inductance * 1000000.0f; break;
		case CAN_GET_FLUX: *value = MotorControl.motor_flux * 1000.0f; break;
		case CAN_GET_ERROR: *value = (float)Get_ErroNow(); break;
		default: return false;
	}
	return true;
}

static uint16_t CAN_StatusWritableParamId(uint8_t param_id)
{
	switch(param_id)
	{
		case CAN_SET_RS: return VL_PARAM_MOTOR_CONTROL_MOTOR_PHASE_RESISTANCE;
		case CAN_SET_LD: return VL_PARAM_MOTOR_CONTROL_MOTOR_D_INDUCTANCE;
		case CAN_SET_LQ: return VL_PARAM_MOTOR_CONTROL_MOTOR_Q_INDUCTANCE;
		case CAN_SET_FLUX: return VL_PARAM_MOTOR_CONTROL_MOTOR_FLUX;
		default: return 0U;
	}
}

static void FDCAN1_ConfigBitTiming(void)
{
	/* 170 MHz, 17 tq/bit. Divide before the 5-bit data prescaler. */
	uint32_t div = (CANMsg.baudrate <= 125U) ? 4U : (CANMsg.baudrate <= 250U ? 2U : 1U);
	hfdcan1.Init.ClockDivider = (div == 4U) ? FDCAN_CLOCK_DIV4 :
	                            (div == 2U) ? FDCAN_CLOCK_DIV2 : FDCAN_CLOCK_DIV1;
	hfdcan1.Init.DataPrescaler = 10000U / (CANMsg.baudrate * div);
	hfdcan1.Init.NominalPrescaler = (CANMsg.baudrate > 1000U) ? 10U : hfdcan1.Init.DataPrescaler;
}

static void FDCAN1_ConfigFilter(void)
{
	FDCAN_FilterTypeDef FDCAN_Filter;
	
	FDCAN_Filter.IdType 		= FDCAN_STANDARD_ID;
	FDCAN_Filter.FilterIndex 	= 0;
	FDCAN_Filter.FilterType		= FDCAN_FILTER_RANGE;
	FDCAN_Filter.FilterConfig	= FDCAN_FILTER_TO_RXFIFO0;

	FDCAN_Filter.FilterID1 = (((uint32_t)CANMsg.node_id) << 8);
	FDCAN_Filter.FilterID2 = FDCAN_Filter.FilterID1 + CAN_GET_ERROR;

	if(HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN_Filter) != HAL_OK)
	{
		Error_Handler();
	}
	
	if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK)
	{
		Error_Handler();
	}
}

static void FDCAN1_StartWithNotification(void)
{
	if(HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
	{
		Error_Handler();
	}
	
	if(HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
	* @brief  FDCAN1 Filter Init  
			  Stdandard ID, Range Mode 
 **/
void FDCAN1_Param_Init(void)
{
	/* Parameter defaults/Flash are loaded before Board_Init reaches this point. */
	if(CANMsg.baudrate < 100U || CANMsg.baudrate > 5000U)
		CANMsg.baudrate = 1000U;
	FDCAN1_ConfigBitTiming();
	if(HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
		Error_Handler();
	FDCAN1_ConfigFilter();
	FDCAN1_StartWithNotification();
	CAN_BaudrateLast = CANMsg.baudrate;
	CAN_NodeIdLast = CANMsg.node_id;
}

/**
	* @brief  Handle CAN heartbeat disconnect protection
 **/
void CAN_DisConnect_Handle(void)
{
	if((hfdcan1.Instance->PSR & FDCAN_PSR_BO) && (hfdcan1.Instance->CCCR & FDCAN_CCCR_INIT))
		CLEAR_BIT(hfdcan1.Instance->CCCR, FDCAN_CCCR_INIT);

	CANMsg.can_hb_en = MotorLimit.can_hb_timeout != 0U &&
		(MotorControl.ModeNow == Current_Mode || MotorControl.ModeNow == Speed_Mode ||
		 MotorControl.ModeNow == Position_Mode);
	if(!CANMsg.can_hb_en)
	{
		CANMsg.can_hb_count = 0U;
		CANMsg.can_rx_en = false;
	}
	else if(CANMsg.can_rx_en && ++CANMsg.can_hb_count >= MotorLimit.can_hb_timeout)
		Set_ErrorNow(CAN_DisConnect);
}

void CAN_ParamChange(void)
{
	if(CAN_BaudrateLast != CANMsg.baudrate || CAN_NodeIdLast != CANMsg.node_id)
	{
		if(HAL_FDCAN_Stop(&hfdcan1) != HAL_OK)
			Error_Handler();
		FDCAN1_Param_Init();
	}
}

/**
	* @brief  Handle received CAN message
			  update motor control paramters
    * @param  param_id: CAN parameter id 
    * @param  data: CAN parameter data
 **/
void CAN_ReceiveMessage_Update(CAN_PARAM_ID param_id, float data)
{
	uint8_t wire_id = (uint8_t)param_id;
	float value;
	VL_Status_TypeDef status;

	if(wire_id < CAN_SET_VBUS)
	{
		uint16_t param = CAN_VectorLinkParamIds[wire_id >> 1];
		if((wire_id & 1U) != 0U)
		{
			status = VectorLink_ReadParameter(param, &value);
			if(status == VL_STATUS_OK)
				CAN_SendMessage_Update(param_id, value);
			return;
		}
		if(VectorLink_WriteParameter(param, data) != VL_STATUS_OK)
			return;
		if(wire_id == CAN_SET_CURRENT)
			ModeSwitch_Handle(Current_Mode);
		else if(wire_id == CAN_SET_SPEED)
			ModeSwitch_Handle(Speed_Mode);
		else if(wire_id == CAN_SET_POS)
			ModeSwitch_Handle(Position_Mode);
		if(VectorLink_ReadParameter(param, &value) == VL_STATUS_OK)
			CAN_SendMessage_Update((CAN_PARAM_ID)(wire_id + 1U), value);
		return;
	}
	if(wire_id <= CAN_GET_ERROR)
	{
		uint16_t status_param_id;
		if((wire_id & 1U) != 0U)
		{
			if(CAN_ReadStatus(wire_id, &value))
				CAN_SendMessage_Update(param_id, value);
			return;
		}
		status_param_id = CAN_StatusWritableParamId(wire_id);
		if(status_param_id != 0U &&
		   VectorLink_WriteParameter(status_param_id, data) == VL_STATUS_OK &&
		   VectorLink_ReadParameter(status_param_id, &value) == VL_STATUS_OK)
			CAN_SendMessage_Update((CAN_PARAM_ID)(wire_id + 1U), value);
	}
}

/**
	* @brief  Update CAN transmit message data
	* @param  param_id: CAN parameter id
	* @param  data: CAN transmit data
 **/
void CAN_SendMessage_Update(CAN_PARAM_ID param_id, float data)
{
	CANMsg.tx_param_id = param_id;
	CANMsg.tx_data = data;
	
	uint32_t tx_data_u32;
	
	tx_data_u32 = FloatToIntBit(CANMsg.tx_data);
	
	CANMsg.tx_data_u8[0] = tx_data_u32 >> 24;
	CANMsg.tx_data_u8[1] = tx_data_u32 >> 16;
	CANMsg.tx_data_u8[2] = tx_data_u32 >> 8;
	CANMsg.tx_data_u8[3] = tx_data_u32;
	
	CANMsg.can_tx_en = true;
}

/**
	* @brief  CAN Rx interrupt Handle  
			  extract param id and data from mail box
 **/
void CANRxIRQHandler(void)
{
	FDCAN_RxHeaderTypeDef FDCAN_RxHeader;
	CANRx_Msg_TypeDef rx_msg = {0};
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	uint8_t rx_data[64];
	
	if(HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &FDCAN_RxHeader, rx_data) != HAL_OK)
	{
		return;
	}

	if(FDCAN_RxHeader.RxFrameType != FDCAN_DATA_FRAME)
		return;

	rx_msg.can_id = FDCAN_RxHeader.Identifier;
	if((rx_msg.can_id & 1U) != 0U)
	{
		/* Reads accept an empty frame or four ignored bytes. */
		if(FDCAN_RxHeader.DataLength != FDCAN_DLC_BYTES_0 &&
		   FDCAN_RxHeader.DataLength != FDCAN_DLC_BYTES_4)
			return;
	}
	else
	{
		if(FDCAN_RxHeader.DataLength != FDCAN_DLC_BYTES_4)
			return;
		memcpy(rx_msg.can_data, rx_data, sizeof(rx_msg.can_data));
	}
	
	xQueueSendFromISR(CANMsg_QueueHandle, &rx_msg, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
	* @brief  CAN Tx function   
			  standard ID, DLC length 4
 **/
void CAN_SendMessage(void)
{
	FDCAN_TxHeaderTypeDef FDCAN_TxHeader = {0};
	CANRx_Msg_TypeDef rx_msg;
	uint8_t node_id;
	uint8_t param_id;
	uint32_t u32_data = 0;
	uint8_t send_num = 0;
	
	xQueueReceive(CANMsg_QueueHandle, &rx_msg, portMAX_DELAY);

	/*high 3 bits*/
	node_id  = rx_msg.can_id >> 8;
	/*low 8 bits*/
	param_id = rx_msg.can_id & 0x0FF;

	/*node id matches*/
	if(node_id != CANMsg.node_id)
	{
		return;
	}

	CANMsg.can_rx_en = true;
	CANMsg.can_hb_count = 0;

	/*clear error if CAN receiver resumed*/
	if(MotorControl.ErrorNow == CAN_DisConnect)
		ModeSwitch_Handle(Clear_Error);

	memcpy(CANMsg.rx_data_u8, rx_msg.can_data, sizeof(CANMsg.rx_data_u8));

	u32_data |= ((uint32_t)CANMsg.rx_data_u8[0]) << 24;
	u32_data |= ((uint32_t)CANMsg.rx_data_u8[1]) << 16;
	u32_data |= ((uint32_t)CANMsg.rx_data_u8[2]) << 8;
	u32_data |= (uint32_t)CANMsg.rx_data_u8[3];

	CANMsg.rx_param_id = (CAN_PARAM_ID)param_id;
	CANMsg.rx_data     = IntBitToFloat(u32_data);

	CAN_ReceiveMessage_Update(CANMsg.rx_param_id, CANMsg.rx_data);

	if(CANMsg.can_tx_en == false)
		return;

	FDCAN_TxHeader.IdType				 = FDCAN_STANDARD_ID;
	FDCAN_TxHeader.Identifier			 = CANMsg.node_id << 8 | CANMsg.tx_param_id;
	FDCAN_TxHeader.FDFormat				 = FDCAN_FD_CAN;
	FDCAN_TxHeader.DataLength            = FDCAN_DLC_BYTES_4;
	FDCAN_TxHeader.ErrorStateIndicator   = FDCAN_ESI_ACTIVE;
	FDCAN_TxHeader.TxFrameType			 = FDCAN_DATA_FRAME;
	FDCAN_TxHeader.BitRateSwitch		 = FDCAN_BRS_ON;
	FDCAN_TxHeader.TxEventFifoControl	 = FDCAN_NO_TX_EVENTS;
	
	while(HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &FDCAN_TxHeader, CANMsg.tx_data_u8))
	{
		/* blocked*/
		if(++send_num == 5)
			break;
	}

	CANMsg.can_tx_en = false;
	
}
