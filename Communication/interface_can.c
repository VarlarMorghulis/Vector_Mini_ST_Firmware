#include "interface_can.h"

#include <string.h>

#include "cmsis_os.h"
#include "queue.h"
#include "fdcan.h"
#include "utils.h"
#include "foc_algorithm.h"
#include "foc_param.h"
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
extern ModeNow_TypeDef ModeLast;
extern FOC_TypeDef FOC;
extern Encoder_TypeDef OnBoard_Encoder,External_Encoder;
extern InterfaceParam_TypeDef InterfaceParam;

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
	VL_PARAM_MOTOR_CONTROL_IS_USE_MTPA_FW,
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
		case 0x67U: *value = FOC.Vbus_filt; break;
		case 0x69U: *value = FOC.Ibus_filt; break;
		case 0x6BU: *value = FOC.Ia; break;
		case 0x6DU: *value = FOC.Ib; break;
		case 0x6FU: *value = FOC.Ic; break;
		case 0x71U: *value = FOC.Id; break;
		case 0x73U: *value = FOC.Iq; break;
		case 0x75U: *value = OnBoard_Encoder.vel; break;
		case 0x77U: *value = OnBoard_Encoder.pos; break;
		case 0x79U: *value = External_Encoder.vel; break;
		case 0x7BU: *value = External_Encoder.pos; break;
		case 0x7DU: *value = FOC.temp; break;
		case 0x7FU: *value = MotorControl.motor_phase_resistance * 1000.0f; break;
		case 0x81U: *value = MotorControl.motor_d_inductance * 1000000.0f; break;
		case 0x83U: *value = MotorControl.motor_q_inductance * 1000000.0f; break;
		case 0x85U: *value = MotorControl.motor_flux * 1000.0f; break;
		case 0x87U: *value = (float)Get_ErroNow(); break;
		default: return false;
	}
	return true;
}

static uint16_t CAN_StatusWritableParamId(uint8_t param_id)
{
	switch(param_id)
	{
		case 0x7EU: return VL_PARAM_MOTOR_CONTROL_MOTOR_PHASE_RESISTANCE;
		case 0x80U: return VL_PARAM_MOTOR_CONTROL_MOTOR_D_INDUCTANCE;
		case 0x82U: return VL_PARAM_MOTOR_CONTROL_MOTOR_Q_INDUCTANCE;
		case 0x84U: return VL_PARAM_MOTOR_CONTROL_MOTOR_FLUX;
		default: return 0U;
	}
}

static void FDCAN1_ConfigBitTiming(void)
{
	if(CANMsg.baudrate <= 1000)
	{
		hfdcan1.Init.DataPrescaler = 10000 / CANMsg.baudrate;
		hfdcan1.Init.NominalPrescaler = 10000 / CANMsg.baudrate;
	}
	else
	{
		hfdcan1.Init.DataPrescaler = 10000 / CANMsg.baudrate;
		hfdcan1.Init.NominalPrescaler = 10;
	}
}

static void FDCAN1_ConfigFilter(void)
{
	FDCAN_FilterTypeDef FDCAN_Filter;
	
	FDCAN_Filter.IdType 		= FDCAN_STANDARD_ID;
	FDCAN_Filter.FilterIndex 	= 0;
	FDCAN_Filter.FilterType		= FDCAN_FILTER_RANGE;
	FDCAN_Filter.FilterConfig	= FDCAN_FILTER_TO_RXFIFO0;

	FDCAN_Filter.FilterID1 = (((uint32_t)CANMsg.node_id) << 8);
	FDCAN_Filter.FilterID2 = (((uint32_t)CANMsg.node_id) << 8) + 0xFF;

	if(HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN_Filter) != HAL_OK)
	{
		Error_Handler();
	}
	
	if(HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) != HAL_OK)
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
	if(MotorLimit.can_hb_timeout != 0)
	{
		if(MotorControl.ModeNow  == Current_Mode || 
		   MotorControl.ModeNow  == Speed_Mode   || 
		   MotorControl.ModeNow  == Position_Mode  )
		{
			CANMsg.can_hb_en = true;
		}
	}
	else
	{
		CANMsg.can_hb_en = false;
	}
		
	if(CANMsg.can_rx_en == true && CANMsg.can_hb_en == true)
	{
		/*timeout protect*/
		if(++ CANMsg.can_hb_count >= MotorLimit.can_hb_timeout)
		{
			Set_ErrorNow(CAN_DisConnect);
		}
	}
}

/**
	* @brief  Set encoder state from CAN parameter value
	* @param  data: encoded encoder state value
 **/
void CAN_SetEncoderState(int data)
{
	int enc1_type,enc1_enable,enc2_type,enc2_enable;

	enc2_enable = data % 10;
	data /= 10;
	enc2_type = data % 10;
	data /= 10;
	enc1_enable = data % 10;
	data /= 10;
	enc1_type = data % 10;
	
	if(enc1_type == 0)
		OnBoard_Encoder.type = TLE5012B;
	
	if(enc1_enable == 0)
		OnBoard_Encoder.enable = ENCODER_DISABLE;
	else if(enc1_enable == 1)
		OnBoard_Encoder.enable = ENCODER_ENABLE;
	
	if(enc2_type == 0)
		External_Encoder.type = TLE5012B;
	else if(enc2_type == 1)
		External_Encoder.type = MT6816;
	else if(enc2_type == 2)
		External_Encoder.type = MT6701;
	
	if(enc2_enable == 0)
		External_Encoder.enable = ENCODER_DISABLE;
	else if(enc2_enable == 1)
		External_Encoder.enable = ENCODER_ENABLE;

	Encoder_SyncPosErrorWindow(&MotorControl, &OnBoard_Encoder, &External_Encoder);
}

/**
	* @brief  Reconfigure CAN when baudrate or node id setting changes
 **/
void CAN_ParamChange(void)
{
	if(CAN_BaudrateLast != CANMsg.baudrate || CAN_NodeIdLast != CANMsg.node_id)
    {
		if (HAL_FDCAN_Stop(&hfdcan1) != HAL_OK)
		{
			Error_Handler();
		}
		
		FDCAN1_ConfigBitTiming();

		if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
		{
			Error_Handler();
		}

		FDCAN1_ConfigFilter();
		FDCAN1_StartWithNotification();
	}
	
	CAN_BaudrateLast = CANMsg.baudrate;
	CAN_NodeIdLast = CANMsg.node_id;
}

/**
	* @brief  Get encoded encoder state
	* @retval encoded encoder state value
 **/
int CAN_GetEncoderState(void)
{
	int encoder_state = 0;
	
	encoder_state += (int)External_Encoder.enable;
	encoder_state += 10 * (int)External_Encoder.type;
	encoder_state += 100 * (int)OnBoard_Encoder.enable;
	encoder_state += 1000 * (int)OnBoard_Encoder.type;
	
	return encoder_state;
}

/**
	* @brief  Handle received CAN message
			  update motor control paramters
    * @param  param_id: CAN parameter id 
    * @param  data: CAN parameter data
 **/
void CAN_ReceiveMessage_Update(CAN_PARAM_ID param_id, float data)
{
	int data_int = (int)data;
	uint8_t wire_id = (uint8_t)param_id;
	float value;
	VL_Status_TypeDef status;

	if(wire_id < 0x66U)
	{
		uint8_t index = (uint8_t)(wire_id >> 1);
		if(index >= (sizeof(CAN_VectorLinkParamIds) / sizeof(CAN_VectorLinkParamIds[0])))
			return;
		if((wire_id & 1U) != 0U)
		{
			status = VectorLink_ReadParameter(CAN_VectorLinkParamIds[index], &value);
			if(status == VL_STATUS_OK)
				CAN_SendMessage_Update(param_id, value);
			return;
		}
		if(index == 1U)
			ModeSwitch_Handle(Current_Mode);
		else if(index == 2U)
			ModeSwitch_Handle(Speed_Mode);
		else if(index == 3U)
			ModeSwitch_Handle(Position_Mode);
		status = VectorLink_WriteParameter(CAN_VectorLinkParamIds[index], data);
		if(status == VL_STATUS_OK && VectorLink_ReadParameter(CAN_VectorLinkParamIds[index], &value) == VL_STATUS_OK)
			CAN_SendMessage_Update((CAN_PARAM_ID)(wire_id + 1U), value);
		return;
	}
	if(wire_id < 0x88U)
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
		return;
	}
	
	switch(param_id)
	{
		/*setting parameters*/
		case CAN_SET_MODE:
			if(data_int >=0 && data_int <= (int)MODE_NUM)
				ModeSwitch_Handle((ModeNow_TypeDef)data_int);
		break;
		case CAN_GET_MODE:
			CAN_SendMessage_Update(CAN_GET_MODE, (float)MotorControl.ModeNow);
		break;
		
		case CAN_SET_CURRENT:
			ModeSwitch_Handle(Current_Mode);
			if(fast_abs(data) <= MotorLimit.max_phase_current)
				MotorControl.is_ref = data;
		break;
		case CAN_GET_CURRENT_SET:
			CAN_SendMessage_Update(CAN_GET_CURRENT_SET, MotorControl.iq_ref);
		break;
				
		case CAN_SET_SPEED:
			ModeSwitch_Handle(Speed_Mode);
			if(fast_abs(data) <= MotorLimit.max_speed * ONE_BY_2PI)
				MotorControl.speed_ref = data * _2PI;
		break;
		case CAN_GET_SPEED_SET:
			CAN_SendMessage_Update(CAN_GET_SPEED_SET, MotorControl.speed_ref * ONE_BY_2PI);
		break;
		
		case CAN_SET_POS:
			ModeSwitch_Handle(Position_Mode);
			MotorControl.pos_ref  = data * _2PI;
		break;
		case CAN_GET_POS_SET:
			CAN_SendMessage_Update(CAN_GET_POS_SET, MotorControl.pos_ref * ONE_BY_2PI);
		break;
		
		
		/*user parameters*/
		case CAN_SET_NODE_ID:
			if(data_int >= 0 && data_int <= 7)
				CANMsg.node_id = data;
		break;
		case CAN_GET_NODE_ID:
			CAN_SendMessage_Update(CAN_GET_NODE_ID, (float)CANMsg.node_id);
		break;
			
		case CAN_SET_POLEPARIS:
			if(data_int >= 2 && data_int <= 30)
				MotorControl.motor_pole_pairs = data;
		break;
		case CAN_GET_POLEPARIS:
			CAN_SendMessage_Update(CAN_GET_POLEPARIS, (float)MotorControl.motor_pole_pairs);
		break;
			
		case CAN_SET_ENCODER_STATE:
			if(MotorControl.ModeNow != Current_Mode && 
			   MotorControl.ModeNow != Speed_Mode   && 
			   MotorControl.ModeNow != Speed_Mode     )
			{
				CAN_SetEncoderState(data_int);
			}
		break;
		case CAN_GET_ENCODER_STATE: 
			CAN_SendMessage_Update(CAN_GET_ENCODER_STATE, (float)CAN_GetEncoderState());
		break;

		case CAN_SET_CURRENT_CAL:
			if(data >= 0.0f && data <= 30.0f)
				MotorControl.calib_current = data;
		break;
		case CAN_GET_CURRENT_CAL:
			CAN_SendMessage_Update(CAN_GET_CURRENT_CAL, MotorControl.calib_current);
		break;
		
		case CAN_SET_CURRENT_LIMIT:
			if(data >= 0.1f && data <= 40.0f)
				MotorControl.current_output_limit = data;
		break;
		case CAN_GET_CURRENT_LIMIT:
			CAN_SendMessage_Update(CAN_GET_CURRENT_LIMIT, MotorControl.current_output_limit);
		break;
		
		case CAN_SET_SPEED_LIMIT:
			if(data >=0.0f && data <= 400.0f)
				MotorControl.speed_output_limit = data * _2PI;
		break;
		case CAN_GET_SPEED_LIMIT:
			CAN_SendMessage_Update(CAN_GET_SPEED_LIMIT, MotorControl.speed_output_limit * ONE_BY_2PI);
		break;
			
		case CAN_SET_SPEED_ACC:
			if(data >= 0.0f && data <= 1000.0f)
				MotorControl.speed_Acc = data * _2PI;
		break;
		case CAN_GET_SPEED_ACC:
			CAN_SendMessage_Update(CAN_GET_SPEED_ACC, MotorControl.speed_Acc * ONE_BY_2PI);
		break;
		
		case CAN_SET_SPEED_DEC:
			if(data >= 0.0f && data <= 1000.0f)
				MotorControl.speed_Dec = data * _2PI;
		break;
		case CAN_GET_SPEED_DEC:
			CAN_SendMessage_Update(CAN_GET_SPEED_DEC, MotorControl.speed_Dec * ONE_BY_2PI);
		break;
		
		case CAN_SET_SPEED_KP:
			if(data >= 0.01f && data <= 2.0f)
				MotorControl.speed_Kp = data;
		break;
		case CAN_GET_SPEED_KP:
			CAN_SendMessage_Update(CAN_GET_SPEED_KP, MotorControl.speed_Kp);
		break;
		
		case CAN_SET_SPEED_KI:
			if(data >= 0.0f && data <= 2.0f)
				MotorControl.speed_Ki = data;
		break;
		case CAN_GET_SPEED_KI:
			CAN_SendMessage_Update(CAN_GET_SPEED_KI, MotorControl.speed_Ki);
		break;
		
		case CAN_SET_POS_ACC:
			if(data >= 0.0f && data <= 200.0f)
				MotorControl.pos_Acc = data * _2PI;
		break;
		case CAN_GET_POS_ACC:
			CAN_SendMessage_Update(CAN_GET_POS_ACC, MotorControl.pos_Acc * ONE_BY_2PI);
		break;
		
		case CAN_SET_POS_DEC:
			if(data >= 0.0f && data <= 200.0f)
				MotorControl.pos_Dec = data * _2PI;		
		break;
		case CAN_GET_POS_DEC:
			CAN_SendMessage_Update(CAN_GET_POS_DEC, MotorControl.pos_Dec * ONE_BY_2PI);	
		break;
		
		case CAN_SET_POS_MAXSPEED:
			if(data >= 0.0f && data <= MotorLimit.max_speed * ONE_BY_2PI)
				MotorControl.speed_output_limit = data * _2PI;			
		break;
		case CAN_GET_POS_MAXSPEED:
			CAN_SendMessage_Update(CAN_GET_POS_MAXSPEED, MotorControl.speed_output_limit * ONE_BY_2PI);		
		break;
		
		case CAN_SET_POS_KP:
			if(data >= 0.01f && data <= 1.0f)
				MotorControl.pos_Kp = data;
		break;
		case CAN_GET_POS_KP:
			CAN_SendMessage_Update(CAN_GET_POS_KP, MotorControl.pos_Kp);
		break;

		case CAN_SET_POS_KD:
			if(data >= 0.0f && data <= 1.0f)
				MotorControl.pos_Kd = data;
		break;
		case CAN_GET_POS_KD:
			CAN_SendMessage_Update(CAN_GET_POS_KD, MotorControl.pos_Kd);
		break;
		
		case CAN_SET_COGGING:
//			if(data_int == 0)
//				MotorControl.isUseAnticogging = false;
//			else if(data_int == 1)
//				MotorControl.isUseAnticogging = true;
		break;
		case CAN_GET_COGGING:
//			CAN_SendMessage_Update(CAN_GET_COGGING, (float)MotorControl.isUseAnticogging);
		break;
	
		case CAN_SET_CAN_BR:
			if(data_int == 100 || data_int == 125  || data_int == 200  || data_int == 250  || data_int == 500 ||
			   data_int ==1000 || data_int == 2000 || data_int == 2500 || data_int == 5000)
				CANMsg.baudrate = data_int;
		break;
		case CAN_GET_CAN_BR:
			CAN_SendMessage_Update(CAN_GET_CAN_HB, (float)CANMsg.baudrate);
		break;
		
		case CAN_SET_CAN_HB:
			if((data_int >= 500 && data <= 1000) || data_int == 0)
				MotorLimit.can_hb_timeout = data_int;
		break;
		case CAN_GET_CAN_HB:
			CAN_SendMessage_Update(CAN_GET_CAN_HB, (float)MotorLimit.can_hb_timeout);
		break;
		
		/*state parameters*/
		case CAN_GET_VBUS:
			CAN_SendMessage_Update(CAN_GET_VBUS, FOC.Vbus_filt);
		break;
		
		case CAN_GET_IBUS:
			CAN_SendMessage_Update(CAN_GET_IBUS, FOC.Ibus_filt);
		break;
		
		case CAN_GET_IA:
			CAN_SendMessage_Update(CAN_GET_IA, FOC.Ia);
		break;
		
		case CAN_GET_IB:
			CAN_SendMessage_Update(CAN_GET_IB, FOC.Ib);
		break;
		
		case CAN_GET_IC:
			CAN_SendMessage_Update(CAN_GET_IC, FOC.Ic);
		break;
		
		case CAN_GET_ID:
			CAN_SendMessage_Update(CAN_GET_ID, FOC.Id);
		break;
		
		case CAN_GET_IQ:
			CAN_SendMessage_Update(CAN_GET_IQ, FOC.Iq);
		break;
		
		case CAN_GET_SPEED1_FILT:
			CAN_SendMessage_Update(CAN_GET_SPEED1_FILT, OnBoard_Encoder.vel);
		break;
		
		case CAN_GET_POS1_FILT:
			CAN_SendMessage_Update(CAN_GET_POS1_FILT, OnBoard_Encoder.pos);
		break;

		case CAN_GET_SPEED2_FILT:
			CAN_SendMessage_Update(CAN_GET_SPEED2_FILT, External_Encoder.vel);
		break;
		
		case CAN_GET_POS2_FILT:
			CAN_SendMessage_Update(CAN_GET_POS2_FILT, External_Encoder.pos);
		break;
		
		case CAN_GET_TEMP:
			CAN_SendMessage_Update(CAN_GET_TEMP, FOC.temp);
		break;

		case CAN_GET_RS:
			CAN_SendMessage_Update(CAN_GET_RS, MotorControl.motor_phase_resistance);
		break;

		case CAN_GET_LD:
			CAN_SendMessage_Update(CAN_GET_LD, MotorControl.motor_d_inductance);
		break;

		case CAN_GET_LQ:
			CAN_SendMessage_Update(CAN_GET_LQ, MotorControl.motor_q_inductance);
		break;

		case CAN_GET_FLUX:
			CAN_SendMessage_Update(CAN_GET_FLUX, MotorControl.motor_flux);
		break;		
		
		case CAN_GET_ERROR:
			CAN_SendMessage_Update(CAN_GET_ERROR, (float)MotorControl.ErrorNow);
		break;
		
		default:break;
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
	CANRx_Msg_TypeDef rx_msg;
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	uint8_t rx_data[8] = {0};
	
	if(HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &FDCAN_RxHeader, rx_data) != HAL_OK)
	{
		return;
	}

	rx_msg.can_id = FDCAN_RxHeader.Identifier;
	memcpy(rx_msg.can_data, rx_data, sizeof(rx_msg.can_data));
	
	xQueueSendFromISR(CANMsg_QueueHandle, &rx_msg, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
	* @brief  CAN Tx function   
			  use ExtId, DLC length 4
 **/
void CAN_SendMessage(void)
{
	FDCAN_TxHeaderTypeDef FDCAN_TxHeader;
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
		Set_ErrorNow(No_Error);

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
	FDCAN_TxHeader.DataLength			 = 4;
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
