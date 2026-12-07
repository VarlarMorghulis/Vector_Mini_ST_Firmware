#include "interface_usb.h"

#include "protocol.h"
#include "usbd_cdc_if.h"
#include "cmsis_os.h"
#include "task.h"
#include "stream_buffer.h"
#include "queue.h"
#include "data_type.h"
#include "encoder.h"
#include "foc_algorithm.h"
#include "foc_errhandle.h"
#include "foc_sweep.h"
#include "hw_conf.h"
#include "utils.h"
#include <math.h>
#include <string.h>

#define USB_TX_MESSAGE_TIMEOUT_MS     20U
#define USB_RX_TASK_BUFFER_LEN        128U
#define USB_APP_ACTIVE_HOLD_MS        3000U
#define USB_STREAM_MAX_CHANNELS       8U
#define USB_STREAM_PERIOD_US          1000U
#define USB_STREAM_CAPTURE_DIVIDER    20U
#define USB_STREAM_RING_CAPACITY      16U
#define USB_SWEEP_RING_CAPACITY       16U

typedef struct
{
	uint8_t  idx;
	uint8_t  mode;
	uint16_t total;
	float    freq_hz;
	float    re;
	float    im;
	float    amp;
}USBSweepPoint_TypeDef;

#define VL_SOF0                       0xA5U
#define VL_SOF1                       0x5AU
#define VL_HEADER_FIELD               0x18U
#define VL_TYPE_ACK                   0x00U
#define VL_TYPE_PARAM                 0x10U
#define VL_TYPE_STREAM_CFG            0x20U
#define VL_TYPE_STREAM_DATA           0x30U
#define VL_TYPE_EVENT                 0x40U
#define VL_FLAG_IS_RESP               0x04U
#define VL_FLAG_ERROR                 0x02U
#define VL_OP_STREAM_START            0x10U
#define VL_OP_STREAM_STOP             0x11U
#define VL_OP_STREAM_CFG_RESP         0x12U
#define VL_OP_STREAM_QUERY            0x13U
#define VL_OP_STREAM_DATA             0x20U
#define VL_OP_STATUS_EVENT            0x30U

#define VL_CH_CURRENT_REF             0x0002U
#define VL_CH_SPEED_REF               0x0004U
#define VL_CH_POSITION_REF            0x0006U
#define VL_CH_VBUS                    0x002CU
#define VL_CH_IA                      0x0030U
#define VL_CH_IB                      0x0032U
#define VL_CH_IC                      0x0034U
#define VL_CH_ID                      0x0036U
#define VL_CH_IQ                      0x0038U
#define VL_CH_SPEED_ONBOARD           0x003AU
#define VL_CH_POS_M_ONBOARD           0x003CU
#define VL_CH_SPEED_EXTERNAL          0x003EU
#define VL_CH_POS_M_EXTERNAL          0x0040U
#define VL_CH_TEMPERATURE             0x0042U
#define VL_CH_POS_E_ONBOARD           0x005CU
#define VL_CH_POS_E_EXTERNAL          0x005EU
#define VL_CH_SPEED_SENSORLESS        0x0060U
#define VL_CH_POS_E_SENSORLESS        0x0062U

static uint8_t VL_BootSeq;
static uint8_t VL_BootOp;
static volatile bool USB_ControlLineDtr;
static volatile bool USB_HostSessionActive;
static volatile bool USB_MotorDisableRequested;
static volatile uint32_t USB_LastActivityTick;
static volatile bool USB_StreamActive;
static volatile bool USB_StreamFlushPending;
static volatile uint8_t USB_StreamCaptureCount;
static volatile uint16_t USB_StreamSampleId;
static volatile uint32_t USB_StreamTimestampUs;
static uint8_t USB_StreamChannelCount;
static uint16_t USB_StreamChannelIds[USB_STREAM_MAX_CHANNELS];
static USBStreamSnapshot_TypeDef USB_StreamRing[USB_STREAM_RING_CAPACITY];
static volatile uint8_t USB_StreamRingRead;
static volatile uint8_t USB_StreamRingWrite;

static USBSweepPoint_TypeDef USB_SweepRing[USB_SWEEP_RING_CAPACITY];
static volatile uint8_t USB_SweepRingRead;
static volatile uint8_t USB_SweepRingWrite;
static volatile bool USB_SweepDonePending;
static volatile uint8_t USB_SweepDoneReason;
static volatile uint8_t USB_SweepDoneReported;
static volatile uint8_t USB_SweepFlags;

extern osMessageQId USB_TxEvent_QueueHandle;
extern osSemaphoreId USB_TxDone_SemaphoreHandle;
extern osMessageQId USB_ControlTxQueueHandle;
extern StreamBufferHandle_t USB_RxStreamBufferHandle;
extern osThreadId USB_SafetyHandle;
extern MotorControl_TypeDef MotorControl;
extern FOC_TypeDef FOC;
extern Encoder_TypeDef OnBoard_Encoder;
extern Encoder_TypeDef External_Encoder;

static uint16_t USB_ReadU16(const uint8_t *data)
{
	return (uint16_t)data[0] | ((uint16_t)data[1] << 8);
}

static void USB_StreamRingReset(void)
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	USB_StreamRingRead = USB_StreamRingWrite;
	__DMB();
	if(primask == 0U)
		__enable_irq();
}

static bool USB_StreamRingPushFromIRQ(const USBStreamSnapshot_TypeDef *snapshot)
{
	uint8_t write_index = USB_StreamRingWrite;
	uint8_t next_index = (uint8_t)((write_index + 1U) % USB_STREAM_RING_CAPACITY);

	if(next_index == USB_StreamRingRead)
		return false;
	USB_StreamRing[write_index] = *snapshot;
	__DMB();
	USB_StreamRingWrite = next_index;
	return true;
}

static bool USB_StreamRingPop(USBStreamSnapshot_TypeDef *snapshot)
{
	uint8_t read_index = USB_StreamRingRead;

	if(read_index == USB_StreamRingWrite)
		return false;
	*snapshot = USB_StreamRing[read_index];
	__DMB();
	USB_StreamRingRead = (uint8_t)((read_index + 1U) % USB_STREAM_RING_CAPACITY);
	return true;
}

static void USB_SweepRingReset(void)
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	USB_SweepRingRead = USB_SweepRingWrite;
	USB_SweepDonePending = false;
	__DMB();
	if(primask == 0U)
		__enable_irq();
}

static bool USB_SweepRingPushFromIRQ(const USBSweepPoint_TypeDef *point)
{
	uint8_t write_index = USB_SweepRingWrite;
	uint8_t next_index = (uint8_t)((write_index + 1U) % USB_SWEEP_RING_CAPACITY);

	if(next_index == USB_SweepRingRead)
		return false;
	USB_SweepRing[write_index] = *point;
	__DMB();
	USB_SweepRingWrite = next_index;
	return true;
}

static bool USB_SweepRingPop(USBSweepPoint_TypeDef *point)
{
	uint8_t read_index = USB_SweepRingRead;

	if(read_index == USB_SweepRingWrite)
		return false;
	*point = USB_SweepRing[read_index];
	__DMB();
	USB_SweepRingRead = (uint8_t)((read_index + 1U) % USB_SWEEP_RING_CAPACITY);
	return true;
}

/**
	* @brief  Queue one finished sweep point. Runs in FOC ISR context, so it only
	*         copies into the ring; gain/phase are resolved by the TX task.
 **/
static void USB_SweepReportPointIRQ(uint8_t idx,
									uint8_t mode,
									uint16_t total,
									float freq_hz,
									float re,
									float im,
									float amp)
{
	USBSweepPoint_TypeDef point;

	point.idx = idx;
	point.mode = mode;
	point.total = total;
	point.freq_hz = freq_hz;
	point.re = re;
	point.im = im;
	point.amp = amp;
	(void)USB_SweepRingPushFromIRQ(&point);
}

/**
	* @brief  Record that the sweep stopped. May be called from ISR or task
	*         context; the TX task turns it into one SWEEP_DONE frame.
 **/
static void USB_SweepReportDoneIRQ(uint8_t reason, uint8_t reported)
{
	USB_SweepDoneReason = reason;
	USB_SweepDoneReported = reported;
	__DMB();
	USB_SweepDonePending = true;
}

static void USB_WriteU16(uint8_t *data, uint16_t value)
{
	data[0] = (uint8_t)(value & 0xFFU);
	data[1] = (uint8_t)(value >> 8);
}

static void USB_WriteU32(uint8_t *data, uint32_t value)
{
	data[0] = (uint8_t)(value & 0xFFU);
	data[1] = (uint8_t)((value >> 8) & 0xFFU);
	data[2] = (uint8_t)((value >> 16) & 0xFFU);
	data[3] = (uint8_t)(value >> 24);
}

static uint8_t USB_CurrentEncoderMask(void)
{
	uint8_t mask = 0U;
	if(OnBoard_Encoder.enable == ENCODER_ENABLE)
		mask |= 0x01U;
	if(External_Encoder.enable == ENCODER_ENABLE)
		mask |= 0x02U;
	return mask;
}

static bool USB_StreamChannelKnown(uint16_t id)
{
	switch(id)
	{
		case VL_CH_CURRENT_REF:
		case VL_CH_SPEED_REF:
		case VL_CH_POSITION_REF:
		case VL_CH_VBUS:
		case VL_CH_IA:
		case VL_CH_IB:
		case VL_CH_IC:
		case VL_CH_ID:
		case VL_CH_IQ:
		case VL_CH_SPEED_ONBOARD:
		case VL_CH_POS_M_ONBOARD:
		case VL_CH_SPEED_EXTERNAL:
		case VL_CH_POS_M_EXTERNAL:
		case VL_CH_POS_E_ONBOARD:
		case VL_CH_POS_E_EXTERNAL:
		case VL_CH_SPEED_SENSORLESS:
		case VL_CH_POS_E_SENSORLESS:
			return true;
		default:
			return false;
	}
}

static bool USB_StreamChannelAvailable(uint16_t id, uint8_t encoder_mask)
{
	if(id == VL_CH_SPEED_ONBOARD || id == VL_CH_POS_M_ONBOARD || id == VL_CH_POS_E_ONBOARD)
		return (encoder_mask & 0x01U) != 0U;
	if(id == VL_CH_SPEED_EXTERNAL || id == VL_CH_POS_M_EXTERNAL || id == VL_CH_POS_E_EXTERNAL)
		return (encoder_mask & 0x02U) != 0U;
	return USB_StreamChannelKnown(id);
}

static float USB_StreamValue(const USBStreamSnapshot_TypeDef *snapshot, uint16_t id)
{
	switch(id)
	{
		case VL_CH_CURRENT_REF: return snapshot->current_ref;
		case VL_CH_SPEED_REF: return snapshot->speed_ref * ONE_BY_2PI;
		case VL_CH_POSITION_REF: return snapshot->position_ref * ONE_BY_2PI;
		case VL_CH_VBUS: return snapshot->vbus;
		case VL_CH_IA: return snapshot->ia;
		case VL_CH_IB: return snapshot->ib;
		case VL_CH_IC: return snapshot->ic;
		case VL_CH_ID: return snapshot->id;
		case VL_CH_IQ: return snapshot->iq;
		case VL_CH_SPEED_ONBOARD: return snapshot->speed_onboard * ONE_BY_2PI;
		case VL_CH_POS_M_ONBOARD: return snapshot->pos_m_onboard * ONE_BY_2PI;
		case VL_CH_SPEED_EXTERNAL: return snapshot->speed_external * ONE_BY_2PI;
		case VL_CH_POS_M_EXTERNAL: return snapshot->pos_m_external * ONE_BY_2PI;
		case VL_CH_POS_E_ONBOARD: return snapshot->pos_e_onboard * ONE_BY_2PI;
		case VL_CH_POS_E_EXTERNAL: return snapshot->pos_e_external * ONE_BY_2PI;
		case VL_CH_SPEED_SENSORLESS: return snapshot->speed_sensorless * ONE_BY_2PI;
		case VL_CH_POS_E_SENSORLESS: return snapshot->pos_e_sensorless * ONE_BY_2PI;
		default: return 0.0f;
	}
}

static uint16_t USB_BuildFrame(uint8_t *frame,
						uint8_t type,
						uint8_t seq,
						uint8_t op,
						uint8_t status,
						const uint8_t *payload,
						uint8_t payload_len)
{
	uint16_t crc;

	frame[0] = VL_SOF0;
	frame[1] = VL_SOF1;
	frame[2] = VL_HEADER_FIELD;
	frame[3] = type;
	frame[4] = seq;
	frame[5] = payload_len;
	frame[6] = op;
	frame[7] = status;
	if(payload_len > 0U && payload != NULL)
		memcpy(&frame[8], payload, payload_len);

	crc = VectorLink_Crc16Ccitt(&frame[2], (uint16_t)(6U + payload_len));
	frame[8U + payload_len] = (uint8_t)(crc & 0xFFU);
	frame[9U + payload_len] = (uint8_t)(crc >> 8);
	return (uint16_t)(10U + payload_len);
}

static bool USB_QueueControlFrame(const uint8_t *frame, uint16_t length)
{
	USBControlFrame_TypeDef item;

	if(USB_ControlTxQueueHandle == NULL || frame == NULL || length == 0U || length > sizeof(item.data))
		return false;

	item.length = length;
	memcpy(item.data, frame, length);
	return xQueueSend(USB_ControlTxQueueHandle, &item, 0U) == pdPASS;
}

static void USB_NotifySafetyTask(void)
{
	if(USB_SafetyHandle == NULL)
		return;

	if(__get_IPSR() != 0U)
	{
		BaseType_t xHigherPriorityTaskWoken = pdFALSE;
		vTaskNotifyGiveFromISR((TaskHandle_t)USB_SafetyHandle, &xHigherPriorityTaskWoken);
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
	else
	{
		(void)xTaskNotifyGive((TaskHandle_t)USB_SafetyHandle);
	}
}

static void USB_RequestMotorDisable(void)
{
	USB_MotorDisableRequested = true;
	__DMB();
	USB_NotifySafetyTask();
}

void USB_SetControlLineState(uint16_t control_line_state)
{
	const bool next_dtr = ((control_line_state & 0x0001U) != 0U);
	USB_ControlLineDtr = next_dtr;
	if(USB_ControlLineDtr)
	{
		USB_HostSessionActive = true;
		USB_LastActivityTick = HAL_GetTick();
	}
	else
	{
		if(USB_HostSessionActive)
			USB_RequestMotorDisable();
		USB_HostSessionActive = false;
		USB_StreamActive = false;
		USB_StreamFlushPending = true;
	}
}

void USB_NotifyDisconnected(void)
{
	if(USB_HostSessionActive || USB_ControlLineDtr)
		USB_RequestMotorDisable();
	USB_HostSessionActive = false;
	USB_ControlLineDtr = false;
	USB_LastActivityTick = 0U;
	USB_StreamActive = false;
	USB_StreamFlushPending = true;
}

static bool USB_ConsumeMotorDisableRequest(void)
{
	bool requested;
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	requested = USB_MotorDisableRequested;
	USB_MotorDisableRequested = false;
	__DMB();
	if(primask == 0U)
		__enable_irq();
	return requested;
}

void USB_DisconnectSafetyTask(void const *argument)
{
	(void)argument;

	for(;;)
	{
		if(!USB_ConsumeMotorDisableRequest())
		{
			(void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
			continue;
		}

		taskENTER_CRITICAL();
		ModeSwitch_Handle(Motor_Disable);
		if(Get_ModeNow() != Motor_Disable)
			Set_ModeNow(Motor_Disable);
		taskEXIT_CRITICAL();

		/*The link is gone, so nothing can stop the excitation any more; drop it
		  here rather than waiting for the FOC fault hook.*/
		Sweep_Abort(SWEEP_DONE_DISCONNECTED);
	}
}

bool USB_IsApplicationActive(void)
{
	uint32_t last_tick = USB_LastActivityTick;

	if(USB_ControlLineDtr)
		return true;
	if(last_tick == 0U)
		return false;
	return ((HAL_GetTick() - last_tick) < USB_APP_ACTIVE_HOLD_MS);
}

static void USB_PostTxEvent(USBTxEvent_TypeDef tx_event)
{
	if(__get_IPSR() != 0U)
	{
		BaseType_t xHigherPriorityTaskWoken = pdFALSE;
		uint32_t tx_event_value = (uint32_t)tx_event;
		(void)xQueueSendFromISR(USB_TxEvent_QueueHandle, &tx_event_value, &xHigherPriorityTaskWoken);
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
	else
	{
		(void)osMessagePut(USB_TxEvent_QueueHandle, (uint32_t)tx_event, 0);
	}
}

static bool USB_TxWrite(uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
	uint32_t elapsed_ms = 0U;
	uint8_t tx_result;

	if(buf == NULL || len == 0U)
		return true;

	while(osSemaphoreWait(USB_TxDone_SemaphoreHandle, 0) == osOK)
	{
	}

	do
	{
		tx_result = CDC_Transmit_FS(buf, len);
		if(tx_result == USBD_OK)
			return osSemaphoreWait(USB_TxDone_SemaphoreHandle, timeout_ms) == osOK;
		if(timeout_ms == 0U)
			break;
		osDelay(1);
		elapsed_ms++;
	}while(elapsed_ms < timeout_ms);

	return false;
}

static bool USB_SendVectorLinkResponse(uint8_t seq, uint8_t op, uint8_t status)
{
	uint8_t frame[10];
	uint8_t type = (status == VL_STATUS_OK) ? (VL_TYPE_ACK | VL_FLAG_IS_RESP) :
										(VL_TYPE_ACK | VL_FLAG_IS_RESP | VL_FLAG_ERROR);
	uint16_t length = USB_BuildFrame(frame, type, seq, op, status, NULL, 0U);
	return USB_TxWrite(frame, length, USB_TX_MESSAGE_TIMEOUT_MS);
}

static bool USB_SendParamValueResponse(uint8_t seq,
								 uint8_t op,
								 uint16_t param_id,
								 float value,
								 uint8_t status)
{
	uint8_t payload[6];
	uint8_t frame[16];
	uint8_t type = VL_TYPE_PARAM | VL_FLAG_IS_RESP;
	uint16_t length;

	if(status != VL_STATUS_OK)
		type |= VL_FLAG_ERROR;
	USB_WriteU16(payload, param_id);
	memcpy(&payload[2], &value, sizeof(value));
	length = USB_BuildFrame(frame, type, seq, op, status, payload, sizeof(payload));

	USB_LastActivityTick = HAL_GetTick();
	return USB_QueueControlFrame(frame, length);
}

static bool USB_SendParamStatusResponse(uint8_t seq, uint8_t op, uint8_t status)
{
	uint8_t frame[10];
	uint8_t type = VL_TYPE_PARAM | VL_FLAG_IS_RESP;
	uint16_t length;

	if(status != VL_STATUS_OK)
		type |= VL_FLAG_ERROR;
	length = USB_BuildFrame(frame, type, seq, op, status, NULL, 0U);
	USB_LastActivityTick = HAL_GetTick();
	return USB_QueueControlFrame(frame, length);
}

static bool USB_QueueStreamConfigResponse(uint8_t seq, bool accepted, uint8_t status)
{
	uint8_t payload[8U + USB_STREAM_MAX_CHANNELS * 2U];
	uint8_t frame[34];
	uint8_t type = VL_TYPE_STREAM_CFG | VL_FLAG_IS_RESP;
	uint8_t count = USB_StreamActive ? USB_StreamChannelCount : 0U;
	uint8_t payload_len = (uint8_t)(8U + 2U * count);

	if(status != VL_STATUS_OK)
		type |= VL_FLAG_ERROR;
	payload[0] = accepted ? 1U : 0U;
	payload[1] = count;
	USB_WriteU16(&payload[2], USB_STREAM_PERIOD_US);
	payload[4] = USB_CurrentEncoderMask();
	payload[5] = 0x01U;
	payload[6] = 0U;
	payload[7] = 0U;
	for(uint8_t i = 0U; i < count; i++)
		USB_WriteU16(&payload[8U + 2U * i], USB_StreamChannelIds[i]);

	uint16_t length = USB_BuildFrame(frame,
								type,
								seq,
								VL_OP_STREAM_CFG_RESP,
								status,
								payload,
								payload_len);
	return USB_QueueControlFrame(frame, length);
}

static void USB_StopStream(void)
{
	taskENTER_CRITICAL();
	USB_StreamActive = false;
	USB_StreamCaptureCount = 0U;
	taskEXIT_CRITICAL();
	USB_StreamRingReset();
}

static void USB_HandleStreamRequest(uint8_t seq,
							 uint8_t op,
							 const uint8_t *payload,
							 uint8_t payload_len)
{
	uint16_t ids[USB_STREAM_MAX_CHANNELS];
	uint8_t encoder_mask = USB_CurrentEncoderMask();
	uint8_t count;

	USB_LastActivityTick = HAL_GetTick();

	if(op == VL_OP_STREAM_QUERY)
	{
		if(payload_len != 0U)
			(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_BAD_FRAME);
		else
			(void)USB_QueueStreamConfigResponse(seq, true, VL_STATUS_OK);
		return;
	}

	if(op == VL_OP_STREAM_STOP)
	{
		if(payload_len != 0U)
		{
			(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_BAD_FRAME);
			return;
		}
		USB_StopStream();
		(void)USB_QueueStreamConfigResponse(seq, true, VL_STATUS_OK);
		return;
	}

	if(op != VL_OP_STREAM_START)
	{
		(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_UNKNOWN_OP);
		return;
	}

	if(payload == NULL || payload_len < 4U || USB_ReadU16(payload) != USB_STREAM_PERIOD_US)
	{
		(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_OUT_OF_RANGE);
		return;
	}

	count = payload[2];
	if(count == 0U || count > USB_STREAM_MAX_CHANNELS || payload_len != (uint8_t)(4U + 2U * count))
	{
		(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_OUT_OF_RANGE);
		return;
	}

	for(uint8_t i = 0U; i < count; i++)
	{
		ids[i] = USB_ReadU16(&payload[4U + 2U * i]);
		if(!USB_StreamChannelKnown(ids[i]))
		{
			(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_UNKNOWN_PARAM);
			return;
		}
		if(!USB_StreamChannelAvailable(ids[i], encoder_mask))
		{
			(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_BUSY);
			return;
		}
		for(uint8_t j = 0U; j < i; j++)
		{
			if(ids[i] == ids[j])
			{
				(void)USB_QueueStreamConfigResponse(seq, false, VL_STATUS_BAD_FRAME);
				return;
			}
		}
	}

	USB_StopStream();
	taskENTER_CRITICAL();
	USB_StreamChannelCount = count;
	for(uint8_t i = 0U; i < count; i++)
		USB_StreamChannelIds[i] = ids[i];
	USB_StreamSampleId = 0U;
	USB_StreamTimestampUs = 0U;
	USB_StreamCaptureCount = 0U;
	USB_StreamActive = true;
	taskEXIT_CRITICAL();
	(void)USB_QueueStreamConfigResponse(seq, true, VL_STATUS_OK);
}

static bool USB_QueueSweepConfigResponse(uint8_t seq, bool accepted, uint8_t status, uint8_t mode)
{
	uint8_t payload[10];
	uint8_t frame[20];
	uint8_t type = VL_TYPE_SWEEP | VL_FLAG_IS_RESP;
	uint16_t length;

	if(status != VL_STATUS_OK)
		type |= VL_FLAG_ERROR;

	payload[0] = accepted ? 1U : 0U;
	payload[1] = mode;
	payload[2] = Sweep.active ? 1U : 0U;
	payload[3] = 0U;
	USB_WriteU16(&payload[4], Sweep.point_count);
	memcpy(&payload[6], &Sweep.start_freq, sizeof(float));
	length = USB_BuildFrame(frame, type, seq, VL_OP_SWEEP_CFG_RESP, status, payload, sizeof(payload));
	return USB_QueueControlFrame(frame, length);
}

/**
	* @brief  Handle a SWEEP_START/SWEEP_STOP request from the host
	* @note   Runs in the USB receive task. The sweep configuration itself arrives
	*         through ordinary PARAM writes beforehand, mirroring how the debug
	*         page configures a mode before pressing Run.
 **/
static void USB_HandleSweepRequest(uint8_t seq,
							 uint8_t op,
							 const uint8_t *payload,
							 uint8_t payload_len)
{
	uint8_t mode;

	USB_LastActivityTick = HAL_GetTick();

	if(op == VL_OP_SWEEP_STOP)
	{
		if(payload_len != 0U)
		{
			(void)USB_QueueSweepConfigResponse(seq, false, VL_STATUS_BAD_FRAME, Sweep.mode);
			return;
		}
		Sweep_Abort(SWEEP_DONE_STOPPED);
		(void)USB_QueueSweepConfigResponse(seq, true, VL_STATUS_OK, Sweep.mode);
		return;
	}

	if(op != VL_OP_SWEEP_START || payload == NULL || payload_len != 2U)
	{
		(void)USB_QueueSweepConfigResponse(seq, false, VL_STATUS_UNKNOWN_OP, Sweep.mode);
		return;
	}

	mode = payload[0];
	if(mode == SWEEP_MODE_CURRENT)
	{
		if(MotorControl.ModeNow != Current_Mode)
		{
			(void)USB_QueueSweepConfigResponse(seq, false, VL_STATUS_BUSY, mode);
			return;
		}
		/*With MTPA/field-weakening active the dq split overwrites is_ref, so the
		  injected excitation would never reach the current loop.*/
		if(MotorControl.isUseMTPA_FW)
		{
			(void)USB_QueueSweepConfigResponse(seq, false, VL_STATUS_WRITE_DENIED, mode);
			return;
		}
	}
	else if(mode == SWEEP_MODE_SPEED)
	{
		if(MotorControl.ModeNow != Speed_Mode)
		{
			(void)USB_QueueSweepConfigResponse(seq, false, VL_STATUS_BUSY, mode);
			return;
		}
	}
	else
	{
		(void)USB_QueueSweepConfigResponse(seq, false, VL_STATUS_OUT_OF_RANGE, mode);
		return;
	}

	/*Drop stale results so the ring only ever carries the current sweep.*/
	USB_SweepRingReset();
	USB_SweepFlags = payload[1];

	if(!Sweep_Start(mode, payload[1]))
	{
		(void)USB_QueueSweepConfigResponse(seq, false, VL_STATUS_OUT_OF_RANGE, mode);
		return;
	}

	(void)USB_QueueSweepConfigResponse(seq, true, VL_STATUS_OK, mode);
}

bool USB_SendStatusEvent(uint8_t mode, uint8_t error)
{
	uint8_t payload[4] = {mode, error, 0U, 0U};
	uint8_t frame[14];
	uint16_t length = USB_BuildFrame(frame,
								VL_TYPE_EVENT,
								0U,
								VL_OP_STATUS_EVENT,
								VL_STATUS_OK,
								payload,
								sizeof(payload));
	return USB_TxWrite(frame, length, USB_TX_MESSAGE_TIMEOUT_MS);
}

static void USB_RequestEnterBootloader(uint8_t seq, uint8_t op)
{
	VL_BootSeq = seq;
	VL_BootOp = op;
	if(USB_HostSessionActive)
		USB_RequestMotorDisable();
	USB_StreamActive = false;
	USB_StreamFlushPending = true;
	USB_PostTxEvent(USB_TX_EVT_ENTER_BOOT);
}

void USB_ServiceInit(void)
{
	Sweep_Init(USB_SweepReportPointIRQ, USB_SweepReportDoneIRQ);
	VectorLink_Init(USB_RequestEnterBootloader,
					USB_SendParamValueResponse,
					USB_SendParamStatusResponse,
					USB_HandleStreamRequest,
					USB_HandleSweepRequest);
}

void USB_RxIRQHandler(uint8_t *data, uint16_t length)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	if(data == NULL || length == 0U || USB_RxStreamBufferHandle == NULL)
		return;
	USB_LastActivityTick = HAL_GetTick();
	(void)xStreamBufferSendFromISR(USB_RxStreamBufferHandle,
								   data,
								   length,
								   &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

void USB_RxTaskLoop(void)
{
	static bool initialized = false;
	uint8_t rx_buf[USB_RX_TASK_BUFFER_LEN];

	if(!initialized)
	{
		USB_ServiceInit();
		initialized = true;
	}
	if(USB_RxStreamBufferHandle == NULL)
	{
		osDelay(1);
		return;
	}

	const size_t rx_len = xStreamBufferReceive(USB_RxStreamBufferHandle,
											   rx_buf,
											   sizeof(rx_buf),
											   portMAX_DELAY);
	if(rx_len > 0U)
		VectorLink_ProcessBytes(rx_buf, (uint16_t)rx_len);
}

void USB_StreamCaptureIRQ(void)
{
	USBStreamSnapshot_TypeDef snapshot;

	if(!USB_StreamActive)
	{
		USB_StreamCaptureCount = 0U;
		return;
	}
	if(++USB_StreamCaptureCount < USB_STREAM_CAPTURE_DIVIDER)
		return;
	USB_StreamCaptureCount = 0U;

	snapshot.sample_id = USB_StreamSampleId++;
	snapshot.timestamp_us = USB_StreamTimestampUs;
	USB_StreamTimestampUs += USB_STREAM_PERIOD_US;
	snapshot.encoder_mask = USB_CurrentEncoderMask();
	snapshot.temperature = FOC.temp;
	snapshot.current_ref = MotorControl.is_ref;
	snapshot.speed_ref = MotorControl.speed_ref;
	snapshot.position_ref = MotorControl.pos_ref;
	snapshot.vbus = FOC.Vbus;
	snapshot.ia = FOC.Ia;
	snapshot.ib = FOC.Ib;
	snapshot.ic = FOC.Ic;
	snapshot.id = FOC.Id;
	snapshot.iq = FOC.Iq;
	snapshot.speed_onboard = OnBoard_Encoder.vel_mech;
	snapshot.pos_m_onboard = OnBoard_Encoder.theta_mech;
	snapshot.speed_external = External_Encoder.vel_mech;
	snapshot.pos_m_external = External_Encoder.theta_mech;
	snapshot.pos_e_onboard = OnBoard_Encoder.theta_elec;
	snapshot.pos_e_external = External_Encoder.theta_elec;
	snapshot.speed_sensorless = FOC.vel_m;
	snapshot.pos_e_sensorless = FOC.theta_e;

	(void)USB_StreamRingPushFromIRQ(&snapshot);
}

bool USB_TxTaskService(void)
{
	USBControlFrame_TypeDef control;
	USBStreamSnapshot_TypeDef snapshot;
	USBSweepPoint_TypeDef sweep_point;
	uint8_t payload[12U + 4U * USB_STREAM_MAX_CHANNELS];
	uint8_t frame[56];
	uint8_t valid_mask = 0U;

	if(USB_StreamFlushPending)
	{
		USB_StreamFlushPending = false;
		USB_StreamRingReset();
	}

	if(USB_ControlTxQueueHandle != NULL &&
	   xQueueReceive(USB_ControlTxQueueHandle, &control, 0U) == pdPASS)
		return USB_TxWrite(control.data, control.length, USB_TX_MESSAGE_TIMEOUT_MS);

	/*Sweep results are resolved here rather than in the FOC ISR: the logarithm
	  and arctangent stay out of the 20 kHz path. One point per call keeps the
	  sweep and the waveform stream interleaved fairly.*/
	if(USB_SweepRingPop(&sweep_point))
	{
		const float mag = __sqrtf(sweep_point.re * sweep_point.re +
								  sweep_point.im * sweep_point.im);
		float gain_db = (sweep_point.amp > 0.0f && mag > 0.0f)
							? (20.0f * log10f(mag / sweep_point.amp))
							: -300.0f;
		float phase_deg = atan2f(sweep_point.re, sweep_point.im) * (180.0f / _PI);
		uint16_t frame_len;

		if((USB_SweepFlags & SWEEP_FLAG_PHASE_COMP) != 0U)
		{
			const float ts = (sweep_point.mode == SWEEP_MODE_SPEED) ? Speed_Ts : Current_Ts;
			phase_deg += 360.0f * sweep_point.freq_hz * SWEEP_LOOP_DELAY_TS * ts;
		}

		payload[0] = sweep_point.idx;
		payload[1] = sweep_point.mode;
		USB_WriteU16(&payload[2], sweep_point.total);
		memcpy(&payload[4], &sweep_point.freq_hz, sizeof(float));
		memcpy(&payload[8], &gain_db, sizeof(float));
		memcpy(&payload[12], &phase_deg, sizeof(float));

		frame_len = USB_BuildFrame(frame,
								   VL_TYPE_SWEEP | VL_FLAG_IS_RESP,
								   0U,
								   VL_OP_SWEEP_RESULT,
								   VL_STATUS_OK,
								   payload,
								   16U);
		return USB_TxWrite(frame, frame_len, USB_TX_MESSAGE_TIMEOUT_MS);
	}

	if(USB_SweepDonePending)
	{
		uint16_t frame_len;

		payload[0] = USB_SweepDoneReason;
		payload[1] = USB_SweepDoneReported;
		payload[2] = 0U;
		payload[3] = 0U;
		USB_SweepDonePending = false;
		frame_len = USB_BuildFrame(frame,
								   VL_TYPE_SWEEP | VL_FLAG_IS_RESP,
								   0U,
								   VL_OP_SWEEP_DONE,
								   VL_STATUS_OK,
								   payload,
								   4U);
		return USB_TxWrite(frame, frame_len, USB_TX_MESSAGE_TIMEOUT_MS);
	}

	if(!USB_StreamActive || !USB_StreamRingPop(&snapshot))
		return false;

	USB_WriteU16(&payload[0], snapshot.sample_id);
	USB_WriteU32(&payload[2], snapshot.timestamp_us);
	payload[7] = USB_StreamChannelCount;
	memcpy(&payload[8], &snapshot.temperature, sizeof(snapshot.temperature));
	for(uint8_t i = 0U; i < USB_StreamChannelCount; i++)
	{
		float value = 0.0f;
		if(USB_StreamChannelAvailable(USB_StreamChannelIds[i], snapshot.encoder_mask))
		{
			valid_mask |= (uint8_t)(1U << i);
			value = USB_StreamValue(&snapshot, USB_StreamChannelIds[i]);
		}
		memcpy(&payload[12U + 4U * i], &value, sizeof(value));
	}
	payload[6] = valid_mask;

	uint8_t payload_len = (uint8_t)(12U + 4U * USB_StreamChannelCount);
	uint16_t frame_len = USB_BuildFrame(frame,
								VL_TYPE_STREAM_DATA,
								0U,
								VL_OP_STREAM_DATA,
								VL_STATUS_OK,
								payload,
								payload_len);
	return USB_TxWrite(frame, frame_len, USB_TX_MESSAGE_TIMEOUT_MS);
}

void USB_EnterBootloader(void)
{
	USB_StopStream();
	(void)USB_SendVectorLinkResponse(VL_BootSeq, VL_BootOp, VL_STATUS_OK);
	*VECTOR_BOOT_MAGIC_ADDR = VECTOR_BOOT_MAGIC_VALUE;
	osDelay(20);
	NVIC_SystemReset();
}

void USB_TxCpltCallback(void)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;
	(void)xSemaphoreGiveFromISR(USB_TxDone_SemaphoreHandle, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
