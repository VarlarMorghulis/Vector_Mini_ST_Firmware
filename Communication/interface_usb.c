#include "interface_usb.h"

#include "protocol.h"
#include "usbd_cdc_if.h"
#include "cmsis_os.h"
#include "stream_buffer.h"
#include <string.h>

#define USB_TX_MESSAGE_TIMEOUT_MS 20U
#define USB_TX_PARAM_TIMEOUT_MS   100U
#define USB_RX_TASK_BUFFER_LEN    128U
#define USB_APP_ACTIVE_HOLD_MS    3000U

#define VL_SOF0                  0xA5U
#define VL_SOF1                  0x5AU
#define VL_HEADER_FIELD          0x18U
#define VL_TYPE_ACK              0x00U
#define VL_TYPE_PARAM            0x10U
#define VL_FLAG_IS_RESP          0x04U
#define VL_FLAG_ERROR            0x02U
#define VL_OP_PARAM_READ_ONE_RESP 0x02U

static uint8_t VL_BootSeq;
static uint8_t VL_BootOp;
static uint8_t VL_ParamReadFrame[16];
static uint16_t VL_ParamReadFrameLen;
static volatile bool USB_ControlLineDtr;
static volatile uint32_t USB_LastActivityTick;
volatile uint32_t g_usb_param_read_req_count;
volatile uint32_t g_usb_param_read_tx_ok_count;
volatile uint32_t g_usb_param_read_tx_fail_count;
volatile uint16_t g_usb_param_read_last_id;
volatile float g_usb_param_read_last_value;

extern osMessageQId USB_TxEvent_QueueHandle;
extern osSemaphoreId USB_TxDone_SemaphoreHandle;
extern StreamBufferHandle_t USB_RxStreamBufferHandle;

/**
	* @brief  Update the USB CDC control-line state from the class request
	* @param  control_line_state: CDC wValue, bit0 is DTR and bit1 is RTS
 **/
void USB_SetControlLineState(uint16_t control_line_state)
{
	USB_ControlLineDtr = ((control_line_state & 0x0001U) != 0U);
	if(USB_ControlLineDtr)
		USB_LastActivityTick = HAL_GetTick();
}

/**
	* @brief  Mark USB CDC as disconnected or closed by the host
 **/
void USB_NotifyDisconnected(void)
{
	USB_ControlLineDtr = false;
	USB_LastActivityTick = 0U;
}

/**
	* @brief  Check whether USB owns application-layer parameter communication
	* @retval true when UART text commands should be ignored
 **/
bool USB_IsApplicationActive(void)
{
	uint32_t last_tick = USB_LastActivityTick;

	if(USB_ControlLineDtr)
		return true;

	if(last_tick == 0U)
		return false;

	return ((HAL_GetTick() - last_tick) < USB_APP_ACTIVE_HOLD_MS);
}

/**
	* @brief  Post a USB transmit-side event from task or ISR context
	* @param  tx_event: USB service event to be handled by the TX task
 **/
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

/**
	* @brief  Transmit one CDC packet and wait until the USB stack releases the buffer
	* @param  buf: transmit buffer pointer
	* @param  len: transmit length in bytes
	* @param  timeout_ms: bounded wait time for a TX slot and completion
	* @retval true when the packet was accepted and completed
 **/
static bool USB_TxWrite(uint8_t *buf, uint16_t len, uint32_t timeout_ms)
{
	uint32_t elapsed_ms = 0;
	uint8_t tx_result;

	if(buf == NULL || len == 0)
		return true;

	/* Drop stale completion tokens before starting a new CDC transfer. */
	while(osSemaphoreWait(USB_TxDone_SemaphoreHandle, 0) == osOK)
	{
	}

	do
	{
		tx_result = CDC_Transmit_FS(buf, len);

		if(tx_result == USBD_OK)
			/* CDC keeps the buffer pointer until transmit complete. */
			return (osSemaphoreWait(USB_TxDone_SemaphoreHandle, timeout_ms) == osOK);

		if(timeout_ms == 0)
			break;

		osDelay(1);
		elapsed_ms++;
	}while(elapsed_ms < timeout_ms);

	return false;
}

/**
	* @brief  Send a Vector Link ACK/NACK frame
	* @param  seq: sequence number echoed from the request
	* @param  op: operation code echoed from the request
	* @param  status: Vector Link status code
	* @retval true when the response was transmitted
 **/
static bool USB_SendVectorLinkResponse(uint8_t seq, uint8_t op, uint8_t status)
{
	uint8_t frame[10];
	uint16_t crc;
	uint8_t type = (status == VL_STATUS_OK) ? (VL_TYPE_ACK | VL_FLAG_IS_RESP) :
								  (VL_TYPE_ACK | VL_FLAG_IS_RESP | VL_FLAG_ERROR);

	frame[0] = VL_SOF0;
	frame[1] = VL_SOF1;
	frame[2] = VL_HEADER_FIELD;
	frame[3] = type;
	frame[4] = seq;
	frame[5] = 0U;
	frame[6] = op;
	frame[7] = status;

	/* ACK/NACK has an empty payload, so the CRC covers the 6-byte header. */
	crc = VectorLink_Crc16Ccitt(&frame[2], 6U);
	frame[8] = (uint8_t)(crc & 0xFFU);
	frame[9] = (uint8_t)(crc >> 8);

	return USB_TxWrite(frame, sizeof(frame), USB_TX_MESSAGE_TIMEOUT_MS);
}

/**
	* @brief  Send a PARAM/READ_ONE_RESP frame over USB CDC
	* @param  seq: sequence number echoed from the READ_ONE request
	* @param  param_id: requested parameter ID
	* @param  value: parameter value in UI units
	* @retval true when the response was transmitted
 **/
static void USB_BuildParamReadResponse(uint8_t seq, uint16_t param_id, float value)
{
	uint16_t crc;

	VL_ParamReadFrame[0] = VL_SOF0;
	VL_ParamReadFrame[1] = VL_SOF1;
	VL_ParamReadFrame[2] = VL_HEADER_FIELD;
	VL_ParamReadFrame[3] = VL_TYPE_PARAM | VL_FLAG_IS_RESP;
	VL_ParamReadFrame[4] = seq;
	VL_ParamReadFrame[5] = 6U;
	VL_ParamReadFrame[6] = VL_OP_PARAM_READ_ONE_RESP;
	VL_ParamReadFrame[7] = VL_STATUS_OK;
	VL_ParamReadFrame[8] = (uint8_t)(param_id & 0xFFU);
	VL_ParamReadFrame[9] = (uint8_t)(param_id >> 8);
	/* Float32 is transported little-endian, matching the Cortex-M memory layout. */
	memcpy(&VL_ParamReadFrame[10], &value, sizeof(value));

	/* Header plus 6-byte payload are included in the CRC. */
	crc = VectorLink_Crc16Ccitt(&VL_ParamReadFrame[2], 12U);
	VL_ParamReadFrame[14] = (uint8_t)(crc & 0xFFU);
	VL_ParamReadFrame[15] = (uint8_t)(crc >> 8);
	VL_ParamReadFrameLen = sizeof(VL_ParamReadFrame);
}

/**
	* @brief  Defer a PARAM/READ_ONE response to the USB TX task
	* @param  seq: sequence number echoed from the READ_ONE request
	* @param  param_id: requested parameter ID
	* @param  value: parameter value in UI units
	* @retval true when the response event was queued
 **/
static bool USB_SendParamReadResponse(uint8_t seq, uint16_t param_id, float value)
{
	USB_BuildParamReadResponse(seq, param_id, value);
	USB_LastActivityTick = HAL_GetTick();
	g_usb_param_read_req_count++;
	g_usb_param_read_last_id = param_id;
	g_usb_param_read_last_value = value;

	if(USB_TxWrite(VL_ParamReadFrame, VL_ParamReadFrameLen, USB_TX_PARAM_TIMEOUT_MS))
	{
		g_usb_param_read_tx_ok_count++;
		return true;
	}

	g_usb_param_read_tx_fail_count++;
	return false;
}

/**
	* @brief  Send the pending PARAM/READ_ONE response from the USB TX task
 **/
void USB_SendPendingParamReadResponse(void)
{
	if(VL_ParamReadFrameLen > 0U)
		(void)USB_TxWrite(VL_ParamReadFrame, VL_ParamReadFrameLen, USB_TX_PARAM_TIMEOUT_MS);
}

/**
	* @brief  Defer FW_ENTER_BOOT reset handling to the USB TX task
	* @param  seq: request sequence number
	* @param  op: firmware operation code
 **/
static void USB_RequestEnterBootloader(uint8_t seq, uint8_t op)
{
	VL_BootSeq = seq;
	VL_BootOp = op;
	USB_PostTxEvent(USB_TX_EVT_ENTER_BOOT);
}

/**
	* @brief  Initialize USB CDC service callbacks used by the Vector Link parser
 **/
void USB_ServiceInit(void)
{
	VectorLink_Init(USB_RequestEnterBootloader, USB_SendParamReadResponse);
}

/**
	* @brief  Push raw CDC bytes from the receive callback into the RX stream buffer
	* @param  data: USB receive buffer pointer
	* @param  length: received byte count
 **/
void USB_RxIRQHandler(uint8_t *data, uint16_t length)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	if(data == NULL || length == 0U)
		return;

	if(USB_RxStreamBufferHandle == NULL)
		return;

	/* Any host traffic gives USB temporary priority when DTR is unavailable. */
	USB_LastActivityTick = HAL_GetTick();

	/* Protocol parsing is done in task context, not inside the USB callback. */
	(void)xStreamBufferSendFromISR(USB_RxStreamBufferHandle,
								   data,
								   length,
								   &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/**
	* @brief  Run the USB RX task loop and feed bytes into Vector Link parser
 **/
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
	{
		/* Vector Link owns framing, CRC checking, and PARAM dispatch. */
		VectorLink_ProcessBytes(rx_buf, (uint16_t)rx_len);
	}
}

/**
	* @brief  ACK the host, set bootloader RAM magic, and reset into bootloader
 **/
void USB_EnterBootloader(void)
{
	(void)USB_SendVectorLinkResponse(VL_BootSeq, VL_BootOp, VL_STATUS_OK);
	/* Bootloader checks this RAM magic to stay in update mode after reset. */
	*VECTOR_BOOT_MAGIC_ADDR = VECTOR_BOOT_MAGIC_VALUE;
	osDelay(20);
	NVIC_SystemReset();
}

/**
	* @brief  Release the USB TX semaphore from CDC transmit-complete callback
 **/
void USB_TxCpltCallback(void)
{
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	(void)xSemaphoreGiveFromISR(USB_TxDone_SemaphoreHandle, &xHigherPriorityTaskWoken);
	portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
