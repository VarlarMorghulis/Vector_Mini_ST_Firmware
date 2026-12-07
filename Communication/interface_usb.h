#ifndef __INTERFACE_USB_H__
#define __INTERFACE_USB_H__

#include "main.h"
#include <stdbool.h>

typedef enum
{
	USB_TX_EVT_NONE = 0,
	USB_TX_EVT_ENTER_BOOT = 4
}USBTxEvent_TypeDef;

typedef struct
{
	uint16_t length;
	uint8_t data[64];
}USBControlFrame_TypeDef;

typedef struct
{
	uint16_t sample_id;
	uint32_t timestamp_us;
	uint8_t encoder_mask;
	float temperature;
	float current_ref;
	float speed_ref;
	float position_ref;
	float vbus;
	float ia;
	float ib;
	float ic;
	float id;
	float iq;
	float speed_onboard;
	float pos_m_onboard;
	float speed_external;
	float pos_m_external;
	float pos_e_onboard;
	float pos_e_external;
	float speed_sensorless;
	float pos_e_sensorless;
}USBStreamSnapshot_TypeDef;

#define VECTOR_BOOT_MAGIC_ADDR  ((uint32_t *)0x20007FF0U)
#define VECTOR_BOOT_MAGIC_VALUE ((uint32_t)0x56424F4FU)

/**
  * @brief  Handle r.
  **/
void USB_RxIRQHandler(uint8_t *data, uint16_t length);
void USB_ServiceInit(void);
void USB_RxTaskLoop(void);
void USB_EnterBootloader(void);
bool USB_SendStatusEvent(uint8_t mode, uint8_t error);
void USB_StreamCaptureIRQ(void);
bool USB_TxTaskService(void);
void USB_TxCpltCallback(void);
void USB_SetControlLineState(uint16_t control_line_state);
void USB_NotifyDisconnected(void);
void USB_DisconnectSafetyTask(void const *argument);
bool USB_IsApplicationActive(void);

#endif
