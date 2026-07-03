#ifndef __INTERFACE_USB_H__
#define __INTERFACE_USB_H__

#include "main.h"
#include <stdbool.h>

typedef enum
{
	USB_TX_EVT_NONE = 0,
	USB_TX_EVT_PARAM_READ_RESP = 1,
	USB_TX_EVT_ENTER_BOOT = 4
}USBTxEvent_TypeDef;

#define VECTOR_BOOT_MAGIC_ADDR  ((uint32_t *)0x20007FF0U)
#define VECTOR_BOOT_MAGIC_VALUE ((uint32_t)0x56424F4FU)

/**
  * @brief  Handle r.
  **/
void USB_RxIRQHandler(uint8_t *data, uint16_t length);
void USB_ServiceInit(void);
void USB_RxTaskLoop(void);
void USB_SendPendingParamReadResponse(void);
void USB_EnterBootloader(void);
void USB_TxCpltCallback(void);
void USB_SetControlLineState(uint16_t control_line_state);
void USB_NotifyDisconnected(void);
bool USB_IsApplicationActive(void);

#endif
