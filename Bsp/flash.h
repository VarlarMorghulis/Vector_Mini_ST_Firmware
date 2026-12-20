#ifndef __FLASH_H__
#define __FLASH_H__

#include "main.h"

#define ADDR_FLASH_PAGE_59    ((uint32_t)0x0801D800) /* Base @ of Page 59, 2 Kbytes */

void flash_write_param(void);
void flash_read_param(void);

#endif