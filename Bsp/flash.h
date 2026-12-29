#ifndef __FLASH_H__
#define __FLASH_H__

#include "main.h"
#include <stdbool.h>

#define ADDR_FLASH_PAGE_59    ((uint32_t)0x0801D800) /* Base @ of Page 59, 2 Kbytes */

void flash_write_param(void);
void flash_read_param(void);

uint32_t flash_crc32(const uint8_t *data, uint32_t size);
const int16_t *flash_load_cogging(uint32_t encoder_key);
bool flash_save_cogging(const int16_t *map, uint32_t encoder_key);
bool flash_clear_cogging(void);

#endif
