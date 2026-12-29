#include "flash.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>
#include "FreeRTOS.h"
#include "foc_param.h"
#include "foc_calibration.h"

#define FLASH_PROGRAM_UNIT_SIZE  8U
/*param page sits right above the app region (see Vector_Mini_ST.sct); the
  bootloader erases [app base, this page) when upgrading, keep both in sync*/
#define FLASH_PARAM_START_ADDR   ADDR_FLASH_PAGE_59
#define FLASH_FILL_VALUE         0xFFU

extern InterfaceParam_TypeDef InterfaceParam;

#if defined(__CC_ARM)
typedef char vector_param_block_must_fit[(sizeof(InterfaceParam_TypeDef) < FLASH_PAGE_SIZE) ? 1 : -1];
#else
_Static_assert(sizeof(InterfaceParam_TypeDef) < FLASH_PAGE_SIZE,
			   "parameter block must fit within one Flash page");
#endif

uint32_t flash_crc32(const uint8_t *data, uint32_t size)
{
	uint32_t crc = 0xFFFFFFFFU;
	for(uint32_t i = 0U; i < size; i++)
	{
		crc ^= data[i];
		for(uint8_t bit = 0U; bit < 8U; bit++)
			crc = (crc & 1U) ? ((crc >> 1) ^ 0xEDB88320U) : (crc >> 1);
	}
	return ~crc;
}

/**
	* @brief  Get flash page number from address
 **/
static uint32_t flash_get_page(uint32_t addr);
/**
	* @brief  Align size up to specified boundary
 **/
static uint32_t flash_align_up(uint32_t size, uint32_t align);
/**
	* @brief  Get required flash page count from address and data size
 **/
static uint32_t flash_get_page_count(uint32_t addr, uint32_t size);
/**
	* @brief  Erase flash pages covered by data size
 **/
static bool flash_erase_by_size(uint32_t addr, uint32_t size);
/**
	* @brief  Write parameter data into flash
 **/
static bool flash_write_data(uint32_t addr, const void *data, uint32_t size);
/**
	* @brief  Read parameter data from flash
 **/
static void flash_read_data(uint32_t addr, void *data, uint32_t size);

/**
	* @brief  Get flash page number from address
	* @param  addr: flash address
	* @retval flash page number
 **/
static uint32_t flash_get_page(uint32_t addr)
{
	return (addr - FLASH_BASE) / FLASH_PAGE_SIZE;
}

/**
	* @brief  Align size up to specified boundary
	* @param  size: original byte size
	* @param  align: alignment boundary
	* @retval aligned byte size
 **/
static uint32_t flash_align_up(uint32_t size, uint32_t align)
{
	return (size + align - 1U) / align * align;
}

/**
	* @brief  Get required flash page count from address and data size
	* @param  addr: start flash address
	* @param  size: data size in bytes
	* @retval flash page count
 **/
static uint32_t flash_get_page_count(uint32_t addr, uint32_t size)
{
	uint32_t offset_in_page = (addr - FLASH_BASE) % FLASH_PAGE_SIZE;
	
	return (offset_in_page + size + FLASH_PAGE_SIZE - 1U) / FLASH_PAGE_SIZE;
}

/**
	* @brief  Erase flash pages covered by data size
	* @param  addr: start flash address
	* @param  size: data size in bytes
	* @retval erase result, true if success
 **/
static bool flash_erase_by_size(uint32_t addr, uint32_t size)
{
	uint32_t page_error = 0;
	FLASH_EraseInitTypeDef EraseInit = {0};
	HAL_StatusTypeDef status;

	HAL_FLASH_Unlock();
	__HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_OPTVERR);
	
	EraseInit.Banks     = FLASH_BANK_1;
	EraseInit.TypeErase = FLASH_TYPEERASE_PAGES;
	EraseInit.Page      = flash_get_page(addr);
	EraseInit.NbPages   = flash_get_page_count(addr, size);
	
	status = HAL_FLASHEx_Erase(&EraseInit, &page_error);
	HAL_FLASH_Lock();
	
	return status == HAL_OK;
}

/**
	* @brief  Write data to flash
	* @param  addr: flash address
	* @param  *data: aligned data buffer pointer
	* @param  size: byte count to write
	* @retval write result, true if success
 **/
static bool flash_write_data(uint32_t addr, const void *data, uint32_t size)
{
	const uint8_t *buffer = (const uint8_t *)data;
	uint32_t temp_addr = addr;
	uint32_t double_word_count = size / FLASH_PROGRAM_UNIT_SIZE;
	HAL_StatusTypeDef status = HAL_OK;
	
	HAL_FLASH_Unlock();
	
	for(uint32_t i = 0; i < double_word_count; i++)
	{
		uint64_t double_word;

		memcpy(&double_word, &buffer[i * FLASH_PROGRAM_UNIT_SIZE], FLASH_PROGRAM_UNIT_SIZE);

		/*64 bits once operation*/
		status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD, temp_addr + i * FLASH_PROGRAM_UNIT_SIZE, double_word);
		if(status != HAL_OK)
		{
			break;
		}
	}

	HAL_FLASH_Lock();

	return status == HAL_OK;
}

/**
	* @brief  Read data from flash
	* @param  addr: flash address
	* @param  *data: data buffer pointer
	* @param  size: byte count to read
 **/
static void flash_read_data(uint32_t addr, void *data, uint32_t size)
{
	memcpy(data, (const void *)addr, size);
}

/**
	* @brief  Write interface parameters to flash
 **/
void flash_write_param(void)
{
	uint32_t param_size = sizeof(InterfaceParam_TypeDef);
	uint32_t write_size = flash_align_up(param_size, FLASH_PROGRAM_UNIT_SIZE);
	uint8_t *param_buffer = pvPortMalloc(write_size);

	if(param_buffer == NULL)
	{
		return;
	}

	Param_Upload();
	InterfaceParam.crc32 = flash_crc32((const uint8_t *)&InterfaceParam,
										(uint32_t)offsetof(InterfaceParam_TypeDef, crc32));

	memset(param_buffer, FLASH_FILL_VALUE, write_size);
	memcpy(param_buffer, &InterfaceParam, param_size);

	if(flash_erase_by_size(FLASH_PARAM_START_ADDR, write_size) == true)
	{
		if(flash_write_data(FLASH_PARAM_START_ADDR, param_buffer, write_size))
		{
			/*Flash is memory mapped, so read the result back in place instead of
			  copying it into a local. A local copy of the whole parameter block
			  costs ~1.2 kB of stack, while Task_Flash only owns 128 words (512 B):
			  the overflow would run into the neighbouring heap blocks, which are
			  the RGB task stack/TCB, and silently kill the RGB breathing task.*/
			if(memcmp((const void *)FLASH_PARAM_START_ADDR, &InterfaceParam, param_size) != 0)
				InterfaceParam.version = 0U;
		}
	}

	vPortFree(param_buffer);
}

/**
	* @brief  Read interface parameters from flash
 **/
void flash_read_param(void)
{
	uint32_t param_size = sizeof(InterfaceParam_TypeDef);
	uint8_t *param_buffer = pvPortMalloc(param_size);

	if(param_buffer == NULL)
	{
		Param_Return_Default();
		return;
	}

	flash_read_data(FLASH_PARAM_START_ADDR, param_buffer, param_size);
	memcpy(&InterfaceParam, param_buffer, param_size);
	/*v5 lacks the reserved slot. Preserve its calibration during migration.*/
	if(InterfaceParam.version == 5U && InterfaceParam.payload_size == param_size - sizeof(float))
	{
		uint32_t old_crc;
		uint32_t old_crc_offset = param_size - sizeof(float) - sizeof(uint32_t);
		memcpy(&old_crc, param_buffer + old_crc_offset, sizeof(old_crc));
		if(old_crc == flash_crc32(param_buffer, old_crc_offset))
		{
			uint32_t insert_offset = (uint32_t)offsetof(InterfaceParam_TypeDef, reserved_speed_pi_rate);
			uint8_t *parameters = (uint8_t *)&InterfaceParam;
			memmove(parameters + insert_offset + sizeof(float), parameters + insert_offset,
			        param_size - sizeof(float) - insert_offset);
			InterfaceParam.reserved_speed_pi_rate = 1.0f;
			InterfaceParam.version = 6U;
			InterfaceParam.payload_size = param_size;
			InterfaceParam.crc32 = flash_crc32(parameters,
								(uint32_t)offsetof(InterfaceParam_TypeDef, crc32));
		}
	}
	if((InterfaceParam.version != 6U && InterfaceParam.version != PARAM_FLASH_VERSION) ||
	   InterfaceParam.payload_size != param_size ||
	   InterfaceParam.crc32 != flash_crc32((const uint8_t *)&InterfaceParam,
	                                      (uint32_t)offsetof(InterfaceParam_TypeDef, crc32)))
		InterfaceParam.version = 0U;
	/*v5/v6 stored normalized PI gains. Keep the response at the saved
	  current limit, then store ampere-based gains on the next save.*/
	else if(InterfaceParam.version == 6U)
	{
		InterfaceParam.speed_kp *= InterfaceParam.current_output_limit;
		InterfaceParam.speed_ki *= InterfaceParam.current_output_limit;
		InterfaceParam.version = PARAM_FLASH_VERSION;
		InterfaceParam.crc32 = flash_crc32((const uint8_t *)&InterfaceParam,
		                                  (uint32_t)offsetof(InterfaceParam_TypeDef, crc32));
	}
	Param_Download();

	vPortFree(param_buffer);
}

/* Page 59 stays compatible with v7. Page 60 holds the entire map, page 61
   holds its validity record. Commit the record only after verifying the data. */
typedef struct
{
	int16_t map[COG_POINTS];
	uint32_t key;
	uint32_t crc;
}CoggingRecord;

static const CoggingRecord *const cogging =
	(const CoggingRecord *)(ADDR_FLASH_PAGE_59 + FLASH_PAGE_SIZE);

const int16_t *flash_load_cogging(uint32_t encoder_key)
{
	if(cogging->key != encoder_key ||
	   cogging->crc != flash_crc32((const uint8_t *)cogging->map, sizeof(cogging->map)))
		return NULL;
	return cogging->map;
}

bool flash_clear_cogging(void)
{
	return cogging->key == 0xFFFFFFFFU ||
	       flash_erase_by_size((uint32_t)&cogging->key, FLASH_PROGRAM_UNIT_SIZE);
}

bool flash_save_cogging(const int16_t *map, uint32_t encoder_key)
{
	uint32_t record[2] = {encoder_key, flash_crc32((const uint8_t *)map, sizeof(cogging->map))};
	return flash_erase_by_size((uint32_t)cogging, sizeof(*cogging)) &&
	       flash_write_data((uint32_t)cogging->map, map, sizeof(cogging->map)) &&
	       memcmp(cogging->map, map, sizeof(cogging->map)) == 0 &&
	       flash_write_data((uint32_t)&cogging->key, record, sizeof(record)) &&
	       cogging->key == record[0] && cogging->crc == record[1];
}
