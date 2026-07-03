#include "flash.h"

#include <stdbool.h>
#include <string.h>
#include "FreeRTOS.h"
#include "foc_param.h"

#define FLASH_PROGRAM_UNIT_SIZE  8U
#define FLASH_PARAM_START_ADDR   ADDR_FLASH_PAGE_56
#define FLASH_FILL_VALUE         0xFFU

extern InterfaceParam_TypeDef InterfaceParam;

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
	InterfaceParam.magic_word = MAGIC_WORD;

	memset(param_buffer, FLASH_FILL_VALUE, write_size);
	memcpy(param_buffer, &InterfaceParam, param_size);

	if(flash_erase_by_size(FLASH_PARAM_START_ADDR, write_size) == true)
	{
		flash_write_data(FLASH_PARAM_START_ADDR, param_buffer, write_size);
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
	Param_Download();

	vPortFree(param_buffer);
}
