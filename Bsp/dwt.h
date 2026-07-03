#ifndef __DWT_H__
#define __DWT_H__

#include "main.h"

/**
  * @brief  Handle t.
  **/
void DWT_Init(void);
void DWT_Enable(void);
void DWT_Disable(void);
void DWT_ResetCounter(void);
void DWT_SetCoreClock(uint32_t core_clock_hz);

/**
  * @brief  Handle k.
  **/
uint32_t DWT_GetCoreClock(void);
uint32_t DWT_GetCycle(void);
uint32_t DWT_GetElapsedCycle(uint32_t start_cycle);

uint64_t DWT_CycleToNs(uint32_t cycles);
uint64_t DWT_CycleToUs(uint32_t cycles);
/**
  * @brief  Handle s.
  **/
uint64_t DWT_CycleToMs(uint32_t cycles);

uint64_t DWT_GetElapsedNs(uint32_t start_cycle);
uint64_t DWT_GetElapsedUs(uint32_t start_cycle);
uint64_t DWT_GetElapsedMs(uint32_t start_cycle);

#endif
