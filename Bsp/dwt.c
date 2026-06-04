#include "dwt.h"

static uint32_t g_dwt_core_clock_hz = 0U;

/**
	* @brief  Initialize DWT cycle counter
	* @note   Call this function after system clock configuration.
 **/
void DWT_Init(void)
{
    g_dwt_core_clock_hz = SystemCoreClock;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
	* @brief  Enable DWT cycle counter
 **/
void DWT_Enable(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
	* @brief  Disable DWT cycle counter
 **/
void DWT_Disable(void)
{
    DWT->CTRL &= ~DWT_CTRL_CYCCNTENA_Msk;
}

/**
	* @brief  Reset DWT cycle counter to zero
 **/
void DWT_ResetCounter(void)
{
    DWT->CYCCNT = 0U;
}

/**
	* @brief  Set core clock frequency used by cycle-to-time conversion
	* @param  core_clock_hz: core clock frequency in Hz
 **/
void DWT_SetCoreClock(uint32_t core_clock_hz)
{
    g_dwt_core_clock_hz = core_clock_hz;
}

/**
	* @brief  Get core clock frequency used by cycle-to-time conversion
	* @retval core clock frequency in Hz
 **/
uint32_t DWT_GetCoreClock(void)
{
    return g_dwt_core_clock_hz;
}

/**
	* @brief  Get current DWT cycle counter value
	* @retval current cycle counter value
 **/
uint32_t DWT_GetCycle(void)
{
    return DWT->CYCCNT;
}

/**
	* @brief  Get elapsed cycles from a start cycle value
	* @param  start_cycle: cycle value returned by DWT_GetCycle()
	* @retval elapsed cycles, valid across uint32_t counter overflow
 **/
uint32_t DWT_GetElapsedCycle(uint32_t start_cycle)
{
    return DWT->CYCCNT - start_cycle;
}

/**
	* @brief  Convert cycles to nanoseconds
	* @param  cycles: cycle count
	* @retval time in nanoseconds
 **/
uint64_t DWT_CycleToNs(uint32_t cycles)
{
    if (g_dwt_core_clock_hz == 0U)
    {
        return 0U;
    }

    return ((uint64_t)cycles * 1000000000ULL) / g_dwt_core_clock_hz;
}

/**
	* @brief  Convert cycles to microseconds
	* @param  cycles: cycle count
	* @retval time in microseconds
 **/
uint64_t DWT_CycleToUs(uint32_t cycles)
{
    if (g_dwt_core_clock_hz == 0U)
    {
        return 0U;
    }

    return ((uint64_t)cycles * 1000000ULL) / g_dwt_core_clock_hz;
}

/**
	* @brief  Convert cycles to milliseconds
	* @param  cycles: cycle count
	* @retval time in milliseconds
 **/
uint64_t DWT_CycleToMs(uint32_t cycles)
{
    if (g_dwt_core_clock_hz == 0U)
    {
        return 0U;
    }

    return ((uint64_t)cycles * 1000ULL) / g_dwt_core_clock_hz;
}

/**
	* @brief  Get elapsed time from a start cycle value in nanoseconds
	* @param  start_cycle: cycle value returned by DWT_GetCycle()
	* @retval elapsed time in nanoseconds
 **/
uint64_t DWT_GetElapsedNs(uint32_t start_cycle)
{
    return DWT_CycleToNs(DWT_GetElapsedCycle(start_cycle));
}

/**
	* @brief  Get elapsed time from a start cycle value in microseconds
	* @param  start_cycle: cycle value returned by DWT_GetCycle()
	* @retval elapsed time in microseconds
 **/
uint64_t DWT_GetElapsedUs(uint32_t start_cycle)
{
    return DWT_CycleToUs(DWT_GetElapsedCycle(start_cycle));
}

/**
	* @brief  Get elapsed time from a start cycle value in milliseconds
	* @param  start_cycle: cycle value returned by DWT_GetCycle()
	* @retval elapsed time in milliseconds
 **/
uint64_t DWT_GetElapsedMs(uint32_t start_cycle)
{
    return DWT_CycleToMs(DWT_GetElapsedCycle(start_cycle));
}
