#ifndef __FOC_TASK_H__
#define __FOC_TASK_H__

#include "main.h"

typedef struct
{
	uint32_t cycles_last;     /* Last FOC20kHzIRQHandler execution cycles */
	uint32_t cycles_max;      /* Peak execution cycles (WCET) */
	uint32_t cycles_min;      /* Minimum execution cycles */
	float    time_us;         /* Last execution time (us) */
	float    time_max_us;     /* Peak execution time (us) */
	float    cpu_load_pct;    /* Percentage of 50 us (20 kHz) PWM period (%) */
	uint8_t  reset;           /* Write 1 in debugger Live Watch to clear min/max */
} FOC_Profile_TypeDef;

extern FOC_Profile_TypeDef FOC_Profile;

void MotorControl_Init(void);
void FOC_Profile_Reset(void);
void FOC20kHzIRQHandler(void);

#endif
