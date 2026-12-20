#include "foc_sensing.h"

#include "adc.h"
#include <math.h>
#include "hw_conf.h"
#include "utils.h"
#include "foc_errhandle.h"

extern MotorLimit_TypeDef MotorLimit;
static bool offset_window_valid;

/**
	* @brief  Bus voltage sensing and calculation
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
 **/
void Vbus_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl)
{
	static int overvoltage_count,undervoltage_count;
	
	/*VBUS is sampled by the ADC2 regular group with a software trigger. Read the
	  result of the conversion that was started on the previous cycle, then start
	  the next one: it finishes long before the next PWM period, and the bus
	  voltage changes slowly so one cycle of latency is irrelevant.*/
	FOC->Vbus = (float)(VBUS_ADC->VBUS_ADC_CHANNEL) * SENSING_VBUS_FACTOR;
	VBUS_ADC->CR |= ADC_CR_ADSTART;
	
	UTILS_LP_FAST(FOC->Vbus_filt, FOC->Vbus, 0.05f);
	
	if(ModeUsesPWM(MotorControl->ModeNow))
	{
		/*over voltage protect*/
		if(FOC->Vbus_filt > MotorLimit.max_vbus)
		{
			if(++overvoltage_count >= 200)
			{
				Set_ErrorNow(Over_Voltage);
				overvoltage_count = 0;
			}
			
		}
		else
		{
			overvoltage_count = 0;
		}
			
		/*under voltage protect*/
		if(FOC->Vbus_filt < MotorLimit.min_vbus)
		{
			if(++undervoltage_count >= 200)
			{
				Set_ErrorNow(Under_Voltage);
				undervoltage_count = 0;
			}
		}
		else
		{
			undervoltage_count = 0;
		}
	}
	else
	{
		overvoltage_count = 0;
		undervoltage_count = 0;
	}
}

/**
 * @brief  Track the three current-sense offsets from the V7 sample
 * @param  *MotorControl: MotorControl struct pointer
 */
void Current_Offset_Update(MotorControl_TypeDef *MotorControl)
{
	const float alpha = Current_Ts / CURRENT_OFFSET_TAU;
	/* CH5 triggers on the down-count. The three conversions span the valley
	   (3 x 19 ADC clocks x 4 = 228 timer ticks). Check both sides of the
	   preload transfer, using the same 500-tick guard as the peak sample. */
	if(offset_window_valid &&
	   TIM1->CCR1 > CURRENT_RECONSTRUCTION_GUARD &&
	   TIM1->CCR2 > CURRENT_RECONSTRUCTION_GUARD &&
	   TIM1->CCR3 > CURRENT_RECONSTRUCTION_GUARD)
	{
		MotorControl->A_Offset += ((float)CURRENT_ADC->IA_ADC_CHANNEL - MotorControl->A_Offset) * alpha;
		MotorControl->B_Offset += ((float)CURRENT_ADC->IB_ADC_CHANNEL - MotorControl->B_Offset) * alpha;
		MotorControl->C_Offset += ((float)CURRENT_ADC->IC_ADC_CHANNEL - MotorControl->C_Offset) * alpha;
	}
}

/**
	* @brief  Three phase current sensing and calculating
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
 **/
void Current_Cal(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl)
{
	static int overcurrent_count;
	float ia, ib, ic;
	uint32_t ccr_a = TIM1->CCR1;
	uint32_t ccr_b = TIM1->CCR2;
	uint32_t ccr_c = TIM1->CCR3;

	/* Save the descending half before the controller writes the next duty. */
	offset_window_valid = ccr_a > CURRENT_RECONSTRUCTION_GUARD &&
	                      ccr_b > CURRENT_RECONSTRUCTION_GUARD &&
	                      ccr_c > CURRENT_RECONSTRUCTION_GUARD;
	
	/*when actual current is near zero, adc offset is ought to be around 2048.
	  The window is written as a positive test so that a NaN offset coming from
	  corrupt flash fails the check instead of poisoning Ia/Ib/Ic.*/
	if(!(MotorControl->A_Offset >= 1948.0f && MotorControl->A_Offset <= 2148.0f) ||
	   !(MotorControl->B_Offset >= 1948.0f && MotorControl->B_Offset <= 2148.0f) ||
	   !(MotorControl->C_Offset >= 1948.0f && MotorControl->C_Offset <= 2148.0f)	)
	{
		Set_ErrorNow(CurrentOffset_Error);
	}
	
	else
	{	
		ia = -((float)(int16_t)CURRENT_ADC->IA_ADC_CHANNEL - MotorControl->A_Offset) * SENSING_CURR_FACTOR;
		ib = -((float)(int16_t)CURRENT_ADC->IB_ADC_CHANNEL - MotorControl->B_Offset) * SENSING_CURR_FACTOR;
		ic = -((float)(int16_t)CURRENT_ADC->IC_ADC_CHANNEL - MotorControl->C_Offset) * SENSING_CURR_FACTOR;

		/*At high duty the phase with the largest compare value has the shortest
		  low-side conduction interval at the ADC trigger. Reconstruct that phase
		  from the other two measured phase currents, as in VESC LONGEST_ZERO.*/
		uint32_t max_ccr = (ccr_a > ccr_b) ? ((ccr_a > ccr_c) ? ccr_a : ccr_c) :
									((ccr_b > ccr_c) ? ccr_b : ccr_c);

		if(max_ccr >= (TIM1->ARR - CURRENT_RECONSTRUCTION_GUARD))
		{
			if(ccr_a >= ccr_b && ccr_a >= ccr_c)
			{
				ia = -(ib + ic);
			}
			else if(ccr_b >= ccr_a && ccr_b >= ccr_c)
			{
				ib = -(ia + ic);
			}
			else
			{
				ic = -(ia + ib);
			}
		}

		FOC->Ia = ia;
		FOC->Ib = ib;
		FOC->Ic = ic;
	}
	
	float i_limit = MotorLimit.max_phase_current;
	
	if(fast_abs(FOC->Ia) > i_limit || fast_abs(FOC->Ib) > i_limit || fast_abs(FOC->Ic) > i_limit)
	{
		if(++overcurrent_count > 20)
		{
			Set_ErrorNow(Over_Current);
			overcurrent_count = 0;
		}
	}
	else
	{
		overcurrent_count = 0;
	}
}

/**
	* @brief  Temperature sensing and protection
	* @param  *FOC: FOC struct pointer
 **/
void Temperature_Update(FOC_TypeDef *FOC)
{
	/*from NTC datasheet*/
	const float B = 3435.0f;
	float R2 = 10.0f;
	float T2 = 25.0f;
	
	uint32_t adc_val;
	float R1;

	/*The ADC is still sampled by the TIM1-triggered injected conversion at the
	  FOC rate. This function only consumes the latest completed sample; the
	  caller runs it from the low-rate temperature task, outside the FOC ISR.*/
	adc_val = TEMP_ADC->TEMP_ADC_CHANNEL;

	R1 = (4095.0f / (float)adc_val - 1.0f) * TEMP_R2;

	FOC->temp = (1.0f / ((1.0f / B) * logf(R1 / R2) + (1.0f / (T2 + 273.15f))) - 273.15f);
	
	if(FOC->temp > MotorLimit.max_temp)
	{
		Set_ErrorNow(High_Temprature);
	}
}
