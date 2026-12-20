#ifndef __FOC_ALGORITHM_H__
#define __FOC_ALGORITHM_H__

#include "data_type.h"
#include "utils.h"
#include "hw_conf.h"

typedef struct
{
	float Vbus,Vbus_filt;
	float Ibus,Ibus_filt;
	float Valpha,Vbeta;
	float Vd,Vq;
	float Ia,Ib,Ic;
	float Ialpha,Ibeta;
	float Ialpha_filt,Ibeta_filt;
	float theta_e,theta_m;
	float vel_e,vel_m;
	float Id,Iq,Id_filt,Iq_filt;
	float Vd_int,Vq_int;
	/*dq voltage of p.u.*/
	float mod_d,mod_q;
	/*alpha-beta voltage of p.u.*/
	float mod_alpha,mod_beta;
	/*duty of voltage utilization */
	float duty;
	/*duty cycle of abc*/
	float dtc_a,dtc_b,dtc_c;
	int32_t sector;
	/*temprature of power board*/
	float temp;
}FOC_TypeDef;

/**
  * @brief  Clarke transform (abc -> alpha-beta)
  **/
FOC_INLINE void Clarke_Transform(float a, float b, float c, float *alpha, float *beta)
{
	*alpha = a;
	*beta  = (b - c) * ONE_BY_SQRT_3;
}

/**
  * @brief  Inverse Clarke transform (alpha-beta -> abc)
  **/
FOC_INLINE void Inverse_Clarke_Transform(float alpha, float beta, float *a, float *b, float *c)
{
	float half_alpha   = -0.5f * alpha;
	float sqrt3_2_beta = SQRT_3_BY_2 * beta;
	*a = alpha;
	*b = half_alpha + sqrt3_2_beta;
	*c = half_alpha - sqrt3_2_beta;
}

/**
  * @brief  Park transform (alpha-beta -> d-q)
  **/
FOC_INLINE void Park_Transform(float alpha, float beta, float theta, float *d, float *q)
{
	float sin_val;
	float cos_val;
	fast_sincos(theta, &sin_val, &cos_val);

	*d =  alpha * cos_val + beta * sin_val;
	*q = -alpha * sin_val + beta * cos_val;
}

/**
  * @brief  Park transform consuming pre-launched CORDIC sin/cos results
  **/
FOC_INLINE void CORDIC_Park_Transform(float alpha, float beta, float *d, float *q)
{
	float sin_val;
	float cos_val;
	CORDIC_SinCos_Read(&sin_val, &cos_val);

	*d =  alpha * cos_val + beta * sin_val;
	*q = -alpha * sin_val + beta * cos_val;
}

/**
  * @brief  Inverse Park transform (d-q -> alpha-beta)
  **/
FOC_INLINE void Inverse_Park_Transform(float d, float q, float theta, float *alpha, float *beta)
{
	float sin_val;
	float cos_val;
	fast_sincos(theta, &sin_val, &cos_val);

	*alpha = d * cos_val - q * sin_val;
	*beta  = d * sin_val + q * cos_val;
}

/**
  * @brief  Inverse Park transform consuming pre-launched CORDIC sin/cos results
  **/
FOC_INLINE void CORDIC_Inverse_Park_Transform(float d, float q, float *alpha, float *beta)
{
	float sin_val;
	float cos_val;
	CORDIC_SinCos_Read(&sin_val, &cos_val);

	*alpha = d * cos_val - q * sin_val;
	*beta  = d * sin_val + q * cos_val;
}

/**
  * @brief  SVPWM via midpoint (min-max) zero-sequence injection on abc voltages
  **/
FOC_INLINE void SVM_ZeroInjection(float a, float b, float c, float *tA, float *tB, float *tC)
{
	float v_zero = 0.5f * (fast_max_3(a, b, c) + fast_min_3(a, b, c));
	*tA = 0.5f - TWO_BY_3 * (a - v_zero);
	*tB = 0.5f - TWO_BY_3 * (b - v_zero);
	*tC = 0.5f - TWO_BY_3 * (c - v_zero);
}

FOC_INLINE void Set_A_Duty(float duty)
{
	TIM1->CCR1 = (uint16_t)(duty * PWM_TIM_PERIOD);
}

FOC_INLINE void Set_B_Duty(float duty)
{
	TIM1->CCR2 = (uint16_t)(duty * PWM_TIM_PERIOD);
}

FOC_INLINE void Set_C_Duty(float duty)
{
	TIM1->CCR3 = (uint16_t)(duty * PWM_TIM_PERIOD);
}

FOC_INLINE void PWM_TurnOnHighSides(void)
{
	TIM1->CCR1 = (uint16_t)(PWM_TIM_PERIOD);
	TIM1->CCR2 = (uint16_t)(PWM_TIM_PERIOD);
	TIM1->CCR3 = (uint16_t)(PWM_TIM_PERIOD);
}

FOC_INLINE void PWM_TurnOnLowSides(void)
{
	TIM1->CCR1 = 0;
	TIM1->CCR2 = 0;
	TIM1->CCR3 = 0;
}

/**
  * @brief  Recompute d/q current-loop PI gains from R, Ld, Lq and current_bandwidth (Hz)
  **/
FOC_INLINE void FOC_UpdateCurrentPI(MotorControl_TypeDef *MotorControl)
{
	float bandwidth = MotorControl->current_bandwidth * _2PI;
	MotorControl->id_Kp = MotorControl->motor_d_inductance * bandwidth;
	MotorControl->iq_Kp = MotorControl->motor_q_inductance * bandwidth;
	MotorControl->id_Ki = MotorControl->motor_phase_resistance * bandwidth;
	MotorControl->iq_Ki = MotorControl->motor_phase_resistance * bandwidth;
}

void FOC_Voltage(FOC_TypeDef *FOC, float Vd_set, float Vq_set, float phase);
void FOC_Current(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, float phase, float phase_vel);

#endif
