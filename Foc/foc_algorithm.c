#include "foc_algorithm.h"

#include "utils.h"
#include "hw_conf.h"

//#pragma arm section code = "CCMRAMCODE"
/**
	* @brief  Clarke transform
			  abc coordinate to alpha-beta coordinate
	* @param  a
	* @param  b
	* @param  c
	* @param  *alpha
	* @param  *beta
 **/
void Clarke_Transform(float a, float b, float c, float *alpha, float *beta)
{
    *alpha = a;
    *beta  = (b - c) * ONE_BY_SQRT_3;
}

/**
	* @brief  Inverse clarke transform
			  alpha-beta coordinate to abc coordinate
	* @param  alpha
	* @param  beta
	* @param  *a
	* @param  *b
	* @param  *c
 **/
void Inverse_Clarke_Transform(float alpha, float beta, float *a, float *b, float *c)
{
    *a = alpha;
    *b = -0.5f * alpha + SQRT_3_BY_2 * beta;
    *c = -0.5f * alpha - SQRT_3_BY_2 * beta;
}

/**
	* @brief  Park transform  
	          alpha-beta coordinate to d-q coordinate 
	* @param  alpha
	* @param  beta
	* @param  theta
	* @param  *d
	* @param  *q
 **/
void Park_Transform(float alpha, float beta, float theta, float *d, float *q)
{
	float sin;
	float cos;
	fast_sincos(theta, &sin, &cos);
	
 	*d =  alpha * cos + beta * sin;
	*q = -alpha * sin + beta * cos;
}

/**
	* @brief  Inverse park transform
			  d-q coordinate to alpha-beta coordinate 
	* @param  d
	* @param  q
	* @param  theta
	* @param  *alpha
	* @param  *beta
 **/
void Inverse_Park_Transform(float d, float q, float theta, float *alpha, float *beta)
{
	float sin;
	float cos;
	fast_sincos(theta, &sin, &cos);
	
	*alpha = d * cos - q * sin;
	*beta  = d * sin + q * cos;
}

/**
	* @brief  Space vector modulation 
			  sector judgement method
	* @param  a
	* @param  b
	* @param  c
	* @param  *alpha
	* @param  *beta
 **/
void SVM_SectorJudge(float alpha, float beta, float *tA, float *tB, float *tC ,int32_t *sector)
{
    if (beta >= 0.0f) 
	{
        if (alpha >= 0.0f) 
		{
            //quadrant I
            if (ONE_BY_SQRT_3 * beta > alpha)
                *sector = 2; //*sector v2-v3
            else
                *sector = 1; //*sector v1-v2
        } 
		else 
		{
            //quadrant II
            if (-ONE_BY_SQRT_3 * beta > alpha)
                *sector = 3; //*sector v3-v4
            else
                *sector = 2; //*sector v2-v3
        }
    } 
	else 
	{
        if (alpha >= 0.0f) 
		{
            //quadrant IV
            if (-ONE_BY_SQRT_3 * beta > alpha)
                *sector = 5; //*sector v5-v6
            else
                *sector = 6; //*sector v6-v1
        } 
		else 
		{
            //quadrant III
            if (ONE_BY_SQRT_3 * beta > alpha)
                *sector = 4; //*sector v4-v5
            else
                *sector = 5; //*sector v5-v6
        }
    }

    switch (*sector) 
	{
		// *sector v1-v2
		case 1: 
		{
			// Vector on-times
			float t1 = alpha - ONE_BY_SQRT_3 * beta;
			float t2 = TWO_BY_SQRT_3 * beta;

			// PWM timings
			*tA = (1.0f - t1 - t2) * 0.5f;
			*tB = *tA + t1;
			*tC = *tB + t2;
		} 
		break;

		// *sector v2-v3
		case 2: 
		{
			// Vector on-times
			float t2 =  alpha + ONE_BY_SQRT_3 * beta;
			float t3 = -alpha + ONE_BY_SQRT_3 * beta;

			// PWM timings
			*tB = (1.0f - t2 - t3) * 0.5f;
			*tA = *tB + t3;
			*tC = *tA + t2;
		} 
		break;

		// *sector v3-v4
		case 3: 
		{
			// Vector on-times
			float t3 = TWO_BY_SQRT_3 * beta;
			float t4 = -alpha - ONE_BY_SQRT_3 * beta;

			// PWM timings
			*tB = (1.0f - t3 - t4) * 0.5f;
			*tC = *tB + t3;
			*tA = *tC + t4;
		} 
		break;

		// *sector v4-v5
		case 4: 
		{
			// Vector on-times
			float t4 = -alpha + ONE_BY_SQRT_3 * beta;
			float t5 = -TWO_BY_SQRT_3 * beta;

			// PWM timings
			*tC = (1.0f - t4 - t5) * 0.5f;
			*tB = *tC + t5;
			*tA = *tB + t4;
		} 
		break;

		// *sector v5-v6
		case 5: 
		{
			// Vector on-times
			float t5 = -alpha - ONE_BY_SQRT_3 * beta;
			float t6 =  alpha - ONE_BY_SQRT_3 * beta;

			// PWM timings
			*tC = (1.0f - t5 - t6) * 0.5f;
			*tA = *tC + t5;
			*tB = *tA + t6;
		} 
		break;

		// *sector v6-v1
		case 6: 
		{
			// Vector on-times
			float t6 = -TWO_BY_SQRT_3 * beta;
			float t1 = alpha + ONE_BY_SQRT_3 * beta;

			// PWM timings
			*tA = (1.0f - t6 - t1) * 0.5f;
			*tC = *tA + t1;
			*tB = *tC + t6;
		} 
		break;
    }
}

/**
	* @brief  Set duty cycle of phase A
	* @param  duty: duty cycle of phase A 0-1
 **/
void Set_A_Duty(float duty)
{
	TIM1->CCR1 = (uint16_t)(duty * PWM_TIM_PERIOD);
}

/**
	* @brief  Set duty cycle of phase B
	* @param  duty: duty cycle of phase B 0-1
 **/
void Set_B_Duty(float duty)
{
	TIM1->CCR2 = (uint16_t)(duty * PWM_TIM_PERIOD);
}

/**
	* @brief  Set duty cycle of phase C
	* @param  duty: duty cycle of phase C 0-1
 **/
void Set_C_Duty(float duty)
{
	TIM1->CCR3 = (uint16_t)(duty * PWM_TIM_PERIOD);
}

/**
	* @brief  Voltage loop 
    * @param  *FOC: FOC struct pointer
	* @param  Vd_set: voltage set in d axis 
	* @param  Vq_set: voltage set in q axis
	* @param  phase: electrical angle
 **/
void FOC_Voltage(FOC_TypeDef *FOC, float Vd_set, float Vq_set, float phase)
{
	/*low pass filter for Id Iq*/
    UTILS_LP_FAST(FOC->Id_filt, FOC->Id, 0.01f);
    UTILS_LP_FAST(FOC->Iq_filt, FOC->Iq, 0.01f);
	
	/*d-q voltage in p.u. using bus voltage*/
	float V_to_mod = 1.5f / FOC->Vbus_filt;
	FOC->mod_d 	   = V_to_mod * Vd_set;
	FOC->mod_q 	   = V_to_mod * Vq_set;
	
	/*over modulation and integral saturation handleing*/
    float mod_scalefactor = 0.95f * SQRT_3_BY_2 / fast_sqrt(FOC->mod_d * FOC->mod_d + FOC->mod_q * FOC->mod_q);
	FOC->duty = sign_hard(FOC->mod_q) / mod_scalefactor;
    if (mod_scalefactor < 1.0f) 
	{
		FOC->mod_d  *= mod_scalefactor;
		FOC->mod_q  *= mod_scalefactor;
    }

	/*inverse park transform*/
	Inverse_Park_Transform(FOC->mod_d, FOC->mod_q, phase, &FOC->mod_alpha, &FOC->mod_beta);

	/*space vector modulation*/
	SVM_SectorJudge(FOC->mod_alpha, FOC->mod_beta, &FOC->dtc_a, &FOC->dtc_b, &FOC->dtc_c, &FOC->sector);
	
	/*set CCR and generate PWM*/
	Set_A_Duty(FOC->dtc_a);
	Set_B_Duty(FOC->dtc_b);
	Set_C_Duty(FOC->dtc_c);
}

/**
	* @brief  Current loop 
    * @param  *FOC: FOC struct pointer
    * @param  *MotorControl: MotorControl struct pointer
	* @param  phase: electrical angle
	* @param  phase_vel: electrical angular velocity 
 **/
void FOC_Current(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, float phase, float phase_vel)
{
	/*the sensorless frame is anti-parallel to the rotor flux (observer angle
	  carries a +pi), so vel_e is -dtheta/dt there; the dq decoupling and the
	  phase-delay compensation below are derived with omega = +dtheta/dt and
	  need the sign flipped. The flux calibration drag passes its own openloop
	  rate in the +dtheta/dt convention and is excluded*/
	if(MotorControl->isUseSensorless && MotorControl->ModeNow != Calib_Motor_R_L_Flux)
		phase_vel = -phase_vel;

	/*voltage normalize*/
	float V_to_mod = 1.5f / FOC->Vbus_filt;
	
	/*Runtime bandwidth is in Hz; motor identification retains the baseline gains.*/
	float bandwidth = MotorControl->current_bandwidth * _2PI;

	MotorControl->id_Kp = MotorControl->motor_d_inductance * bandwidth;
	MotorControl->iq_Kp = MotorControl->motor_q_inductance * bandwidth;
	MotorControl->id_Ki = MotorControl->motor_phase_resistance * bandwidth;
	MotorControl->iq_Ki = MotorControl->motor_phase_resistance * bandwidth;

	/*low pass filter for Id Iq*/
    UTILS_LP_FAST(FOC->Id_filt, FOC->Id, 0.1f);
    UTILS_LP_FAST(FOC->Iq_filt, FOC->Iq, 0.1f);
	
	float Ierr_d = MotorControl->id_ref - FOC->Id;
	float Ierr_q = MotorControl->iq_ref - FOC->Iq;
	float Vd_pi  = FOC->Vd_int + Ierr_d * MotorControl->id_Kp;
	float Vq_pi  = FOC->Vq_int + Ierr_q * MotorControl->iq_Kp;
	
	/*dq forward decoupling*/
	float dec_vd = 0;
	float dec_vq = 0;
	if(MotorControl->isUseCurrentDecoupling == true && MotorControl->ModeNow != Calib_Motor_R_L_Flux)
	{
		dec_vd = -phase_vel * MotorControl->motor_q_inductance * FOC->Iq_filt;
		dec_vq =  phase_vel * (MotorControl->motor_d_inductance * FOC->Id_filt + MotorControl->motor_flux);
	}

	/*record the pre-saturation command voltage for the MTPA/FW voltage loop*/
	FOC->Vd = Vd_pi + dec_vd;
	FOC->Vq = Vq_pi + dec_vq;

	/*apply PI control*/
	FOC->mod_d = V_to_mod * FOC->Vd;
	FOC->mod_q = V_to_mod * FOC->Vq;
	
	/*over modulation and integral saturation handleing*/
    float mod_scalefactor = 0.95f * SQRT_3_BY_2 / fast_sqrt(FOC->mod_d * FOC->mod_d + FOC->mod_q * FOC->mod_q);
	FOC->duty = sign_hard(FOC->mod_q) / mod_scalefactor;
	if(mod_scalefactor < 1.0f)
	{
		FOC->mod_d  *= mod_scalefactor;
		FOC->mod_q  *= mod_scalefactor;
	}
	else
	{
		FOC->Vd_int += Ierr_d * MotorControl->id_Ki * Current_Ts;
		FOC->Vq_int += Ierr_q * MotorControl->iq_Ki * Current_Ts;
	}
	
	/*phase compensation*/
	float pwm_phase = phase + phase_vel * Current_Ts;
	/*inverse park transform*/
	Inverse_Park_Transform(FOC->mod_d, FOC->mod_q, pwm_phase, &FOC->mod_alpha, &FOC->mod_beta);
	
	/*calculate bus current and power*/
    FOC->Ibus = (FOC->mod_d * FOC->Id + FOC->mod_q * FOC->Iq);
    UTILS_LP_FAST(FOC->Ibus_filt, FOC->Ibus, 0.01f);
    FOC->Power_filt = FOC->Vbus_filt * FOC->Ibus_filt;
		
	/*space vector modulation*/
	SVM_SectorJudge(FOC->mod_alpha, FOC->mod_beta, &FOC->dtc_a, &FOC->dtc_b, &FOC->dtc_c, &FOC->sector);
	
	/*set CCR and generate PWM*/
	Set_A_Duty(FOC->dtc_a);
	Set_B_Duty(FOC->dtc_b);
	Set_C_Duty(FOC->dtc_c);
}

/**
	* @brief  Turn on all high side mosfets
 **/
void PWM_TurnOnHighSides(void)
{
	TIM1->CCR1 = (uint16_t)(PWM_TIM_PERIOD);
	TIM1->CCR2 = (uint16_t)(PWM_TIM_PERIOD);
	TIM1->CCR3 = (uint16_t)(PWM_TIM_PERIOD);
} 

/**
	* @brief  Turn on all low side mosfets
 **/
void PWM_TurnOnLowSides(void)
{
	TIM1->CCR1 = 0;
	TIM1->CCR2 = 0;
	TIM1->CCR3 = 0;
} 

//#pragma arm section
