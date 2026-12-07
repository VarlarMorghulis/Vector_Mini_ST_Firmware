#include "foc_algorithm.h"

/**
	* @brief  Voltage loop
    * @param  *FOC: FOC struct pointer
	* @param  Vd_set: voltage set in d axis
	* @param  Vq_set: voltage set in q axis
	* @param  phase: electrical angle
 **/
void FOC_Voltage(FOC_TypeDef *FOC, float Vd_set, float Vq_set, float phase)
{
	float va, vb, vc;

	/*low pass filter for Id Iq*/
    UTILS_LP_FAST(FOC->Id_filt, FOC->Id, 0.01f);
    UTILS_LP_FAST(FOC->Iq_filt, FOC->Iq, 0.01f);

	/*d-q voltage in p.u. using bus voltage*/
	float V_to_mod = 1.5f / FOC->Vbus_filt;
	FOC->mod_d 	   = V_to_mod * Vd_set;
	FOC->mod_q 	   = V_to_mod * Vq_set;

	/*over modulation and integral saturation handling*/
    float mod_scalefactor = 0.95f * SQRT_3_BY_2 / __sqrtf(FOC->mod_d * FOC->mod_d + FOC->mod_q * FOC->mod_q);
	FOC->duty = sign_hard(FOC->mod_q) / mod_scalefactor;
    if (mod_scalefactor < 1.0f)
	{
		FOC->mod_d  *= mod_scalefactor;
		FOC->mod_q  *= mod_scalefactor;
    }

	/*inverse park transform*/
	Inverse_Park_Transform(FOC->mod_d, FOC->mod_q, phase, &FOC->mod_alpha, &FOC->mod_beta);

	/*space vector modulation via inverse Clarke + midpoint zero-sequence injection*/
	Inverse_Clarke_Transform(FOC->mod_alpha, FOC->mod_beta, &va, &vb, &vc);
	SVM_ZeroInjection(va, vb, vc, &FOC->dtc_a, &FOC->dtc_b, &FOC->dtc_c);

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
	float va, vb, vc;

	/*the sensorless frame is anti-parallel to the rotor flux (observer angle
	  carries a +pi), so vel_e is -dtheta/dt there; the dq decoupling and the
	  phase-delay compensation below are derived with omega = +dtheta/dt and
	  need the sign flipped. The flux calibration drag passes its own openloop
	  rate in the +dtheta/dt convention and is excluded*/
	if(MotorControl->isUseSensorless && MotorControl->ModeNow != Calib_Motor_R_L_Flux)
		phase_vel = -phase_vel;

	/*pre-launch CORDIC sin/cos on compensated PWM phase while CPU runs PI & clamping*/
	float pwm_phase = phase + phase_vel * Current_Ts;
	CORDIC_SinCos_Start(pwm_phase);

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
	float dec_vd = 0.0f;
	float dec_vq = 0.0f;
	if(MotorControl->isUseCurrentDecoupling == true && MotorControl->ModeNow != Calib_Motor_R_L_Flux)
	{
		float flux_sign = MotorControl->isUseSensorless ? -1.0f : 1.0f;
		dec_vd = -phase_vel * MotorControl->motor_q_inductance * FOC->Iq_filt;
		dec_vq =  phase_vel * (MotorControl->motor_d_inductance * FOC->Id_filt + flux_sign * MotorControl->motor_flux);
	}

	/*record the pre-saturation command voltage for the MTPA/FW voltage loop*/
	FOC->Vd = Vd_pi + dec_vd;
	FOC->Vq = Vq_pi + dec_vq;

	/*apply PI control*/
	FOC->mod_d = V_to_mod * FOC->Vd;
	FOC->mod_q = V_to_mod * FOC->Vq;

	/*d-axis priority voltage limit: d keeps its demand (field weakening acts
	  through it), q takes the rest of the circle; only clamped axes freeze*/
	const float mod_max = 0.95f * SQRT_3_BY_2;
	float mod_mag = __sqrtf(FOC->mod_d * FOC->mod_d + FOC->mod_q * FOC->mod_q);
	FOC->duty = sign_hard(FOC->mod_q) * mod_mag / mod_max;
	if(mod_mag > mod_max)
	{
		if(fast_abs(FOC->mod_d) < mod_max)
			FOC->Vd_int += Ierr_d * MotorControl->id_Ki * Current_Ts;
		else
			FOC->mod_d = copy_sign(mod_max, FOC->mod_d);
		FOC->mod_q = copy_sign(__sqrtf(fast_max(mod_max * mod_max - FOC->mod_d * FOC->mod_d, 0.0f)), FOC->mod_q);
	}
	else
	{
		FOC->Vd_int += Ierr_d * MotorControl->id_Ki * Current_Ts;
		FOC->Vq_int += Ierr_q * MotorControl->iq_Ki * Current_Ts;
	}

	/*inverse park transform (reads pre-launched CORDIC cos/sin with zero stall)*/
	CORDIC_Inverse_Park_Transform(FOC->mod_d, FOC->mod_q, &FOC->mod_alpha, &FOC->mod_beta);

	/*calculate bus current and power*/
    FOC->Ibus = (FOC->mod_d * FOC->Id + FOC->mod_q * FOC->Iq);
    UTILS_LP_FAST(FOC->Ibus_filt, FOC->Ibus, 0.01f);
    FOC->Power_filt = FOC->Vbus_filt * FOC->Ibus_filt;

	/*space vector modulation via inverse Clarke + midpoint zero-sequence injection*/
	Inverse_Clarke_Transform(FOC->mod_alpha, FOC->mod_beta, &va, &vb, &vc);
	SVM_ZeroInjection(va, vb, vc, &FOC->dtc_a, &FOC->dtc_b, &FOC->dtc_c);

	/*set CCR and generate PWM*/
	Set_A_Duty(FOC->dtc_a);
	Set_B_Duty(FOC->dtc_b);
	Set_C_Duty(FOC->dtc_c);
}
