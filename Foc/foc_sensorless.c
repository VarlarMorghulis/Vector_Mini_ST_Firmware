#include "foc_sensorless.h"

#include "utils.h"
#include "hw_conf.h"

extern MotorLimit_TypeDef MotorLimit;

#define IF_CURRENT_MIN	0.05f		/*amps: below this the drag parks silently*/

/**
	* @brief  Update flux observer (Ortega + flux magnitude correction)
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Fluxobserver: Fluxobserver struct pointer
 **/
static void Fluxobserver_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver)
{
	float mod_to_V = FOC->Vbus_filt / 1.5f;
	float Rs   = MotorControl->motor_phase_resistance;
	float Ls   = (MotorControl->motor_d_inductance + MotorControl->motor_q_inductance) * 0.5f;
	float flux = MotorControl->motor_flux;
	float delta_theta = 0.0f;

	/*update input parameters*/
	Fluxobserver->Ialpha = FOC->Ialpha;
	Fluxobserver->Ibeta  = FOC->Ibeta;
	Fluxobserver->Ualpha = FOC->mod_alpha * mod_to_V;
	Fluxobserver->Ubeta  = FOC->mod_beta  * mod_to_V;

	/*flux observer*/
	Fluxobserver->y1_last = -Rs * Fluxobserver->Ialpha + Fluxobserver->Ualpha;
	Fluxobserver->y2_last = -Rs * Fluxobserver->Ibeta  + Fluxobserver->Ubeta;

	Fluxobserver->etax1 = Fluxobserver->x1_last - Ls * Fluxobserver->Ialpha;
	Fluxobserver->etax2 = Fluxobserver->x2_last - Ls * Fluxobserver->Ibeta;

	Fluxobserver->phi_err = fast_sq(flux) - (fast_sq(Fluxobserver->etax1) + fast_sq(Fluxobserver->etax2));

	Fluxobserver->x1 = Current_Ts * (Fluxobserver->y1_last + Fluxobserver->gamma * Fluxobserver->etax1 * Fluxobserver->phi_err) + Fluxobserver->x1_last;
	Fluxobserver->x2 = Current_Ts * (Fluxobserver->y2_last + Fluxobserver->gamma * Fluxobserver->etax2 * Fluxobserver->phi_err) + Fluxobserver->x2_last;

	/*iteration*/
	Fluxobserver->x1_last = Fluxobserver->x1;
	Fluxobserver->x2_last = Fluxobserver->x2;

	Fluxobserver->cos = (Fluxobserver->x1 - Ls * Fluxobserver->Ialpha) / flux;
	Fluxobserver->sin = (Fluxobserver->x2 - Ls * Fluxobserver->Ibeta ) / flux;

	/*calculate angle with atan, the +pi makes the output frame anti-parallel to
	  the rotor flux, so omega_e = -dtheta/dt is the physical rotation direction*/
	Fluxobserver->theta_e = fast_atan2(Fluxobserver->sin,Fluxobserver->cos) + _PI;

	Fluxobserver->theta_e = normalizeAngle(Fluxobserver->theta_e);

	delta_theta = Fluxobserver->theta_last - Fluxobserver->theta_e;

	Fluxobserver->theta_last = Fluxobserver->theta_e;

	if(delta_theta < -4.0f)
		delta_theta += _2PI;
	else if(delta_theta > 4.0f)
		delta_theta -= _2PI;

	UTILS_LP_FAST(Fluxobserver->omega_e, delta_theta / Current_Ts, 0.01f);
}

/**
	* @brief  I-F drag profile: hold the frame for sl_if_lock, then ramp the rate
	*			towards the fixed drag-out speed sl_if_speed
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *IF: IF drag struct pointer
 **/
static void IF_Update(MotorControl_TypeDef *MotorControl, SensorlessIF_TypeDef *IF)
{
	/*no torque demand: hold the profile fresh and keep the frame still, so an
	  idle drive parks silently instead of rotating an empty frame*/
	if(fast_abs(MotorControl->is_ref) < IF_CURRENT_MIN)
	{
		IF->timer = 0.0f;
		IF->rate = 0.0f;
	}
	else
	{
		IF->timer += Current_Ts;

		if(IF->timer < MotorControl->sl_if_lock)
			IF->rate = 0.0f;
		else if(IF->timer < MotorControl->sl_if_lock + MotorControl->sl_if_ramp)
			IF->rate = MotorControl->sl_if_speed * (IF->timer - MotorControl->sl_if_lock) / MotorControl->sl_if_ramp;
		else
			IF->rate = MotorControl->sl_if_speed;
	}

	/*positive torque rotates the drag frame backwards: in the anti-parallel
	  observer convention (theta_e = flux angle + pi) the speed is -dtheta/dt*/
	IF->theta_e = normalizeAngle(IF->theta_e - IF->sign * IF->rate * Current_Ts);
}

/**
	* @brief  (Re-)enter the I-F drag from the flux observer, continuing from the
	*			live angle so the frame handover is bumpless
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Sensorless: Sensorless struct pointer
 **/
static void Sensorless_IfEnter(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Sensorless_TypeDef *Sensorless)
{
	Sensorless->state = Sensorless_State_If;

	/*continue from the current best angle so the frame handover is bumpless*/
	Sensorless->if_ctrl.theta_e = FOC->theta_e;
	Sensorless->if_ctrl.rate = 0.0f;
	Sensorless->if_ctrl.timer = 0.0f;
	Sensorless->if_ctrl.sign = (MotorControl->is_ref >= 0.0f) ? 1.0f : -1.0f;
	Sensorless->redrag_timer = 0.0f;
}

/**
	* @brief  Park the whole sensorless chain, called while the motor is disabled
	* @param  *Sensorless: Sensorless struct pointer
 **/
static void Sensorless_Reset(Sensorless_TypeDef *Sensorless)
{
	Sensorless->state = Sensorless_State_If;

	Sensorless->if_ctrl.theta_e = 0.0f;
	Sensorless->if_ctrl.rate = 0.0f;
	Sensorless->if_ctrl.timer = 0.0f;
	Sensorless->if_ctrl.sign = 1.0f;
	Sensorless->redrag_timer = 0.0f;
}

/**
	* @brief  Initialize sensorless module, called once before the FOC ISR runs
	* @param  *Fluxobserver: Fluxobserver struct pointer
	* @param  *Sensorless: Sensorless struct pointer
 **/
void Sensorless_ParamInit(Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless)
{
	Fluxobserver->gamma = 100000000.0f;

	Sensorless_Reset(Sensorless);
}

/**
	* @brief  Sensorless top level, runs every FOC cycle when isUseSensorless
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Fluxobserver: Fluxobserver struct pointer
	* @param  *Sensorless: Sensorless struct pointer
 **/
void Sensorless_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless)
{
	float theta_out, omega_out;

	/*disabled: park the chain so the next start begins from the I-F drag*/
	if(MotorControl->ModeNow == Motor_Disable)
	{
		Sensorless_Reset(Sensorless);
		return;
	}

	/*the drag pins the observer state to the drag-angle mid-point every cycle:
	  at handover the observer is already converged on the rotor (VESC
	  m_phase_observer_override) and the handover carries no angle step. The
	  I-f equilibrium puts the rotor flux between the frame d axis and the
	  current vector (frame + 90deg), the pin sits at their middle*/
	if(Sensorless->state == Sensorless_State_If)
	{
		float seed = Sensorless->if_ctrl.theta_e + Sensorless->if_ctrl.sign * (_PI * 0.25f);

		Fluxobserver->x1_last = -MotorControl->motor_flux * fast_sin(seed);
		Fluxobserver->x2_last =  MotorControl->motor_flux * fast_cos(seed);
	}

	Fluxobserver_Update(FOC, MotorControl, Fluxobserver);

	theta_out = Fluxobserver->theta_e;
	omega_out = Fluxobserver->omega_e;

	switch(Sensorless->state)
	{
		case Sensorless_State_If:
		{
			IF_Update(MotorControl, &Sensorless->if_ctrl);

			theta_out = Sensorless->if_ctrl.theta_e;
			omega_out = Sensorless->if_ctrl.sign * Sensorless->if_ctrl.rate;

			/*profile complete: release the pin, the observer takes over from the
			  state it was seeded into*/
			if(Sensorless->if_ctrl.timer >= MotorControl->sl_if_lock + MotorControl->sl_if_ramp)
				Sensorless->state = Sensorless_State_Flux;
		}
		break;

		case Sensorless_State_Flux:
		default:
		break;
	}

	/*stall re-drag: below the current-mapped drag-out speed for sl_redrag_hyst
	  seconds the I-F drag re-engages (VESC foc_sl_openloop_hyst); the current
	  mapping keeps an idle drive from cycling empty drags*/
	if(Sensorless->state != Sensorless_State_If)
	{
		float redrag_speed = MotorControl->sl_if_speed *
		                     constrain(fast_abs(MotorControl->is_ref) / MotorLimit.max_phase_current, 0.0f, 1.0f);

		if(fast_abs(Fluxobserver->omega_e) < redrag_speed)
			Sensorless->redrag_timer += Current_Ts;
		else
			Sensorless->redrag_timer = 0.0f;

		if(Sensorless->redrag_timer >= MotorControl->sl_redrag_hyst)
			Sensorless_IfEnter(FOC, MotorControl, Sensorless);
	}

	FOC->theta_e = normalizeAngle(theta_out);
	FOC->vel_e = omega_out;
	FOC->vel_m = omega_out / (float)MotorControl->motor_pole_pairs;
}
