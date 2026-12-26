#include "foc_sensorless.h"

#include "utils.h"
#include "hw_conf.h"

extern MotorLimit_TypeDef MotorLimit;

#define IF_CURRENT_MIN      0.05f		/*amps: below this current-mode drag parks*/
#define IF_SPEED_ZERO_EPS   (0.05f * _2PI)
#define IF_CURR_RAMP_TIME   0.015f
#define IF_HOLD_TIME        0.03f
#define IF_TAPER_TIME       0.06f
#define IF_TAPER_RATIO      0.4f
#define IF_REENTRY_RATIO    0.85f
#define SL_BLEND_TIME       0.04f
#define SL_PLL_KP           800.0f
#define SL_PLL_KI           160000.0f

static float wrap_pi(float a)
{
	if(a > _PI)
		a -= _2PI;
	else if(a < -_PI)
		a += _2PI;
	return a;
}

static float smoothstep(float t)
{
	return t * t * (3.0f - 2.0f * t);
}

static float step_towards(float value, float target, float step)
{
	if(value < target)
		return fast_min(value + step, target);
	if(value > target)
		return fast_max(value - step, target);
	return target;
}

/**
	* @brief  Seed flux observer and PLL from the current I-F drag frame
	* @note   Calls fast_sincos(), so must run before CORDIC_SinCos_StartNorm()
 **/
static void Fluxobserver_Seed(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl,
	Fluxobserver_TypeDef *Fluxobserver, float pre_drag_theta, float sign, float omega_e)
{
	float flux = MotorControl->motor_flux;
	float seed = pre_drag_theta + sign * (_PI * 0.25f);
	float sin_seed;
	float cos_seed;

	fast_sincos(seed, &sin_seed, &cos_seed);
	Fluxobserver->x1_last = -sign * flux * sin_seed;
	Fluxobserver->x2_last =  sign * flux * cos_seed;
	Fluxobserver->x1      = Fluxobserver->x1_last;
	Fluxobserver->x2      = Fluxobserver->x2_last;
	Fluxobserver->i_alpha_last = FOC->Ialpha;
	Fluxobserver->i_beta_last  = FOC->Ibeta;

	Fluxobserver->flux_cached = flux;
	Fluxobserver->flux_sq     = fast_sq(flux);
	Fluxobserver->gamma       = (Fluxobserver->flux_sq > 1.0e-12f) ? (1000.0f / Fluxobserver->flux_sq) : 0.0f;
	Fluxobserver->lambda_est  = flux;

	Fluxobserver->theta_e   = normalizeAngle(fast_atan2(Fluxobserver->x2, Fluxobserver->x1) + _PI);
	Fluxobserver->pll_phase = Fluxobserver->theta_e;
	Fluxobserver->pll_omega = omega_e;
	Fluxobserver->omega_e   = omega_e;
}

/**
	* @brief  Update flux observer (VESC MXLEMMING + lambda adaptation + PLL)
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Fluxobserver: Fluxobserver struct pointer
 **/
static void Fluxobserver_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver)
{
	float mod_to_V = FOC->Vbus_filt * TWO_BY_3;
	float Rs       = MotorControl->motor_phase_resistance;
	float flux     = MotorControl->motor_flux;
	float i_sq     = fast_sq(FOC->Id) + fast_sq(FOC->Iq);
	float Ls       = (i_sq > 0.01f)
		? (MotorControl->motor_d_inductance + (MotorControl->motor_q_inductance - MotorControl->motor_d_inductance) * fast_sq(FOC->Iq) / i_sq)
		: ((MotorControl->motor_d_inductance + MotorControl->motor_q_inductance) * 0.5f);
	float duty_scale;
	float gamma_now;
	float phi_err;
	float err;

	if(flux != Fluxobserver->flux_cached)
	{
		Fluxobserver->flux_cached = flux;
		Fluxobserver->flux_sq     = fast_sq(flux);
		Fluxobserver->gamma       = (Fluxobserver->flux_sq > 1.0e-12f) ? (1000.0f / Fluxobserver->flux_sq) : 0.0f;
		Fluxobserver->lambda_est  = flux;
	}

	/*update input parameters*/
	Fluxobserver->Ialpha = FOC->Ialpha;
	Fluxobserver->Ibeta  = FOC->Ibeta;
	Fluxobserver->Ualpha = FOC->mod_alpha * mod_to_V;
	Fluxobserver->Ubeta  = FOC->mod_beta  * mod_to_V;

	/*MXLEMMING flux integration*/
	Fluxobserver->x1 = Fluxobserver->x1_last
		+ (Fluxobserver->Ualpha - Rs * Fluxobserver->Ialpha) * Current_Ts
		- Ls * (Fluxobserver->Ialpha - Fluxobserver->i_alpha_last);
	Fluxobserver->x2 = Fluxobserver->x2_last
		+ (Fluxobserver->Ubeta  - Rs * Fluxobserver->Ibeta)  * Current_Ts
		- Ls * (Fluxobserver->Ibeta  - Fluxobserver->i_beta_last);
	Fluxobserver->i_alpha_last = Fluxobserver->Ialpha;
	Fluxobserver->i_beta_last  = Fluxobserver->Ibeta;

	duty_scale = constrain(fast_abs(FOC->duty) * FOC->Vbus_filt * 0.025f, 0.05f, 1.0f);
	gamma_now  = Fluxobserver->gamma * duty_scale;

	phi_err = fast_sq(Fluxobserver->lambda_est) - (fast_sq(Fluxobserver->x1) + fast_sq(Fluxobserver->x2));
	Fluxobserver->phi_err    = phi_err;
	Fluxobserver->lambda_est = constrain(
		Fluxobserver->lambda_est + 0.1f * gamma_now * Fluxobserver->lambda_est * (-phi_err) * Current_Ts,
		flux * 0.3f, flux * 2.5f);

	Fluxobserver->x1 = constrain(Fluxobserver->x1, -Fluxobserver->lambda_est, Fluxobserver->lambda_est);
	Fluxobserver->x2 = constrain(Fluxobserver->x2, -Fluxobserver->lambda_est, Fluxobserver->lambda_est);
	Fluxobserver->x1_last = Fluxobserver->x1;
	Fluxobserver->x2_last = Fluxobserver->x2;

	/*anti-parallel rotor-flux convention: theta_e = flux angle + pi, omega_e = -dtheta_e/dt*/
	Fluxobserver->theta_e = normalizeAngle(fast_atan2(Fluxobserver->x2, Fluxobserver->x1) + _PI);

	Fluxobserver->pll_phase = normalizeAngle(Fluxobserver->pll_phase - Fluxobserver->pll_omega * Current_Ts);
	err = wrap_pi(Fluxobserver->theta_e - Fluxobserver->pll_phase);
	Fluxobserver->pll_phase = normalizeAngle(Fluxobserver->pll_phase + SL_PLL_KP * err * Current_Ts);
	Fluxobserver->pll_omega -= SL_PLL_KI * err * Current_Ts;
	Fluxobserver->omega_e    = Fluxobserver->pll_omega;
}

/**
	* @brief  (Re-)enter I-F drag from the flux observer, continuing from the
	*         live angle so the frame handover is bumpless
 **/
static void Sensorless_IfEnter(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl,
	Sensorless_TypeDef *Sensorless, float omega_e, bool from_stall)
{
	SensorlessIF_TypeDef *IF = &Sensorless->if_ctrl;

	Sensorless->state = Sensorless_State_If;
	IF->theta_e = FOC->theta_e;
	IF->timer   = 0.0f;
	Sensorless->blend_err     = 0.0f;
	Sensorless->blend_vel_err = 0.0f;
	Sensorless->redrag_timer  = 0.0f;

	if(from_stall || fast_abs(omega_e) < 0.25f * MotorControl->sl_if_speed)
	{
		IF->rate = 0.0f;
		IF->sign = (MotorControl->ModeNow == Speed_Mode)
			? ((MotorControl->speed_Shadow >= 0.0f) ? 1.0f : -1.0f)
			: ((MotorControl->is_ref >= 0.0f) ? 1.0f : -1.0f);
		IF->drag_current = 0.0f;
		IF->phase = (MotorControl->sl_if_lock > 0.0f) ? IF_Phase_Lock : IF_Phase_Run;
	}
	else
	{
		IF->rate = omega_e;
		IF->sign = (IF->rate >= 0.0f) ? 1.0f : -1.0f;
		IF->drag_current = fast_max(0.0f, MotorControl->is_ref * IF->sign);
		IF->phase = IF_Phase_Run;
	}
}

/**
	* @brief  Park the whole sensorless chain while the motor is disabled
 **/
static void Sensorless_Reset(Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless)
{
	Sensorless->state                = Sensorless_State_If;
	Sensorless->if_ctrl.phase        = IF_Phase_Park;
	Sensorless->if_ctrl.theta_e      = 0.0f;
	Sensorless->if_ctrl.rate         = 0.0f;
	Sensorless->if_ctrl.timer        = 0.0f;
	Sensorless->if_ctrl.sign         = 1.0f;
	Sensorless->if_ctrl.drag_current = 0.0f;
	Sensorless->blend_err            = 0.0f;
	Sensorless->blend_vel_err        = 0.0f;
	Sensorless->redrag_timer         = 0.0f;

	Fluxobserver->i_alpha_last = 0.0f;
	Fluxobserver->i_beta_last  = 0.0f;
	Fluxobserver->x1_last      = 0.0f;
	Fluxobserver->x2_last      = 0.0f;
	Fluxobserver->x1           = 0.0f;
	Fluxobserver->x2           = 0.0f;
	Fluxobserver->theta_e      = 0.0f;
	Fluxobserver->omega_e      = 0.0f;
	Fluxobserver->pll_phase    = 0.0f;
	Fluxobserver->pll_omega    = 0.0f;
	Fluxobserver->lambda_est   = (Fluxobserver->flux_cached > 0.0f) ? Fluxobserver->flux_cached : 0.0f;
}

/**
	* @brief  I-F state machine for Speed_Mode and Current_Mode
 **/
static void IF_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl,
	Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless)
{
	SensorlessIF_TypeDef *IF = &Sensorless->if_ctrl;
	float ramp = MotorControl->sl_if_ramp;
	float accel;

	if(ramp != Sensorless->ramp_cached)
	{
		Sensorless->ramp_cached    = ramp;
		Sensorless->inv_sl_if_ramp = (ramp > 1.0e-6f) ? (1.0f / ramp) : 0.0f;
	}

	accel = (Sensorless->inv_sl_if_ramp > 0.0f)
		? (MotorControl->sl_if_speed * Sensorless->inv_sl_if_ramp)
		: (MotorControl->sl_if_speed * 2.0f);

	if(MotorControl->ModeNow == Speed_Mode)
	{
		float target_we  = MotorControl->speed_Shadow * (float)MotorControl->motor_pole_pairs;
		float i_target   = MotorControl->current_output_limit;
		float ramp_slope = (target_we >= IF->rate) ? MotorControl->speed_Acc : MotorControl->speed_Dec;

		if(MotorControl->isUseSpeedRamp && ramp_slope > 0.0f)
			accel = ramp_slope * (float)MotorControl->motor_pole_pairs;

		switch(IF->phase)
		{
			case IF_Phase_Park:
				IF->rate = 0.0f;
				IF->drag_current = 0.0f;
				IF->timer = 0.0f;
				if(fast_abs(MotorControl->speed_Shadow) >= IF_SPEED_ZERO_EPS)
				{
					IF->sign  = (MotorControl->speed_Shadow >= 0.0f) ? 1.0f : -1.0f;
					IF->phase = (MotorControl->sl_if_lock > 0.0f) ? IF_Phase_Lock : IF_Phase_Run;
				}
			break;

			case IF_Phase_Lock:
				IF->rate = 0.0f;
				if(fast_abs(MotorControl->speed_Shadow) < IF_SPEED_ZERO_EPS &&
				   fast_abs(MotorControl->speed_ref) < IF_SPEED_ZERO_EPS)
				{
					IF->drag_current = 0.0f;
					IF->timer = 0.0f;
					IF->phase = IF_Phase_Park;
					break;
				}
				IF->timer += Current_Ts;
				if(MotorControl->sl_if_lock <= 1.0e-4f)
				{
					IF->drag_current = i_target;
					IF->timer = 0.0f;
					IF->phase = IF_Phase_Run;
				}
				else
				{
					float ramp_t = fast_min(MotorControl->sl_if_lock, 0.01f);
					IF->drag_current = i_target * fast_min(1.0f, IF->timer / ramp_t);
					if(IF->timer >= MotorControl->sl_if_lock)
					{
						IF->drag_current = i_target;
						IF->timer = 0.0f;
						IF->phase = IF_Phase_Run;
					}
				}
			break;

			case IF_Phase_Run:
			{
				float clamped_we = constrain(target_we, -MotorControl->sl_if_speed, MotorControl->sl_if_speed);
				float prev_rate  = IF->rate;

				IF->drag_current = step_towards(IF->drag_current, i_target, (i_target / IF_CURR_RAMP_TIME) * Current_Ts);
				IF->rate = step_towards(IF->rate, clamped_we, accel * Current_Ts);

				if((prev_rate * IF->rate <= 0.0f) && (clamped_we * IF->sign < 0.0f))
				{
					IF->sign    = -IF->sign;
					IF->theta_e = normalizeAngle(IF->theta_e + _PI);
					FOC->Vd_int = -FOC->Vd_int;
					FOC->Vq_int = -FOC->Vq_int;
				}

				IF->theta_e = normalizeAngle(IF->theta_e - IF->rate * Current_Ts);

				if(fast_abs(MotorControl->speed_ref) < IF_SPEED_ZERO_EPS && fast_abs(IF->rate) < 1.0f)
				{
					IF->rate = 0.0f;
					IF->drag_current = 0.0f;
					IF->phase = IF_Phase_Park;
				}
				else if(target_we * IF->sign >= MotorControl->sl_if_speed &&
				        IF->rate * IF->sign >= MotorControl->sl_if_speed * 0.995f)
				{
					IF->rate  = IF->sign * MotorControl->sl_if_speed;
					IF->timer = 0.0f;
					Fluxobserver_Seed(FOC, MotorControl, Fluxobserver, IF->theta_e, IF->sign, IF->rate);
					IF->phase = IF_Phase_Hold;
				}
			}
			break;

			case IF_Phase_Hold:
				if(target_we * IF->sign < MotorControl->sl_if_speed * IF_REENTRY_RATIO)
				{
					IF->phase = IF_Phase_Run;
					IF->timer = 0.0f;
					IF->theta_e = normalizeAngle(IF->theta_e - IF->rate * Current_Ts);
				}
				else
				{
					/*Keep ramping while the PLL settles and drag current tapers.*/
					IF->rate    = step_towards(IF->rate, target_we, accel * Current_Ts);
					IF->theta_e = normalizeAngle(IF->theta_e - IF->rate * Current_Ts);
					Fluxobserver_Update(FOC, MotorControl, Fluxobserver);
					IF->timer += Current_Ts;
					/*Let the PLL settle at full current, then unload the drag
					  frame while the speed PI still tracks the signed current.*/
					float t = constrain((IF->timer - IF_HOLD_TIME) / IF_TAPER_TIME, 0.0f, 1.0f);
					float hold_current = i_target * (1.0f - (1.0f - IF_TAPER_RATIO) * smoothstep(t));
					IF->drag_current = step_towards(IF->drag_current, hold_current, (i_target / IF_CURR_RAMP_TIME) * Current_Ts);
					if(t >= 1.0f)
					{
						MotorControl->speed_Shadow = IF->rate * Sensorless->inv_pole_pairs;
						Sensorless->state = Sensorless_State_Flux;
					}
				}
			break;
		}
	}
	else
	{
		if(fast_abs(MotorControl->is_ref) < IF_CURRENT_MIN)
		{
			IF->rate  = 0.0f;
			IF->timer = 0.0f;
			IF->phase = IF_Phase_Park;
			return;
		}

		switch(IF->phase)
		{
			case IF_Phase_Park:
				IF->rate  = 0.0f;
				IF->timer = 0.0f;
				IF->sign  = (MotorControl->is_ref >= 0.0f) ? 1.0f : -1.0f;
				IF->phase = (MotorControl->sl_if_lock > 0.0f) ? IF_Phase_Lock : IF_Phase_Run;
			break;

			case IF_Phase_Lock:
				IF->rate   = 0.0f;
				IF->timer += Current_Ts;
				if(IF->timer >= MotorControl->sl_if_lock)
				{
					IF->timer = 0.0f;
					IF->phase = IF_Phase_Run;
				}
			break;

			case IF_Phase_Run:
				IF->rate    = step_towards(IF->rate, IF->sign * MotorControl->sl_if_speed, accel * Current_Ts);
				IF->theta_e = normalizeAngle(IF->theta_e - IF->rate * Current_Ts);
				if(fast_abs(IF->rate) >= MotorControl->sl_if_speed * 0.995f)
				{
					IF->rate  = IF->sign * MotorControl->sl_if_speed;
					IF->timer = 0.0f;
					Fluxobserver_Seed(FOC, MotorControl, Fluxobserver, IF->theta_e, IF->sign, IF->rate);
					IF->phase = IF_Phase_Hold;
				}
			break;

			case IF_Phase_Hold:
				IF->rate    = IF->sign * MotorControl->sl_if_speed;
				IF->theta_e = normalizeAngle(IF->theta_e - IF->rate * Current_Ts);
				Fluxobserver_Update(FOC, MotorControl, Fluxobserver);
				IF->timer += Current_Ts;
				if(IF->timer >= IF_HOLD_TIME)
					Sensorless->state = Sensorless_State_Flux;
			break;
		}
	}
}

/**
	* @brief  Initialize sensorless module, called once before the FOC ISR runs
	* @param  *Fluxobserver: Fluxobserver struct pointer
	* @param  *Sensorless: Sensorless struct pointer
 **/
void Sensorless_ParamInit(Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless)
{
	Fluxobserver->flux_cached = -1.0f;
	Fluxobserver->flux_sq     = 0.0f;
	Fluxobserver->gamma       = 10000000.0f;
	Fluxobserver->lambda_est  = 0.0f;

	Sensorless->pole_pairs_cached = 0;
	Sensorless->inv_pole_pairs    = 0.0f;
	Sensorless->ramp_cached       = -1.0f;
	Sensorless->inv_sl_if_ramp    = 0.0f;

	Sensorless_Reset(Fluxobserver, Sensorless);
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
	float theta_out;
	float omega_fbk;
	float omega_frame;
	SensorlessIF_TypeDef *IF = &Sensorless->if_ctrl;
	int32_t pole_pairs;

	/*disabled: park the chain so the next start begins from the I-F drag*/
	if(MotorControl->ModeNow == Motor_Disable)
	{
		Sensorless_Reset(Fluxobserver, Sensorless);
		FOC->vel_e = 0.0f;
		FOC->vel_m = 0.0f;
		/*Keep WDATA/RDATA paired for CORDIC_Park_Transform in FOC20kHzIRQHandler*/
		CORDIC_SinCos_StartNorm(FOC->theta_e);
		return;
	}

	pole_pairs = MotorControl->motor_pole_pairs;
	if(pole_pairs != Sensorless->pole_pairs_cached && pole_pairs > 0)
	{
		Sensorless->pole_pairs_cached = pole_pairs;
		Sensorless->inv_pole_pairs    = 1.0f / (float)pole_pairs;
	}

	if(Sensorless->state == Sensorless_State_If)
	{
		IF_Update(FOC, MotorControl, Fluxobserver, Sensorless);
		theta_out = IF->theta_e;
		omega_frame = omega_fbk = IF->rate;
		if(Sensorless->state == Sensorless_State_Flux)
		{
			Sensorless->blend_err     = wrap_pi(IF->theta_e - Fluxobserver->pll_phase);
			Sensorless->blend_vel_err = IF->rate - Fluxobserver->omega_e;
			IF->timer = 0.0f;
			Sensorless->redrag_timer = 0.0f;
		}
	}
	else
	{
		Fluxobserver_Update(FOC, MotorControl, Fluxobserver);
		theta_out = Fluxobserver->pll_phase;
		omega_frame = omega_fbk = Fluxobserver->omega_e;
		if(IF->timer < SL_BLEND_TIME)
		{
			IF->timer += Current_Ts;
			float t = fast_min(IF->timer / SL_BLEND_TIME, 1.0f);
			float k = smoothstep(t);
			theta_out = normalizeAngle(theta_out + (1.0f - k) * Sensorless->blend_err);
			/*Preserve PLL acceleration by fading only the initial speed offset.*/
			if(MotorControl->ModeNow == Speed_Mode)
				omega_fbk += (1.0f - k) * Sensorless->blend_vel_err;
			else
				omega_fbk = IF->rate + k * (omega_fbk - IF->rate);
			/*omega_frame = -d(theta_out)/dt. Only the current loop needs
			  the phase correction rate, not the mechanical speed PI.*/
			omega_frame += Sensorless->blend_err * (6.0f / SL_BLEND_TIME) * t * (1.0f - t);
		}
	}

	/*theta_out is already normalized to [0, 2*pi); pre-launch Window 2 CORDIC
	  for Park_Transform while CPU runs re-entry checks & mechanical velocity math*/
	FOC->theta_e = theta_out;
	CORDIC_SinCos_StartNorm(theta_out);
	FOC->vel_e = omega_frame;
	FOC->vel_m = omega_fbk * Sensorless->inv_pole_pairs;

	if(Sensorless->state == Sensorless_State_Flux)
	{
		/*Use the actual command and raw PLL speed for re-entry checks.*/
		float target_we = MotorControl->speed_ref * (float)pole_pairs;
		if(MotorControl->ModeNow == Speed_Mode &&
		   fast_abs(Fluxobserver->omega_e) < MotorControl->sl_if_speed * IF_REENTRY_RATIO &&
		   (fast_abs(target_we) < MotorControl->sl_if_speed * IF_REENTRY_RATIO || target_we * Fluxobserver->omega_e < 0.0f))
		{
			Sensorless_IfEnter(FOC, MotorControl, Sensorless, Fluxobserver->omega_e, false);
		}
		else
		{
			float abs_is    = fast_abs(MotorControl->is_ref);
			float abs_omega = fast_abs(Fluxobserver->omega_e);
			float imax      = MotorLimit.max_phase_current;
			bool below_redrag = (abs_is >= imax)
				? (abs_omega < MotorControl->sl_if_speed)
				: (abs_omega * imax < MotorControl->sl_if_speed * abs_is);

			if(below_redrag)
				Sensorless->redrag_timer += Current_Ts;
			else
				Sensorless->redrag_timer = 0.0f;

			if(below_redrag && Sensorless->redrag_timer >= MotorControl->sl_redrag_hyst)
				Sensorless_IfEnter(FOC, MotorControl, Sensorless, Fluxobserver->omega_e, true);
		}
	}
}
