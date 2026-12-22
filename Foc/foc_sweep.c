#include "foc_sweep.h"

#include "common_inc.h"

Sweep_TypeDef Sweep;

extern MotorControl_TypeDef MotorControl;
extern MotorLimit_TypeDef MotorLimit;

static float Sweep_Limit(uint8_t mode)
{
	return mode == SWEEP_MODE_SPEED
		? fast_min(MotorControl.speed_output_limit, MotorLimit.max_speed)
		: fast_min(MotorControl.current_output_limit, MotorLimit.max_phase_current);
}

static Sweep_PointCallback Sweep_OnPoint;
static Sweep_DoneCallback Sweep_OnDone;

/**
	* @brief  Recompute the per-step phase increment for the current point
 **/
static void Sweep_UpdatePhaseInc(void)
{
	/*The speed loop runs every second FOC interrupt, so its excitation is
	  advanced at Speed_Ts rather than Current_Ts.*/
	const float ts = (Sweep.mode == SWEEP_MODE_SPEED) ? Speed_Ts : Current_Ts;
	Sweep.phase_inc = _2PI * Sweep.freq * ts;
}

/**
	* @brief  Clear the phase accumulator and lock-in accumulators
 **/
static void Sweep_ResetAccumulator(void)
{
	Sweep.phase = 0.0f;
	Sweep.period_count = 0U;
	Sweep.acc_re = 0.0f;
	Sweep.acc_im = 0.0f;
	Sweep.acc_dc = 0.0f;
	Sweep.acc_c = 0.0f;
	Sweep.acc_s = 0.0f;
	Sweep.sample_count = 0U;
	Sweep.sat_flags = SWEEP_SAT_NONE;
}

/**
	* @brief  Release the excitation and report the sweep as finished
 **/
static void Sweep_ClearExcitation(void)
{
	Sweep.active = false;
	Sweep_ResetAccumulator();
	MotorControl.is_ref = 0.0f;
	MotorControl.id_ref = 0.0f;
	MotorControl.iq_ref = 0.0f;
	MotorControl.speed_Shadow = 0.0f;
	__DMB();
}

/**
	* @brief  Publish the finished point and move on, or end the sweep
 **/
static void Sweep_FinishPoint(void)
{
	float re = 0.0f;
	float im = 0.0f;

	if(Sweep.sample_count > 0U)
	{
		const float inv_n = 1.0f / (float)Sweep.sample_count;
		const float mean = Sweep.acc_dc * inv_n;
		const float inv2 = 2.0f * inv_n;
		re = (Sweep.acc_re - mean * Sweep.acc_c) * inv2;
		im = (Sweep.acc_im - mean * Sweep.acc_s) * inv2;
	}

	if(Sweep_OnPoint != NULL)
		Sweep_OnPoint((uint8_t)Sweep.point_index,
					  Sweep.mode,
					  Sweep.point_count,
					  Sweep.freq,
					  re,
					  im,
					  Sweep.amp_ref,
					  Sweep.sat_flags);

	Sweep.point_index++;
	if(Sweep.point_index >= Sweep.point_count)
	{
		Sweep_ClearExcitation();
		if(Sweep_OnDone != NULL)
			Sweep_OnDone(SWEEP_DONE_COMPLETED, (uint8_t)Sweep.point_count);
		return;
	}

	Sweep.freq *= Sweep.freq_ratio;
	Sweep_UpdatePhaseInc();
	Sweep_ResetAccumulator();
}

/**
	* @brief  One excitation/lock-in step, shared by both loops
	* @param  MotorControl: runtime control structure to drive
	* @param  fb: feedback value (Iq in A, or mechanical speed in rad/s)
 **/
static void Sweep_Step(MotorControl_TypeDef *MotorControl, float fb)
{
	float s;
	float c;
	float ref;

	/* A limit may have been reduced since START. Do not clip a measured sine. */
	if(fast_abs(Sweep.dc_ref) + Sweep.amp_ref > Sweep_Limit(Sweep.mode))
	{
		Sweep_Abort(SWEEP_DONE_FAULT);
		return;
	}
	Sweep.phase += Sweep.phase_inc;
	if(Sweep.phase >= _2PI)
	{
		Sweep.phase -= _2PI;
		Sweep.period_count++;
	}

	/*Close the point on an exact period boundary so the accumulation window
	  always holds a whole number of excitation periods and no leakage occurs.
	  If more points remain, fall through so the new point immediately writes
	  its reference without a 1-step drop back to speed_ref.*/
	if(Sweep.period_count >= (uint16_t)(Sweep.settle_periods + Sweep.integ_periods))
	{
		Sweep_FinishPoint();
		if(!Sweep.active)
			return;
	}

	/*Sweep.phase is bounded in [0, _2PI), so feed CORDIC directly without
	  angle wrapping; one 6-cycle hardware op returns both cos and sin.*/
	CORDIC_SinCos_StartNorm(Sweep.phase);
	CORDIC_SinCos_Read(&s, &c);
	ref = Sweep.dc_ref + Sweep.amp_ref * s;

	if(Sweep.mode == SWEEP_MODE_SPEED)
		MotorControl->speed_Shadow = ref;
	else if(Sweep.mode == SWEEP_MODE_CURRENT_ID)
	{
		MotorControl->id_ref = ref;
		MotorControl->iq_ref = 0.0f;
		MotorControl->is_ref = 0.0f;
	}
	else
	{
		MotorControl->id_ref = 0.0f;
		MotorControl->iq_ref = ref;
		MotorControl->is_ref = ref;
	}

	if(Sweep.period_count >= Sweep.settle_periods)
	{
		Sweep.acc_re += fb * c;
		Sweep.acc_im += fb * s;
		Sweep.acc_dc += fb;
		Sweep.acc_c += c;
		Sweep.acc_s += s;
		Sweep.sample_count++;
	}
}

/**
	* @brief  Initialize the sweep module with its transport callbacks
 **/
void Sweep_Init(Sweep_PointCallback on_point, Sweep_DoneCallback on_done)
{
	Sweep_OnPoint = on_point;
	Sweep_OnDone = on_done;
	Sweep_ClearExcitation();

	/*These are transient analysis settings kept in RAM only, so they must be
	  seeded here: Param_Download() skips Param_Return_Default() whenever the
	  stored flash version still matches.*/
	Sweep.id_dc = 0.0f;
	Sweep.id_amp = 1.0f;
	Sweep.iq_dc = 0.0f;
	Sweep.iq_amp = 1.0f;
	Sweep.spd_dc = 0.0f;
	Sweep.spd_amp = 0.0f;
	Sweep.cur_f_start = 1.0f;
	Sweep.cur_f_end = 1000.0f;
	Sweep.cur_points = 30U;
	Sweep.cur_settle = 5U;
	Sweep.cur_integ = 10U;
	Sweep.spd_f_start = 0.5f;
	Sweep.spd_f_end = 200.0f;
	Sweep.spd_points = 20U;
	Sweep.spd_settle = 5U;
	Sweep.spd_integ = 10U;
}

/**
	* @brief  Start a sweep using the configuration currently held in RAM
	* @retval SWEEP_ACCEPTED or a specific rejection reason
 **/
SweepStartResult Sweep_Start(uint8_t mode, uint8_t flags)
{
	float f_start;
	float f_end;
	float f_max;
	float dc;
	float amp;
	uint16_t points;
	uint16_t settle;
	uint16_t integ;
	uint32_t primask;

	if(mode == SWEEP_MODE_CURRENT || mode == SWEEP_MODE_CURRENT_ID)
	{
		f_start = Sweep.cur_f_start;
		f_end = Sweep.cur_f_end;
		f_max = 4000.0f;
		points = Sweep.cur_points;
		settle = Sweep.cur_settle;
		integ = Sweep.cur_integ;
		dc = (mode == SWEEP_MODE_CURRENT_ID) ? Sweep.id_dc : Sweep.iq_dc;
		amp = (mode == SWEEP_MODE_CURRENT_ID) ? Sweep.id_amp : Sweep.iq_amp;
	}
	else if(mode == SWEEP_MODE_SPEED)
	{
		f_start = Sweep.spd_f_start;
		f_end = Sweep.spd_f_end;
		f_max = 1000.0f;
		points = Sweep.spd_points;
		settle = Sweep.spd_settle;
		integ = Sweep.spd_integ;
		dc = Sweep.spd_dc;
		amp = Sweep.spd_amp;
	}
	else
	{
		return SWEEP_REJECT_MODE;
	}

	if(points < 2U || points > SWEEP_MAX_POINTS)
		return SWEEP_REJECT_POINTS;
	if(f_start <= 0.0f || f_end <= f_start || f_end > f_max)
		return SWEEP_REJECT_FREQUENCY;
	if(settle == 0U || integ == 0U)
		return SWEEP_REJECT_PERIODS;
	/*Without an excitation amplitude the lock-in would only measure noise.*/
	if(amp <= 0.0f)
		return SWEEP_REJECT_AMPLITUDE;
	if(fast_abs(dc) + amp > Sweep_Limit(mode))
		return SWEEP_REJECT_LIMIT;

	float freq_ratio = powf(f_end / f_start, 1.0f / (float)(points - 1U));
	SweepStartResult result = SWEEP_ACCEPTED;
	primask = __get_PRIMASK();
	__disable_irq();

	if(MotorControl.ErrorNow != No_Error)
		result = SWEEP_REJECT_FAULT;
	else if(Sweep.active)
		result = SWEEP_REJECT_ACTIVE;
	else if(MotorControl.ModeNow != (mode == SWEEP_MODE_SPEED ? Speed_Mode : Current_Mode))
		result = SWEEP_REJECT_CONTROL_MODE;
	else if(mode == SWEEP_MODE_SPEED && MotorControl.isUseSensorless && Sensorless.state == Sensorless_State_If)
		result = SWEEP_REJECT_SENSORLESS_IF;
	if(result != SWEEP_ACCEPTED)
	{
		if(primask == 0U)
			__enable_irq();
		return result;
	}
	Sweep.mode = mode;
	Sweep.flags = flags;
	Sweep.point_index = 0U;
	Sweep.point_count = points;
	Sweep.freq = f_start;
	Sweep.start_freq = f_start;
	Sweep.freq_ratio = freq_ratio;
	Sweep.dc_ref = dc;
	Sweep.amp_ref = amp;
	Sweep.settle_periods = settle;
	Sweep.integ_periods = integ;
	Sweep_ResetAccumulator();
	Sweep_UpdatePhaseInc();
	Sweep.active = true;
	__DMB();

	if(primask == 0U)
		__enable_irq();
	return SWEEP_ACCEPTED;
}

/**
	* @brief  Stop the sweep, drop the excitation and report why
	* @param  reason: one of SWEEP_DONE_*
	* @note   Idempotent: an already inactive sweep reports nothing, so a fault
	*         and a disconnect racing each other cannot emit two DONE frames.
 **/
void Sweep_Abort(uint8_t reason)
{
	uint8_t reported;
	uint32_t primask;

	primask = __get_PRIMASK();
	__disable_irq();
	if(!Sweep.active)
	{
		if(primask == 0U)
			__enable_irq();
		return;
	}
	reported = (uint8_t)Sweep.point_index;
	Sweep_ClearExcitation();
	if(primask == 0U)
		__enable_irq();

	if(Sweep_OnDone != NULL)
		Sweep_OnDone(reason, reported);
}

/**
	* @brief  Record control-loop saturation during the active integration window
 **/
void Sweep_MarkSaturated(uint8_t mask)
{
	if(Sweep.active && Sweep.period_count >= Sweep.settle_periods)
		Sweep.sat_flags |= mask;
}

/**
	* @brief  Advance the current-loop sweep by one 20 kHz FOC step
 **/
void Sweep_CurrentStep(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl)
{
	if(!Sweep.active)
		return;
	const float fb = (Sweep.mode == SWEEP_MODE_CURRENT_ID) ? FOC->Id : FOC->Iq;
	Sweep_Step(MotorControl, fb);
}

/**
	* @brief  Advance the speed-loop sweep by one 10 kHz speed-loop step
 **/
void Sweep_SpeedStep(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl)
{
	if(!Sweep.active)
		return;
	Sweep_Step(MotorControl, FOC->vel_m);
}
