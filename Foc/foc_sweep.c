#include "foc_sweep.h"

#include "common_inc.h"

Sweep_TypeDef Sweep;

extern MotorControl_TypeDef MotorControl;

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
	Sweep.sample_count = 0U;
}

/**
	* @brief  Release the excitation and report the sweep as finished
 **/
static void Sweep_ClearExcitation(void)
{
	Sweep.active = false;
	Sweep_ResetAccumulator();
	MotorControl.is_ref = 0.0f;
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
		const float inv = 2.0f / (float)Sweep.sample_count;
		re = Sweep.acc_re * inv;
		im = Sweep.acc_im * inv;
	}

	if(Sweep_OnPoint != NULL)
		Sweep_OnPoint((uint8_t)Sweep.point_index,
					  Sweep.mode,
					  Sweep.point_count,
					  Sweep.freq,
					  re,
					  im,
					  Sweep.amp_ref);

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

	Sweep.phase += Sweep.phase_inc;
	if(Sweep.phase >= _2PI)
	{
		Sweep.phase -= _2PI;
		Sweep.period_count++;
	}

	/*Close the point on an exact period boundary so the accumulation window
	  always holds a whole number of excitation periods and no leakage occurs.*/
	if(Sweep.period_count >= (uint16_t)(Sweep.settle_periods + Sweep.integ_periods))
	{
		Sweep_FinishPoint();
		return;
	}

	/*Sweep.phase is bounded in [0, _2PI), so feed CORDIC directly without
	  angle wrapping; one 6-cycle hardware op returns both cos and sin.*/
	CORDIC_SinCos_StartNorm(Sweep.phase);
	CORDIC_SinCos_Read(&s, &c);
	ref = Sweep.dc_ref + Sweep.amp_ref * s;

	if(Sweep.mode == SWEEP_MODE_SPEED)
		MotorControl->speed_Shadow = ref;
	else
		MotorControl->is_ref = ref;

	if(Sweep.period_count >= Sweep.settle_periods)
	{
		Sweep.acc_re += fb * c;
		Sweep.acc_im += fb * s;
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
	Sweep.iq_dc = 5.0f;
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
	* @retval true when the configuration is valid and the sweep was armed
 **/
bool Sweep_Start(uint8_t mode, uint8_t flags)
{
	float f_start;
	float f_end;
	float dc;
	float amp;
	uint16_t points;
	uint16_t settle;
	uint16_t integ;
	uint32_t primask;

	if(mode == SWEEP_MODE_CURRENT)
	{
		f_start = Sweep.cur_f_start;
		f_end = Sweep.cur_f_end;
		points = Sweep.cur_points;
		settle = Sweep.cur_settle;
		integ = Sweep.cur_integ;
		dc = Sweep.iq_dc;
		amp = Sweep.iq_amp;
	}
	else if(mode == SWEEP_MODE_SPEED)
	{
		f_start = Sweep.spd_f_start;
		f_end = Sweep.spd_f_end;
		points = Sweep.spd_points;
		settle = Sweep.spd_settle;
		integ = Sweep.spd_integ;
		dc = Sweep.spd_dc;
		amp = Sweep.spd_amp;
	}
	else
	{
		return false;
	}

	if(points < 2U || points > SWEEP_MAX_POINTS)
		return false;
	if(f_start <= 0.0f || f_end <= f_start)
		return false;
	if(settle == 0U || integ == 0U)
		return false;
	/*Without an excitation amplitude the lock-in would only measure noise.*/
	if(amp <= 0.0f)
		return false;

	primask = __get_PRIMASK();
	__disable_irq();

	Sweep.active = false;
	Sweep.mode = mode;
	Sweep.flags = flags;
	Sweep.point_index = 0U;
	Sweep.point_count = points;
	Sweep.freq = f_start;
	Sweep.start_freq = f_start;
	Sweep.freq_ratio = powf(f_end / f_start, 1.0f / (float)(points - 1U));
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
	return true;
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
	* @brief  Advance the current-loop sweep by one 20 kHz FOC step
 **/
void Sweep_CurrentStep(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl)
{
	if(!Sweep.active)
		return;
	Sweep_Step(MotorControl, FOC->Iq);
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
