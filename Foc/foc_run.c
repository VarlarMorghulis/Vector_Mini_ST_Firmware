#include "foc_run.h"

#include "common_inc.h"
#include "foc_sweep.h"

extern volatile ModeNow_TypeDef ModeLast;
extern MotorLimit_TypeDef MotorLimit;

#define POSITION_SETTLE_SPEED         (0.05f * _2PI) /* 0.05 mechanical Turns/s */
#define POSITION_EXIT_WINDOW_FACTOR   4.0f
#define POSITION_TARGET_SETTLE_CYCLES 100U           /* 20 ms at the 5 kHz position loop */

typedef struct
{
	uint8_t loop_phase;
	float target;
	float pending_target;
	uint16_t target_settle_count;
}PositionLoopState;

static void Position_Reset(PositionLoopState *state,
	MotorControl_TypeDef *MotorControl, PID_TypeDef *PID)
{
	state->loop_phase = 0U;
	state->target = MotorControl->pos_ref;
	state->pending_target = MotorControl->pos_ref;
	state->target_settle_count = POSITION_TARGET_SETTLE_CYCLES;
	MotorControl->posTrajUpdated = true;
	MotorControl->isReachTargetPos = false;
	Clear_PID_Param(PID);
}

/*Latch a host target after 20 ms without changes, keeping the current profile.*/
static void Position_LatchTarget(PositionLoopState *state,
	MotorControl_TypeDef *MotorControl)
{
	if(fast_abs(state->pending_target - MotorControl->pos_ref) > 1.0e-6f)
	{
		state->pending_target = MotorControl->pos_ref;
		state->target_settle_count = 0U;
	}
	else if(state->target_settle_count < POSITION_TARGET_SETTLE_CYCLES)
	{
		state->target_settle_count++;
	}

	if(state->target_settle_count >= POSITION_TARGET_SETTLE_CYCLES &&
	   fast_abs(state->target - state->pending_target) > 1.0e-6f)
	{
		state->target = state->pending_target;
		MotorControl->posTrajUpdated = true;
	}
}

static void Position_UpdateReference(PositionLoopState *state,
	FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, PID_TypeDef *PID)
{
	/*Only mode entry and a new latched target start a profile.*/
	if(MotorControl->pos_Acc <= 0.0f ||
	   MotorControl->pos_Dec <= 0.0f ||
	   MotorControl->speed_output_limit <= 0.0f)
	{
		Traj.profile_done = true;
	}
	else if(MotorControl->posTrajUpdated)
	{
		TRAJ_plan(state->target, FOC->theta_m, FOC->vel_m,
				  MotorControl->speed_output_limit,
				  MotorControl->pos_Acc, MotorControl->pos_Dec);
	}
	MotorControl->posTrajUpdated = false;

	if(Traj.profile_done)
	{
		/*Hold the target through disturbances with zero velocity feed-forward.*/
		MotorControl->pos_Shadow = state->target;
		MotorControl->speed_Shadow = 0.0f;
	}
	else
	{
		TRAJ_eval();
		MotorControl->pos_Shadow = TRAJ_Get_Y();
		MotorControl->speed_Shadow = TRAJ_Get_Yd();
	}

	float pos_err = MotorControl->pos_Shadow - FOC->theta_m;
	float pos_p_output = MotorControl->pos_Kp * pos_err;
	/*D acts on tracking error velocity, preserving the trajectory feed-forward.*/
	float pos_d_output = MotorControl->pos_Kd *
		(MotorControl->speed_Shadow - FOC->vel_m);
	PID->ref_value = MotorControl->speed_Shadow + pos_p_output + pos_d_output;
	PID->ref_value = constrain(PID->ref_value,
		-MotorControl->speed_output_limit, MotorControl->speed_output_limit);

	/*Arrival hysteresis only affects status, never the reference.*/
	float abs_target_error = fast_abs(state->target - FOC->theta_m);
	if(!Traj.profile_done || state->target_settle_count < POSITION_TARGET_SETTLE_CYCLES ||
	   abs_target_error > MotorControl->pos_error_window * POSITION_EXIT_WINDOW_FACTOR)
		MotorControl->isReachTargetPos = false;
	else if(abs_target_error <= MotorControl->pos_error_window &&
	        fast_abs(FOC->vel_m) <= POSITION_SETTLE_SPEED)
		MotorControl->isReachTargetPos = true;
}

/**
	* @brief  Current mode control task
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Encoder: primary encoder struct pointer
 **/
void Task_Current_Mode(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Encoder_TypeDef *Encoder)
{
	/*Measure a single current axis. The allocator would rotate or clip its
	  reference, so bypass it only while the sweep owns the dq commands.*/
	if(Sweep.active)
		Sweep_CurrentStep(FOC, MotorControl);
	else
	{
		const float limit = fast_min(MotorControl->current_output_limit, MotorLimit.max_phase_current);
		const float base_ref = MotorControl->is_ref;
		const float cmd_ref = constrain(base_ref + AntiCogging_Current(Encoder, FOC->vel_m), -limit, limit);
		if(MotorControl->isUseMTPA_FW)
		{
			MotorControl->is_ref = cmd_ref;
			MTPA_FW_Update(FOC, MotorControl, MotorControl->current_output_limit, Current_Ts);
			MotorControl->is_ref = base_ref;
		}
		else
		{
			MotorControl->id_ref = 0.0f;
			MotorControl->iq_ref = cmd_ref;
		}
	}

	FOC_Current(FOC, MotorControl, FOC->theta_e, FOC->vel_e);

	if(Sweep.active && fast_abs(FOC->duty) > 1.0f)
		Sweep_MarkSaturated(SWEEP_SAT_VOLTAGE);
}

/**
	* @brief  Speed mode control task
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *PID: PID struct pointer
	* @param  *Encoder: encoder struct pointer
 **/
void Task_Speed_Mode(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, PID_TypeDef *PID, Encoder_TypeDef *Encoder)
{
	static int speedloop_count;
	const bool if_active = MotorControl->isUseSensorless && Sensorless.state == Sensorless_State_If;

	if(++speedloop_count >= 2)
	{
		/*Start the speed ramp together with the I-F frame after alignment.*/
		if(if_active && Sensorless.if_ctrl.phase == IF_Phase_Lock)
		{
			MotorControl->speed_Shadow = 0.0f;
		}
		else if(MotorControl->isUseSpeedRamp == true)
		{
			if(MotorControl->speed_ref > MotorControl->speed_Shadow)
			{
				if(MotorControl->speed_Acc > 0.0f)
				{
					MotorControl->speed_Shadow += MotorControl->speed_Acc * Speed_Ts;
					if(MotorControl->speed_Shadow > MotorControl->speed_ref)
						MotorControl->speed_Shadow = MotorControl->speed_ref;
				}
				else
				{
					MotorControl->speed_Shadow = MotorControl->speed_ref;
				}
			}
			else if(MotorControl->speed_ref < MotorControl->speed_Shadow)
			{
				if(MotorControl->speed_Dec > 0.0f)
				{
					MotorControl->speed_Shadow -= MotorControl->speed_Dec * Speed_Ts;
					if(MotorControl->speed_Shadow < MotorControl->speed_ref)
						MotorControl->speed_Shadow = MotorControl->speed_ref;
				}
				else
				{
					MotorControl->speed_Shadow = MotorControl->speed_ref;
				}
			}
		}
		else
		{
			MotorControl->speed_Shadow = MotorControl->speed_ref;
		}
		if(!if_active)
		{
			PID->Kp = MotorControl->speed_Kp;
			PID->Ki = MotorControl->speed_Ki;
			PID->fbk_value = FOC->vel_m;
			/*Inject after the ramp block: overwriting speed_Shadow here keeps the
			  ramp from low-passing the excitation and skewing the phase.*/
			if(Sweep.active)
				Sweep_SpeedStep(FOC, MotorControl);
			PID->ref_value  = MotorControl->speed_Shadow;

			float ff = AntiCogging_Current(Encoder, FOC->vel_m);
			MotorControl->is_ref = Speed_PI_Ctrl(PID, MotorControl->current_output_limit, ff);
			if(Sweep.active && fast_abs(PID->output) >= MotorControl->current_output_limit)
				Sweep_MarkSaturated(SWEEP_SAT_CURRENT);
		}

		speedloop_count = 0;
	}

	/* Angle and signed drag current must change on the same 20 kHz tick.
	   Track the applied current in amps for handover to the speed PI. */
	if(if_active)
	{
		MotorControl->is_ref = Sensorless.if_ctrl.sign *
			fast_min(Sensorless.if_ctrl.drag_current, MotorControl->current_output_limit);
		PID->error = 0.0f;
		PID->output = MotorControl->is_ref;
		PID->error_sum = PID->output;
	}

	if(MotorControl->isUseMTPA_FW)
		MTPA_FW_Update(FOC, MotorControl, MotorControl->current_output_limit, Current_Ts);
	else
	{
		MotorControl->id_ref = 0.0f;
		MotorControl->iq_ref = MotorControl->is_ref;
	}

	FOC_Current(FOC, MotorControl, FOC->theta_e, FOC->vel_e);

	if(Sweep.active && fast_abs(FOC->duty) > 1.0f)
		Sweep_MarkSaturated(SWEEP_SAT_VOLTAGE);
}

/**
	* @brief  Position mode control task (phase-staggered outer/middle loops)
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *PID: PID struct pointer
	* @param  *Encoder: encoder struct pointer
 **/
void Task_Position_Mode(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, PID_TypeDef *PID, Encoder_TypeDef *Encoder)
{
	static PositionLoopState state;
	uint8_t phase;

	if(ModeLast != Position_Mode)
		Position_Reset(&state, MotorControl, PID);

	phase = state.loop_phase;
	state.loop_phase = (uint8_t)((phase + 1U) & 0x03U);

	if(phase == 0U)
	{
		/* 5 kHz position loop (every 4th ISR = 200 us): consumes current-cycle
		   FOC->theta_m and FOC->vel_m to update PID->ref_value. */
		Position_LatchTarget(&state, MotorControl);
		Position_UpdateReference(&state, FOC, MotorControl, PID);
	}
	else if((phase & 0x01U) != 0U)
	{
		/* 10 kHz speed loop on odd phases (slots 1 and 3, spaced by 100 us):
		   never collides with Position_UpdateReference / TRAJ_plan, consumes
		   current-cycle FOC->vel_m, and feeds FOC_Current in the same ISR. */
		PID->Kp = MotorControl->speed_Kp;
		PID->Ki = MotorControl->speed_Ki;
		PID->fbk_value = FOC->vel_m;
		float ff = AntiCogging_Current(Encoder, FOC->vel_m);
		MotorControl->is_ref = Speed_PI_Ctrl(PID, MotorControl->current_output_limit, ff);
	}

	if(MotorControl->isUseMTPA_FW)
		MTPA_FW_Update(FOC, MotorControl, MotorControl->current_output_limit, Current_Ts);
	else
	{
		MotorControl->id_ref = 0.0f;
		MotorControl->iq_ref = MotorControl->is_ref;
	}

	FOC_Current(FOC, MotorControl, FOC->theta_e, FOC->vel_e);
}
