#include "foc_run.h"

#include "common_inc.h"
#include "foc_sweep.h"

extern MotorLimit_TypeDef MotorLimit;

/**
	* @brief  Current mode control task
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
 **/
void Task_Current_Mode(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl)
{
	/*The bandwidth sweep writes its DC + sine excitation into is_ref before the
	  dq split, so the current loop stays closed around the injected signal.*/
	if(Sweep.active)
		Sweep_CurrentStep(FOC, MotorControl);

	if(MotorControl->isUseMTPA_FW)
		MTPA_FW_Update(FOC, MotorControl, MotorLimit.max_phase_current, Current_Ts);
	else
	{
		MotorControl->id_ref = 0.0f;
		MotorControl->iq_ref = MotorControl->is_ref;
	}

	FOC_Current(FOC, MotorControl, FOC->theta_e, FOC->vel_e);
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
	
	if(++speedloop_count >= 2)
	{
		if(MotorControl->speedAcc == 0.0f || MotorControl->speedDec == 0.0f)
			MotorControl->isUseSpeedRamp = false;
		else
			MotorControl->isUseSpeedRamp = true;
		
		/*enable speed ramp*/
		if(MotorControl->isUseSpeedRamp == true)
		{
			if(MotorControl->speedRef > MotorControl->speedShadow)
			{
				MotorControl->speedShadow += MotorControl->speedAcc * Speed_Ts;
				if(MotorControl->speedShadow > MotorControl->speedRef)
					MotorControl->speedShadow = MotorControl->speedRef;
			}
			else if(MotorControl->speedRef < MotorControl->speedShadow)
			{
					MotorControl->speedShadow -= MotorControl->speedDec * Speed_Ts;
					if(MotorControl->speedShadow < MotorControl->speedRef)
						MotorControl->speedShadow = MotorControl->speedRef;			
			}
		}
		else
		{
			MotorControl->speedShadow = MotorControl->speedRef;
		}
		PID->Kp = MotorControl->speed_Kp;
		PID->Ki = MotorControl->speed_Ki;
		PID->fbk_value = FOC->vel_m;
		/*Inject after the ramp block: overwriting speedShadow here keeps the
		  ramp from low-passing the excitation and skewing the phase.*/
		if(Sweep.active)
			Sweep_SpeedStep(FOC, MotorControl);
		PID->ref_value  = MotorControl->speedShadow;
		
		MotorControl->is_ref = Speed_PI_Ctrl(PID) * MotorControl->current_output_limit;

		speedloop_count = 0;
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

/**
	* @brief  Position mode control task
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *PID: PID struct pointer
	* @param  *Encoder: encoder struct pointer
 **/
void Task_Position_Mode(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, PID_TypeDef *PID, Encoder_TypeDef *Encoder)
{
	static int speedloop_count;
	static int positionloop_count;
	
	static float pos_ref_last;
	static float pos_err_last;
	
	/*position ref alternated*/
	if(pos_ref_last != MotorControl->posRef)
	{
		MotorControl->posTrajUpdated = true;
		MotorControl->isReachTargetPos = false;
	}
	
	pos_ref_last = MotorControl->posRef;
	
	if(++positionloop_count >= 4)
	{
		if(MotorControl->posTrajUpdated == true)
		{
			/*clear position ref update flag*/
			MotorControl->posTrajUpdated = false;
			
			MotorControl->posShadow = FOC->theta_m;
			
			/*trapezoid profile plan*/
			TRAJ_plan(MotorControl->posRef,
					  MotorControl->posShadow,
					  MotorControl->speedShadow,
					  MotorControl->speed_output_limit,
					  MotorControl->posAcc, 
					  MotorControl->posDec);
		}
		
		/*position error between allowed value*/
		if(fast_abs(FOC->theta_m - MotorControl->posRef) <= MotorControl->pos_error_window)
			MotorControl->isReachTargetPos = true;
			
		TRAJ_eval();
		MotorControl->posShadow = TRAJ_Get_Y();
		MotorControl->speedShadow = TRAJ_Get_Yd();
		
		PID->ref_value = MotorControl->speedShadow;
		
		float pos_err = MotorControl->posShadow - FOC->theta_m;
		float d_err = (pos_err - pos_err_last) / Position_Ts;
		
		float pos_p_output = MotorControl->pos_Kp * pos_err;
		float pos_d_output = MotorControl->pos_Kd * d_err;
			
		/*anti-disturbtion, enhance robustness during trajectory plan*/
		if(MotorControl->isReachTargetPos == false)
		{
			PID->ref_value  += pos_p_output;
			PID->ref_value  = constrain(PID->ref_value, -MotorControl->speed_output_limit, MotorControl->speed_output_limit);
		}
		/* normal position loop without trajectory plan*/
		else
		{
			PID->ref_value = pos_p_output + pos_d_output; 
			PID->ref_value  = constrain(PID->ref_value, -MotorControl->speed_output_limit, MotorControl->speed_output_limit);
		}
		
		pos_err_last = pos_err;
		
		positionloop_count = 0;
	}
	
	if(++speedloop_count >= 2)
	{
		PID->Kp = MotorControl->speed_Kp;
		PID->Ki = MotorControl->speed_Ki;
		
		PID->fbk_value = FOC->vel_m;
		PID->error = PID->ref_value - PID->fbk_value;
		PID->error_sum += PID->error * PID->Ki * Speed_Ts;
		PID->error_sum = constrain(PID->error_sum, -1.0f, 1.0f);
		
		PID->output = PID->Kp * PID->error + PID->error_sum;
		PID->output = constrain(PID->output,-1.0f,1.0f);
	
		MotorControl->is_ref = PID->output * MotorControl->current_output_limit;

		speedloop_count = 0;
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
