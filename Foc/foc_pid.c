#include "foc_pid.h"

#include <stdbool.h>

#include "utils.h"
#include "hw_conf.h"

/**
	* @brief  Speed loop PI control 
    * @param  *PID: PID struct pointer
	* @param  current_limit: current command limit (A)
    * @param  feedforward: signed compensation current (A)
    * @retval signed current command (A)
 **/
float Speed_PI_Ctrl(PID_TypeDef *PID, float current_limit, float feedforward)
{
	PID->error = PID->ref_value - PID->fbk_value;
	
	/*Keep the integral term during position holding so the speed loop can
	  generate the torque required by a constant external load. Stop integrating
	  only when the output is already saturated in the same direction as the
	  speed error.*/
	float integral_candidate = PID->error_sum + PID->error * PID->Ki * Speed_Ts;
	float proportional = PID->Kp * PID->error + feedforward;
	float unsaturated_output = proportional + integral_candidate;
	bool drives_high = (unsaturated_output > current_limit && PID->error > 0.0f);
	bool drives_low  = (unsaturated_output < -current_limit && PID->error < 0.0f);

	if(!drives_high && !drives_low)
		PID->error_sum = integral_candidate;

	/*A lower current limit also applies to the stored integral.*/
	PID->error_sum = constrain(PID->error_sum, -current_limit, current_limit);
	PID->output = constrain(proportional + PID->error_sum, -current_limit, current_limit);
	
	return PID->output;
}

/**
	* @brief  Clear running PID parameter
    * @param  *PID: PID struct pointer
 **/
void Clear_PID_Param(PID_TypeDef *PID)
{
	PID->ref_value = 0.0f;
	PID->error = 0.0f;
	PID->output = 0.0f;
	PID->error_sum = 0.0f;
}
