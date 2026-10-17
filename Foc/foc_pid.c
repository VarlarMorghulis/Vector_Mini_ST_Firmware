#include "foc_pid.h"

#include <stdbool.h>

#include "utils.h"
#include "hw_conf.h"

/**
	* @brief  Speed loop PI control 
    * @param  *PID: PID struct pointer
	* @retval output value of PI calculation
 **/
float Speed_PI_Ctrl(PID_TypeDef *PID)
{
	PID->error = PID->ref_value - PID->fbk_value;
	
	/*Keep the integral term during position holding so the speed loop can
	  generate the torque required by a constant external load. Stop integrating
	  only when the output is already saturated in the same direction as the
	  speed error.*/
	float integral_candidate = PID->error_sum + PID->error * PID->Ki * Speed_Ts;
	float unsaturated_output = PID->Kp * PID->error + integral_candidate;
	bool drives_high = (unsaturated_output > 1.0f && PID->error > 0.0f);
	bool drives_low  = (unsaturated_output < -1.0f && PID->error < 0.0f);

	if(!drives_high && !drives_low)
		PID->error_sum = constrain(integral_candidate, -1.0f, 1.0f);
	
	PID->output = PID->Kp * PID->error + PID->error_sum;
	
	PID->output = constrain(PID->output, -1.0f, 1.0f);
	
	return PID->output;
}

/**
	* @brief  Position loop P control 
    * @param  *PID: PID struct pointer
	* @retval output value of PI calculation
 **/
float Position_P_Ctrl(PID_TypeDef *PID)
{
	PID->error = PID->ref_value - PID->fbk_value;
	
	PID->error_sum += PID->error * PID->Ki * Position_Ts;
	
	PID->error_sum = constrain(PID->error_sum, -1.0f, 1.0f);
	
	PID->output = PID->Kp * PID->error;
	
	PID->output= constrain(PID->output, -1.0f, 1.0f);

	return PID->output * PID->output_max;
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
