#ifndef __FOC_PID_H__
#define __FOC_PID_H__

typedef struct
{
	/*Mechanical speed (rad/s)*/
	float ref_value,fbk_value;
	/*Kp (A per rad/s), Ki (A per rad)*/
	float Kp,Ki;
	float error;        /*speed error (rad/s)*/
	float error_sum;    /*integral current (A)*/
	/*Signed current command (A)*/
	float output;
}PID_TypeDef;

float Speed_PI_Ctrl(PID_TypeDef *PID, float current_limit, float feedforward);
void Clear_PID_Param(PID_TypeDef *PID);

#endif
