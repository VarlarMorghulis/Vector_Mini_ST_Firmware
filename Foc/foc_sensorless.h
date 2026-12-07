#ifndef __FOC_SENSORLESS_H__
#define __FOC_SENSORLESS_H__

#include "data_type.h"
#include "foc_algorithm.h"

/*sensorless sub-states: openloop I-F drag carries the motor from standstill
  up to the flux observer's usable speed, then hands over; if the observer
  loses the rotor afterwards the drag re-engages (stall recovery)*/
typedef enum
{
	Sensorless_State_If = 0,
	Sensorless_State_Flux
}SensorlessState_TypeDef;

typedef enum
{
	IF_Phase_Park = 0,
	IF_Phase_Lock,
	IF_Phase_Run,
	IF_Phase_Hold
}SensorlessIfPhase_TypeDef;

typedef struct
{
	float Ualpha,Ubeta;
	float Ialpha,Ibeta;

	float flux_cached;
	float flux_sq;
	float gamma;
	float lambda_est;

	float i_alpha_last,i_beta_last;
	float phi_err;
	float x1_last,x2_last;
	float x1,x2;
	float theta_e,omega_e;
	float pll_phase,pll_omega;
}Fluxobserver_TypeDef;

/*openloop I-F drag (VESC timer_update + m_phase_observer_override): frame
  angle driven by a lock->ramp->hold speed profile, amplitude follows
  drag_current in Speed_Mode or is_ref in Current_Mode, flux observer
  seeded and converged during hold for a bumpless handover*/
typedef struct
{
	SensorlessIfPhase_TypeDef phase;
	float theta_e;				/*drag frame angle (elec rad)*/
	float rate;					/*current profile rate (elec rad/s, omega-convention sign)*/
	float timer;				/*profile time (s)*/
	float sign;					/*drag direction (+1.0 or -1.0)*/
	float drag_current;			/*unsigned drag current amplitude for Speed_Mode (A)*/
}SensorlessIF_TypeDef;

typedef struct
{
	SensorlessState_TypeDef state;
	SensorlessIF_TypeDef if_ctrl;
	float blend_err;			/*handover angle residual decayed to 0 over SL_BLEND_TIME (rad)*/
	float redrag_timer;			/*time spent below the current-mapped re-drag speed (s)*/
	int32_t pole_pairs_cached;
	float inv_pole_pairs;
	float ramp_cached;
	float inv_sl_if_ramp;
}Sensorless_TypeDef;

/*module instances, defined in foc_task.c next to MotorControl/FOC/encoders*/
extern Fluxobserver_TypeDef Fluxobserver;
extern Sensorless_TypeDef Sensorless;

void Sensorless_ParamInit(Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless);
void Sensorless_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless);

#endif
