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

typedef struct
{
	float Ualpha,Ubeta;
	float Ialpha,Ibeta;

	float sin,cos;

	float gamma;

	float y1_last,y2_last;
	float etax1,etax2;
	float phi_err;
	float x1_last,x2_last;
	float x1,x2;
	float theta_e,omega_e;
	float theta_last,omega_last;
}Fluxobserver_TypeDef;

/*openloop I-F drag (VESC timer_update + m_phase_observer_override): frame
  angle driven by a lock->ramp speed profile, amplitude follows |is_ref|,
  flux observer state pinned to the drag angle for a bumpless handover*/
typedef struct
{
	float theta_e;				/*drag frame angle (elec rad)*/
	float rate;					/*current profile rate (elec rad/s, omega-convention sign)*/
	float timer;				/*profile time (s)*/
	float sign;					/*drag direction, sign(is_ref) latched at entry*/
}SensorlessIF_TypeDef;

typedef struct
{
	SensorlessState_TypeDef state;
	SensorlessIF_TypeDef if_ctrl;
	float redrag_timer;			/*time spent below the current-mapped re-drag speed (s)*/
}Sensorless_TypeDef;

/*module instances, defined in foc_task.c next to MotorControl/FOC/encoders*/
extern Fluxobserver_TypeDef Fluxobserver;
extern Sensorless_TypeDef Sensorless;

void Sensorless_ParamInit(Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless);
void Sensorless_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver, Sensorless_TypeDef *Sensorless);

#endif
