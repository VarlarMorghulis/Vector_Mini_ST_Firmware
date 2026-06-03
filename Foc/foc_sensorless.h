#ifndef __FOC_SENSORLESS_H__
#define __FOC_SENSORLESS_H__

#include "data_type.h"
#include "foc_algorithm.h"

typedef enum
{
	Sensorless_State_HFI = 0,
	Sensorless_State_BlendToFlux,
	Sensorless_State_Flux,
	Sensorless_State_BlendToHFI
}SensorlessState_TyepeDef;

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

typedef struct
{
	bool init;
	float ialpha,ibeta;
	float ialpha_x1,ibeta_x1;
	float ialpha_x2,ibeta_x2;
	float inj_sign;
	float uinj;
	float inject_scale;
	float ialpha_h,ibeta_h;
	float ialpha_h_x1,ibeta_h_x1;
	float id;
	float id_x1;
	float id_x2;
	float id_h;
	float pll_kp,pll_ki;
	float kp_output,ki_output;
	float pll_output;
	float theta_e,omega_e;
	float theta_last,omega_last;
	SensorlessState_TyepeDef sensorless_state;
	float blend_factor;
	float hfi_to_flux_speed;
	float flux_to_hfi_speed;
	float update_warmup_margin;
	float blend_step;
	uint16_t flux_update_count;
	uint16_t flux_update_div;
	uint16_t hfi_update_count;
	uint16_t hfi_update_div;
	uint16_t hfi_valid_count;
	uint16_t hfi_valid_count_min;
}HFI_TypeDef;

void Fluxobserver_ParamInit(Fluxobserver_TypeDef *Fluxobserver);
void Fluxobserver_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver);
void HFI_ParamInit(HFI_TypeDef *HFI);
void HFI_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, HFI_TypeDef *HFI);
float Observer_GetElePhase(Fluxobserver_TypeDef *Fluxobserver);
float Observer_GetEleVel(Fluxobserver_TypeDef *Fluxobserver);
float HFI_GetElePhase(HFI_TypeDef *HFI);
void Sensorless_StateChange(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver, HFI_TypeDef *HFI);

#endif
