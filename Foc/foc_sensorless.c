#include "foc_sensorless.h"

#include "utils.h"
#include "hw_conf.h"

/**
	* @brief  Initialize flux observer parameters
	* @param  *Fluxobserver: flux observer struct pointer
 **/
void Fluxobserver_ParamInit(Fluxobserver_TypeDef *Fluxobserver)
{
	Fluxobserver->gamma = 100000000.0f;
}

/**
	* @brief  Update flux observer
    * @param  *MotorControl: MotorControl struct pointer
	  @param  *Fluxobserver: Fluxobserver struct pointer  
 **/
void Fluxobserver_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver)
{
	float mod_to_V = FOC->Vbus_filt / 1.5f;
	float Rs   = MotorControl->motor_phase_resistance;
	float Ls   = (MotorControl->motor_d_inductance + MotorControl->motor_q_inductance) * 0.5f;
	float flux = MotorControl->motor_flux;
	float delta_theta = 0.0f;
	
	/*update input parameters*/
	Fluxobserver->Ialpha = FOC->Ialpha;
	Fluxobserver->Ibeta  = FOC->Ibeta;
	Fluxobserver->Ualpha = FOC->mod_alpha * mod_to_V;
	Fluxobserver->Ubeta  = FOC->mod_beta  * mod_to_V;
	
	/*flux observer*/
	Fluxobserver->y1_last = -Rs * Fluxobserver->Ialpha + Fluxobserver->Ualpha;
	Fluxobserver->y2_last = -Rs * Fluxobserver->Ibeta  + Fluxobserver->Ubeta;
	
	Fluxobserver->etax1 = Fluxobserver->x1_last - Ls * Fluxobserver->Ialpha;
	Fluxobserver->etax2 = Fluxobserver->x2_last - Ls * Fluxobserver->Ibeta;
	
	Fluxobserver->phi_err = fast_sq(flux) - (fast_sq(Fluxobserver->etax1) + fast_sq(Fluxobserver->etax2));
	
	Fluxobserver->x1 = Current_Ts * (Fluxobserver->y1_last + Fluxobserver->gamma * Fluxobserver->etax1 * Fluxobserver->phi_err) + Fluxobserver->x1_last;
	Fluxobserver->x2 = Current_Ts * (Fluxobserver->y2_last + Fluxobserver->gamma * Fluxobserver->etax2 * Fluxobserver->phi_err) + Fluxobserver->x2_last;
	
	/*iteration*/
	Fluxobserver->x1_last = Fluxobserver->x1;
	Fluxobserver->x2_last = Fluxobserver->x2;
	
	Fluxobserver->cos = (Fluxobserver->x1 - Ls * Fluxobserver->Ialpha) / flux;
	Fluxobserver->sin = (Fluxobserver->x2 - Ls * Fluxobserver->Ibeta ) / flux;
	
	/*calculate angle with atan*/
	Fluxobserver->theta_e = fast_atan2(Fluxobserver->sin,Fluxobserver->cos) + _PI;
	
	delta_theta = Fluxobserver->theta_last - Fluxobserver->theta_e;
	
	Fluxobserver->theta_last = Fluxobserver->theta_e;
	
	if(delta_theta < -4.0f)
		delta_theta += _2PI;
	else if(delta_theta > 4.0f)
		delta_theta -= _2PI;
	
	UTILS_LP_FAST(Fluxobserver->omega_e, delta_theta / Current_Ts, 0.01f);
}

void HFI_ParamInit(HFI_TypeDef *HFI)
{
	HFI->inj_sign = 1.0f;
	HFI->pll_kp = 5000.0f;
	HFI->pll_ki = 10000.0f;
}

static void HFI_NSPolarity_Check(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, HFI_TypeDef *HFI)
{
	static uint16_t check_count;
	static float id_sum1,id_sum2;
	
	if(HFI->init == false)
		return;
	
	check_count++;
	
	HFI->id = FOC->Id;
	
	HFI->id_h = (HFI->id - 2.0f * HFI->id_x1 + HFI->id_x2) * 0.25f;
	
	HFI->id_x2 = HFI->id_x1;
	HFI->id_x1 = HFI->id;
	
	MotorControl->iqRef = 0.0f;
	
	/*no current injection*/
	if(check_count < 400)
	{
		MotorControl->idRef = 0.0f;
	}
	/*positive d axis current injection*/
	else if(check_count < 600)
	{
		MotorControl->idRef = 2.0f;
	}
	/*positive d axis current injection and sample*/
	else if(check_count < 610)
	{
		MotorControl->idRef = 2.0f;
		id_sum1 += fast_abs(HFI->id_h);
	}
	/*no current injection*/
	else if(check_count < 810)
	{
		MotorControl->idRef = 0.0f;
	}
	/*negative d axis current injection*/
	else if(check_count < 1010)
	{
		MotorControl->idRef = -2.0f;
	}
	/*negative d axis current injection and sample*/
	else if(check_count < 1020)
	{
		MotorControl->idRef = -2.0f;
		id_sum2 += fast_abs(HFI->id_h);
	}
	else
	{
		MotorControl->idRef = 0.0f;
		
		if(id_sum2 > id_sum1)
			HFI->theta_e += _PI;
		
		HFI->theta_e = normalizeAngle(HFI->theta_e);
		
		check_count = 0;
		id_sum1 = 0.0f;
		id_sum2 = 0.0f;
		HFI->init = false;
	}
}

void HFI_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, HFI_TypeDef *HFI)
{
	float Ialpha,Ibeta;
	float pll_input;
	
	HFI_NSPolarity_Check(FOC, MotorControl, HFI);
	
	HFI->ialpha = FOC->Ialpha;
	HFI->ibeta  = FOC->Ibeta;
	
	HFI->ialpha_h = (HFI->ialpha - 2.0f * HFI->ialpha_x1 + HFI->ialpha_x2) * 0.25f;
	HFI->ibeta_h  = (HFI->ibeta - 2.0f * HFI->ibeta_x1 + HFI->ibeta_x2) * 0.25f;

	Ialpha = (HFI->ialpha_h - HFI->ialpha_h_x1) * HFI->inj_sign;
	Ibeta  = (HFI->ibeta_h - HFI->ibeta_h_x1) * HFI->inj_sign;
	
	/*iteration*/
	HFI->ialpha_x2 = HFI->ialpha_x1;
	HFI->ibeta_x2  = HFI->ibeta_x1;
	HFI->ialpha_x1 = HFI->ialpha;
	HFI->ibeta_x1  = HFI->ibeta;
	HFI->ialpha_h_x1 = HFI->ialpha_h;
	HFI->ibeta_h_x1  = HFI->ibeta_h;
	
	pll_input = Ialpha * fast_sin(HFI->theta_e) - Ibeta * fast_cos(HFI->theta_e);
	
	HFI->kp_output = pll_input * HFI->pll_kp;
	HFI->ki_output += pll_input * HFI->pll_ki * Current_Ts;
	
	/*omega calculation*/
	////
	
	HFI->pll_output += (HFI->kp_output + HFI->ki_output) * Current_Ts;
	
	HFI->theta_e = normalizeAngle(HFI->pll_output);
	
}

/**
	* @brief  Get observer electrical phase
	* @param  *Fluxobserver: flux observer struct pointer
	* @retval observer electrical phase
 **/
float Observer_GetElePhase(Fluxobserver_TypeDef *Fluxobserver)
{
	return Fluxobserver->theta_e;
}

/**
	* @brief  Get observer electrical velocity
	* @param  *Fluxobserver: flux observer struct pointer
	* @retval observer electrical velocity
 **/
float Observer_GetEleVel(Fluxobserver_TypeDef *Fluxobserver)
{
	return Fluxobserver->omega_e;
}

float HFI_GetElePhase(HFI_TypeDef *HFI)
{
	return HFI->theta_e;
}
