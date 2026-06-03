#include "foc_sensorless.h"

#include "utils.h"
#include "hw_conf.h"

/**
	* @brief  Blend hfi and flux electrical angle with sin/cos vector
	* @param  theta_hfi: hfi electrical angle
	* @param  theta_flux: flux observer electrical angle
	* @param  flux_weight: flux observer weight
	* @retval blended electrical angle
 **/
static float Sensorless_BlendAngle(float theta_hfi, float theta_flux, float flux_weight)
{
	float hfi_weight = 1.0f - flux_weight;
	float sin_mix = hfi_weight * fast_sin(theta_hfi) + flux_weight * fast_sin(theta_flux);
	float cos_mix = hfi_weight * fast_cos(theta_hfi) + flux_weight * fast_cos(theta_flux);
	
	return normalizeAngle(fast_atan2(sin_mix, cos_mix));
}

/**
	* @brief  Set final sensorless output to FOC struct
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  theta_e: electrical angle
	* @param  omega_e: electrical velocity
 **/
static void Sensorless_OutputSet(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, float theta_e, float omega_e)
{
	FOC->theta_e = normalizeAngle(theta_e);
	FOC->vel_e = omega_e;
	
	if(MotorControl->motor_pole_pairs > 0)
		FOC->vel_m = omega_e / (float)MotorControl->motor_pole_pairs;
	else
		FOC->vel_m = 0.0f;
}

/**
	* @brief  Set flux observer state from final sensorless output before warm-up
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Fluxobserver: flux observer struct pointer
	* @param  theta_e: electrical angle
	* @param  omega_e: electrical velocity
 **/
static void Sensorless_FluxSync(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver, float theta_e, float omega_e)
{
	float Ls = (MotorControl->motor_d_inductance + MotorControl->motor_q_inductance) * 0.5f;
	float flux = MotorControl->motor_flux;
	float flux_theta = theta_e - _PI;
	
	Fluxobserver->theta_e = normalizeAngle(theta_e);
	Fluxobserver->theta_last = Fluxobserver->theta_e;
	Fluxobserver->omega_e = omega_e;
	
	/*keep observer integrator close to present angle before low-rate update*/
	Fluxobserver->x1_last = Ls * FOC->Ialpha + flux * fast_cos(flux_theta);
	Fluxobserver->x2_last = Ls * FOC->Ibeta  + flux * fast_sin(flux_theta);
}

/**
	* @brief  Set HFI PLL state from final sensorless output before warm-up
	* @param  *HFI: HFI struct pointer
	* @param  theta_e: electrical angle
	* @param  omega_e: electrical velocity
 **/
static void Sensorless_HFISync(HFI_TypeDef *HFI, float theta_e, float omega_e)
{
	HFI->theta_e = normalizeAngle(theta_e);
	HFI->theta_last = HFI->theta_e;
	HFI->omega_e = omega_e;
	HFI->pll_output = HFI->theta_e;
	HFI->ki_output = omega_e;
}

/**
	* @brief  Decide whether to run a divided warm-up update this cycle
	* @param  *count: divider counter pointer
	* @param  div: update divider
	* @retval true if update should run
 **/
static bool Sensorless_DividedUpdateCheck(uint16_t *count, uint16_t div)
{
	if(div <= 1)
		return true;
	
	(*count)++;
	if(*count >= div)
	{
		*count = 0;
		return true;
	}
	
	return false;
}

/**
	* @brief  Update active and warm-up sensorless observers by current state
	* @param  *FOC: FOC struct pointer
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Fluxobserver: flux observer struct pointer
	* @param  *HFI: HFI struct pointer
 **/
static void Sensorless_ObserverUpdate(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver, HFI_TypeDef *HFI)
{
	float abs_hfi_speed = fast_abs(HFI->omega_e);
	float abs_flux_speed = fast_abs(Fluxobserver->omega_e);
	bool update_flux = false;
	bool update_hfi = false;
	bool flux_warmup = false;
	bool hfi_warmup = false;
	
	switch(HFI->sensorless_state)
	{
		case Sensorless_State_HFI:
		{
			update_hfi = true;
			
			if(abs_hfi_speed > (HFI->hfi_to_flux_speed - HFI->update_warmup_margin))
			{
				Sensorless_FluxSync(FOC, MotorControl, Fluxobserver, HFI->theta_e, HFI->omega_e);
				flux_warmup = true;
			}
		}
		break;
		
		case Sensorless_State_BlendToFlux:
		{
			update_hfi = true;
			update_flux = true;
		}
		break;
		
		case Sensorless_State_Flux:
		{
			update_flux = true;
			
			if(abs_flux_speed < (HFI->flux_to_hfi_speed + HFI->update_warmup_margin))
			{
				Sensorless_HFISync(HFI, Fluxobserver->theta_e, Fluxobserver->omega_e);
				hfi_warmup = true;
			}
		}
		break;
		
		case Sensorless_State_BlendToHFI:
		{
			update_hfi = true;
			update_flux = true;
		}
		break;
		
		default:
		{
			update_hfi = true;
		}
		break;
	}
	
	if(flux_warmup == true && Sensorless_DividedUpdateCheck(&HFI->flux_update_count, HFI->flux_update_div) == true)
		update_flux = true;
	
	if(hfi_warmup == true && Sensorless_DividedUpdateCheck(&HFI->hfi_update_count, HFI->hfi_update_div) == true)
		update_hfi = true;
	
	if(update_flux == true)
		Fluxobserver_Update(FOC, MotorControl, Fluxobserver);
	
	if(update_hfi == true)
		HFI_Update(FOC, MotorControl, HFI);
}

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
	HFI->sensorless_state = Sensorless_State_HFI;
	HFI->blend_factor = 0.0f;
	HFI->hfi_to_flux_speed = 120.0f;
	HFI->flux_to_hfi_speed = 80.0f;
	HFI->update_warmup_margin = 20.0f;
	HFI->blend_step = 0.001f;
	HFI->flux_update_div = 4;
	HFI->hfi_update_div = 4;
	HFI->hfi_valid_count_min = 32;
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
	UTILS_LP_FAST(HFI->omega_e, HFI->kp_output + HFI->ki_output, 0.01f);
	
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

void Sensorless_StateChange(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Fluxobserver_TypeDef *Fluxobserver, HFI_TypeDef *HFI)
{
	float theta_out = HFI->theta_e;
	float omega_out = HFI->omega_e;
	float abs_hfi_speed;
	float abs_flux_speed;
	
	Sensorless_ObserverUpdate(FOC, MotorControl, Fluxobserver, HFI);
	
	abs_hfi_speed = fast_abs(HFI->omega_e);
	abs_flux_speed = fast_abs(Fluxobserver->omega_e);
	
	switch(HFI->sensorless_state)
	{
		case Sensorless_State_HFI:
		{
			HFI->blend_factor = 0.0f;
			theta_out = HFI->theta_e;
			omega_out = HFI->omega_e;
			
			if(abs_hfi_speed > HFI->hfi_to_flux_speed)
			{
				HFI->sensorless_state = Sensorless_State_BlendToFlux;
				HFI->blend_factor = 0.0f;
			}
		}
		break;
		
		case Sensorless_State_BlendToFlux:
		{
			HFI->blend_factor += HFI->blend_step;
			HFI->blend_factor = constrain(HFI->blend_factor, 0.0f, 1.0f);
			
			theta_out = Sensorless_BlendAngle(HFI->theta_e, Fluxobserver->theta_e, HFI->blend_factor);
			omega_out = (1.0f - HFI->blend_factor) * HFI->omega_e + HFI->blend_factor * Fluxobserver->omega_e;
			
			if(HFI->blend_factor >= 1.0f)
			{
				HFI->sensorless_state = Sensorless_State_Flux;
				HFI->blend_factor = 1.0f;
			}
		}
		break;
		
		case Sensorless_State_Flux:
		{
			HFI->blend_factor = 1.0f;
			theta_out = Fluxobserver->theta_e;
			omega_out = Fluxobserver->omega_e;
			
			if(abs_flux_speed < HFI->flux_to_hfi_speed)
			{
				HFI->sensorless_state = Sensorless_State_BlendToHFI;
				HFI->blend_factor = 1.0f;
				HFI->hfi_valid_count = 0;
				HFI->theta_e = Fluxobserver->theta_e;
				HFI->pll_output = Fluxobserver->theta_e;
			}
		}
		break;
		
		case Sensorless_State_BlendToHFI:
		{
			if(HFI->hfi_valid_count < HFI->hfi_valid_count_min)
			{
				HFI->hfi_valid_count++;
				HFI->theta_e = Fluxobserver->theta_e;
				HFI->pll_output = Fluxobserver->theta_e;
				theta_out = Fluxobserver->theta_e;
				omega_out = Fluxobserver->omega_e;
			}
			else
			{
				HFI->blend_factor -= HFI->blend_step;
				HFI->blend_factor = constrain(HFI->blend_factor, 0.0f, 1.0f);
				
				theta_out = Sensorless_BlendAngle(HFI->theta_e, Fluxobserver->theta_e, HFI->blend_factor);
				omega_out = (1.0f - HFI->blend_factor) * HFI->omega_e + HFI->blend_factor * Fluxobserver->omega_e;
				
				if(HFI->blend_factor <= 0.0f)
				{
					HFI->sensorless_state = Sensorless_State_HFI;
					HFI->blend_factor = 0.0f;
				}
			}
		}
		break;
		
		default:
		{
			HFI->sensorless_state = Sensorless_State_HFI;
			HFI->blend_factor = 0.0f;
			theta_out = HFI->theta_e;
			omega_out = HFI->omega_e;
		}
		break;
	}
	
	Sensorless_OutputSet(FOC, MotorControl, theta_out, omega_out);
}
