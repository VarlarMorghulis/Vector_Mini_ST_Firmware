#include "foc_mtpa_fw.h"

#include "utils.h"
#include "data_type.h"

/*voltage loop is skipped while Vbus_filt is still settling after power-up*/
#define MTPA_UMIN		2.0f
/*below this electrical speed the voltage ellipse is outside the current circle*/
#define MTPA_WE_MIN		1.0f
/* saliency below this fraction of Lq is treated as SPM (calibration noise)*/
#define MTPA_SALIENCY_MIN	0.05f
/*the over-ceiling coast latches until the speed falls back 4% below it*/
#define MTPA_CEIL_HYST		0.96f

MTPA_FW_TypeDef MTPA_FW;

extern MotorLimit_TypeDef MotorLimit;

/**
	* @brief  Clear voltage loop integrator and observability data
 **/
void MTPA_FW_Reset(void)
{
	MTPA_FW.active		= false;
	MTPA_FW.over_ceiling	= false;
	MTPA_FW.integ		= 0.0f;
	MTPA_FW.did_out		= 0.0f;
	MTPA_FW.id_mtpa		= 0.0f;
	MTPA_FW.us_mag		= 0.0f;
	MTPA_FW.iq_lim		= 0.0f;
}

/**
	* @brief  Pure integrator with conditional integration anti-windup
 **/
static float MTPA_Integrator(float err, float ki, float dt, float lo, float hi)
{
	float uncl = MTPA_FW.integ + err * ki * dt;

	/*hold the integrator when it is clamped and the error pushes further out*/
	if(!((uncl > hi && err > 0.0f) || (uncl < lo && err < 0.0f)))
		MTPA_FW.integ = uncl;

	return constrain(MTPA_FW.integ, lo, hi);
}

/**
	* @brief  Feasible id interval at a given iq: voltage ellipse intersect the
	*         current circle intersect id <= 0. Returns false when the set is empty.
 **/
static bool MTPA_IdInterval(const MotorControl_TypeDef *mc, float we, float iq, float umax, float imax, float *lo, float *hi)
{
	const float rs = mc->motor_phase_resistance;
	const float b = we * mc->motor_q_inductance;
	const float c = we * mc->motor_d_inductance;
	const float d = we * mc->motor_flux;

	/*(rs*id - we*lq*iq)^2 + (we*ld*id + rs*iq + we*psi_f)^2 <= umax^2*/
	const float P = rs * rs + c * c;
	const float Q = 2.0f * (c * d + rs * we * iq * (mc->motor_d_inductance - mc->motor_q_inductance));
	const float R = b * b * iq * iq + (rs * iq + d) * (rs * iq + d) - umax * umax;

	float disc = Q * Q - 4.0f * P * R;
	if(disc <= 0.0f)
		return false;

	float root = fast_sqrt(disc);
	*lo = (-Q - root) / (2.0f * P);
	*hi = (-Q + root) / (2.0f * P);

	float id_circ = -fast_sqrt(fast_max(imax * imax - iq * iq, 0.0f));
	if(id_circ > *lo)
		*lo = id_circ;
	if(*hi > 0.0f)
		*hi = 0.0f;

	return *lo <= *hi;
}

/**
	* @brief  MTPA / field weakening allocator, runs every current loop cycle
			  after the speed (or host) command, before FOC_Current.
	* @param  dt: current loop period
	* @note   writes MotorControl->id_ref / iq_ref
 **/
void MTPA_FW_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, float i_budget, float dt)
{
	const float rs = MotorControl->motor_phase_resistance;
	const float ld = MotorControl->motor_d_inductance;
	const float lq = MotorControl->motor_q_inductance;
	const float imax = fast_min(i_budget, MotorLimit.max_phase_current);
	const float we = FOC->vel_e;
	const float awe = fast_abs(we);

	/*voltage constraints need a settled bus voltage and enough speed for the
	  ellipse to reach the current circle; otherwise run as plain MTPA*/
	const float umax = MotorControl->fw_margin * FOC->Vbus_filt * ONE_BY_SQRT_3;
	const bool fw_active = (umax > MTPA_UMIN) && (awe > MTPA_WE_MIN) && (lq > 0.0f);
	MTPA_FW.active = fw_active;

	/* ---------- 1) voltage loop: regulate commanded |us| to umax ---------- */
	float us = fast_sqrt(FOC->Vd * FOC->Vd + FOC->Vq * FOC->Vq);
	MTPA_FW.us_mag = us;

	float did = 0.0f;
	if(fw_active)
	{
		/*plant gain dus/did ~ we*Ld, scheduling ki by 1/(we*Ld) keeps the loop
		  bandwidth at fw_bw over the whole weakening range*/
		float ki = MotorControl->fw_bw / fast_max(awe * ld, 0.01f);
		did = MTPA_Integrator(umax - us, ki, dt, -imax, 0.0f);
	}
	else
	{
		MTPA_FW.integ = 0.0f;
	}
	MTPA_FW.did_out = did;

	/* ---------- 2) torque budget m and MTPA split ---------- */
	float m = fast_min(fast_abs(MotorControl->is_ref), imax);
	float iq_m = m;
	float id_m = 0.0f;

	/*MTPA split of the magnitude: id^2 - iq^2 = 2a*id intersected with
	  id^2 + iq^2 = m^2 gives id = (a - sqrt(a^2+2m^2))/2 (also valid for psi_f=0)*/
	float saliency = lq - ld;
	if(saliency > MTPA_SALIENCY_MIN * lq)
	{
		float a = MotorControl->motor_flux / (2.0f * saliency);
		id_m = 0.5f * (a - fast_sqrt(a * a + 2.0f * m * m));
		iq_m = fast_sqrt(fast_max(m * m - id_m * id_m, 0.0f));
	}
	if(MotorControl->is_ref < 0.0f)
		iq_m = -iq_m;
	MTPA_FW.id_mtpa = id_m;

	/* ---------- 3) iq limit and feasible id interval ---------- */
	float iq = iq_m;
	bool saturated = false;
	float lo = -imax;
	float hi = 0.0f;

	if(fw_active)
	{
		float iq_vlim = (umax - MotorControl->fw_rs_margin * rs * imax) / (awe * lq);
		if(iq_vlim < 0.0f)
			iq_vlim = 0.0f;
		else if(iq_vlim > imax)
			iq_vlim = imax;
		MTPA_FW.iq_lim = iq_vlim;

		if(fast_abs(iq) > iq_vlim)
		{
			iq = (iq > 0.0f) ? iq_vlim : -iq_vlim;
			saturated = true;
		}

		/*while latched above the no-load ceiling, torque stays off, the slide
		  is skipped and only the release check at the end of this function runs*/
		if(MTPA_FW.over_ceiling)
		{
			iq = 0.0f;
			saturated = true;
		}

		/*when the voltage ellipse and the current circle no longer intersect at
		  this iq, the demand is beyond the voltage envelope: slide down the
		  circle, trading iq for id, to the largest q current still feasible*/
		else if(!MTPA_IdInterval(MotorControl, we, iq, umax, imax, &lo, &hi))
		{
			float sgn = (iq >= 0.0f) ? 1.0f : -1.0f;
			float t_hi = fast_abs(iq);
			float t_lo = 0.0f;
			bool feasible = false;
			lo = -imax;				/*fallback if even iq = 0 is infeasible*/
			hi = 0.0f;
			for(int i = 0; i < 8; i++)
			{
				float t = 0.5f * (t_hi + t_lo);
				float lo_t, hi_t;
				if(MTPA_IdInterval(MotorControl, we, sgn * t, umax, imax, &lo_t, &hi_t))
				{
					t_lo = t;
					lo = lo_t;
					hi = hi_t;
					feasible = true;
				}
				else
				{
					t_hi = t;
				}
			}
			iq = sgn * t_lo;
			saturated = true;

			/*even iq = 0 is infeasible: the speed is beyond the no-load
			  ceiling of this current budget, coast and latch*/
			if(!feasible)
				MTPA_FW.over_ceiling = true;
		}
	}

	/*above the no-load ceiling the converter has no authority left: coast on
	  full d-axis weakening. Latched until the speed falls back below the
	  ceiling with margin, otherwise the allocator bang-bangs on the edge*/
	if(MTPA_FW.over_ceiling)
	{
		float lo_t, hi_t;
		if(!fw_active || MTPA_IdInterval(MotorControl, we, 0.0f, umax * MTPA_CEIL_HYST, imax, &lo_t, &hi_t))
			MTPA_FW.over_ceiling = false;
		else
		{
			iq = 0.0f;
			lo = -imax;
			hi = 0.0f;
			saturated = true;
		}
	}

	/* ---------- 4) id target ---------- */
	float id_t = saturated ? lo : constrain(id_m, lo, hi);

	/* ---------- 5) apply correction, then re-clamp (kills Rs*id feedback) ---------- */
	float id = constrain(id_t + did, lo, hi);

	MotorControl->id_ref = id;
	MotorControl->iq_ref = iq;
}
