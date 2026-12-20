#include "foc_mtpa_fw.h"

#include "utils.h"
#include "data_type.h"

/*voltage loop is skipped while Vbus_filt is still settling after power-up*/
#define MTPA_UMIN			2.0f
/*saliency below this fraction of Lq is treated as SPM (calibration noise)*/
#define MTPA_SALIENCY_MIN	0.05f

MTPA_FW_TypeDef MTPA_FW;

extern MotorLimit_TypeDef MotorLimit;

/**
	* @brief  Clear voltage loop integrator and observability data
 **/
void MTPA_FW_Reset(void)
{
	MTPA_FW.did_out	= 0.0f;
	MTPA_FW.id_mtpa	= 0.0f;
	MTPA_FW.us_mag	= 0.0f;
	MTPA_FW.iq_lim	= 0.0f;
}

/**
	* @brief  MTPA / field weakening allocator, runs every current loop cycle
			  after the speed (or host) command, before FOC_Current.
	* @param  dt: current loop period
	* @note   writes MotorControl->id_ref / iq_ref
 **/
void MTPA_FW_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, float i_budget, float dt)
{
	const float ld = MotorControl->motor_d_inductance;
	const float lq = MotorControl->motor_q_inductance;
	const float flux = MotorControl->motor_flux;
	const float imax = fast_min(i_budget, MotorLimit.max_phase_current);
	const float awe = fast_abs(FOC->vel_e);
	const float umax = MotorControl->fw_margin * FOC->Vbus_filt * ONE_BY_SQRT_3;

	/* ---------- 1) MTPA split of the magnitude m ---------- */
	float m = fast_min(fast_abs(MotorControl->is_ref), imax);
	float id_m = 0.0f;
	float saliency = lq - ld;
	if(m > 0.0f && saliency > MTPA_SALIENCY_MIN * lq)
	{
		/*(a - sqrt(a^2+2m^2))/2 rationalized: no cancellation when a >> m*/
		float a = flux / (2.0f * saliency);
		id_m = -m * m / (a + __sqrtf(a * a + 2.0f * m * m));
	}
	float iq_m = __sqrtf(fast_max(m * m - id_m * id_m, 0.0f));
	MTPA_FW.id_mtpa = id_m;

	/* ---------- 2) deepest useful id: current circle or ellipse centre ---------- */
	float id_lo = (imax * ld > flux) ? -flux / ld : -imax;
	id_lo = fast_min(id_lo, id_m);
	const float fw_lim = fast_max(MotorControl->fw_max_current, 0.0f);
	const float did_lo = fast_max(id_lo - id_m, -fw_lim);

	/* Filter the applied (saturated) voltage, excluding current PI spikes.
	   At low back EMF, resistive drop cannot be corrected by weakening. */
	float us = __sqrtf(fast_sq(FOC->mod_d) + fast_sq(FOC->mod_q)) * FOC->Vbus_filt * TWO_BY_3;
	MTPA_FW.us_mag += dt / (0.001f + dt) * (us - MTPA_FW.us_mag);

	float did = 0.0f;
	if(fw_lim > 0.0f && umax > MTPA_UMIN && ld > 0.0f)
	{
		if(awe * flux > 0.5f * umax)
		{
			float ki = MotorControl->fw_bw / fast_max(awe * ld, 0.01f);
			did = MTPA_FW.did_out + (umax - MTPA_FW.us_mag) * ki * dt;
		}
		else
			did = MTPA_FW.did_out * (1.0f - MotorControl->fw_bw * dt);
		did = constrain(did, did_lo, 0.0f);
	}
	MTPA_FW.did_out = did;

	/* ---------- 4) id first, iq takes the rest of the current circle ---------- */
	float id = id_m + did;
	float iq_lim = __sqrtf(fast_max(imax * imax - id * id, 0.0f));
	MTPA_FW.iq_lim = iq_lim;
	iq_m = fast_min(iq_m, iq_lim);

	MotorControl->id_ref = id;
	MotorControl->iq_ref = (MotorControl->is_ref < 0.0f) ? -iq_m : iq_m;
}
