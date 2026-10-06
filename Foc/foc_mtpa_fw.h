#ifndef __FOC_MTPA_FW_H__
#define __FOC_MTPA_FW_H__

#include "foc_algorithm.h"

/*
 * MTPA + field weakening (region I) current allocator, IPM oriented.
 *
 *   is_ref (current magnitude, from host or speed loop)
 *              |
 *              |  MTPA split: id^2-iq^2 = 2a*id, a = psi_f/(2*(Lq-Ld))
 *              |  -> id_mtpa = (a - sqrt(a^2 + 2m^2))/2, iq_m = sqrt(m^2-id_m^2)
 *              v
 *   voltage loop: integ(umax - |us|) -> did (<=0), gain scheduled by 1/(we*Ld)
 *              |
 *   id = clamp(clamp(id_mtpa, lo, hi) + did, lo, hi)   lo/hi = voltage ellipse
 *            |                                          intersect current circle
 *            | when the ellipse misses the circle at the demanded iq, the q
 *            | current slides down the circle (bisection) until they touch
 *            v
 *   iq follows
 *
 * Failure modes guarded: id/iq always come from the same budget m (no
 * mismatch), the iq limit keeps an Rs headroom so the integrator cannot stall,
 * a saturated torque demand takes the deepest feasible id instead of the
 * near-side ellipse intersection, the final clamp kills the Rs*id positive
 * feedback, and the circle slide keeps the commanded current inside the circle
 * while leaving the voltage loop room to deepen id (without it a saturated
 * speed loop pins iq at the MTPA point and locks field weakening out).
 */
typedef struct
{
	bool active;		/*field weakening constraints engaged this cycle*/
	bool over_ceiling;	/*latched coast above the no-load voltage ceiling*/
	float integ;		/*voltage loop integrator state (A)*/
	float did_out;		/*voltage loop output did (A)*/
	float id_mtpa;		/*MTPA feedforward id (A)*/
	float us_mag;		/*commanded |us| of the previous cycle (V)*/
	float iq_lim;		/*voltage derived iq limit (A), 0 while inactive*/
}MTPA_FW_TypeDef;

extern MTPA_FW_TypeDef MTPA_FW;

void MTPA_FW_Reset(void);

/**
	* @brief  MTPA / field weakening allocator, runs every current loop cycle
	* @param  i_budget: torque-current budget of the mode. Speed/position pass
	*         current_output_limit (it scales the speed PI output); current mode
	*         passes max_phase_current (is_ref is already bounded by it). The
	*         budget is clamped to the hardware limit inside.
 **/
void MTPA_FW_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, float i_budget, float dt);

#endif
