#ifndef __FOC_MTPA_FW_H__
#define __FOC_MTPA_FW_H__

#include "foc_algorithm.h"

/*
 * MTPA + closed-loop field weakening current allocator (sensored, id <= 0).
 *
 *   is_ref (current magnitude m, from host or speed loop)
 *              |
 *              |  MTPA split: id^2-iq^2 = 2a*id, a = psi_f/(2*(Lq-Ld))
 *              |  -> id_mtpa = -m^2/(a + sqrt(a^2 + 2m^2)), iq_m = sqrt(m^2-id_m^2)
 *              v
 *   voltage loop: integ(umax - |us|) -> did (<=0), gain scheduled by 1/(we*Ld)
 *              |
 *   id = id_mtpa + did, did clamped to [max(id_lo - id_m, -fw_max_current), 0]
 *              |    id_lo = -min(imax, psi_f/Ld): current circle or the voltage
 *              |    ellipse centre, deeper id only adds copper loss;
 *              |    fw_max_current == 0 disables field weakening (MTPA-only)
 *              v
 *   iq = clamp(iq_m, sqrt(imax^2 - id^2))   d first, q takes the rest
 *
 * The voltage loop owns the operating point, so Rs/L/psi_f errors only shift
 * where weakening starts. Deeper id lowers |us| and, once the current circle
 * binds, also lowers iq, so the loop is monotonic down to id_lo. The
 * integrator state is clamped to the usable span every cycle: no windup.
 */
typedef struct
{
	float did_out;		/*voltage loop output, also its integrator state (A)*/
	float id_mtpa;		/*MTPA feedforward id (A)*/
	float us_mag;		/*commanded |us| of the previous cycle (V)*/
	float iq_lim;		/*current circle iq limit at the commanded id (A)*/
}MTPA_FW_TypeDef;

extern MTPA_FW_TypeDef MTPA_FW;

void MTPA_FW_Reset(void);

/**
	* @brief  MTPA / field weakening allocator, runs every current loop cycle
	* @param  i_budget: stator-current circle radius of the mode. Speed/position
	*         pass current_output_limit; current mode passes |is_ref| so field
	*         weakening never pulls total current above the commanded magnitude.
	*         The budget is clamped to the hardware limit inside.
 **/
void MTPA_FW_Update(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, float i_budget, float dt);

#endif
