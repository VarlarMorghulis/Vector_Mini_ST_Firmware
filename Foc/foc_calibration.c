#include "foc_calibration.h"

#include <stdbool.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "flash.h"
#include "utils.h"
#include "foc_errhandle.h"
#include "foc_sweep.h"
#include "hw_conf.h"

extern volatile ModeNow_TypeDef ModeLast;
static void AntiCogging_Service(void);

/*encoder offset samples, int16 keeps the error lossless (cpr <= 32768) at half
  the heap block: 21 pole pairs need 21*128*2 = 5376 bytes instead of 10752,
  which fits the free heap left by the RTOS tasks and queues*/
int16_t *p_error_arr = NULL;

/*How many samples p_error_arr can hold. Written by Calib_Encoder_Service in task
  context, read by the ISR sweep. The sweep sizes its own loop from the *current*
  motor_pole_pairs, so without this check a pole pair write arriving mid
  calibration would make the ISR run past the end of a smaller buffer and corrupt
  the heap. A 32 bit store is atomic on Cortex-M, so no lock is needed.*/
static uint32_t p_error_arr_samples = 0U;

volatile CalibStep_TyepeDef CalibStep = CS_NULL;

extern MotorControl_TypeDef MotorControl;

typedef enum
{
	CALIB_REQ_NONE = 0,
	CALIB_REQ_ALLOC,
	CALIB_REQ_FREE,
	CALIB_REQ_ABORT,
}Calib_Encoder_Req_TypeDef;

/*The FOC ISR runs at 20 kHz and must not touch the RTOS heap. The low-rate
  calibration task performs the allocation and release.*/
static volatile Calib_Encoder_Req_TypeDef Calib_Encoder_PendingRequest = CALIB_REQ_NONE;

/**
	* @brief  Post the newest calibration request, from task or ISR context
 **/
static void Calib_Encoder_Request(Calib_Encoder_Req_TypeDef request)
{
	Calib_Encoder_PendingRequest = request;
}

/**
	* @brief Abort any in-progress calibration and reset its secondary state machine
 **/
void Calib_Abort(void)
{
	/*Reset synchronously so the ISR stops stepping the state machine right away;
	  the buffer itself is released by Calib_Encoder_Service() in task context.*/
	CalibStep = CS_NULL;
	Calib_Encoder_Request(CALIB_REQ_ABORT);
}

/**
	* @brief  Allocate and release encoder calibration buffer outside FOC IRQ.
 **/
void Calib_Encoder_Service(void)
{
	Calib_Encoder_Req_TypeDef request;

	AntiCogging_Service();

	/*Clear before processing so a request posted while the heap operation runs
	  remains pending for the next service pass.*/
	taskENTER_CRITICAL();
	request = Calib_Encoder_PendingRequest;
	Calib_Encoder_PendingRequest = CALIB_REQ_NONE;
	taskEXIT_CRITICAL();

	if(request == CALIB_REQ_NONE)
		return;

	switch(request)
	{
		case CALIB_REQ_ALLOC:
		{
			uint32_t sample_num  = (uint32_t)MotorControl.motor_pole_pairs * SAMPLES_PER_PPAIR;
			uint32_t buffer_size = sample_num * sizeof(int16_t);

			/*A buffer left over from an aborted run is only reusable while it is
			  still large enough: the ISR sizes its sweep from motor_pole_pairs at
			  run time, so a stale smaller buffer would be overrun.*/
			if(p_error_arr != NULL && p_error_arr_samples != sample_num)
			{
				vPortFree(p_error_arr);
				p_error_arr = NULL;
				p_error_arr_samples = 0U;
			}
			if(p_error_arr != NULL)
				break;

			p_error_arr = pvPortMalloc(buffer_size);
			if(p_error_arr == NULL)
			{
				CalibStep = CS_NULL;
				Set_ErrorNow(Encoder_Error);
				break;
			}
			memset(p_error_arr, 0, buffer_size);
			p_error_arr_samples = sample_num;

			/*hand the buffer over to the ISR state machine*/
			CalibStep = CS_ENCODER_CW_LOOP;
		}
		break;

		case CALIB_REQ_FREE:
		case CALIB_REQ_ABORT:
		{
			/*Calib_Abort() already cleared CalibStep, so only the buffer is left*/
			if(p_error_arr != NULL)
			{
				vPortFree(p_error_arr);
				p_error_arr = NULL;
				p_error_arr_samples = 0U;
			}
		}
		break;

		default:
		break;
	}
}

/**
	* @brief  One ISR step of the VESC inductance pulse pattern (mcpwm_foc_measure_inductance).
			Holds +V for two PWM periods, then -V for two, at injection angle hfi->theta,
			and samples the current rise across the second +V period.
			The two-period hold is required on this hardware: TIM1 runs center-aligned
			with RCR=0, so the CCR preload transfers at every valley as well as peak and
			a single-period pulse is split evenly across two sampled di intervals.
			Across one sweep hfi->theta covers 2*pi in 32 steps, giving 1/L(θ); bin0 of
			that buffer is the mean inverse inductance and its 2θ harmonic (bin2) the
			Ld/Lq split: Ld = 1/(bin0 + 2*|bin2|), Lq = 1/(bin0 - 2*|bin2|).
	* @param  *FOC: FOC struct pointer
	* @param  hfi_voltage: pulse voltage amplitude in volts
	* @param  *hfi: pulse measurement state, owned by Task_Calib_R_L_Flux
	* @retval true when a full 32-angle sweep completed, results in hfi->ld/hfi->lq/hfi->mean_di
 **/
static bool Calib_L_PulseStep(FOC_TypeDef *FOC, float hfi_voltage, HfiCalib_TypeDef *hfi)
{
	float s1, c1;
	fast_sincos(hfi->theta, &s1, &c1);

	float proj = FOC->Ialpha * c1 + FOC->Ibeta * s1;
	float di   = proj - hfi->prev_proj;
	hfi->prev_proj = proj;

	FOC_Voltage(FOC, (hfi->ph < 2) ? hfi_voltage : -hfi_voltage, 0.0f, hfi->theta);

	if(hfi->ph == 2)
	{
		hfi->di_sum += di;

		/*di = V*Ts/L of one full pulse; VESC keeps only the rising samples*/
		if(di > 0.01f)
		{
			float x = di / (hfi_voltage * Current_Ts);	/*inverse inductance, VESC: f_zv*di/V*/

			/*Double-angle identities reuse (s1, c1): cos(2t) = c1^2 - s1^2, sin(2t) = 2*s1*c1*/
			hfi->x_sum += x;
			hfi->x_re2 += x * (c1 * c1 - s1 * s1);
			hfi->x_im2 -= x * (2.0f * s1 * c1);
		}
	}

	if(++hfi->ph < 4)
	{
		return false;
	}

	hfi->ph = 0;
	hfi->theta += _2PI / 32.0f;

	if(++hfi->ind < 32)
	{
		return false;
	}

	float offset	= hfi->x_sum * (1.0f / 32.0f);
	float re		= hfi->x_re2 * (1.0f / 32.0f);
	float im		= hfi->x_im2 * (1.0f / 32.0f);
	float amplitude	= 2.0f * __sqrtf(re * re + im * im);

	hfi->mean_di = hfi->di_sum * (1.0f / 32.0f);
	hfi->ld = 1.0f / (offset + amplitude);
	hfi->lq = 1.0f / (offset - amplitude);

	hfi->ind    = 0;
	hfi->theta  = 0.0f;
	hfi->x_sum  = 0.0f;
	hfi->x_re2  = 0.0f;
	hfi->x_im2  = 0.0f;
	hfi->di_sum = 0.0f;

	return true;
}

/**
	* @brief  Calibrate Rs Ld Lq Flux
    * @param  *FOC: FOC struct pointer
    * @param  *MotorControl: MotorControl struct pointer
 **/
void Task_Calib_R_L_Flux(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, MotorLimit_TypeDef *MotorLimit)
{
	static int loop_count;
	static float time;

    /*R*/
	static float duty;
	static float R_voltage[3];
	static float R_current[3];

    /*L: VESC-style short pulse measurement state + sweep averaging*/
	static HfiCalib_TypeDef hfi;
	static float l_sum,lq_diff_sum;
	static int l_iters;

	/*Flux*/
	static bool reach_max_duty = false;
	static float theta_e_flux;
	static float we_flux;
	static float voltage_norm,current_norm;

	switch(CalibStep)
	{
		case CS_NULL:
			CalibStep = CS_MOTOR_R_START;
		break;

		case CS_MOTOR_R_START:
		{
			loop_count  = 0;
			time = 0;
			duty = 0.0f;
			R_voltage[0] = 0.0f;
			R_voltage[1] = 0.0f;
			R_voltage[2] = 0.0f;
			R_current[0] = 0.0f;
			R_current[1] = 0.0f;
		    R_current[2] = 0.0f;
			CalibStep  = CS_MOTOR_RA_LOOP;
		}
		break;

		case CS_MOTOR_RA_LOOP:
		{
			if(fast_abs(FOC->Ia) < MotorControl->calib_current)
			{
				/*add duty cycle graudually*/
				if(time >= 0.01f)
				{
					duty += 0.0002f;
					Set_A_Duty(duty);
					Set_B_Duty(0.0f);
					Set_C_Duty(0.0f);

					loop_count = 0;
					time = 0;
				}

				if(duty >= 1)
				{
					Set_ErrorNow(Large_Phase_Resistance);
					CalibStep = CS_NULL;
					loop_count = 0;
					time = 0;
				}
			}
			/*reach the maximum calib current*/
			else
			{
				if(time < 1.0f)
				{
					R_voltage[0] += FOC->Vbus_filt * (duty - 2.0f * (float)(MOS_DEADTIME / PWM_PERIOD));
					R_current[0] += fast_abs(FOC->Ia);
				}

				else
				{
					R_voltage[0] = R_voltage[0] / (1.0f / Current_Ts);
					R_current[0] = R_current[0] / (1.0f / Current_Ts);
					duty = 0.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_RB_LOOP;
					loop_count = 0;
					time = 0;
				}
			}
		}
		break;

		case CS_MOTOR_RB_LOOP:
		{
			if(fast_abs(FOC->Ib) < MotorControl->calib_current)
			{
				if(time >= 0.01f)
				{
					duty += 0.0002f;
					Set_B_Duty(duty);
					Set_A_Duty(0.0f);
					Set_C_Duty(0.0f);

					loop_count = 0;
					time = 0;
				}

				if(duty >= 1)
				{
					Set_ErrorNow(Large_Phase_Resistance);
					CalibStep = CS_NULL;
					loop_count = 0;
				}
			}
			else
			{
				if(time < 1.0f)
				{
					R_voltage[1] += FOC->Vbus_filt * (duty - 2.0f * (float)(MOS_DEADTIME / PWM_PERIOD));
					R_current[1] += fast_abs(FOC->Ib);
				}

				else
				{
					R_voltage[1] = R_voltage[1] / (1.0f / Current_Ts);
					R_current[1] = R_current[1] / (1.0f / Current_Ts);
					duty = 0.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_RC_LOOP;
					loop_count = 0;
					time = 0;
				}
			}
		}
		break;

		case CS_MOTOR_RC_LOOP:
		{
			if(fast_abs(FOC->Ic) < MotorControl->calib_current)
			{
				if(time >= 0.01f)
				{
					duty += 0.0002f;
					Set_C_Duty(duty);
					Set_A_Duty(0.0f);
					Set_B_Duty(0.0f);

					loop_count = 0;
					time = 0;
				}

				if(duty >= 1)
				{
					Set_ErrorNow(Large_Phase_Resistance);
					CalibStep = CS_NULL;
					loop_count = 0;
					time = 0;
				}

			}
			else
			{
				if(time < 1.0f)
				{
					R_voltage[2] += FOC->Vbus_filt * (duty - 2.0f * (float)(MOS_DEADTIME / PWM_PERIOD));
					R_current[2] += fast_abs(FOC->Ic);
				}

				else
				{
					R_voltage[2] = R_voltage[2] / (1.0f / Current_Ts);
					R_current[2] = R_current[2] / (1.0f / Current_Ts);
					duty = 0.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_R_END;
					loop_count = 0;
					time = 0;
				}
			}
		}
		break;

		case CS_MOTOR_R_END:
		{
			/*4mohm is consideration of Rdson of MOSFET + shunt resistor + line resistance*/
			MotorControl->motor_phase_resistance =
			(R_voltage[0] + R_voltage[1] + R_voltage[2]) / (R_current[0] + R_current[1] + R_current[2]) *
			2.0f / 3.0f - 0.004f;

			R_voltage[0] = 0.0f;
			R_voltage[1] = 0.0f;
			R_voltage[2] = 0.0f;
			R_current[0] = 0.0f;
			R_current[1] = 0.0f;
		    R_current[2] = 0.0f;

			if(!(MotorControl->motor_phase_resistance > 0.0f &&
			     MotorControl->motor_phase_resistance <= MotorLimit->max_phase_resistance))
			{
				Set_ErrorNow(Large_Phase_Resistance);
				CalibStep = CS_NULL;
			}
			else
			{
				FOC_UpdateCurrentPI(MotorControl);

				CalibStep = CS_MOTOR_L_START;
			}
		}
		break;

		case CS_MOTOR_L_START:
		{
			/*short all phases so the R-measurement current decays before pulsing*/
			PWM_TurnOnHighSides();

			if(time >= 0.01f)
			{
				loop_count    = 0;
				time          = 0;

				hfi.duty      = 0.02f;
				hfi.theta     = 0.0f;
				hfi.prev_proj = 0.0f;
				hfi.ind       = 0;
				hfi.ph        = 0;
				hfi.x_sum     = 0.0f;
				hfi.x_re2     = 0.0f;
				hfi.x_im2     = 0.0f;
				hfi.di_sum    = 0.0f;
				l_sum         = 0.0f;
				lq_diff_sum   = 0.0f;
				l_iters       = 0;

				CalibStep = CS_MOTOR_L_DUTY;
			}
		}
		break;

		case CS_MOTOR_L_DUTY:
		{
			if(Calib_L_PulseStep(FOC, hfi.duty * FOC->Vbus_filt * ONE_BY_SQRT_3, &hfi))
			{
				/*VESC: step the pulse voltage up until the pulse current is reached*/
				if(hfi.mean_di < MotorControl->calib_current && hfi.duty * 1.5f < 0.5f)
				{
					hfi.duty *= 1.5f;
				}
				else
				{
					CalibStep = CS_MOTOR_L_MEASURE;
				}
			}
		}
		break;

		case CS_MOTOR_L_MEASURE:
		{
			if(Calib_L_PulseStep(FOC, hfi.duty * FOC->Vbus_filt * ONE_BY_SQRT_3, &hfi))
			{
				l_sum       += 0.5f * (hfi.ld + hfi.lq);
				lq_diff_sum += hfi.lq - hfi.ld;

				if(++l_iters >= 10)
				{
					CalibStep = CS_MOTOR_L_END;
				}
			}
		}
		break;

		case CS_MOTOR_L_END:
		{
			float l_avg  = l_sum / (float)l_iters;
			float l_diff = lq_diff_sum / (float)l_iters;

			/*VESC scales the raw result by 0.9: deadtime and sample delays bias it
			upward, and the observer is more stable with a slightly low inductance*/
			MotorControl->motor_d_inductance = (l_avg - 0.5f * l_diff) * 0.9f;
			MotorControl->motor_q_inductance = (l_avg + 0.5f * l_diff) * 0.9f;

			loop_count = 0;
			time = 0;

			if(!(MotorControl->motor_d_inductance > 0.0f &&
			     MotorControl->motor_d_inductance <= MotorLimit->max_phase_inductance &&
			     MotorControl->motor_q_inductance > 0.0f &&
			     MotorControl->motor_q_inductance <= MotorLimit->max_phase_inductance))
			{
				Set_ErrorNow(Large_Phase_Inductance);
				CalibStep = CS_NULL;
			}
			else
			{
				FOC_UpdateCurrentPI(MotorControl);
				CalibStep = CS_MOTOR_FLUX_START;
				PWM_TurnOnHighSides();
			}
		}
		break;

		case CS_MOTOR_FLUX_START:
		{
			loop_count  = 0;
			time = 0;
			reach_max_duty = false;
			theta_e_flux = 0.0f;
			we_flux = 0.0f;
			voltage_norm = 0.0f;
			current_norm = 0.0f;

			/*the L-stage injection leaves its modulation magnitude in duty,
			which would block the speed ramp below on the first pass*/
			FOC->duty = 0.0f;

			MotorControl->iq_ref = MotorControl->calib_current * 0.5f;
			MotorControl->id_ref = 0.0f;

			CalibStep = CS_MOTOR_FLUX_LOOP;
		}
		break;

		case CS_MOTOR_FLUX_LOOP:
		{
			theta_e_flux += we_flux * Current_Ts;
			theta_e_flux = normalizeAngle(theta_e_flux);
			
			/*cover the real id iq*/
			Park_Transform(FOC->Ialpha, FOC->Ibeta, theta_e_flux, &FOC->Id, &FOC->Iq);

			if(fast_abs(FOC->duty) < MotorLimit->max_calib_duty && reach_max_duty == false)
			{
				we_flux += 0.01f;
			}
			else
			{
				if(reach_max_duty == false)
				{
					reach_max_duty = true;
					time = 0;
				}

				if(time < 1.0f)
				{
					float vd = FOC->mod_d * FOC->Vbus_filt / 1.5f;
					float vq = FOC->mod_q * FOC->Vbus_filt / 1.5f;
					float id = FOC->Id;
					float iq = FOC->Iq;

					voltage_norm += __sqrtf(vd * vd + vq * vq);
					current_norm += __sqrtf(id * id + iq * iq);
				}
				else
				{
					loop_count = 0;
					time = 0;
					voltage_norm /= (1.0f / Current_Ts);
					current_norm /= (1.0f / Current_Ts);
					MotorControl->iq_ref = 0.0f;
					Stop_PWM_Generate();
					CalibStep = CS_MOTOR_FLUX_END;
				}
			}
			
			FOC_Current(FOC, MotorControl, theta_e_flux, we_flux);
		}
		break;

		case CS_MOTOR_FLUX_END:
		{
			float L = (MotorControl->motor_d_inductance + MotorControl->motor_q_inductance) * 0.5f;
			
			float flux = (voltage_norm - MotorControl->motor_phase_resistance * current_norm) / we_flux - L * current_norm;
			

			/*judge the freshly computed value, not the stale stored field*/
			if(!(flux > 0.0f && flux <= MotorLimit->max_flux))
			{
				Set_ErrorNow(Large_Flux);
			}
			else
			{
				MotorControl->motor_flux = flux;
				PWM_TurnOnHighSides();
				Set_ModeNow(Save_Param);
			}
			
			loop_count = 0;
			time = 0;
			CalibStep = CS_NULL;
			
		}
		break;

		default:break;
	}
	loop_count ++;
	time += Current_Ts;
}

/**
	* @brief  Calibrate encoder offset and linearization
    * @param  *FOC: FOC struct pointer
    * @param  *MotorControl: MotorControl struct pointer
    * @param  *Encoder: Encoder struct pointer
 **/
void Task_Calib_Encoder(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Encoder_TypeDef *Encoder)
{
	static int loop_count;

	static const float calib_phase_vel = _PI;

	static float phase_set;
	static float start_count;

    static int sample_count;
    static float   next_sample_time;

	float time = (float) loop_count * Current_Ts;

    const float voltage = MotorControl->calib_current * MotorControl->motor_phase_resistance * 3.0f / 2.0f;

	switch(CalibStep)
	{
		case CS_NULL:
		{
			/*The sweep below is open loop: its only excitation is
			  calib_current * Rs * 3/2. With a zero phase resistance - the default
			  after any Flash format change - that is zero volts, the rotor never
			  moves, and the recorded error degenerates into a full range ramp whose
			  LUT comes out around +-cpr/2 instead of +-tens. Refuse to start rather
			  than silently writing that into the encoder.*/
			if(MotorControl->motor_phase_resistance <= 0.0f)
			{
				CalibStep = CS_NULL;
				Set_ErrorNow(Encoder_Error);
				break;
			}

			CalibStep = CS_DIR_START;
		}
		break;

		case CS_DIR_START:
		{
			Encoder->dir = +1;
			phase_set = 0.0f;
			FOC_Voltage(FOC, voltage, 0.0f, phase_set);
			if(time >= 2.0f)
			{
				start_count = (float) Encoder->shadow_count;
				CalibStep = CS_DIR_LOOP;
				break;
			}
		}
		break;

		case CS_DIR_LOOP:
		{
			phase_set += calib_phase_vel * Current_Ts;
			FOC_Voltage(FOC, voltage, 0.0f, phase_set);
			if(phase_set >= 4.0f * _2PI)
				CalibStep = CS_DIR_END;
		}
		break;

		case CS_DIR_END:
		{
			int32_t diff = Encoder->shadow_count - start_count;

			/*A zero shadow count delta means the rotor never followed the open loop
			  ramp: the direction is undefined, and the error sweep below would be
			  meaningless (see the CS_NULL guard). Bail out instead of producing a
			  full scale LUT.*/
			if(diff == 0)
			{
				CalibStep = CS_NULL;
				Set_ErrorNow(Encoder_Error);
				break;
			}

			/*judge the direction of encoder*/
			/*to ensure that positive Q current produces torque*/
			/*in the positive direction wrt the position sensor*/
			if(diff > 0)
				Encoder->dir = +1;
			else
				Encoder->dir = -1;

			CalibStep = CS_ENCODER_START;
		}
		break;

		case CS_ENCODER_START:
		{
			uint32_t sample_num = (uint32_t)MotorControl->motor_pole_pairs * SAMPLES_PER_PPAIR;

			phase_set        = 0;
			loop_count       = 0;
			sample_count     = 0;
			next_sample_time = 0;

			if(p_error_arr == NULL || p_error_arr_samples != sample_num)
			{
				/*allocate outside the ISR and wait here until Calib_Encoder_Service()
				  publishes the buffer through CalibStep*/
				Calib_Encoder_Request(CALIB_REQ_ALLOC);
				CalibStep = CS_ENCODER_HEAP_MALLOC;
			}
			else
			{
				/*a buffer survived an abort: reuse it, the sweep rewrites every entry*/
				CalibStep = CS_ENCODER_CW_LOOP;
			}

		}
		break;

		case CS_ENCODER_HEAP_MALLOC:
		{
			loop_count = 0;
			PWM_TurnOnHighSides();
		}
		break;

		case CS_ENCODER_CW_LOOP:
		{
			if (sample_count < (MotorControl->motor_pole_pairs * SAMPLES_PER_PPAIR))
			{
				if (time > next_sample_time)
				{
					next_sample_time += _2PI / ((float) SAMPLES_PER_PPAIR * calib_phase_vel);

					int count_ref = (phase_set * (float)Encoder->cpr) / (_2PI * (float) MotorControl->motor_pole_pairs);
					int error     = Encoder->raw - count_ref;
					error += Encoder->cpr * (error < 0);
					p_error_arr[sample_count] = error;

					sample_count++;
				}

				phase_set += calib_phase_vel * Current_Ts;
			}
			else
			{
				phase_set -= calib_phase_vel * Current_Ts;
				loop_count = 0;
				sample_count--;
				next_sample_time = 0;
				CalibStep = CS_ENCODER_CCW_LOOP;
				break;
			}
			FOC_Voltage(FOC, voltage, 0.0f, phase_set);
		}
		break;

		case CS_ENCODER_CCW_LOOP:
		{
			if (sample_count >= 0)
			{
				if (time > next_sample_time)
				{
					next_sample_time += _2PI / ((float) SAMPLES_PER_PPAIR * calib_phase_vel);

					int count_ref = (phase_set * (float)Encoder->cpr) / (_2PI * (float) MotorControl->motor_pole_pairs);
					int error     = Encoder->raw - count_ref;
					error += Encoder->cpr * (error < 0);
					p_error_arr[sample_count] = (p_error_arr[sample_count] + error) / 2;

					sample_count--;
				}

				phase_set -= calib_phase_vel * Current_Ts;
			}
			else
			{
				PWM_TurnOnLowSides();
				CalibStep = CS_ENCODER_END;
				break;
			}
			FOC_Voltage(FOC, voltage, 0.0f, phase_set);
		}
		break;

		case CS_ENCODER_END:
		{
			/*calculate average offset*/
			int64_t moving_avg = 0;
			for (int i = 0; i < (MotorControl->motor_pole_pairs * SAMPLES_PER_PPAIR); i++)
			{
				moving_avg += p_error_arr[i];
			}
			Encoder->offset = moving_avg / (MotorControl->motor_pole_pairs * SAMPLES_PER_PPAIR);

			/*FIR and map measurements to lut*/
			int window     = SAMPLES_PER_PPAIR;
			int lut_offset = p_error_arr[0] * OFFSET_LUT_NUM / Encoder->cpr;
			for (int i = 0; i < OFFSET_LUT_NUM; i++)
			{
				moving_avg = 0;
				for (int j = (-window) / 2; j < (window) / 2; j++)
				{
					int index = i * MotorControl->motor_pole_pairs * SAMPLES_PER_PPAIR / OFFSET_LUT_NUM + j;
					if (index < 0)
					{
						index += (SAMPLES_PER_PPAIR * MotorControl->motor_pole_pairs);
					}
					else if (index > (SAMPLES_PER_PPAIR * MotorControl->motor_pole_pairs - 1))
					{
						index -= (SAMPLES_PER_PPAIR * MotorControl->motor_pole_pairs);
					}
					moving_avg += p_error_arr[index];
				}
				moving_avg    = moving_avg / window;
				int lut_index = lut_offset + i;

				if(lut_index > (OFFSET_LUT_NUM - 1))
				{
					lut_index -= OFFSET_LUT_NUM;
				}
				Encoder->offset_lut[lut_index] = moving_avg - Encoder->offset;
			}

			loop_count            = 0;
			sample_count          = 0;
			next_sample_time      = 0;
			CalibStep             = CS_NULL;
			PWM_TurnOnHighSides();
			Set_ModeNow(Save_Param);
			Calib_Encoder_Request(CALIB_REQ_FREE);
		}
		break;

		default:break;
	}

	loop_count++;
}

/* ---------------- Anti-cogging calibration & feedforward ---------------- */

#define ANTICOGGING_FADE_START_TURNS_S  2.0f
#define ANTICOGGING_FADE_END_TURNS_S    5.0f

volatile AntiCogging_TypeDef AntiCogging;

/* One full turn per pass, always paired at the same mechanical speed.
   Keep the last pair at low speed to refine the slow-motion estimate. */
static const float cog_speeds[] = {0.4f, -0.4f, 0.2f, -0.2f, 0.1f, -0.1f, 0.1f, -0.1f};
enum { COG_MASK = COG_POINTS - 1, COG_SCALE = 4096 };

typedef struct
{
	int16_t map[COG_POINTS];       /* learned current, 4096 units/A */
	int16_t residual[COG_POINTS];  /* temporary PI correction for a pair */
}CogWorkspace;

static CogWorkspace *cog_work;
static struct
{
	uint32_t ticks, samples;
	int bin;
	float sum, dc, speed;
	uint16_t pass, bins;
	bool odd, aligned;
}cog_cal;

static Encoder_TypeDef *cog_primary;
static int cog_direction, cog_offset, cog_poles;
static Encoder_Type cog_type;
static volatile bool cog_invalidate;

static void cog_bind_encoder(Encoder_TypeDef *enc)
{
	cog_primary = enc;
	cog_direction = enc->dir;
	cog_type = enc->type;
	cog_offset = enc->offset;
	cog_poles = MotorControl.motor_pole_pairs;
}

/* The mechanical user zero and SPI clock do not define the lookup frame. */
static uint32_t cog_encoder_key(void)
{
	uint32_t key[] = {1U, cog_primary->source, cog_type, cog_direction, cog_offset, cog_poles,
		flash_crc32((const uint8_t *)cog_primary->offset_lut, sizeof(cog_primary->offset_lut))};
	return flash_crc32((const uint8_t *)key, sizeof(key)) & 0x7FFFFFFFU;
}

void AntiCogging_Init(Encoder_TypeDef *enc)
{
	if(enc != NULL)
	{
		cog_bind_encoder(enc);
		AntiCogging.map = flash_load_cogging(cog_encoder_key());
		AntiCogging.valid = AntiCogging.map != NULL;
	}
	if(!AntiCogging.valid)
		cog_invalidate = true; /* clear stale metadata once, including a boot with no encoder */
}

void AntiCogging_CheckEncoder(Encoder_TypeDef *enc)
{
	if(!AntiCogging.valid && ModeLast != Calib_Anticogging)
		return;
	if(enc == NULL || enc != cog_primary || enc->dir != cog_direction || enc->type != cog_type ||
	   enc->offset != cog_offset || MotorControl.motor_pole_pairs != cog_poles ||
	   MotorControl.ModeNow == Calib_EncoderOffset || MotorControl.ModeNow == Default_Param)
	{
		AntiCogging.valid = false;
		AntiCogging.map = NULL;
		AntiCogging.state = COG_INVALID;
		cog_invalidate = true;
		if(MotorControl.ModeNow == Calib_Anticogging)
			Set_ModeNow(Motor_Disable);
	}
}

/* Called by the 1 ms calibration task. Never allocate or erase in the ADC ISR. */
static void AntiCogging_Service(void)
{
	if(cog_invalidate && ModeLast == Motor_Disable)
	{
		taskENTER_CRITICAL();
		if(MotorControl.ModeNow == Motor_Disable)
		{
			if(!flash_clear_cogging())
				AntiCogging.state = COG_FLASH_ERROR;
			cog_invalidate = false;
		}
		taskEXIT_CRITICAL();
	}

	if(AntiCogging.state == COG_PREPARE)
	{
		if(cog_work == NULL)
			cog_work = pvPortMalloc(sizeof(*cog_work));
		if(cog_work != NULL)
			memset(cog_work, 0, sizeof(*cog_work));

		taskENTER_CRITICAL();
		if(AntiCogging.state == COG_PREPARE)
			AntiCogging.state = cog_work ? COG_RAMP : COG_NO_MEMORY;
		taskEXIT_CRITICAL();
	}
	else if(cog_work != NULL && ModeLast != Calib_Anticogging && AntiCogging.state != COG_SAVING)
	{
		vPortFree(cog_work);
		cog_work = NULL;
	}
}

/* Flash task, after the normal PWM shutdown. Do not save unrelated RAM parameters. */
void AntiCogging_Save(void)
{
	int32_t sum = 0;
	for(unsigned i = 0; i < COG_POINTS; ++i)
		sum += cog_work->map[i];
	int32_t mean = sum / (int32_t)COG_POINTS;
	const int32_t bound = COG_SCALE / 2;
	for(unsigned i = 0; i < COG_POINTS; ++i)
	{
		int32_t value = cog_work->map[i] - mean;
		cog_work->map[i] = (int16_t)(value > bound ? bound : value < -bound ? -bound : value);
	}

	uint32_t key = cog_encoder_key();
	AntiCogging.valid = false;
	AntiCogging.map = NULL;
	if(flash_save_cogging(cog_work->map, key))
	{
		AntiCogging.map = flash_load_cogging(key);
		AntiCogging.valid = AntiCogging.map != NULL;
	}
	cog_invalidate = false;
	AntiCogging.state = AntiCogging.valid ? COG_DONE : COG_FLASH_ERROR;
}

void AntiCogging_Stop(void)
{
	if((AntiCogging.state >= COG_PREPARE && AntiCogging.state <= COG_BRAKE) ||
	   (AntiCogging.state == COG_SAVING && MotorControl.ModeNow != Save_Param))
		AntiCogging.state = COG_ABORTED;
}

/* Both supported CPRs are powers of two. Use the low 4 or 5 bits for interpolation. */
static float cog_lookup(const int16_t *map, const Encoder_TypeDef *enc)
{
	unsigned shift = enc->resolution - COG_BITS;
	unsigned count = enc->count_in_cpr;
	unsigned i = count >> shift;
	unsigned fraction = count & ((1U << shift) - 1U);
	float t = (float)fraction * (COG_POINTS * enc->one_by_cpr);
	return (map[i] + t * (map[(i + 1U) & COG_MASK] - map[i])) * (1.0f / COG_SCALE);
}

float AntiCogging_Current(const Encoder_TypeDef *enc, float velocity)
{
	float current = 0.0f;
	if(MotorControl.isUseAnticogging && AntiCogging.valid && enc != NULL &&
	   !MotorControl.isUseSensorless && !Sweep.active)
	{
		float speed = fast_abs(velocity) * ONE_BY_2PI;
		if(speed < ANTICOGGING_FADE_END_TURNS_S)
		{
			current = cog_lookup(AntiCogging.map, enc);
			if(speed > ANTICOGGING_FADE_START_TURNS_S)
			{
				float t = (ANTICOGGING_FADE_END_TURNS_S - speed) /
				          (ANTICOGGING_FADE_END_TURNS_S - ANTICOGGING_FADE_START_TURNS_S);
				current *= t * t * (3.0f - 2.0f * t);
			}
		}
	}
	return current;
}

static void cog_fail(CogState reason)
{
	AntiCogging.state = reason;
	Set_ModeNow(Motor_Disable);
}

/* Nearest-node bins match the interpolation knots in either direction. Wait
   for the first boundary, then require exactly one complete revolution. */
static void cog_sample(const Encoder_TypeDef *enc, float correction)
{
	unsigned shift = enc->resolution - COG_BITS;
	int bin = ((enc->count_in_cpr + (1 << (shift - 1))) >> shift) & COG_MASK;
	int step = cog_cal.speed > 0.0f ? 1 : -1;
	if(bin != cog_cal.bin)
	{
		/* Ignore one-count jitter back across the last boundary. */
		if(bin == ((cog_cal.bin - step) & COG_MASK))
			return;
		if(bin != ((cog_cal.bin + step) & COG_MASK))
		{
			cog_fail(COG_TRACKING_ERROR);
			return;
		}

		if(cog_cal.aligned)
		{
			/* PI residual excludes the current map already being applied.
			   512 counts/A accommodates the full calibration current range. */
			float avg = cog_cal.sum * 512.0f / (float)cog_cal.samples;
			if((cog_cal.pass & 1U) != 0U)
				cog_work->residual[cog_cal.bin] = (int16_t)avg;
			else
			{
				int16_t pair = (int16_t)(0.5f * (avg + cog_work->residual[cog_cal.bin]));
				cog_work->residual[cog_cal.bin] = pair;
				cog_cal.dc += pair;
			}
			if(++cog_cal.bins == COG_POINTS)
			{
				cog_cal.ticks = 0;
				if((cog_cal.pass & 1U) != 0U)
				{
					++cog_cal.pass;
					AntiCogging.state = COG_RAMP;
				}
				else
				{
					cog_cal.dc *= 1.0f / COG_POINTS;
					AntiCogging.state = COG_UPDATE;
				}
				return;
			}
		}
		cog_cal.aligned = true;
		cog_cal.bin = bin;
		cog_cal.sum = 0.0f;
		cog_cal.samples = 0;
	}
	cog_cal.sum += correction;
	++cog_cal.samples;
}

/* Spread the update over 1024 speed ticks. A circular [1 2 1]/4 filter
   rejects bin noise without shifting the map. Learn half the paired residual. */
static void cog_update_node(unsigned i, float limit)
{
	float residual = (cog_work->residual[(i - 1U) & COG_MASK] +
	                  2 * cog_work->residual[i] + cog_work->residual[(i + 1U) & COG_MASK]) * 0.25f;
	float next = cog_work->map[i] + (residual - cog_cal.dc) * (0.5f * COG_SCALE / 512.0f);
	float bound = fast_min(0.5f, 0.5f * limit) * COG_SCALE;
	cog_work->map[i] = (int16_t)constrain(next, -bound, bound);
}

static void cog_speed_step(FOC_TypeDef *foc, MotorControl_TypeDef *mc, PID_TypeDef *pid, Encoder_TypeDef *enc)
{
	float target = AntiCogging.state == COG_BRAKE ? 0.0f : cog_speeds[cog_cal.pass - 1U];
	const float limit = mc->calib_current;
	cog_cal.speed += constrain(target - cog_cal.speed, -Speed_Ts, Speed_Ts); /* 1 turn/s^2 */
	mc->speed_Shadow = cog_cal.speed * _2PI;
	pid->ref_value = mc->speed_Shadow;
	pid->fbk_value = foc->vel_m;
	pid->Kp = mc->speed_Kp;
	pid->Ki = mc->speed_Ki;
	float ff = cog_lookup(cog_work->map, enc);
	mc->is_ref = Speed_PI_Ctrl(pid, limit, ff);

	++cog_cal.ticks;
	switch(AntiCogging.state)
	{
		case COG_RAMP:
		case COG_BRAKE:
			if(cog_cal.ticks > 30000U)
				cog_fail(COG_TRACKING_ERROR);
			else if(fast_abs(cog_cal.speed - target) < 1e-6f &&
			        cog_cal.ticks >= 12000U && fast_abs(pid->error) < 0.05f * _2PI)
			{
				if(AntiCogging.state == COG_BRAKE)
				{
					AntiCogging.state = COG_SAVING;
					Set_ModeNow(Save_Param);
					break;
				}
				cog_cal.ticks = 0;
				cog_cal.dc = 0.0f;
				cog_cal.aligned = false;
				cog_cal.samples = 0;
				cog_cal.bin = ((enc->count_in_cpr + (enc->cpr >> (COG_BITS + 1))) >>
				               (enc->resolution - COG_BITS)) & COG_MASK;
				cog_cal.bins = 0;
				AntiCogging.state = COG_SAMPLE;
			}
			break;

		case COG_SAMPLE:
			if(fast_abs(mc->is_ref) >= limit || fast_abs(foc->duty) >= 1.0f)
				cog_fail(COG_SATURATED);
			else if(cog_cal.ticks * Speed_Ts * fast_abs(target) > 1.5f || cog_cal.samples > 2000U)
				cog_fail(COG_TRACKING_ERROR);
			else
				cog_sample(enc, mc->is_ref - ff);
			break;

		case COG_UPDATE:
			cog_update_node(cog_cal.ticks - 1U, limit);
			if(cog_cal.ticks == COG_POINTS)
			{
				cog_cal.ticks = 0;
				if(cog_cal.pass == sizeof(cog_speeds) / sizeof(cog_speeds[0]))
					AntiCogging.state = COG_BRAKE;
				else
				{
					++cog_cal.pass;
					AntiCogging.state = COG_RAMP;
				}
			}
			break;
		default: break;
	}
}

void Task_Calib_AntiCogging(FOC_TypeDef *foc, MotorControl_TypeDef *mc,
                            PID_TypeDef *pid, Encoder_TypeDef *enc)
{
	if(ModeLast != Calib_Anticogging)
	{
		if(ModeLast != Motor_Disable || mc->isUseSensorless || enc == NULL ||
		   enc->count_in_cpr_prev < 0 || mc->iq_Kp <= 0.0f || mc->speed_Kp <= 0.0f ||
		   mc->calib_current <= 0.0f ||
		   mc->speed_output_limit < cog_speeds[0] * _2PI || Sweep.active)
		{
			cog_fail(COG_INVALID);
			return;
		}
		cog_bind_encoder(enc);
		Clear_PID_Param(pid);
		memset(&cog_cal, 0, sizeof(cog_cal));
		mc->is_ref = 0.0f;
		cog_cal.pass = 1U;
		AntiCogging.state = COG_PREPARE;
	}

	if(AntiCogging.state == COG_NO_MEMORY || mc->isUseSensorless)
	{
		cog_fail(mc->isUseSensorless ? COG_INVALID : COG_NO_MEMORY);
		return;
	}
	if(fast_abs(foc->vel_m) > _2PI) /* calibration commands at most 0.4 turn/s */
	{
		cog_fail(COG_TRACKING_ERROR);
		return;
	}
	if(AntiCogging.state == COG_PREPARE)
		return;
	cog_cal.odd = !cog_cal.odd;
	if(cog_cal.odd)
		cog_speed_step(foc, mc, pid, enc);

	if(mc->ModeNow == Calib_Anticogging)
	{
		mc->id_ref = 0.0f;
		mc->iq_ref = mc->is_ref;
		FOC_Current(foc, mc, foc->theta_e, foc->vel_e);
	}
}

