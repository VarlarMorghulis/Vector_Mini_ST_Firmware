#include "foc_calibration.h"

#include <stdbool.h>
#include <string.h>
#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "queue.h"
#include "utils.h"
#include "foc_errhandle.h"
#include "hw_conf.h"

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
extern MotorLimit_TypeDef MotorLimit;

/*The FOC ISR runs at 20 kHz and must not touch the RTOS heap, so the buffer is
  allocated and freed by Task_Encoder_Calib. The ISR only posts a request and,
  for the allocation, waits in CS_ENCODER_HEAP_MALLOC until the task publishes
  the buffer through CalibStep. A blocking queue replaces the old 1 ms polling:
  the task sleeps until there is real work and wakes in the same ISR exit that
  posted the request. The queue is created by CubeMX, depth 1, see
  FREERTOS.Queues01 in Vector_Mini_ST.ioc.*/
extern osMessageQId Calib_Encoder_ReqQueueHandle;

/**
	* @brief  Post a calibration request, from task or ISR context
			The queue is one deep, so the newest request overwrites the pending
			one: an abort supersedes a still-unserviced allocate/free.
 **/
static void Calib_Encoder_PostRequest(Calib_Encoder_Req_TypeDef request)
{
	if(Calib_Encoder_ReqQueueHandle == NULL)
		return;

	if(xPortIsInsideInterrupt() != pdFALSE)
	{
		BaseType_t higher_priority_task_woken = pdFALSE;

		configASSERT(xQueueOverwriteFromISR(Calib_Encoder_ReqQueueHandle, &request,
		                                    &higher_priority_task_woken) == pdPASS);
		portYIELD_FROM_ISR(higher_priority_task_woken);
	}
	else
	{
		configASSERT(xQueueOverwrite(Calib_Encoder_ReqQueueHandle, &request) == pdPASS);
	}
}

/**
	* @brief  Ask Task_Encoder_Calib to allocate the encoder error buffer.
			Called from the FOC ISR, which then waits in CS_ENCODER_HEAP_MALLOC
			for the buffer to be handed over.
 **/
void Calib_Encoder_RequestAlloc(void)
{
	Calib_Encoder_PostRequest(CALIB_REQ_ALLOC);
}

/**
	* @brief  Ask Task_Encoder_Calib to release the encoder error buffer.
			Called from the FOC ISR once the calibration samples are consumed.
 **/
void Calib_Encoder_RequestFree(void)
{
	Calib_Encoder_PostRequest(CALIB_REQ_FREE);
}

/**
	* @brief Abort any in-progress calibration and reset its secondary state machine
 **/
void Calib_Abort(void)
{
	/*Reset synchronously so the ISR stops stepping the state machine right away;
	  the buffer itself is released by Calib_Encoder_Service() in task context.*/
	CalibStep = CS_NULL;
	Calib_Encoder_PostRequest(CALIB_REQ_ABORT);
}

/**
	* @brief  Allocate and release encoder calibration buffer outside FOC IRQ.
			Blocks until a request is posted, so it costs no CPU while idle.
 **/
void Calib_Encoder_Service(void)
{
	Calib_Encoder_Req_TypeDef request;

	if(Calib_Encoder_ReqQueueHandle == NULL)
		return;

	if(xQueueReceive(Calib_Encoder_ReqQueueHandle, &request, portMAX_DELAY) != pdPASS)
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
	float proj = FOC->Ialpha * fast_cos(hfi->theta) + FOC->Ibeta * fast_sin(hfi->theta);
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

			hfi->x_sum += x;
			hfi->x_re2 += x * fast_cos(2.0f * hfi->theta);
			hfi->x_im2 -= x * fast_sin(2.0f * hfi->theta);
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
	float amplitude	= 2.0f * fast_sqrt(re * re + im * im);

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

	static float A_offset_sum,B_offset_sum,C_offset_sum;


	switch(CalibStep)
	{
		case CS_NULL:
			CalibStep = CS_ADC_OFFSET_START;
		break;

		case CS_ADC_OFFSET_START:
		{
			loop_count = 0;
			time = 0;
			CalibStep = CS_ADC_OFFSET_LOOP;
		}
		break;

		case CS_ADC_OFFSET_LOOP:
		{
			A_offset_sum += (float)CURRENT_ADC->IA_ADC_CHANNEL;
			B_offset_sum += (float)CURRENT_ADC->IB_ADC_CHANNEL;
			C_offset_sum += (float)CURRENT_ADC->IC_ADC_CHANNEL;
			if(time >= 1.0f)
			{
				CalibStep = CS_ADC_OFFSET_END;
			}
		}
		break;

		case CS_ADC_OFFSET_END:
		{
			/*keep the fractional part: truncating it here would leave a fixed
			  sub-LSB bias in every Ia/Ib/Ic sample*/
			MotorControl->A_Offset = A_offset_sum / (1.0f / Current_Ts);
			MotorControl->B_Offset = B_offset_sum / (1.0f / Current_Ts);
			MotorControl->C_Offset = C_offset_sum / (1.0f / Current_Ts);

			A_offset_sum = 0;
			B_offset_sum = 0;
			C_offset_sum = 0;

			if(MotorControl->A_Offset < 1948 || MotorControl->A_Offset > 2148 ||
			   MotorControl->B_Offset < 1948 || MotorControl->B_Offset > 2148 ||
			   MotorControl->C_Offset < 1948 || MotorControl->C_Offset > 2148	)
			{
				Set_ErrorNow(CurrentOffset_Error);
				CalibStep = CS_NULL;
			}
			else
			{
				CalibStep = CS_MOTOR_R_START;
			}
		}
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

			if(MotorControl->motor_phase_resistance > MotorLimit->max_phase_resistance)
			{
				Set_ErrorNow(Large_Phase_Resistance);
				CalibStep = CS_NULL;
			}
			else
			{
				MotorControl->id_Ki = MotorControl->motor_phase_resistance * MotorControl->current_bandwidth;
				MotorControl->iq_Ki = MotorControl->motor_phase_resistance * MotorControl->current_bandwidth;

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

			if(MotorControl->motor_d_inductance > MotorLimit->max_phase_inductance  ||
			   MotorControl->motor_q_inductance > MotorLimit->max_phase_inductance)
			{
				Set_ErrorNow(Large_Phase_Inductance);
				CalibStep = CS_NULL;
			}
			else
			{
				MotorControl->id_Kp = MotorControl->motor_d_inductance * MotorControl->current_bandwidth;
				MotorControl->iq_Kp = MotorControl->motor_q_inductance * MotorControl->current_bandwidth;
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

					voltage_norm += fast_sqrt(vd * vd + vq * vq);
					current_norm += fast_sqrt(id * id + iq * iq);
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
			if(flux > MotorLimit->max_flux)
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
				Calib_Encoder_RequestAlloc();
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
			Calib_Encoder_RequestFree();
		}
		break;

		default:break;
	}

	loop_count++;
}

