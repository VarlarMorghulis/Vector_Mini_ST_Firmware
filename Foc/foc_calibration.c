#include "foc_calibration.h"

#include <stdbool.h>
#include <string.h>
#include "FreeRTOS.h"
#include "utils.h"
#include "foc_errhandle.h"
#include "hw_conf.h"

int *p_error_arr = NULL;

volatile CalibStep_TyepeDef CalibStep = CS_NULL;

extern MotorControl_TypeDef MotorControl;
extern MotorLimit_TypeDef MotorLimit;

static volatile bool encoder_calib_start_requested;
static volatile bool encoder_calib_release_requested;
static volatile bool encoder_calib_abort_requested;

/**
	* @brief  Request encoder calibration buffer allocation in task context
 **/
void Calib_Encoder_RequestStart(void)
{
	encoder_calib_release_requested = false;
	encoder_calib_abort_requested = false;
	encoder_calib_start_requested = true;
	CalibStep = CS_ENCODER_START;
	Set_ModeNow(Calib_EncoderOffset);
}

/**
	* @brief  Request encoder calibration buffer release in task context
 **/
void Calib_Encoder_RequestRelease(void)
{
	encoder_calib_release_requested = true;
}

/**
	* @brief Abort any in-progress calibration and reset its secondary state machine
 **/
void Calib_Abort(void)
{
	/* The buffer itself is released by Calib_Encoder_Service() in task context. */
	CalibStep = CS_NULL;
	encoder_calib_start_requested = false;
	encoder_calib_release_requested = false;
	encoder_calib_abort_requested = true;
}

/**
	* @brief  Allocate and release encoder calibration buffer outside FOC IRQ
 **/
void Calib_Encoder_Service(void)
{
	if(encoder_calib_abort_requested == true)
	{
		encoder_calib_abort_requested = false;
		encoder_calib_start_requested = false;
		encoder_calib_release_requested = false;

		if(p_error_arr != NULL)
		{
			vPortFree(p_error_arr);
			p_error_arr = NULL;
		}

		CalibStep = CS_NULL;
		return;
	}

	if(encoder_calib_release_requested == true)
	{
		encoder_calib_release_requested = false;

		if(p_error_arr == NULL)
		{
			uint32_t sample_num = (uint32_t)MotorControl.motor_pole_pairs * SAMPLES_PER_PPAIR;
			uint32_t buffer_size = sample_num * sizeof(int);

			p_error_arr = pvPortMalloc(buffer_size);
			if(p_error_arr == NULL)
			{
				CalibStep = CS_NULL;
				Set_ErrorNow(Encoder_Error);
				return;
			}
			memset(p_error_arr, 0, buffer_size);
			CalibStep = CS_ENCODER_CW_LOOP;
		}
		else
		{
			vPortFree(p_error_arr);
			p_error_arr = NULL;
		}
	}
}

/**
	* @brief  Calibrate Rs Ld Lq Flux
    * @param  *FOC: FOC struct pointer
    * @param  *MotorControl: MotorControl struct pointer
 **/
void Task_Calib_R_L_Flux(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, MotorLimit_TypeDef *MotorLimit)
{
	static int loop_count;

    /*R*/
	static uint32_t R_count;
	static float duty;
	static float R_voltage[3];
	static float R_current[3];

    /*L*/
	static uint32_t L_count;
	static float voltage_d,voltage_q;
    static float L_voltage_pu[20];
	static float Is;
	static float Is_testd,Is_testq;
    static const float we_L = _2PI * 1000.0f;

	/*Flux*/
	static uint32_t Flux_count;
	static bool reach_max_duty = false;
	static float theta_e_flux;
	static float we_flux;
	static float voltage_norm,current_norm;

	float time = (float) loop_count * Current_Ts;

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
			MotorControl->A_Offset = (uint16_t)(A_offset_sum / 20000.0f);
			MotorControl->B_Offset = (uint16_t)(B_offset_sum / 20000.0f);
			MotorControl->C_Offset = (uint16_t)(C_offset_sum / 20000.0f);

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
				}

				if(duty >= 1)
				{
					Set_ErrorNow(Large_Phase_Resistance);
					CalibStep = CS_NULL;
					loop_count = 0;
				}
			}
			/*reach the maximum calib current*/
			else
			{
				if(++R_count <= 20000)
				{
					R_voltage[0] += FOC->Vbus_filt * (duty - 2.0f * (float)(MOS_DEADTIME / PWM_PERIOD));
					R_current[0] += fast_abs(FOC->Ia);
				}

				else
				{
					R_voltage[0] = R_voltage[0] / 20000.0f;
					R_current[0] = R_current[0] / 20000.0f;
					R_count = 0;
					duty = 0.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_RB_LOOP;
					loop_count = 0;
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
				if(++R_count <= 20000)
				{
					R_voltage[1] += FOC->Vbus_filt * (duty - 2.0f * (float)(MOS_DEADTIME / PWM_PERIOD));
					R_current[1] += fast_abs(FOC->Ib);
				}

				else
				{
					R_voltage[1] = R_voltage[1] / 20000.0f;
					R_current[1] = R_current[1] / 20000.0f;
					R_count = 0;
					duty = 0.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_RC_LOOP;
					loop_count = 0;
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
				if(++R_count <= 20000)
				{
					R_voltage[2] += FOC->Vbus_filt * (duty - 2.0f * (float)(MOS_DEADTIME / PWM_PERIOD));
					R_current[2] += fast_abs(FOC->Ic);
				}

				else
				{
					R_voltage[2] = R_voltage[2] / 20000.0f;
					R_current[2] = R_current[2] / 20000.0f;
					R_count = 0;
					duty = 0.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_R_END;
					loop_count = 0;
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
			loop_count  = 0;
			L_count = 0;

			float angle = 0;
			for(int i = 0; i < 20; i++)
			{
				angle = (float)i / 20.0f;
				L_voltage_pu[i] = fast_sin(angle);
			}

			CalibStep = CS_MOTOR_LD_LOOP;
		}
		break;

		case CS_MOTOR_LD_LOOP:
		{
			int i = loop_count % 20;

			Is = fast_sqrt(FOC->Ialpha * FOC->Ialpha + FOC->Ibeta * FOC->Ibeta);

			if(Is < MotorControl->calib_current * 0.5f)
			{
				voltage_d += 0.0001f;
			}
			else
			{
				if(++L_count <= 10000)
				{
					UTILS_LP_FAST(FOC->Ialpha_filt, FOC->Ialpha, 0.2f);
					UTILS_LP_FAST(FOC->Ibeta_filt, FOC->Ibeta, 0.2f);

					Is_testd += fast_sqrt(FOC->Ialpha_filt * FOC->Ialpha_filt + FOC->Ibeta_filt * FOC->Ibeta_filt);
				}
				else
				{
					loop_count = 0;
					L_count = 0;
					Is_testd = Is_testd / 10000.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_LQ_LOOP;
				}
			}

			/*inject sine wave along d axis*/
			FOC_Voltage(FOC, voltage_d * L_voltage_pu[i], 0, 0);

		}
		break;

		case CS_MOTOR_LQ_LOOP:
		{
			int i = loop_count % 20;

			Is = fast_sqrt(FOC->Ialpha * FOC->Ialpha + FOC->Ibeta * FOC->Ibeta);

			if(Is < MotorControl->calib_current * 0.5f)
			{
				voltage_q += 0.0001f;
			}
			else
			{
				if(++L_count <= 10000)
				{
					UTILS_LP_FAST(FOC->Ialpha_filt, FOC->Ialpha, 0.2f);
					UTILS_LP_FAST(FOC->Ibeta_filt, FOC->Ibeta, 0.2f);

					Is_testq += fast_sqrt(FOC->Ialpha_filt * FOC->Ialpha_filt + FOC->Ibeta_filt * FOC->Ibeta_filt);
				}
				else
				{
					loop_count = 0;
					L_count = 0;
					Is_testq = Is_testq / 10000.0f;
					PWM_TurnOnHighSides();
					CalibStep = CS_MOTOR_L_END;
				}
			}

			/*inject sine wave along q axis*/
			FOC_Voltage(FOC, 0, voltage_q * L_voltage_pu[i], 0);
		}
		break;

		case CS_MOTOR_L_END:
		{
			float Ld = (voltage_d - MotorControl->motor_phase_resistance * Is_testd) / (we_L * Is_testd);
			float Lq = (voltage_q - MotorControl->motor_phase_resistance * Is_testq) / (we_L * Is_testq);

			MotorControl->motor_d_inductance = Ld * 2.25f;
			MotorControl->motor_q_inductance = Lq * 2.25f;

			loop_count = 0;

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
			Flux_count = 0;
			reach_max_duty = false;
			theta_e_flux = 0.0f;
			we_flux = 0.0f;
			voltage_norm = 0.0f;
			current_norm = 0.0f;

			MotorControl->iqRef = MotorControl->calib_current * 0.5f;
			MotorControl->idRef = 0.0f;

			CalibStep = CS_MOTOR_FLUX_LOOP;
		}
		break;

		case CS_MOTOR_FLUX_LOOP:
		{
			theta_e_flux += we_flux * Current_Ts;
			theta_e_flux = normalizeAngle(theta_e_flux);
			
			/*cover the real id iq*/
			Park_Transform(FOC->Ialpha, FOC->Ibeta, theta_e_flux, &FOC->Id, &FOC->Iq);
			FOC->mod_hfi_uinj = 0.0f;
			
			if(fast_abs(FOC->duty) < MotorLimit->max_calib_duty && reach_max_duty == false)
			{
				we_flux += 0.01f;
			}
			else
			{
				reach_max_duty = true;
				if(++Flux_count <= 20000)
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
					Flux_count = 0;
					voltage_norm /= 20000.0f;
					current_norm /= 20000.0f;
					MotorControl->iqRef = 0.0f;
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
			

			if(MotorControl->motor_flux > MotorLimit->max_flux)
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
			CalibStep = CS_NULL;
			
		}
		break;

		default:break;
	}
	loop_count ++;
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
			CalibStep = CS_DIR_START;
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
			phase_set        = 0;
			loop_count       = 0;
			sample_count     = 0;
			next_sample_time = 0;

			if(p_error_arr == NULL)
			{
				Calib_Encoder_RequestRelease();
				CalibStep = CS_ENCODER_HEAP_MALLOC;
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
			Calib_Encoder_RequestRelease();
		}
		break;

		default:break;
	}

	loop_count++;
}

