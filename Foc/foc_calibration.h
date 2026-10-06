#ifndef __FOC_CALIBRATION_H__
#define __FOC_CALIBRATION_H__

#include "main.h"

#include "foc_algorithm.h"
#include "data_type.h"
#include "encoder.h"

#define OFFSET_LUT_NUM   		128U

#define SAMPLES_PER_PPAIR    	128U

#define COGGING_MAP_NUM		 	5000U

/*state of the VESC-style short pulse measurement, instantiated as a function-local
  static inside Task_Calib_R_L_Flux and shared with Calib_L_PulseStep by pointer*/
typedef struct
{
	float duty;						/*pulse voltage duty, stepped x1.5 by the search*/
	float theta;					/*injection angle, 32 steps over one electrical rev*/
	float prev_proj;				/*current projection of the previous ISR*/
	float x_sum;					/*bin0 accumulator: sum of 1/L samples*/
	float x_re2;					/*bin2 real accumulator (2*theta correlation)*/
	float x_im2;					/*bin2 imaginary accumulator*/
	float di_sum;					/*sum of measured pulse responses, for the current anchor*/
	float ld,lq;					/*last sweep result*/
	float mean_di;					/*last sweep mean pulse current*/
	int ind,ph;						/*angle index 0..31, phase 0..3 within one angle*/
}HfiCalib_TypeDef;

typedef enum
{
	CS_NULL = 0,
	
	CS_ADC_OFFSET_START,
	CS_ADC_OFFSET_LOOP,
	CS_ADC_OFFSET_END,
	
	CS_MOTOR_R_START,
	CS_MOTOR_RA_LOOP,
	CS_MOTOR_RB_LOOP,
	CS_MOTOR_RC_LOOP,
	CS_MOTOR_R_END,
	
	CS_MOTOR_L_START,
	CS_MOTOR_L_DUTY,
	CS_MOTOR_L_MEASURE,
	CS_MOTOR_L_END,
	
	CS_MOTOR_FLUX_START,
	CS_MOTOR_FLUX_LOOP,
	CS_MOTOR_FLUX_END,
	
	CS_DIR_START,
	CS_DIR_LOOP,
	CS_DIR_END,
	
	CS_ENCODER_START,
	CS_ENCODER_HEAP_MALLOC,
	CS_ENCODER_CW_LOOP,
	CS_ENCODER_CCW_LOOP,
	CS_ENCODER_END,
	
	CS_ANTICOGGING_START,
	CS_ANTICOGGING_CW_TEMP,
	CS_ANTICOGGING_CW_SAMPLE,
	CS_ANTICOGGING_CCW_TEMP,
	CS_ANTICOGGING_CCW_SAMPLE,
	CS_ANTICOGGING_END,
	
}CalibStep_TyepeDef;

/*Requests produced by the FOC ISR and consumed by the Encoder_Calib task.
  They travel through a one-deep overwrite queue: the newest request always
  wins, so an abort supersedes a still-pending allocate/free and the queue can
  never fill up.*/
typedef enum
{
	CALIB_REQ_ALLOC = 0,	/*allocate p_error_arr, then release the ISR from CS_ENCODER_HEAP_MALLOC*/
	CALIB_REQ_FREE,			/*free p_error_arr*/
	CALIB_REQ_ABORT,		/*free p_error_arr if still held, after the state machine was reset*/
}Calib_Encoder_Req_TypeDef;

void Task_Calib_R_L_Flux(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, MotorLimit_TypeDef *MotorLimit);
void Task_Calib_Encoder(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Encoder_TypeDef *Encoder);
void Calib_Encoder_RequestAlloc(void);
void Calib_Encoder_RequestFree(void);
void Calib_Abort(void);
void Calib_Encoder_Service(void);

#endif
