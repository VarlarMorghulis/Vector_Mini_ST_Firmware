#ifndef __FOC_CALIBRATION_H__
#define __FOC_CALIBRATION_H__

#include "main.h"

#include "foc_algorithm.h"
#include "data_type.h"
#include "encoder.h"
#include "foc_pid.h"

#define OFFSET_LUT_NUM   		128U

#define SAMPLES_PER_PPAIR    	128U

enum { COG_BITS = 10, COG_POINTS = 1U << COG_BITS };

typedef enum
{
	COG_IDLE, COG_PREPARE, COG_RAMP, COG_SAMPLE, COG_UPDATE, COG_BRAKE,
	COG_SAVING, COG_DONE, COG_ABORTED, COG_INVALID, COG_NO_MEMORY,
	COG_TRACKING_ERROR, COG_SATURATED, COG_FLASH_ERROR
}CogState;

typedef struct
{
	bool valid;
	CogState state;
	const int16_t *map;    /* Flash, 4096 units/A */
}AntiCogging_TypeDef;

extern volatile AntiCogging_TypeDef AntiCogging;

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
	
}CalibStep_TyepeDef;

void Task_Calib_R_L_Flux(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, MotorLimit_TypeDef *MotorLimit);
void Task_Calib_Encoder(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Encoder_TypeDef *Encoder);
void Calib_Abort(void);
void Calib_Encoder_Service(void);

void AntiCogging_Init(Encoder_TypeDef *enc);
void AntiCogging_CheckEncoder(Encoder_TypeDef *enc);
void AntiCogging_Save(void);
void AntiCogging_Stop(void);
float AntiCogging_Current(const Encoder_TypeDef *enc, float velocity);
void Task_Calib_AntiCogging(FOC_TypeDef *foc, MotorControl_TypeDef *mc,
                            PID_TypeDef *pid, Encoder_TypeDef *enc);

#endif
