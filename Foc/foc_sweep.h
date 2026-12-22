#ifndef __FOC_SWEEP_H__
#define __FOC_SWEEP_H__

#include "main.h"
#include <stdbool.h>

#include "data_type.h"
#include "foc_algorithm.h"

/*Closed-loop bandwidth sweep.

  The excitation is generated on the board with a phase accumulator, and the
  feedback is demodulated with a synchronous lock-in (I/Q correlation) at the
  very same frequency. That keeps the injection phase-locked to the sampling,
  so the 1 kHz host link never limits the measurable bandwidth and no
  anti-alias filtering is required.

  Only the finished correlation of each frequency point leaves the board; the
  host derives gain/phase, plots the Bode curve and finds -3 dB.*/

#define SWEEP_MODE_CURRENT    0U
#define SWEEP_MODE_SPEED      1U
#define SWEEP_MODE_CURRENT_ID 2U

#define SWEEP_FLAG_PHASE_COMP 0x01U

#define SWEEP_SAT_NONE        0x00U
#define SWEEP_SAT_VOLTAGE     0x01U
#define SWEEP_SAT_CURRENT     0x02U

#define SWEEP_DONE_COMPLETED    0U
#define SWEEP_DONE_STOPPED      1U
#define SWEEP_DONE_FAULT        2U
#define SWEEP_DONE_DISCONNECTED 3U

#define SWEEP_MAX_POINTS 64U

/*SWEEP_CFG_RESP byte 3. Zero also denotes unspecified on older firmware.*/
typedef enum
{
	SWEEP_ACCEPTED = 0,
	SWEEP_REJECT_MODE = 1,
	SWEEP_REJECT_ACTIVE = 2,
	SWEEP_REJECT_FAULT = 3,
	SWEEP_REJECT_CONTROL_MODE = 4,
	SWEEP_REJECT_SENSORLESS_IF = 5,
	SWEEP_REJECT_POINTS = 6,
	SWEEP_REJECT_FREQUENCY = 7,
	SWEEP_REJECT_PERIODS = 8,
	SWEEP_REJECT_AMPLITUDE = 9,
	SWEEP_REJECT_LIMIT = 10
}SweepStartResult;

/*Sampling-to-actuation delay of the digital loop, expressed in loop periods.
  The reference computed in one period is applied at its end and the current is
  sampled in the next one, so the demodulated phase leads by about 1.5 Ts.*/
#define SWEEP_LOOP_DELAY_TS 1.5f

typedef struct
{
	bool     active;
	uint8_t  mode;
	uint8_t  flags;
	uint16_t point_index;
	uint16_t point_count;
	float    freq;			/*current point frequency (Hz)*/
	float    start_freq;	/*first point frequency, for status reporting*/
	float    freq_ratio;	/*geometric step between consecutive points*/
	float    dc_ref;		/*A (current) or mechanical rad/s (speed)*/
	float    amp_ref;		/*A (current) or mechanical rad/s (speed)*/
	uint16_t settle_periods;
	uint16_t integ_periods;

	float    phase;			/*phase accumulator, 0..2pi*/
	float    phase_inc;		/*per-step phase increment*/
	uint16_t period_count;	/*completed excitation periods in this point*/
	float    acc_re;		/*sum of fb*cos(phase)*/
	float    acc_im;		/*sum of fb*sin(phase)*/
	float    acc_dc;		/*sum of fb for DC mean removal*/
	float    acc_c;			/*sum of cos(phase) for DC mean removal*/
	float    acc_s;			/*sum of sin(phase) for DC mean removal*/
	uint32_t sample_count;
	uint8_t  sat_flags;		/*SWEEP_SAT_* observed during integration window*/

	/*parameter mirrors, RAM only (transient analysis configuration)*/
	float    id_dc;
	float    id_amp;
	float    iq_dc;
	float    iq_amp;
	float    spd_dc;
	float    spd_amp;
	float    cur_f_start;
	float    cur_f_end;
	uint16_t cur_points;
	uint16_t cur_settle;
	uint16_t cur_integ;
	float    spd_f_start;
	float    spd_f_end;
	uint16_t spd_points;
	uint16_t spd_settle;
	uint16_t spd_integ;
}Sweep_TypeDef;

extern Sweep_TypeDef Sweep;

/*Called from ISR context when one frequency point finishes. Must not block.*/
typedef void (*Sweep_PointCallback)(uint8_t idx,
									uint8_t mode,
									uint16_t total,
									float freq_hz,
									float re,
									float im,
									float amp,
									uint8_t sat_flags);
/*Called from ISR or task context when the sweep stops for any reason.*/
typedef void (*Sweep_DoneCallback)(uint8_t reason, uint8_t reported);

void Sweep_Init(Sweep_PointCallback on_point, Sweep_DoneCallback on_done);
SweepStartResult Sweep_Start(uint8_t mode, uint8_t flags);
void Sweep_Abort(uint8_t reason);
void Sweep_MarkSaturated(uint8_t mask);
void Sweep_CurrentStep(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl);
void Sweep_SpeedStep(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl);

#endif
