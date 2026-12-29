#ifndef __ENCODER_H__
#define __ENCODER_H__

#include "main.h"
#include <stdbool.h>
#include "foc_algorithm.h"
#include "data_type.h"

typedef enum
{
	TLE5012B = 0,
	MT6816 = 1,
	MT6701 = 2
}Encoder_Type;

typedef enum
{
	ON_BOARD = 0,
	EXTERNAL = 1
}Encoder_Source;

typedef enum
{
	ENCODER_DISABLE = 0,
	ENCODER_ENABLE = 1
}Encoder_Enable;

typedef enum
{
	SPI_10_63_Mbps,
	SPI_5_31_Mbps,
	SPI_2_66_Mbps
}SPI_BaudRate;

typedef struct
{
	Encoder_Type type;
	Encoder_Enable enable;
	Encoder_Source source;
	SPI_BaudRate spi_baudrate;

	int resolution;

	int cpr;
	float one_by_cpr;
	int dir;

	int raw;
	int count_in_cpr;
	int count_in_cpr_prev;
	int64_t shadow_count;
	float pos_cpr_counts;
	float vel_estimate_counts;
	uint16_t resync_anchor;
	uint8_t resync_frames;

	float pos, vel;             /* turns, turns/s */
	float theta_elec, vel_elec; /* rad, rad/s */
	float theta_mech, vel_mech;
	float pll_kp, pll_ki;
	float interpolation;
	float snap_threshold;

	int offset;
	int offset_lut[128];
	int zero_count;

	int disconnect_count;
}Encoder_TypeDef;

FOC_INLINE Encoder_TypeDef *Encoder_GetPrimary(Encoder_TypeDef *onboard_enc, Encoder_TypeDef *external_enc)
{
	if(onboard_enc != NULL && onboard_enc->enable == ENCODER_ENABLE)
		return onboard_enc;
	if(external_enc != NULL && external_enc->enable == ENCODER_ENABLE)
		return external_enc;
	return NULL;
}

void Encoder_ParamInit(Encoder_TypeDef *Encoder);
void Encoder_SyncPosErrorWindow(MotorControl_TypeDef *MotorControl, Encoder_TypeDef *onboard_enc, Encoder_TypeDef *external_enc);

bool Encoder_Configure(Encoder_TypeDef *enc, Encoder_Type type, SPI_BaudRate baud,
                       Encoder_Enable enable, int dir);

void Task_Set_ZeroPosition(MotorControl_TypeDef *MotorControl, Encoder_TypeDef *Encoder);

void Sensored_StateUpdate(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Encoder_TypeDef *onboard_enc, Encoder_TypeDef *external_enc, Encoder_TypeDef *primary_enc);

#endif
