#include "encoder.h"

#include <stdbool.h>
#include "spi.h"
#include "hw_conf.h"
#include "utils.h"
#include "foc_errhandle.h"

extern MotorControl_TypeDef MotorControl;
extern MotorLimit_TypeDef MotorLimit;
extern Encoder_TypeDef OnBoard_Encoder, External_Encoder;

#ifndef ENC_SPI_XFER_SPIN_MAX
#define ENC_SPI_XFER_SPIN_MAX (340U)
#endif

/**
	* @brief  Update position-loop arrival window when primary encoder CPR changes
 **/
void Encoder_SyncPosErrorWindow(MotorControl_TypeDef *mc, Encoder_TypeDef *onboard_enc, Encoder_TypeDef *external_enc)
{
	Encoder_TypeDef *primary_enc;

	if(mc == NULL)
		return;

	primary_enc = Encoder_GetPrimary(onboard_enc, external_enc);
	if(primary_enc == NULL)
		primary_enc = external_enc;
	if(primary_enc != NULL && primary_enc->one_by_cpr > 0.0f)
		mc->pos_error_window = 4.0f * _2PI * primary_enc->one_by_cpr;
}

/**
	* @brief  Init encoder parameters
 **/
void Encoder_ParamInit(Encoder_TypeDef *Encoder)
{
    Encoder->raw                 = 0;
    Encoder->count_in_cpr        = 0;
    Encoder->count_in_cpr_prev   = 0;
    Encoder->shadow_count        = 0;
    Encoder->pos_cpr_counts      = 0;
    Encoder->vel_estimate_counts = 0;
    Encoder->pos                 = 0;
    Encoder->vel                 = 0;
    Encoder->theta_elec          = 0;
    Encoder->vel_elec            = 0;
    Encoder->interpolation       = 0;
	int   encoder_pll_bw   	   		= 500;	/*rad/s, ODrive default; ki ~ bw^2 so a stiff PLL amplifies SPI noise*/
    float bandwidth            		= fast_min((float)encoder_pll_bw, 0.25f * PWM_TIM_FREQ);
    Encoder->pll_kp         		= 2.0f * bandwidth;           
    Encoder->pll_ki         		= 0.25f * fast_sq(Encoder->pll_kp); 
    Encoder->snap_threshold 		= 0.5f * Current_Ts * Encoder->pll_ki;
	
	SPI_HandleTypeDef *enc_spi = NULL;
	
	if(Encoder->source == ON_BOARD)
		enc_spi = &brd_enc_spi;
	else if(Encoder->source == EXTERNAL)
		enc_spi = &ext_enc_spi;
	
	switch(Encoder->type)
	{
		case TLE5012B:
			enc_spi->Init.DataSize = SPI_DATASIZE_16BIT;
			enc_spi->Init.CLKPolarity = SPI_POLARITY_LOW;
			enc_spi->Init.CLKPhase = SPI_PHASE_2EDGE;
		
			Encoder->resolution = 15;
			Encoder->cpr = 32768;
			Encoder->one_by_cpr = 1.0f / 32768.0f;
		break;
		
		case MT6816:
			enc_spi->Init.DataSize = SPI_DATASIZE_16BIT;
			enc_spi->Init.CLKPolarity = SPI_POLARITY_HIGH;
			enc_spi->Init.CLKPhase = SPI_PHASE_2EDGE;
		
			Encoder->resolution = 14;
			Encoder->cpr = 16384;
			Encoder->one_by_cpr = 1.0f / 16384.0f;
		break;
		
		case MT6701:
			enc_spi->Init.DataSize = SPI_DATASIZE_16BIT;
			enc_spi->Init.CLKPolarity = SPI_POLARITY_LOW;
			enc_spi->Init.CLKPhase = SPI_PHASE_2EDGE;
		
			Encoder->resolution = 14;
			Encoder->cpr = 16384;
			Encoder->one_by_cpr = 1.0f / 16384.0f;
		break;
		
		default:break;
	}
	
	switch(Encoder->spi_baudrate)
	{
		case SPI_10_63_Mbps:
			enc_spi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
		break;
		
		case SPI_5_31_Mbps:
			enc_spi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32;
		break;
		
		case SPI_2_66_Mbps:
			enc_spi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64;
		break;
	}
	
	if (HAL_SPI_Init(enc_spi) != HAL_OK)
	{
		Error_Handler();
	}

	Encoder_SyncPosErrorWindow(&MotorControl, &OnBoard_Encoder, &External_Encoder);
}

/**
  * @brief  Set SPI2 MOSI (PB15) to Hi-Z input for TLE5012 half-duplex rx
  */
static void SPI2_MOSI_HiZ(void)
{
	/* Clear MODER[31:30] to set PB15 as input (00) */
	GPIOB->MODER &= ~(0x3UL << 30U);
}

/**
  * @brief  Restore SPI2 MOSI (PB15) to AF5 push-pull
  */
static void SPI2_MOSI_Restore_AF(void)
{
	/* Set PB15 MODER[31:30] = 10 (AF mode) */
	GPIOB->MODER = (GPIOB->MODER & ~(0x3UL << 30U)) | (0x2UL << 30U);
	/* Set AF5 for pin 15 (AFR[1] bits 31:28 = 5) */
	GPIOB->AFR[1] = (GPIOB->AFR[1] & ~(0xFUL << 28U)) | (0x5UL << 28U);
}

/**
  * @brief  SPI register-level transmit/receive one 16-bit word
  * @param  SPIx: SPI peripheral (SPI1 or SPI2)
  * @param  tx_data: 16-bit data to transmit
  * @retval true if 16-bit word exchanged without timeout
  */
static bool SPI_Reg_TxRx16(SPI_TypeDef *SPIx, uint16_t tx_data, uint16_t *rx_data)
{
	uint32_t spin;

	/* Enable SPI if disabled */
	if (!(SPIx->CR1 & SPI_CR1_SPE))
	{
		SPIx->CR1 |= SPI_CR1_SPE;
	}

	/* Clear pending OVR by reading DR then SR */
	if (SPIx->SR & SPI_FLAG_OVR)
	{
		(void)*(__IO uint16_t *)&SPIx->DR;
		(void)SPIx->SR;
	}
	else if(SPIx->SR & SPI_FLAG_RXNE)
	{
		/* Discard a word completed after a previous timeout. */
		(void)*(__IO uint16_t *)&SPIx->DR;
	}

	/* Wait for TXE flag with timeout */
	spin = 0U;
	while (!(SPIx->SR & SPI_FLAG_TXE))
	{
		if (++spin > ENC_SPI_XFER_SPIN_MAX) return false;
	}

	/* Write tx data to DR to start transfer */
	*(__IO uint16_t *)&SPIx->DR = tx_data;

	/* Wait for RXNE flag with timeout */
	spin = 0U;
	while (!(SPIx->SR & SPI_FLAG_RXNE))
	{
		if (++spin > ENC_SPI_XFER_SPIN_MAX) return false;
	}

	/* Read rx data from DR */
	*rx_data = *(__IO uint16_t *)&SPIx->DR;

	/* Do not release chip select while the SPI shift register is still busy. */
	spin = 0U;
	while (SPIx->SR & SPI_FLAG_BSY)
	{
		if (++spin > ENC_SPI_XFER_SPIN_MAX) return false;
	}

	return true;
}

/**
	* @brief  Read raw data of TLE5012B encoder
    * @retval Raw data of mechanical angle (0-32767)
 **/
static bool ReadTLE5012B_Checked(Encoder_Source source, uint16_t *angle)
{
	uint16_t data_t[2] = {0x8021U, 0x0000U};
	uint16_t data_r[2] = {0U, 0U};
	bool ok = false;

	/* Register-level SPI, faster */
	if(source == ON_BOARD)
	{
		BRD_ENC_CS_ENABLE;
		/* Send command word, discard rx */
		ok = SPI_Reg_TxRx16(BRD_ENC_SPI, data_t[0], &data_r[0]);
		if(ok)
		{
			/* MOSI to HiZ for half-duplex rx */
			SPI2_MOSI_HiZ();
			/* Send dummy, receive angle data */
			ok = SPI_Reg_TxRx16(BRD_ENC_SPI, data_t[1], &data_r[1]);
			/* Restore MOSI AF */
			SPI2_MOSI_Restore_AF();
		}
		BRD_ENC_CS_DISABLE;
	}
	else if(source == EXTERNAL)
	{
		EXT_ENC_CS_ENABLE;
		/* Full-duplex: tx cmd + tx dummy, rx dummy + rx angle */
		ok = SPI_Reg_TxRx16(EXT_ENC_SPI, data_t[0], &data_r[0]);
		if(ok)
			ok = SPI_Reg_TxRx16(EXT_ENC_SPI, data_t[1], &data_r[1]);
		EXT_ENC_CS_DISABLE;
	}

	if(ok && angle != NULL)
		*angle = (data_r[1] & 0x7FFFU);
	return ok;
}

uint16_t ReadTLE5012B_Raw(Encoder_Source source)
{
	uint16_t angle = 0U;
	(void)ReadTLE5012B_Checked(source, &angle);
	return angle;
}

/**
	* @brief  Read raw data of MT6816 encoder (single attempt, XOR-fold even parity)
    * @retval true if valid mechanical angle (0-16383) read
 **/
static bool ReadMT6816_Checked(Encoder_Source source, uint16_t *angle)
{
	uint16_t sample_data;
	uint16_t parity;
	uint16_t data_t[2];
	uint16_t data_r[2] = {0U, 0U};

	if(source != EXTERNAL)
		return false;

	data_t[0] = (0x80U | 0x03U) << 8;
	data_t[1] = (0x80U | 0x04U) << 8;

	/* Single non-retried read in ISR: on SPI or parity failure drop this sample
	   and retain the PLL state, matching the quarter-turn glitch drop below. */
	EXT_ENC_CS_ENABLE;
	if(!SPI_Reg_TxRx16(EXT_ENC_SPI, data_t[0], &data_r[0]))
	{
		EXT_ENC_CS_DISABLE;
		return false;
	}
	EXT_ENC_CS_DISABLE;

	EXT_ENC_CS_ENABLE;
	if(!SPI_Reg_TxRx16(EXT_ENC_SPI, data_t[1], &data_r[1]))
	{
		EXT_ENC_CS_DISABLE;
		return false;
	}
	EXT_ENC_CS_DISABLE;

	sample_data = (uint16_t)(((data_r[0] & 0x00FFU) << 8) | (data_r[1] & 0x00FFU));
	parity = sample_data;
	parity ^= parity >> 8;
	parity ^= parity >> 4;
	parity ^= parity >> 2;
	parity ^= parity >> 1;
	if((parity & 1U) != 0U)
		return false;

	if(angle != NULL)
		*angle = sample_data >> 2;
	return true;
}

uint16_t ReadMT6816_Raw(Encoder_Source source)
{
	uint16_t angle = 0U;
	(void)ReadMT6816_Checked(source, &angle);
	return angle;
}

/**
	* @brief  Read raw data of MT6701 encoder
    * @retval Raw data of mechanical angle (0-16383)
 **/
static bool ReadMT6701_Checked(Encoder_Source source, uint16_t *angle)
{
	uint16_t data_t = 0x0000U;
	uint16_t data_r = 0U;
	bool ok = false;

	/* Register-level SPI, faster */
	if(source == EXTERNAL)
	{
		EXT_ENC_CS_ENABLE;
		ok = SPI_Reg_TxRx16(EXT_ENC_SPI, data_t, &data_r);
		EXT_ENC_CS_DISABLE;
	}

	if(ok && angle != NULL)
		*angle = (data_r & 0xFFFCU) >> 2;
	return ok;
}

uint16_t ReadMT6701_Raw(Encoder_Source source)
{
	uint16_t angle = 0U;
	(void)ReadMT6701_Checked(source, &angle);
	return angle;
}

/**
	* @brief  Read raw data of encoder
    * @retval Raw data of mechanical angle
 **/
static bool ReadSPIEncoder_Checked(Encoder_TypeDef *Encoder, uint16_t *encoder_raw)
{
	switch(Encoder->type)
	{
		case TLE5012B:
			return ReadTLE5012B_Checked(Encoder->source, encoder_raw);
		
		case MT6816:
			return ReadMT6816_Checked(Encoder->source, encoder_raw);
		
		case MT6701:
			return ReadMT6701_Checked(Encoder->source, encoder_raw);
		
		default:
			return false;
	}
}

uint16_t ReadSPIEncoder_Raw(Encoder_TypeDef *Encoder)
{
	uint16_t encoder_raw = 0U;
	(void)ReadSPIEncoder_Checked(Encoder, &encoder_raw);
	return encoder_raw;
}

/**
	* @brief  Update encoder parameters
			  get encoder count considering offset and linearization
			  apply PLL to get a smooth speed profile
    * @param  *mc: MotorControl struct pointer
	* @param  *Encoder: Encoder struct pointer
	* @param  is_primary: true when Encoder is the active primary encoder
 **/
void Encoder_Update(MotorControl_TypeDef *mc, Encoder_TypeDef *Encoder, bool is_primary)
{
	bool encoder_calibrating;
	uint16_t raw_sample;
	int cpr;
	int cpr_mask;
	int half_cpr;
	float cpr_f;
	float half_cpr_f;
	int count;
	int delta_count;

	if(Encoder->enable == ENCODER_DISABLE)
		return;
	if(!ReadSPIEncoder_Checked(Encoder, &raw_sample))
		return;

	cpr = Encoder->cpr;
	cpr_mask = cpr - 1;
	half_cpr = cpr >> 1;
	encoder_calibrating = (mc->ModeNow == Calib_EncoderOffset) && is_primary;
	if(Encoder->dir == -1)
		raw_sample = (raw_sample == 0U) ? 0U : (uint16_t)(cpr - (int)raw_sample);

	if(encoder_calibrating)
	{
		/*The sweep needs the latest raw angle and must not depend on an old LUT.*/
		Encoder->raw = raw_sample;
		count = (int)raw_sample;
	}
	else
	{
		/*Linearization is calculated on the candidate sample before it is committed.*/
		uint32_t off_bit = (uint32_t)(Encoder->resolution - 7);
		uint32_t lut_idx = (uint32_t)raw_sample >> off_bit;
		uint32_t frac    = (uint32_t)raw_sample & ((1U << off_bit) - 1U);
		int off_1        = Encoder->offset_lut[lut_idx & 0x7FU];
		int off_2        = Encoder->offset_lut[(lut_idx + 1U) & 0x7FU];
		int off_interp   = off_1 + (((off_2 - off_1) * (int)frac) >> off_bit);
		count = (int)raw_sample - off_interp;
	}
	count &= cpr_mask;

	delta_count = count - Encoder->count_in_cpr_prev;
	if(delta_count > half_cpr)
		delta_count -= cpr;
	else if(delta_count < -half_cpr)
		delta_count += cpr;

	/*glitch rejection: no real rotor moves a quarter turn within one control
	period, so a bigger wrapped step means a corrupted SPI sample - drop it and
	resync from the next sample instead of kicking the PLL velocity estimate*/
	if(!encoder_calibrating &&
	   (delta_count > (cpr >> 2) || delta_count < -(cpr >> 2)))
	{
		Encoder->count_in_cpr_prev = count;
		return;
	}

	Encoder->raw = raw_sample;
	Encoder->count_in_cpr = count;
	Encoder->count_in_cpr_prev = count;

	if(Encoder->raw == 0 || Encoder->raw == 1 || Encoder->raw == cpr || Encoder->raw == cpr - 1)
	{
		if(++Encoder->disconnect_count >= 500)
		{
			if(mc->ModeNow == Current_Mode ||
  			   mc->ModeNow == Speed_Mode)
			{
				Set_ErrorNow(Encoder_Error);
			}
			Encoder->disconnect_count = 0;
		}
	}
	else
	{
		Encoder->disconnect_count = 0;
	}

    /* Add measured delta to encoder count */
    Encoder->shadow_count += delta_count;

    /* Run vel PLL */
    cpr_f = (float)cpr;
    half_cpr_f = (float)half_cpr;
    Encoder->pos_cpr_counts += Current_Ts * Encoder->vel_estimate_counts;
    float delta_pos_cpr_counts = (float)(Encoder->count_in_cpr - (int)Encoder->pos_cpr_counts);
    if (delta_pos_cpr_counts > half_cpr_f)
        delta_pos_cpr_counts -= cpr_f;
    else if (delta_pos_cpr_counts < -half_cpr_f)
        delta_pos_cpr_counts += cpr_f;

    Encoder->pos_cpr_counts += Current_Ts * Encoder->pll_kp * delta_pos_cpr_counts;
    if (Encoder->pos_cpr_counts >= cpr_f)
        Encoder->pos_cpr_counts -= cpr_f;
    else if (Encoder->pos_cpr_counts < 0.0f)
        Encoder->pos_cpr_counts += cpr_f;

    Encoder->vel_estimate_counts += Current_Ts * Encoder->pll_ki * delta_pos_cpr_counts;

    /* align delta-sigma on zero to prevent jitter */
    bool snap_to_zero_vel = false;
    if (fast_abs(Encoder->vel_estimate_counts) < Encoder->snap_threshold) 
	{
        Encoder->vel_estimate_counts = 0.0f;
        snap_to_zero_vel            = true;
    }

    /* run encoder count interpolation */
    /* if we are stopped, make sure we don't randomly drift */
    if (snap_to_zero_vel) 
	{
        Encoder->interpolation = 0.5f;
        /*reset interpolation if encoder edge comes */
    } 
	else if (delta_count > 0) 
	{
        Encoder->interpolation = 0.0f;
    } 
	else if (delta_count < 0) 
	{
        Encoder->interpolation = 1.0f;
    } 
	else 
	{
        /* Interpolate (predict) between encoder counts using vel_estimate */
        Encoder->interpolation += Current_Ts * Encoder->vel_estimate_counts;
        /* don't allow interpolation indicated position outside of [enc, enc+1) */
        if (Encoder->interpolation > 1.0f)
            Encoder->interpolation = 1.0f;
        else if (Encoder->interpolation < 0.0f)
            Encoder->interpolation = 0.0f;
    }
    int aligned_count = (Encoder->count_in_cpr - Encoder->offset) & cpr_mask;
    float interpolated_enc = (float)aligned_count + Encoder->interpolation;

    /* Split 64-bit shadow_count in integer domain via funnel shift (resolution is
       14 or 15) to avoid both __aeabi_l2f and __aeabi_lasr helper calls */
    int64_t zeroed_count = Encoder->shadow_count - (int64_t)Encoder->zero_count;
    uint32_t shift       = (uint32_t)Encoder->resolution;
    uint32_t zeroed_lo   = (uint32_t)zeroed_count;
    uint32_t zeroed_hi   = (uint32_t)((uint64_t)zeroed_count >> 32U);
    int32_t turns_i      = (int32_t)((zeroed_lo >> shift) | (zeroed_hi << (32U - shift)));
    int32_t residual_i   = (int32_t)(zeroed_lo & (uint32_t)cpr_mask);
    Encoder->turns       = (float)turns_i;

    /*outputs from encoder for controller*/
    Encoder->pos = Encoder->turns + (float)residual_i * Encoder->one_by_cpr;
    UTILS_LP_MOVING_AVG_APPROX(Encoder->vel, (Encoder->vel_estimate_counts * Encoder->one_by_cpr), 5);
	
	if(mc->motor_pole_pairs <= 0 || mc->motor_pole_pairs > 30)
		Set_ErrorNow(PolePairs_Error);

    float pole_pairs_2pi = _2PI * (float)mc->motor_pole_pairs;
    Encoder->theta_elec  = normalizeAngle((interpolated_enc * pole_pairs_2pi) * Encoder->one_by_cpr);
    Encoder->vel_elec 	 = Encoder->vel * pole_pairs_2pi;
	Encoder->theta_mech  = Encoder->pos * _2PI;
	Encoder->vel_mech  	 = Encoder->vel * _2PI;
}

/**
	* @brief  Detect encoder type changes and reinitialize parameters
	* @param  *Encoder1: first encoder struct pointer
	* @param  *Encoder2: second encoder struct pointer
 **/
void Encoder_ChangeDetect(Encoder_TypeDef *Encoder1, Encoder_TypeDef *Encoder2)
{
	static Encoder_Type Encoder1_type_last;
	static Encoder_Type Encoder2_type_last;
	
	static SPI_BaudRate Encoder1_SPI_BaudRate_last;
	static SPI_BaudRate Encoder2_SPI_BaudRate_last;
	
	if(Encoder1->type != Encoder1_type_last)
	{
		Encoder_ParamInit(Encoder1);
	}
	if(Encoder2->type != Encoder2_type_last)
	{
		Encoder_ParamInit(Encoder2);
	}
	if(Encoder1->spi_baudrate != Encoder1_SPI_BaudRate_last)
	{
		Encoder_ParamInit(Encoder1);
	}
	if(Encoder2->spi_baudrate != Encoder2_SPI_BaudRate_last)
	{
		Encoder_ParamInit(Encoder2);
	}
	
	Encoder1_type_last = Encoder1->type;
	Encoder2_type_last = Encoder2->type;
	Encoder1_SPI_BaudRate_last = Encoder1->spi_baudrate;
	Encoder2_SPI_BaudRate_last = Encoder2->spi_baudrate;
}

/**
	* @brief  Set current encoder count as zero position
	* @param  *mc: MotorControl struct pointer
	* @param  *Encoder: encoder struct pointer
 **/
void Task_Set_ZeroPosition(MotorControl_TypeDef *mc, Encoder_TypeDef *Encoder)
{
	Encoder->zero_count = Encoder->count_in_cpr;
	Encoder->shadow_count = Encoder->zero_count;
	
	mc->posTrajUpdated = true;
	
	mc->ModeNow = Save_Param;
}

void Sensored_StateUpdate(FOC_TypeDef *FOC_p, MotorControl_TypeDef *mc, Encoder_TypeDef *onboard_enc, Encoder_TypeDef *external_enc, Encoder_TypeDef *primary_enc)
{
	static int overspeed_count;

	Encoder_Update(mc, onboard_enc, onboard_enc == primary_enc);
	Encoder_Update(mc, external_enc, external_enc == primary_enc);

	if(primary_enc == NULL)
	{
		overspeed_count = 0;
		if(mc->ModeNow == Current_Mode ||
		   mc->ModeNow == Speed_Mode ||
		   mc->ModeNow == Position_Mode ||
		   mc->ModeNow == Calib_EncoderOffset)
		{
			Set_ErrorNow(Encoder_Error);
		}
		/*Keep WDATA/RDATA paired for CORDIC_Park_Transform in FOC20kHzIRQHandler*/
		CORDIC_SinCos_StartNorm(FOC_p->theta_e);
		return;
	}

	FOC_p->theta_e = Encoder_GetElePhase(primary_enc);
	/*Window 2: pre-launch CORDIC on fresh theta_e while CPU finishes velocity & overspeed checks*/
	CORDIC_SinCos_StartNorm(FOC_p->theta_e);
	FOC_p->theta_m = Encoder_GetMecPos(primary_enc);
	FOC_p->vel_e   = Encoder_GetEleVel(primary_enc);
	FOC_p->vel_m   = Encoder_GetMecVel(primary_enc);

	/*over speed protect, 200 counts = 10ms debounce at 20kHz*/
	if(fast_abs(FOC_p->vel_m) > MotorLimit.max_speed)
	{
		if(++overspeed_count >= 200)
		{
			Set_ErrorNow(Over_Speed);
			overspeed_count = 0;
		}
	}
	else
	{
		overspeed_count = 0;
	}
}
