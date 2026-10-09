#include "encoder.h"

#include <stdbool.h>
#include "spi.h"
#include "hw_conf.h"
#include "utils.h"
#include "foc_errhandle.h"

extern MotorLimit_TypeDef MotorLimit;

#ifndef ENC_SPI_XFER_SPIN_MAX
#define ENC_SPI_XFER_SPIN_MAX (340U)
#endif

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
    float bandwidth            		= fast_min(encoder_pll_bw, 0.25f * PWM_TIM_FREQ);
    Encoder->pll_kp         		= 2.0f * bandwidth;           
    Encoder->pll_ki         		= 0.25f * fast_sq(Encoder->pll_kp); 
    Encoder->snap_threshold 		= 0.5f * Current_Ts * Encoder->pll_ki;
	
	SPI_HandleTypeDef *enc_spi;
	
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
  * @retval 16-bit received data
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
	uint16_t data_t[2] = {0x8021, 0x0000};
	uint16_t data_r[2] = {0U, 0U};
	bool ok = false;

	// /*HAL method, less efficient*/
	// if(source == ON_BOARD)
	// {
	// 	BRD_ENC_CS_ENABLE;
	// 	HAL_SPI_Transmit(&brd_enc_spi, (uint8_t *)&data_t[0], 1, 10);
	// 	SPI2_MOSI_HiZ();
	// 	HAL_SPI_Receive(&brd_enc_spi, (uint8_t *)&data_r[1], 1, 10);
	// 	SPI2_MOSI_Restore_AF();
	// 	BRD_ENC_CS_DISABLE;
	// }
	// else if(source == EXTERNAL)
	// {
	// 	EXT_ENC_CS_ENABLE;
	// 	HAL_SPI_TransmitReceive(&ext_enc_spi, (uint8_t *)data_t, (uint8_t *)data_r, 2, 10);
	// 	EXT_ENC_CS_DISABLE;
	// }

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
		*angle = (data_r[1] & 0x7FFF);
	return ok;
}

uint16_t ReadTLE5012B_Raw(Encoder_Source source)
{
	uint16_t angle = 0U;
	(void)ReadTLE5012B_Checked(source, &angle);
	return angle;
}

/**
	* @brief  Read raw data of MT6816 encoder
    * @retval Raw data of mechanical angle (0-16383)
 **/
static bool ReadMT6816_Checked(Encoder_Source source, uint16_t *angle)
{
	uint16_t sample_data = 0U;

	uint8_t pc_flag = 0U;
	
	uint16_t data_t[2];
	uint16_t data_r[2] = {0U, 0U};
	uint8_t h_count;
	
	data_t[0] = (0x80 | 0x03) << 8;
	data_t[1] = (0x80 | 0x04) << 8;
	
	for(uint8_t i = 0; i < 3; i++)
	{
		 /*HAL method, less efficient*/
//		if(source == EXTERNAL)
//		{
//			EXT_ENC_CS_ENABLE;
//		 	HAL_SPI_TransmitReceive(&ext_enc_spi, (uint8_t*)&data_t[0], (uint8_t*)&data_r[0], 1, 0x10);
//		 	EXT_ENC_CS_DISABLE;
//		 	EXT_ENC_CS_ENABLE;
//		 	HAL_SPI_TransmitReceive(&ext_enc_spi, (uint8_t*)&data_t[1], (uint8_t*)&data_r[1], 1, 0x10);
//		 	EXT_ENC_CS_DISABLE;
//		}

		/* Register-level SPI, faster */
		if(source == EXTERNAL)
		{
			EXT_ENC_CS_ENABLE;
			if(!SPI_Reg_TxRx16(EXT_ENC_SPI, data_t[0], &data_r[0]))
			{
				EXT_ENC_CS_DISABLE;
				continue;
			}
			EXT_ENC_CS_DISABLE;
			EXT_ENC_CS_ENABLE;
			if(!SPI_Reg_TxRx16(EXT_ENC_SPI, data_t[1], &data_r[1]))
			{
				EXT_ENC_CS_DISABLE;
				continue;
			}
			EXT_ENC_CS_DISABLE;
		}
		
		sample_data = ((data_r[0] & 0x00FF) << 8) | (data_r[1] & 0x00FF);
		h_count = 0;
		
		for(int j = 0; j < 16; j++)
		{
			if(sample_data & (0x0001 << j))
				h_count++;
		}
		if(h_count & 0x01){
			pc_flag = 0;
		}
		else{
			pc_flag = 1;
			break;
		}
	}
	if(pc_flag && angle != NULL)
		*angle = sample_data >> 2;
	return pc_flag != 0U;
}

uint16_t ReadMT6816_Raw(Encoder_Source source)
{
	uint16_t angle = 0U;
	(void)ReadMT6816_Checked(source, &angle);
	return angle;
}

/**
	* @brief  Read raw data of MT6701 encoder
    * @param  Reg: Register address 
    * @retval Raw data of mechanical angle (0-16383)
 **/
static bool ReadMT6701_Checked(Encoder_Source source, uint16_t *angle)
{
	uint16_t data_t;
	uint16_t data_r = 0U;
	bool ok = false;
	
	data_t = 0x0000;
	
	// /*HAL method, less efficient*/
	// if(source == EXTERNAL)
	// {
	// 	EXT_ENC_CS_ENABLE;
	// 	HAL_SPI_TransmitReceive(&ext_enc_spi, (uint8_t *)&data_t, (uint8_t *)&data_r, 1, 10);
	// 	EXT_ENC_CS_DISABLE;
	// }

	/* Register-level SPI, faster */
	if(source == EXTERNAL)
	{
		EXT_ENC_CS_ENABLE;
		ok = SPI_Reg_TxRx16(EXT_ENC_SPI, data_t, &data_r);
		EXT_ENC_CS_DISABLE;
	}
	
	if(ok && angle != NULL)
		*angle = (data_r & 0xFFFC) >> 2;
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
    * @param  *MotorControl: MotorControl struct pointer
	  @param  *Encoder: Encoder struct pointer
 **/
void Encoder_Update(MotorControl_TypeDef *MotorControl, Encoder_TypeDef *Encoder)
{
	bool encoder_calibrating;
	uint16_t raw_sample;
	int off_bit;
	int off_1;
	int off_2;
	int off_interp;
	int count;
	int delta_count;

	if(Encoder->enable == ENCODER_DISABLE)
		return;
	if(!ReadSPIEncoder_Checked(Encoder, &raw_sample))
		return;
	encoder_calibrating = (MotorControl->ModeNow == Calib_EncoderOffset);
	if(Encoder->dir == -1)
		raw_sample = (raw_sample == 0U) ? 0U : (uint16_t)(Encoder->cpr - raw_sample);

	if(encoder_calibrating)
	{
		/*The sweep needs the latest raw angle and must not depend on an old LUT.*/
		Encoder->raw = raw_sample;
		count = (int)raw_sample;
	}
	else
	{
		/*Linearization is calculated on the candidate sample before it is committed.*/
		off_bit = Encoder->resolution - 7;
		off_1 = Encoder->offset_lut[raw_sample >> off_bit];
		off_2 = Encoder->offset_lut[((raw_sample >> off_bit) + 1U) % 128U];
		off_interp = off_1
				 + ((off_2 - off_1) * (raw_sample - ((raw_sample >> off_bit) << off_bit))
				 >> off_bit);
		count = (int)raw_sample - off_interp;
	}
	while(count >= Encoder->cpr)
		count -= Encoder->cpr;
	while(count < 0)
		count += Encoder->cpr;

	delta_count = count - Encoder->count_in_cpr_prev;
	while(delta_count > +(Encoder->cpr >> 1))
		delta_count -= Encoder->cpr;
	while(delta_count < -(Encoder->cpr >> 1))
		delta_count += Encoder->cpr;

	/*glitch rejection: no real rotor moves a quarter turn within one control
	period, so a bigger wrapped step means a corrupted SPI sample - drop it and
	resync from the next sample instead of kicking the PLL velocity estimate*/
	if(!encoder_calibrating &&
	   (delta_count > (Encoder->cpr >> 2) || delta_count < -(Encoder->cpr >> 2)))
	{
		Encoder->count_in_cpr_prev = count;
		return;
	}

	Encoder->raw = raw_sample;
	Encoder->count_in_cpr = count;
	Encoder->count_in_cpr_prev = count;

	if(Encoder->raw == 0 || Encoder->raw == 1 || Encoder->raw == Encoder->cpr || Encoder->raw == Encoder->cpr - 1)
	{
		if(++ Encoder->disconnect_count >= 500)
		{
			if(MotorControl->ModeNow == Current_Mode ||
  			   MotorControl->ModeNow == Speed_Mode)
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
    Encoder->pos_cpr_counts += Current_Ts * Encoder->vel_estimate_counts;
    float delta_pos_cpr_counts = (float) (Encoder->count_in_cpr - (int) Encoder->pos_cpr_counts);
    while (delta_pos_cpr_counts > +(Encoder->cpr >> 1))
        delta_pos_cpr_counts -= (float)Encoder->cpr;
    while (delta_pos_cpr_counts < -(Encoder->cpr >> 1))
        delta_pos_cpr_counts += (float)Encoder->cpr;
    Encoder->pos_cpr_counts += Current_Ts * Encoder->pll_kp * delta_pos_cpr_counts;
    while (Encoder->pos_cpr_counts > Encoder->cpr)
        Encoder->pos_cpr_counts -= (float)Encoder->cpr;
    while (Encoder->pos_cpr_counts < 0)
        Encoder->pos_cpr_counts += (float)Encoder->cpr;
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
        if (Encoder->interpolation < 0.0f)
            Encoder->interpolation = 0.0f;
    }
    float interpolated_enc = Encoder->count_in_cpr - Encoder->offset + Encoder->interpolation;
    while (interpolated_enc > Encoder->cpr)
        interpolated_enc -= Encoder->cpr;
    while (interpolated_enc < 0)
        interpolated_enc += Encoder->cpr;

    float shadow_count_f = (float)Encoder->shadow_count;
    Encoder->turns          = shadow_count_f * Encoder->one_by_cpr;
    float residual       = shadow_count_f - Encoder->turns * (float)Encoder->cpr - Encoder->zero_count;
	
    /*outputs from encoder for controller*/
    Encoder->pos = Encoder->turns + residual * Encoder->one_by_cpr;
    UTILS_LP_MOVING_AVG_APPROX(Encoder->vel, (Encoder->vel_estimate_counts * Encoder->one_by_cpr), 5);
	
	if(MotorControl->motor_pole_pairs <= 0 || MotorControl->motor_pole_pairs > 30)
		Set_ErrorNow(PolePairs_Error);

    Encoder->theta_elec  = normalizeAngle((interpolated_enc * _2PI * MotorControl->motor_pole_pairs) * Encoder->one_by_cpr);
    Encoder->vel_elec 	= Encoder->vel * _2PI * MotorControl->motor_pole_pairs;
	
	Encoder->theta_mech  = Encoder->pos * _2PI;
	Encoder->vel_mech  	= Encoder->vel * _2PI;
	
}

/**
	* @brief  Get encoder electrical phase
	* @param  *Encoder: encoder struct pointer
	* @retval electrical phase
 **/
float Encoder_GetElePhase(Encoder_TypeDef *Encoder)
{
	return Encoder->theta_elec;
}

/**
	* @brief  Get encoder mechanical position
	* @param  *Encoder: encoder struct pointer
	* @retval mechanical position
 **/
float Encoder_GetMecPos(Encoder_TypeDef *Encoder)
{
	return Encoder->theta_mech;
}

/**
	* @brief  Get encoder electrical velocity
	* @param  *Encoder: encoder struct pointer
	* @retval electrical velocity
 **/
float Encoder_GetEleVel(Encoder_TypeDef *Encoder)
{
	return Encoder->vel_elec;
}

/**
	* @brief  Get encoder mechanical velocity
	* @param  *Encoder: encoder struct pointer
	* @retval mechanical velocity
 **/
float Encoder_GetMecVel(Encoder_TypeDef *Encoder)
{
	return Encoder->vel_mech;
}

/**
	* @brief  Get encoder count ratio in one CPR
	* @param  *Encoder: encoder struct pointer
	* @retval count ratio in one CPR
 **/
float Encoder_GetCountInCPR_Ratio(Encoder_TypeDef *Encoder)
{
	return Encoder->count_in_cpr * Encoder->one_by_cpr;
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
	* @param  *MotorControl: MotorControl struct pointer
	* @param  *Encoder: encoder struct pointer
 **/
void Task_Set_ZeroPosition(MotorControl_TypeDef *MotorControl, Encoder_TypeDef *Encoder)
{
	Encoder->zero_count = Encoder->count_in_cpr;
	Encoder->shadow_count = Encoder->zero_count;
	
	MotorControl->posTrajUpdated = true;
	
	MotorControl->ModeNow = Save_Param;
}

void Sensored_StateUpdate(FOC_TypeDef *FOC, MotorControl_TypeDef *MotorControl, Encoder_TypeDef *OnBoard_Encoder, Encoder_TypeDef *External_Encoder)
{
	static int overspeed_count;

	Encoder_Update(MotorControl, OnBoard_Encoder);
	Encoder_Update(MotorControl, External_Encoder);

	FOC->theta_e = Encoder_GetElePhase(External_Encoder);
	FOC->theta_m = Encoder_GetMecPos(External_Encoder);
	FOC->vel_e = Encoder_GetEleVel(External_Encoder);
	FOC->vel_m = FOC->vel_e / (float)MotorControl->motor_pole_pairs;

	/*over speed protect, 200 counts = 10ms debounce at 20kHz*/
	if(External_Encoder->vel_mech > MotorLimit.max_speed)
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

