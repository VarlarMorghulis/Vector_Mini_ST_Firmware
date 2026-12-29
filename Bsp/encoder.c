#include "encoder.h"

#include "spi.h"
#include "cmsis_os.h"
#include "hw_conf.h"
#include "utils.h"
#include "foc_errhandle.h"
#include "foc_calibration.h"

extern MotorControl_TypeDef MotorControl;
extern MotorLimit_TypeDef MotorLimit;
extern Encoder_TypeDef OnBoard_Encoder, External_Encoder;

#define ENC_SPI_XFER_SPIN_MAX 512U

#define BRD_ENC_CS_ENABLE  BRD_ENC_CS_GPIO_Port->BSRR = (uint32_t)BRD_ENC_CS_Pin << 16U
#define BRD_ENC_CS_DISABLE BRD_ENC_CS_GPIO_Port->BSRR = BRD_ENC_CS_Pin
#define EXT_ENC_CS_ENABLE  EXT_ENC_CS_GPIO_Port->BSRR = (uint32_t)EXT_ENC_CS_Pin << 16U
#define EXT_ENC_CS_DISABLE EXT_ENC_CS_GPIO_Port->BSRR = EXT_ENC_CS_Pin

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
	SPI_HandleTypeDef *spi = Encoder->source == ON_BOARD ? &hspi2 : &hspi1;
	bool mt6816 = Encoder->type == MT6816;

	Encoder->raw = 0;
	Encoder->count_in_cpr = 0;
	Encoder->count_in_cpr_prev = -1;
	Encoder->disconnect_count = 0;
	Encoder->resync_frames = 0;
	Encoder->shadow_count = 0;
	Encoder->pos_cpr_counts = Encoder->vel_estimate_counts = 0.0f;
	Encoder->pos = Encoder->vel = 0.0f;
	Encoder->theta_elec = Encoder->vel_elec = 0.0f;
	Encoder->theta_mech = Encoder->vel_mech = 0.0f;
	Encoder->interpolation = 0.0f;
	Encoder->pll_kp = 2.0f * fast_min(500.0f, 0.25f * PWM_TIM_FREQ);
	Encoder->pll_ki = 0.25f * fast_sq(Encoder->pll_kp);
	Encoder->snap_threshold = 0.5f * Current_Ts * Encoder->pll_ki;

	Encoder->resolution = Encoder->type == TLE5012B ? 15 : 14;
	Encoder->cpr = 1 << Encoder->resolution;
	Encoder->one_by_cpr = 1.0f / (float)Encoder->cpr;
	spi->Init.DataSize = mt6816 ? SPI_DATASIZE_8BIT : SPI_DATASIZE_16BIT;
	spi->Init.CLKPolarity = mt6816 ? SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
	spi->Init.CLKPhase = SPI_PHASE_2EDGE;
	switch(Encoder->spi_baudrate)
	{
		case SPI_10_63_Mbps: spi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16; break;
		case SPI_5_31_Mbps:  spi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_32; break;
		case SPI_2_66_Mbps:  spi->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_64; break;
	}
	if(HAL_SPI_Init(spi) != HAL_OK)
		Error_Handler();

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
		ok = SPI_Reg_TxRx16(SPI2, data_t[0], &data_r[0]);
		if(ok)
		{
			/* MOSI to HiZ for half-duplex rx */
			SPI2_MOSI_HiZ();
			/* Send dummy, receive angle data */
			ok = SPI_Reg_TxRx16(SPI2, data_t[1], &data_r[1]);
			/* Restore MOSI AF */
			SPI2_MOSI_Restore_AF();
		}
		BRD_ENC_CS_DISABLE;
	}
	else if(source == EXTERNAL)
	{
		EXT_ENC_CS_ENABLE;
		/* Full-duplex: tx cmd + tx dummy, rx dummy + rx angle */
		ok = SPI_Reg_TxRx16(SPI1, data_t[0], &data_r[0]);
		if(ok)
			ok = SPI_Reg_TxRx16(SPI1, data_t[1], &data_r[1]);
		EXT_ENC_CS_DISABLE;
	}

	if(ok && angle != NULL)
		*angle = (data_r[1] & 0x7FFFU);
	return ok;
}

/* Read 0x03 and 0x04 in one CS window so the two angle bytes cannot tear. */
static bool ReadMT6816_Checked(Encoder_Source source, uint16_t *angle)
{
	uint8_t rx[3];
	uint32_t spin = 0;
	uint16_t word, parity;

	if(source != EXTERNAL || (SPI1->SR & (SPI_SR_BSY | SPI_SR_FTLVL)))
		return false;
	if(!(SPI1->CR1 & SPI_CR1_SPE))
		SPI1->CR1 |= SPI_CR1_SPE;

	/* Clear any late bytes and overrun left by a timed-out transaction. */
	for(unsigned i = 0; i < 4U && (SPI1->SR & SPI_SR_RXNE); ++i)
		(void)*(__IO uint8_t *)&SPI1->DR;
	if(SPI1->SR & SPI_SR_OVR)
	{
		(void)*(__IO uint8_t *)&SPI1->DR;
		(void)SPI1->SR;
	}

	EXT_ENC_CS_ENABLE;
	for(volatile unsigned d = 0; d < 6U; ++d)
		__NOP();

	/* The empty TX FIFO holds all 24 clocks. Use byte accesses throughout. */
	*(__IO uint8_t *)&SPI1->DR = 0x83U;
	*(__IO uint8_t *)&SPI1->DR = 0U;
	*(__IO uint8_t *)&SPI1->DR = 0U;
	for(unsigned i = 0; i < 3U; ++i)
	{
		while(!(SPI1->SR & SPI_SR_RXNE))
			if(++spin > ENC_SPI_XFER_SPIN_MAX)
				goto failed;
		rx[i] = *(__IO uint8_t *)&SPI1->DR;
	}
	while(SPI1->SR & SPI_SR_BSY)
		if(++spin > ENC_SPI_XFER_SPIN_MAX)
			goto failed;

	for(volatile unsigned d = 0; d < 5U; ++d)
		__NOP();
	EXT_ENC_CS_DISABLE;
	if(SPI1->SR & (SPI_SR_OVR | SPI_SR_RXNE))
		return false;

	word = ((uint16_t)rx[1] << 8) | rx[2];
	parity = word;
	parity ^= parity >> 8;
	parity ^= parity >> 4;
	parity ^= parity >> 2;
	parity ^= parity >> 1;
	if((parity & 1U) || (word & 2U)) /* even parity, no magnetic field alarm */
		return false;
	*angle = word >> 2;
	return true;

failed:
	EXT_ENC_CS_DISABLE;
	return false;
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
		ok = SPI_Reg_TxRx16(SPI1, data_t, &data_r);
		EXT_ENC_CS_DISABLE;
	}

	if(ok && angle != NULL)
		*angle = (data_r & 0xFFFCU) >> 2;
	return ok;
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

static void Encoder_MissedSample(Encoder_TypeDef *enc, ModeNow_TypeDef mode, bool is_primary)
{
	if(++enc->disconnect_count >= 500)
	{
		if(is_primary && (mode == Current_Mode || mode == Speed_Mode ||
		                  mode == Position_Mode || mode == Calib_EncoderOffset || mode == Calib_Anticogging))
			Set_ErrorNow(Encoder_Error);
		enc->disconnect_count = 0;
	}
}

/* After a sampling gap the last accepted count may stay over a quarter turn
   away. Only re-lock while disabled, with eight readings near one anchor. */
static bool Encoder_StableAfterGap(Encoder_TypeDef *enc, int count, ModeNow_TypeDef mode)
{
	if(mode != Motor_Disable)
	{
		enc->resync_frames = 0;
		return false;
	}
	if(enc->resync_frames)
	{
		int half = enc->cpr >> 1;
		int diff = ((count - enc->resync_anchor + half) & (enc->cpr - 1)) - half;
		if(diff >= -2 && diff <= 2)
			return ++enc->resync_frames >= 8;
	}
	enc->resync_anchor = (uint16_t)count;
	enc->resync_frames = 1;
	return false;
}

static int Encoder_Linearize(const Encoder_TypeDef *enc, int raw)
{
	int shift = enc->resolution - 7;
	int idx = raw >> shift;
	int frac = raw & ((1 << shift) - 1);
	int a = enc->offset_lut[idx];
	int b = enc->offset_lut[(idx + 1) & 127];
	return (raw - a - (((b - a) * frac) >> shift)) & (enc->cpr - 1);
}

static void Encoder_Update(MotorControl_TypeDef *mc, Encoder_TypeDef *Encoder, bool is_primary)
{
	uint16_t raw_sample;
	if(Encoder->enable == ENCODER_DISABLE)
		return;
	if(!ReadSPIEncoder_Checked(Encoder, &raw_sample))
	{
		Encoder->resync_frames = 0;
		Encoder_MissedSample(Encoder, mc->ModeNow, is_primary);
		return;
	}

	int cpr = Encoder->cpr;
	int cpr_mask = cpr - 1;
	int half_cpr = cpr >> 1;
	if(Encoder->dir == -1)
		raw_sample = (uint16_t)((cpr - raw_sample) & cpr_mask);

	/* Calibration must not depend on an old correction table. */
	bool calibrating = mc->ModeNow == Calib_EncoderOffset && is_primary;
	int count = calibrating ? raw_sample : Encoder_Linearize(Encoder, raw_sample);
	if(Encoder->count_in_cpr_prev < 0)
	{
		int relative = ((count - Encoder->zero_count + half_cpr) & cpr_mask) - half_cpr;
		Encoder->shadow_count = Encoder->zero_count + relative;
		Encoder->pos_cpr_counts = (float)count;
		Encoder->count_in_cpr_prev = count;
	}

	int delta_count = ((count - Encoder->count_in_cpr_prev + half_cpr) & cpr_mask) - half_cpr;
	if(!calibrating && (delta_count > (cpr >> 2) || delta_count < -(cpr >> 2)))
	{
		if(!Encoder_StableAfterGap(Encoder, count, mc->ModeNow))
		{
			Encoder_MissedSample(Encoder, mc->ModeNow, is_primary);
			return;
		}
		/* Preserve the nearest turn, but do not feed the gap into the PLL. */
		Encoder->pos_cpr_counts = (float)count;
		Encoder->vel_estimate_counts = Encoder->vel = 0.0f;
	}

	Encoder->resync_frames = 0;
	Encoder->raw = raw_sample;
	Encoder->count_in_cpr = count;
	Encoder->count_in_cpr_prev = count;
	Encoder->shadow_count += delta_count;
	if(raw_sample <= 1U || raw_sample == cpr - 1)
		Encoder_MissedSample(Encoder, mc->ModeNow, is_primary);
	else
		Encoder->disconnect_count = 0;

	/* Track the wrapped position and speed in encoder counts. */
	Encoder->pos_cpr_counts += Current_Ts * Encoder->vel_estimate_counts;
	int error = count - (int)Encoder->pos_cpr_counts;
	if(error > half_cpr)
		error -= cpr;
	else if(error < -half_cpr)
		error += cpr;
	Encoder->pos_cpr_counts += Current_Ts * Encoder->pll_kp * (float)error;
	if(Encoder->pos_cpr_counts >= (float)cpr)
		Encoder->pos_cpr_counts -= (float)cpr;
	else if(Encoder->pos_cpr_counts < 0.0f)
		Encoder->pos_cpr_counts += (float)cpr;

	Encoder->vel_estimate_counts += Current_Ts * Encoder->pll_ki * (float)error;
	if(fast_abs(Encoder->vel_estimate_counts) < Encoder->snap_threshold)
	{
		Encoder->vel_estimate_counts = 0.0f;
		Encoder->interpolation = 0.5f;
	}
	else if(delta_count != 0)
		Encoder->interpolation = delta_count > 0 ? 0.0f : 1.0f;
	else
		Encoder->interpolation = constrain(Encoder->interpolation + Current_Ts * Encoder->vel_estimate_counts, 0.0f, 1.0f);

	int aligned_count = (count - Encoder->offset) & cpr_mask;
	float interpolated_enc = (float)aligned_count + Encoder->interpolation;

    /* Split 64-bit shadow_count in integer domain via funnel shift (resolution is
       14 or 15) to avoid both __aeabi_l2f and __aeabi_lasr helper calls */
    int64_t zeroed_count = Encoder->shadow_count - (int64_t)Encoder->zero_count;
    uint32_t shift       = (uint32_t)Encoder->resolution;
    uint32_t zeroed_lo   = (uint32_t)zeroed_count;
    uint32_t zeroed_hi   = (uint32_t)((uint64_t)zeroed_count >> 32U);
    int32_t turns_i      = (int32_t)((zeroed_lo >> shift) | (zeroed_hi << (32U - shift)));
    int32_t residual_i   = (int32_t)(zeroed_lo & (uint32_t)cpr_mask);

    /*outputs from encoder for controller*/
    Encoder->pos = (float)turns_i + (float)residual_i * Encoder->one_by_cpr;
    UTILS_LP_MOVING_AVG_APPROX(Encoder->vel, (Encoder->vel_estimate_counts * Encoder->one_by_cpr), 5);

	if(mc->motor_pole_pairs <= 0 || mc->motor_pole_pairs > 30)
		Set_ErrorNow(PolePairs_Error);

    float pole_pairs_2pi = _2PI * (float)mc->motor_pole_pairs;
    Encoder->theta_elec  = normalizeAngle((interpolated_enc * pole_pairs_2pi) * Encoder->one_by_cpr);
    Encoder->vel_elec 	 = Encoder->vel * pole_pairs_2pi;
	Encoder->theta_mech  = Encoder->pos * _2PI;
	Encoder->vel_mech  	 = Encoder->vel * _2PI;
}

/* Apply type and SPI changes together while the ADC interrupt is masked. */
bool Encoder_Configure(Encoder_TypeDef *enc, Encoder_Type type, SPI_BaudRate baud,
                       Encoder_Enable enable, int dir)
{
	taskENTER_CRITICAL();
	if(MotorControl.ModeNow != Motor_Disable)
	{
		taskEXIT_CRITICAL();
		return false;
	}

	if(enc->type != type || enc->spi_baudrate != baud || enc->dir != dir || enc->enable != enable)
	{
		enc->type = type;
		enc->spi_baudrate = baud;
		enc->enable = enable;
		enc->dir = dir;
		Encoder_ParamInit(enc);
		AntiCogging_CheckEncoder(Encoder_GetPrimary(&OnBoard_Encoder, &External_Encoder));
	}
	taskEXIT_CRITICAL();
	return true;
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
		   mc->ModeNow == Calib_EncoderOffset || mc->ModeNow == Calib_Anticogging)
		{
			Set_ErrorNow(Encoder_Error);
		}
		/*Keep WDATA/RDATA paired for CORDIC_Park_Transform in FOC20kHzIRQHandler*/
		CORDIC_SinCos_StartNorm(FOC_p->theta_e);
		return;
	}

	FOC_p->theta_e = primary_enc->theta_elec;
	/*Window 2: pre-launch CORDIC on fresh theta_e while CPU finishes velocity & overspeed checks*/
	CORDIC_SinCos_StartNorm(FOC_p->theta_e);
	FOC_p->theta_m = primary_enc->theta_mech;
	FOC_p->vel_e   = primary_enc->vel_elec;
	FOC_p->vel_m   = primary_enc->vel_mech;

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
