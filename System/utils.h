#ifndef __FOC_UTILS_H__
#define __FOC_UTILS_H__

#include "main.h"
#include <math.h>
#include <stdint.h>

#if defined(__CC_ARM)
#define FOC_INLINE static __forceinline
#elif defined(__GNUC__) || defined(__clang__)
#define FOC_INLINE static inline __attribute__((always_inline))
#else
#define FOC_INLINE static inline
#endif

#define _PI 			3.1415926536f
#define _PI_2 			1.5707963268f
#define _PI_3 			1.0471975512f
#define _2PI 			6.2831853072f
#define _3PI_2 			4.7123889804f
#define ONE_BY_2PI		0.1591549431f

#define _SQRT_3			1.7320508076f
#define ONE_BY_SQRT_3 	0.5773502692f
#define TWO_BY_SQRT_3	1.1547005384f
#define SQRT_3_BY_2		0.8660254038f
#define ONE_BY_3		0.3333333333f
#define TWO_BY_3		0.6666666667f

#define CORDIC_RAD_TO_U32	683565275.5764316f
#define CORDIC_TURNS_TO_U32	4294967296.0f
#define CORDIC_Q31_TO_FLT	4.656612873077393e-10f

#define UTILS_LP_FAST(value, sample, filter_constant) (value -= (filter_constant) * ((value) - (sample)))

#define UTILS_LP_MOVING_AVG_APPROX(value, sample, N)  UTILS_LP_FAST(value, sample, 2.0f / ((N) + 1.0f))

typedef struct
{
	float state_n,state_n_1,state_n_2;
	float a0,a1,a2;
	float b0,b1,b2;
	float gain0,gain1;
}IIR_Butterworth_TypeDef;

/**
  * @brief  Constrain value between low and high limits
  **/
FOC_INLINE float constrain(float amt, float low, float high)
{
	return ((amt < low) ? (low) : ((amt > high) ? high : amt));
}

/**
  * @brief  Normalize angle to [0, 2*PI)
  **/
FOC_INLINE float normalizeAngle(float angle)
{
	int a_int = (int)(angle * ONE_BY_2PI);
	float a = angle - (float)a_int * _2PI;

	if (a < 0.0f)
		a += _2PI;

	return (a >= _2PI) ? 0.0f : a;
}

/**
  * @brief  Transform float to uint32 bit pattern without precision loss
  **/
FOC_INLINE uint32_t FloatToIntBit(float float_val)
{
	union
	{
		float f;
		uint32_t u;
	} conv;
	conv.f = float_val;
	return conv.u;
}

/**
  * @brief  Transform uint32_t bit pattern to float without precision loss
  **/
FOC_INLINE float IntBitToFloat(uint32_t int_val)
{
	union
	{
		uint32_t u;
		float f;
	} conv;
	conv.u = int_val;
	return conv.f;
}

/**
  * @brief  Fast absolute value on FPU (VABS.F32)
  **/
FOC_INLINE float fast_abs(float x)
{
	return fabsf(x);
}

/**
  * @brief  Fast square calculation
  **/
FOC_INLINE float fast_sq(float x)
{
	return x * x;
}

/**
  * @brief  Fast maximum of two values
  **/
FOC_INLINE float fast_max(float x, float y)
{
	return ((x > y) ? x : y);
}

/**
  * @brief  Fast maximum of three values
  **/
FOC_INLINE float fast_max_3(float x, float y, float z)
{
	float max_xy = (x > y) ? x : y;
	return (max_xy > z) ? max_xy : z;
}

/**
  * @brief  Fast minimum of two values
  **/
FOC_INLINE float fast_min(float x, float y)
{
	return ((x < y) ? x : y);
}

/**
  * @brief  Fast minimum of three values
  **/
FOC_INLINE float fast_min_3(float x, float y, float z)
{
	float min_xy = (x < y) ? x : y;
	return (min_xy < z) ? min_xy : z;
}

/**
  * @brief  Hard sign function
  **/
FOC_INLINE float sign_hard(float x)
{
	return (x < 0.0f) ? -1.0f : 1.0f;
}

/**
  * @brief  Copy sign from y onto magnitude x
  **/
FOC_INLINE float copy_sign(float x, float y)
{
	return (y >= 0.0f) ? x : -x;
}

/**
  * @brief  Enable STM32G4 CORDIC clock and configure persistent q1.31 Cosine/Sine mode
  **/
FOC_INLINE void CORDIC_SinCos_Init(void)
{
	RCC->AHB1ENR |= RCC_AHB1ENR_CORDICEN;
	(void)RCC->AHB1ENR;
	RCC->AHB1RSTR |= RCC_AHB1RSTR_CORDICRST;
	RCC->AHB1RSTR &= ~RCC_AHB1RSTR_CORDICRST;

	/* FUNC = 0 (Cosine), PRECISION = 6 (24 iterations / 6 cycles), SCALE = 0,
	   NARGS = 0 (1 angle write, modulus defaults to +1.0), NRES = 1 (2 reads: cos then sin) */
	CORDIC->CSR = (6UL << CORDIC_CSR_PRECISION_Pos) | CORDIC_CSR_NRES;
}

/**
  * @brief  Pre-launch CORDIC sin/cos for angle already normalized in [0, 2*PI)
  **/
FOC_INLINE void CORDIC_SinCos_StartNorm(float theta_norm)
{
	CORDIC->WDATA = (uint32_t)(theta_norm * CORDIC_RAD_TO_U32);
}

/**
  * @brief  Pre-launch CORDIC sin/cos calculation for arbitrary angle theta (rad)
  **/
FOC_INLINE void CORDIC_SinCos_Start(float theta)
{
	float turns = theta * ONE_BY_2PI;
	int32_t turns_i = (int32_t)turns;
	float frac = turns - (float)turns_i;
	if (frac < 0.0f)
		frac += 1.0f;
	CORDIC->WDATA = (uint32_t)(frac * CORDIC_TURNS_TO_U32);
}

/**
  * @brief  Read completed CORDIC cos and sin results (must follow CORDIC_SinCos_Start*)
  **/
FOC_INLINE void CORDIC_SinCos_Read(float *sin_value, float *cos_value)
{
	int32_t cos_q31 = (int32_t)CORDIC->RDATA;
	int32_t sin_q31 = (int32_t)CORDIC->RDATA;
	*cos_value = (float)cos_q31 * CORDIC_Q31_TO_FLT;
	*sin_value = (float)sin_q31 * CORDIC_Q31_TO_FLT;
}

/**
  * @brief  Hardware CORDIC sine calculation (drains both NRES = 1 results)
  **/
FOC_INLINE float fast_sin(float theta)
{
	int32_t sin_q31;
	CORDIC_SinCos_Start(theta);
	(void)CORDIC->RDATA;
	sin_q31 = (int32_t)CORDIC->RDATA;
	return (float)sin_q31 * CORDIC_Q31_TO_FLT;
}

/**
  * @brief  Hardware CORDIC cosine calculation (drains both NRES = 1 results)
  **/
FOC_INLINE float fast_cos(float theta)
{
	int32_t cos_q31;
	CORDIC_SinCos_Start(theta);
	cos_q31 = (int32_t)CORDIC->RDATA;
	(void)CORDIC->RDATA;
	return (float)cos_q31 * CORDIC_Q31_TO_FLT;
}

/**
  * @brief  Hardware CORDIC simultaneous sine and cosine calculation
  **/
FOC_INLINE void fast_sincos(float theta, float *sin_value, float *cos_value)
{
	CORDIC_SinCos_Start(theta);
	CORDIC_SinCos_Read(sin_value, cos_value);
}

float IIR_Butterworth(float input, IIR_Butterworth_TypeDef *IIR_Butterworth_t);
float fast_atan2(float y, float x);
float fast_pow(float x, int y);

#endif
