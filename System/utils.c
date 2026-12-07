#include "utils.h"

/**
	* @brief  IIR Butterworth low-pass filter
              2 order
    * @param  input: value to be filtered
    * @param  *IIR_Butterworth: IIR_Butterworth struct pointer
	* @retval filtered value
 **/
float IIR_Butterworth(float input, IIR_Butterworth_TypeDef *IIR_Butterworth)
{
	float output;

	IIR_Butterworth->state_n = IIR_Butterworth->gain0 * input
								 - IIR_Butterworth->a1 * IIR_Butterworth->state_n_1
								 - IIR_Butterworth->a2 * IIR_Butterworth->state_n_2;

	output = IIR_Butterworth->gain1 * (IIR_Butterworth->b0 * IIR_Butterworth->state_n
									  + IIR_Butterworth->b1 * IIR_Butterworth->state_n_1
								      + IIR_Butterworth->b2 * IIR_Butterworth->state_n_2);

	IIR_Butterworth->state_n_2 = IIR_Butterworth->state_n_1;
	IIR_Butterworth->state_n_1 = IIR_Butterworth->state_n;

	return output;
}

/**
	* @brief  Fast atan2 approximation
	* @param  y: y input value
	* @param  x: x input value
	* @retval angle value
 **/
float fast_atan2(float y, float x)
{
    float abs_y = fast_abs(y) + 1e-20f; // kludge to prevent 0/0 condition
    float angle;

    if (x >= 0.0f) {
        float r = (x - abs_y) / (x + abs_y);
        float rsq = r * r;
        angle = ((0.1963f * rsq) - 0.9817f) * r + (_PI * 0.25f);
    } else {
        float r = (x + abs_y) / (abs_y - x);
        float rsq = r * r;
        angle = ((0.1963f * rsq) - 0.9817f) * r + (3.0f * _PI * 0.25f);
    }

    return (y < 0.0f) ? (-angle) : angle;
}

/**
	* @brief  Fast integer power calculation
	* @param  x: base value
	* @param  y: exponent value
	* @retval power value
 **/
float fast_pow(float x, int y)
{
	float result = 1.0f;
	for(int i = 0; i < y; i++)
	{
		result *= x;
	}
	return result;
}
