#include "utils.h"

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
