#include "alg_math.h"

float Math_Abs_F32(float x)
{
    return (x >= 0.0f) ? x : -x;
}

void Math_Constrain_F32(float *x, float min_value, float max_value)
{
    if (x == 0)
    {
        return;
    }

    if (*x < min_value)
    {
        *x = min_value;
    }
    else if (*x > max_value)
    {
        *x = max_value;
    }
}
