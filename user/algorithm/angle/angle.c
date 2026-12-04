#include "angle.h"

#include <math.h>

float angle_wrap(float rad)
{
    float wrapped = remainderf(rad, ANGLE_TWO_PI);
    if (wrapped >= ANGLE_PI)
    {
        wrapped -= ANGLE_TWO_PI;
    }
    else if (wrapped < -ANGLE_PI)
    {
        wrapped += ANGLE_TWO_PI;
    }
    return wrapped;
}

float angle_diff(float target_rad, float base_rad)
{
    return angle_wrap(target_rad - base_rad);
}

float angle_interp(float a_rad, float b_rad, float lambda)
{
    return angle_wrap(a_rad + lambda * angle_diff(b_rad, a_rad));
}
