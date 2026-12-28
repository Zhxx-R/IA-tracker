/* @author: YueLin */

#ifndef PI
#define PI 3.141592653589793

#include <math.h>

const double deg2rad = PI / 180;
const double rad2deg = 180 / PI;

inline double angle(double rad)
{
    static const double sup = PI * 2;
    
    if(rad < 0)
        rad = fmod(rad, sup) + sup;
    if(rad >= sup)
        rad = fmod(rad, sup);
    if(rad > PI)
        rad -= sup;
    return rad;
}

#endif
