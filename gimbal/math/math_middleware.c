#include "math_middleware.h"

// #define USE_STANDARD_MATH
#define USE_ARM_MATH

#ifdef USE_STANDARD_MATH
#include "math.h"
#include "user_mat.h"
#endif
#ifdef USE_ARM_MATH
#include "arm_math.h"
#include "user_mat.h"
#endif

double sin_u(double x)
{
#ifdef USE_ARM_MATH
    double ret = arm_sin_f32((float32_t)x);
    return ret;
#endif
#ifdef USE_STANDARD_MATH
    double ret = sin(x);
    return ret;
#endif
}
double cos_u(double x)
{
#ifdef USE_ARM_MATH
    double ret = arm_cos_f32((float32_t)x);
    return ret;
#endif
#ifdef USE_STANDARD_MATH
    double ret = cos(x);
    return ret;
#endif
}
double tan_u(double x)
{
#ifdef USE_ARM_MATH
    double ret = arm_sin_f32((float32_t)x) / arm_cos_f32((float32_t)x);
    return ret;
#endif
#ifdef USE_STANDARD_MATH
    double ret = tan(x);
    return ret;
#endif
}
// arm_math中没有找到反三角函数
double asin_u(double x)
{
    double ret = asin(x);
    return ret;
}
double acos_u(double x)
{
    double ret = acos(x);
    return ret;
}
double atan2_u(double y, double x)
{
    double ret = atan2(y, x);
    return ret;
}
double sqrt_u(double x)
{
#ifdef USE_ARM_MATH
    float32_t ret = 0;
    arm_sqrt_f32((float32_t)x, &ret);
    return (double)ret;
#endif
#ifdef USE_STANDARD_MATH
    double ret = sqrt(x);
    return ret;
#endif
}
//目前都用用户矩阵库,arm库还没好好测试过,默认用户矩阵库数据类型
void mat_add_u(double M1[], double M2[], double resM[])
{
#ifdef USE_ARM_MATH
    // to be continued
    user_mat_add(M1, M2, resM);
#endif
#ifdef USE_STANDARD_MATH
    user_mat_add(M1, M2, resM);
#endif
}
void mat_subtract_u(double M1[], double M2[], double resM[])
{
#ifdef USE_ARM_MATH
    // to be continued
    user_mat_subtract(M1, M2, resM);
#endif
#ifdef USE_STANDARD_MATH
    user_mat_subtract(M1, M2, resM);
#endif
}
void mat_multiply_u(double M1[], double M2[], double resM[])
{
#ifdef USE_ARM_MATH
    // to be continued
    user_mat_multiply(M1, M2, resM);
#endif
#ifdef USE_STANDARD_MATH
    user_mat_multiply(M1, M2, resM);
#endif
}
void mat_transpose_u(double M1[], double resM[])
{
#ifdef USE_ARM_MATH
    // to be continued
    user_mat_transpose(M1, resM);
#endif
#ifdef USE_STANDARD_MATH
    user_mat_transpose(M1, resM);
#endif
}
void mat_inverse_u(double M1[], double resM[])
{
#ifdef USE_ARM_MATH
    // to be continued
    user_mat_inverse(M1, resM);
#endif
#ifdef USE_STANDARD_MATH
    user_mat_inverse(M1, resM);
#endif
}
void mat_num_multiply_u(double M1[], double num, double resM[])
{
#ifdef USE_ARM_MATH
    // to be continued
    user_mat_num_multiply(M1, num, resM);
#endif
#ifdef USE_STANDARD_MATH
    user_mat_num_multiply(M1, num, resM);
#endif
}
double fabs_u(double x)
{
#ifdef USE_ARM_MATH
    float32_t x_f = x;
    float32_t ret = 0;
    arm_abs_f32(&x_f, &ret, 1);
    return (double)ret;
#endif
#ifdef USE_STANDARD_MATH
    double ret = fabs(x);
    return ret;
#endif
}
