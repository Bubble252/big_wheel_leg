#ifndef MATH_MIDDLEWARE_H
#define MATH_MIDDLEWARE_H

#ifndef PI
#define PI (3.14159265358979311599796346854418516159057617)
#endif

double sin_u(double x);
double cos_u(double x);
double tan_u(double x);
double asin_u(double x);
double acos_u(double x);
double atan2_u(double y, double x);
double sqrt_u(double x);
void mat_add_u(double M1[], double M2[], double resM[]);
void mat_subtract_u(double M1[], double M2[], double resM[]);
void mat_transpose_u(double M1[], double resM[]);
void mat_multiply_u(double M1[], double M2[], double resM[]);
void mat_inverse_u(double M1[], double resM[]);
void mat_num_multiply_u(double M1[], double num, double resM[]);
double fabs_u(double x);

#endif
