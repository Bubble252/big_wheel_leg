#ifndef BMI088_H
#define BMI088_H

#include "bsp_spi.h"
#include "BMI088reg.h"

extern uint8_t bmi088_2_accel_ok;
extern uint8_t bmi088_2_gyro_ok;

void BMI088_2_read(float gyro[3], float accel[3], float *temperate);
uint8_t BMI088_2_init(void);

#endif // BMI088_H
