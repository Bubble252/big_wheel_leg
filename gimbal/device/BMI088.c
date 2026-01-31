#include "BMI088.h"
/*****************************************************************/
/****************************用户使用定义***************************/
//定义bmi088外设 默认 1--h_spi1 2--h_spi2 3--h_spi3
/*****************************************************************/
/*****************************************************************/
#define BMI088_TEMP_FACTOR 0.125f
#define BMI088_TEMP_OFFSET 23.0f
#define BMI088_WRITE_ACCEL_REG_NUM 6
#define BMI088_WRITE_GYRO_REG_NUM 6
#define BMI088_GYRO_DATA_READY_BIT 0
#define BMI088_ACCEL_DATA_READY_BIT 1
#define BMI088_ACCEL_TEMP_DATA_READY_BIT 2
#define BMI088_LONG_DELAY_TIME 80
#define BMI088_COM_WAIT_SENSOR_TIME 150
#define BMI088_ACCEL_IIC_ADDRESSE (0x18 << 1)
#define BMI088_GYRO_IIC_ADDRESSE (0x68 << 1)
#define BMI088_ACCEL_RANGE_3G
//#define BMI088_ACCEL_RANGE_6G
//#define BMI088_ACCEL_RANGE_12G
//#define BMI088_ACCEL_RANGE_24G
#define BMI088_GYRO_RANGE_2000
//#define BMI088_GYRO_RANGE_1000
//#define BMI088_GYRO_RANGE_500
//#define BMI088_GYRO_RANGE_250
//#define BMI088_GYRO_RANGE_125
#define BMI088_ACCEL_3G_SEN 0.0008974358974f
#define BMI088_ACCEL_6G_SEN 0.00179443359375f
#define BMI088_ACCEL_12G_SEN 0.0035888671875f
#define BMI088_ACCEL_24G_SEN 0.007177734375f
#define BMI088_GYRO_2000_SEN 0.00106526443603169529841533860381f
#define BMI088_GYRO_1000_SEN 0.00053263221801584764920766930190693f
#define BMI088_GYRO_500_SEN 0.00026631610900792382460383465095346f
#define BMI088_GYRO_250_SEN 0.00013315805450396191230191732547673f
#define BMI088_GYRO_125_SEN 0.000066579027251980956150958662738366f
enum
{
    BMI088_NO_ERROR = 0x00,
    BMI088_ACC_PWR_CTRL_ERROR = 0x01,
    BMI088_ACC_PWR_CONF_ERROR = 0x02,
    BMI088_ACC_CONF_ERROR = 0x03,
    BMI088_ACC_SELF_TEST_ERROR = 0x04,
    BMI088_ACC_RANGE_ERROR = 0x05,
    BMI088_INT1_IO_CTRL_ERROR = 0x06,
    BMI088_INT_MAP_DATA_ERROR = 0x07,
    BMI088_GYRO_RANGE_ERROR = 0x08,
    BMI088_GYRO_BANDWIDTH_ERROR = 0x09,
    BMI088_GYRO_LPM1_ERROR = 0x0A,
    BMI088_GYRO_CTRL_ERROR = 0x0B,
    BMI088_GYRO_INT3_INT4_IO_CONF_ERROR = 0x0C,
    BMI088_GYRO_INT3_INT4_IO_MAP_ERROR = 0x0D,

    BMI088_SELF_TEST_ACCEL_ERROR = 0x80,
    BMI088_SELF_TEST_GYRO_ERROR = 0x40,
    BMI088_NO_SENSOR = 0xFF,
};
const float BMI088_ACCEL_SEN = BMI088_ACCEL_3G_SEN;
const float BMI088_GYRO_SEN = BMI088_GYRO_2000_SEN;
static uint8_t write_BMI088_accel_reg_data_error[BMI088_WRITE_ACCEL_REG_NUM][3] =
    {
        {BMI088_ACC_PWR_CTRL, BMI088_ACC_ENABLE_ACC_ON, BMI088_ACC_PWR_CTRL_ERROR},
        {BMI088_ACC_PWR_CONF, BMI088_ACC_PWR_ACTIVE_MODE, BMI088_ACC_PWR_CONF_ERROR},
        {BMI088_ACC_CONF, BMI088_ACC_NORMAL | BMI088_ACC_800_HZ | BMI088_ACC_CONF_MUST_Set, BMI088_ACC_CONF_ERROR},
        {BMI088_ACC_RANGE, BMI088_ACC_RANGE_3G, BMI088_ACC_RANGE_ERROR},
        {BMI088_INT1_IO_CTRL, BMI088_ACC_INT1_IO_ENABLE | BMI088_ACC_INT1_GPIO_PP | BMI088_ACC_INT1_GPIO_LOW, BMI088_INT1_IO_CTRL_ERROR},
        {BMI088_INT_MAP_DATA, BMI088_ACC_INT1_DRDY_INTERRUPT, BMI088_INT_MAP_DATA_ERROR}

};
static uint8_t write_BMI088_gyro_reg_data_error[BMI088_WRITE_GYRO_REG_NUM][3] =
    {
        {BMI088_GYRO_RANGE, BMI088_GYRO_2000, BMI088_GYRO_RANGE_ERROR},
        {BMI088_GYRO_BANDWIDTH, BMI088_GYRO_1000_116_HZ | BMI088_GYRO_BANDWIDTH_MUST_Set, BMI088_GYRO_BANDWIDTH_ERROR},
        {BMI088_GYRO_LPM1, BMI088_GYRO_NORMAL_MODE, BMI088_GYRO_LPM1_ERROR},
        {BMI088_GYRO_CTRL, BMI088_DRDY_ON, BMI088_GYRO_CTRL_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_CONF, BMI088_GYRO_INT3_GPIO_PP | BMI088_GYRO_INT3_GPIO_LOW, BMI088_GYRO_INT3_INT4_IO_CONF_ERROR},
        {BMI088_GYRO_INT3_INT4_IO_MAP, BMI088_GYRO_DRDY_IO_INT3, BMI088_GYRO_INT3_INT4_IO_MAP_ERROR}

};
/*******************************************************************************************/
/*****************************************bmi088_1********************************************/
// to be continued
/*******************************************************************************************/
/*****************************************bmi088_2********************************************/
#define BMI088_2_ACCEL_CS_L H_SPI2_CS1_L
#define BMI088_2_ACCEL_CS_H H_SPI2_CS1_H
#define BMI088_2_GYRO_CS_L H_SPI2_CS2_L
#define BMI088_2_GYRO_CS_H H_SPI2_CS2_H
#define BMI088_2_ACCEL_INT_PIN GPIO_PIN_10
#define BMI088_2_GYRO_INT_PIN GPIO_PIN_12
static void BMI088_2_write_single_reg(uint8_t reg, uint8_t data)
{
    h_spi2_read_write_byte(reg);
    h_spi2_read_write_byte(data);
}
static void BMI088_2_read_single_reg(uint8_t reg, uint8_t *return_data)
{
    h_spi2_read_write_byte(reg | 0x80);
    *return_data = h_spi2_read_write_byte(0x55);
}
static void BMI088_2_read_muli_reg(uint8_t reg, uint8_t *buf, uint8_t len)
{
    h_spi2_read_write_byte(reg | 0x80);
    while (len != 0)
    {
        *buf = h_spi2_read_write_byte(0x55);
        buf++;
        len--;
    }
}
#define BMI088_2_accel_write_single_reg(reg, data) \
    {                                              \
        BMI088_2_ACCEL_CS_L                        \
        BMI088_2_write_single_reg((reg), (data));  \
        BMI088_2_ACCEL_CS_H                        \
    }
#define BMI088_2_accel_read_single_reg(reg, data) \
    {                                             \
        BMI088_2_ACCEL_CS_L                       \
        h_spi2_read_write_byte((reg) | 0x80);     \
        h_spi2_read_write_byte(0x55);             \
        (data) = h_spi2_read_write_byte(0x55);    \
        BMI088_2_ACCEL_CS_H                       \
    }
#define BMI088_2_accel_read_muli_reg(reg, data, len) \
    {                                                \
        BMI088_2_ACCEL_CS_L                          \
        h_spi2_read_write_byte((reg) | 0x80);        \
        BMI088_2_read_muli_reg(reg, data, len);      \
        BMI088_2_ACCEL_CS_H                          \
    }
#define BMI088_2_gyro_write_single_reg(reg, data) \
    {                                             \
        BMI088_2_GYRO_CS_L                        \
        BMI088_2_write_single_reg((reg), (data)); \
        BMI088_2_GYRO_CS_H                        \
    }
#define BMI088_2_gyro_read_single_reg(reg, data)  \
    {                                             \
        BMI088_2_GYRO_CS_L                        \
        BMI088_2_read_single_reg((reg), &(data)); \
        BMI088_2_GYRO_CS_H                        \
    }
#define BMI088_2_gyro_read_muli_reg(reg, data, len)   \
    {                                                 \
        BMI088_2_GYRO_CS_L                            \
        BMI088_2_read_muli_reg((reg), (data), (len)); \
        BMI088_2_GYRO_CS_H                            \
    }
uint8_t bmi088_2_accel_init(void)
{
    uint8_t res = 0;
    uint8_t write_reg_num = 0;
    // check commiunication
    BMI088_2_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_2_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    // accel software reset
    BMI088_2_accel_write_single_reg(BMI088_ACC_SOFTRESET, BMI088_ACC_SOFTRESET_VALUE);
    spi_delay_ms(BMI088_LONG_DELAY_TIME);
    // check commiunication is normal after reset
    BMI088_2_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_2_accel_read_single_reg(BMI088_ACC_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    // check the "who am I"
    if (res != BMI088_ACC_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }
    // set accel sonsor config and check
    for (write_reg_num = 0; write_reg_num < BMI088_WRITE_ACCEL_REG_NUM; write_reg_num++)
    {
        BMI088_2_accel_write_single_reg(write_BMI088_accel_reg_data_error[write_reg_num][0], write_BMI088_accel_reg_data_error[write_reg_num][1]);
        spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        BMI088_2_accel_read_single_reg(write_BMI088_accel_reg_data_error[write_reg_num][0], res);
        spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        if (res != write_BMI088_accel_reg_data_error[write_reg_num][1])
        {
            return write_BMI088_accel_reg_data_error[write_reg_num][2];
        }
    }
    return BMI088_NO_ERROR;
}
uint8_t bmi088_2_gyro_init(void)
{
    uint8_t write_reg_num = 0;
    uint8_t res = 0;
    // check commiunication
    BMI088_2_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_2_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    // reset the gyro sensor
    BMI088_2_gyro_write_single_reg(BMI088_GYRO_SOFTRESET, BMI088_GYRO_SOFTRESET_VALUE);
    spi_delay_ms(BMI088_LONG_DELAY_TIME);
    // check commiunication is normal after reset
    BMI088_2_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    BMI088_2_gyro_read_single_reg(BMI088_GYRO_CHIP_ID, res);
    spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
    // check the "who am I"
    if (res != BMI088_GYRO_CHIP_ID_VALUE)
    {
        return BMI088_NO_SENSOR;
    }
    // set gyro sonsor config and check
    for (write_reg_num = 0; write_reg_num < BMI088_WRITE_GYRO_REG_NUM; write_reg_num++)
    {
        BMI088_2_gyro_write_single_reg(write_BMI088_gyro_reg_data_error[write_reg_num][0], write_BMI088_gyro_reg_data_error[write_reg_num][1]);
        spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        BMI088_2_gyro_read_single_reg(write_BMI088_gyro_reg_data_error[write_reg_num][0], res);
        spi_delay_us(BMI088_COM_WAIT_SENSOR_TIME);
        if (res != write_BMI088_gyro_reg_data_error[write_reg_num][1])
        {
            return write_BMI088_gyro_reg_data_error[write_reg_num][2];
        }
    }
    return BMI088_NO_ERROR;
}
void BMI088_2_read(float gyro[3], float accel[3], float *temperate)
{
    uint8_t buf[8] = {0, 0, 0, 0, 0, 0};
    int16_t bmi088_raw_temp;
    BMI088_2_accel_read_muli_reg(BMI088_ACCEL_XOUT_L, buf, 6);
    bmi088_raw_temp = (int16_t)((buf[1]) << 8) | buf[0];
    accel[0] = bmi088_raw_temp * BMI088_ACCEL_SEN;
    bmi088_raw_temp = (int16_t)((buf[3]) << 8) | buf[2];
    accel[1] = bmi088_raw_temp * BMI088_ACCEL_SEN;
    bmi088_raw_temp = (int16_t)((buf[5]) << 8) | buf[4];
    accel[2] = bmi088_raw_temp * BMI088_ACCEL_SEN;
    BMI088_2_gyro_read_muli_reg(BMI088_GYRO_CHIP_ID, buf, 8);
    if (buf[0] == BMI088_GYRO_CHIP_ID_VALUE)
    {
        bmi088_raw_temp = (int16_t)((buf[3]) << 8) | buf[2];
        gyro[0] = bmi088_raw_temp * BMI088_GYRO_SEN;
        bmi088_raw_temp = (int16_t)((buf[5]) << 8) | buf[4];
        gyro[1] = bmi088_raw_temp * BMI088_GYRO_SEN;
        bmi088_raw_temp = (int16_t)((buf[7]) << 8) | buf[6];
        gyro[2] = bmi088_raw_temp * BMI088_GYRO_SEN;
    }
    BMI088_2_accel_read_muli_reg(BMI088_TEMP_M, buf, 2);
    bmi088_raw_temp = (int16_t)((buf[0] << 3) | (buf[1] >> 5));
    if (bmi088_raw_temp > 1023)
    {
        bmi088_raw_temp -= 2048;
    }
    *temperate = bmi088_raw_temp * BMI088_TEMP_FACTOR + BMI088_TEMP_OFFSET;
}
uint8_t BMI088_2_init(void)
{
    uint8_t error = BMI088_NO_ERROR;
    error |= bmi088_2_accel_init();
    error |= bmi088_2_gyro_init();

    return error;
}
/*******************************************************************************************/
/*****************************************bmi088_3********************************************/
// to be continued
/*******************************************************************************************/
/*****************************************bmi088_4********************************************/
// to be continued
/*******************************************************************************************/

//角速度计中断
uint8_t bmi088_2_accel_ok = 0;
uint8_t bmi088_2_gyro_ok = 0;
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == BMI088_2_ACCEL_INT_PIN)
    {
        bmi088_2_accel_ok = 1;
    }
    if (GPIO_Pin == BMI088_2_GYRO_INT_PIN)
    {
        bmi088_2_gyro_ok = 1;
    }
}
