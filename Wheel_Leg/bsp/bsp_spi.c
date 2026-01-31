#include "bsp_spi.h"

//硬件spi2读写
uint8_t h_spi2_read_write_byte(uint8_t txdata)
{
    uint8_t rx_data;
    HAL_SPI_TransmitReceive(&hspi2, &txdata, &rx_data, 1, 1000);
    return rx_data;
}
//延时函数
void spi_delay_us(uint16_t us)
{
    float s = ((float)us) / 1000000.f;
    DWT_Delay(s);
}
void spi_delay_ms(uint16_t ms)
{
    float s = ((float)ms) / 1000.f;
    DWT_Delay(s);
}
