#ifndef BSP_SPI_H
#define BSP_SPI_H

#include "stdint.h"
#include "main.h"
#include "spi.h"
#include "gpio.h"
#include "bsp_dwt.h"

/****************************勾选板子上使用的硬件spi********************************/
// extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;
// extern SPI_HandleTypeDef hspi3;
// extern SPI_HandleTypeDef hspi6;
//硬件spi2
#define H_SPI2_CS1_PORT GPIOC
#define H_SPI2_CS1_PIN GPIO_PIN_0
#define H_SPI2_CS2_PORT GPIOC
#define H_SPI2_CS2_PIN GPIO_PIN_3
#define H_SPI2_CS1_H HAL_GPIO_WritePin(H_SPI2_CS1_PORT, H_SPI2_CS1_PIN, GPIO_PIN_SET);
#define H_SPI2_CS1_L HAL_GPIO_WritePin(H_SPI2_CS1_PORT, H_SPI2_CS1_PIN, GPIO_PIN_RESET);
#define H_SPI2_CS2_H HAL_GPIO_WritePin(H_SPI2_CS2_PORT, H_SPI2_CS2_PIN, GPIO_PIN_SET);
#define H_SPI2_CS2_L HAL_GPIO_WritePin(H_SPI2_CS2_PORT, H_SPI2_CS2_PIN, GPIO_PIN_RESET);
/********************************软件spi引脚定义************************************/
// gpio的初始化统一在MX_GPIO_Init();执行
//默认2个外设片选，可以覆盖绝大部分情况
//软件spi1
#define S_SPI1_CS1_PORT
#define S_SPI1_CS1_PIN
#define S_SPI1_CS2_PORT
#define S_SPI1_CS2_PIN
#define S_SPI1_SCK_PORT
#define S_SPI1_SCK_PIN
#define S_SPI1_MOSI_PORT
#define S_SPI1_MOSI_PIN
#define S_SPI1_MISO_PORT
#define S_SPI1_MISO_PIN
#define S_SPI1_CS1_H HAL_GPIO_WritePin(S_SPI1_CS1_PORT, S_SPI1_CS1_PIN, GPIO_PIN_SET);
#define S_SPI1_CS1_L HAL_GPIO_WritePin(S_SPI1_CS1_PORT, S_SPI1_CS1_PIN, GPIO_PIN_RESET);
#define S_SPI1_CS2_H HAL_GPIO_WritePin(S_SPI1_CS2_PORT, S_SPI1_CS2_PIN, GPIO_PIN_SET);
#define S_SPI1_CS2_L HAL_GPIO_WritePin(S_SPI1_CS2_PORT, S_SPI1_CS2_PIN, GPIO_PIN_RESET);
#define S_SPI1_SCK_H HAL_GPIO_WritePin(S_SPI1_SCK_PORT, S_SPI1_SCK_PIN, GPIO_PIN_SET);
#define S_SPI1_SCK_L HAL_GPIO_WritePin(S_SPI1_SCK_PORT, S_SPI1_SCK_PIN, GPIO_PIN_RESET);
#define S_SPI1_MOSI_H HAL_GPIO_WritePin(S_SPI1_MOSI_PORT, S_SPI1_MOSI_PIN, GPIO_PIN_SET);
#define S_SPI1_MOSI_L HAL_GPIO_WritePin(S_SPI1_MOSI_PORT, S_SPI1_MOSI_PIN, GPIO_PIN_RESET);
#define S_SPI1_READ_MISO HAL_GPIO_ReadPin(S_SPI1_MISO_PORT, S_SPI1_MISO_PIN);
//软件spi2
#define S_SPI2_CS1_PORT
#define S_SPI2_CS1_PIN
#define S_SPI2_CS2_PORT
#define S_SPI2_CS2_PIN
#define S_SPI2_SCK_PORT
#define S_SPI2_SCK_PIN
#define S_SPI2_MOSI_PORT
#define S_SPI2_MOSI_PIN
#define S_SPI2_MISO_PORT
#define S_SPI2_MISO_PIN
#define S_SPI2_CS1_H HAL_GPIO_WritePin(S_SPI2_CS1_PORT, S_SPI2_CS1_PIN, GPIO_PIN_SET);
#define S_SPI2_CS1_L HAL_GPIO_WritePin(S_SPI2_CS1_PORT, S_SPI2_CS1_PIN, GPIO_PIN_RESET);
#define S_SPI2_CS2_H HAL_GPIO_WritePin(S_SPI2_CS2_PORT, S_SPI2_CS2_PIN, GPIO_PIN_SET);
#define S_SPI2_CS2_L HAL_GPIO_WritePin(S_SPI2_CS2_PORT, S_SPI2_CS2_PIN, GPIO_PIN_RESET);
#define S_SPI2_CS1_H HAL_GPIO_WritePin(S_SPI2_CS1_PORT, S_SPI2_CS1_PIN, GPIO_PIN_SET);
#define S_SPI2_CS1_L HAL_GPIO_WritePin(S_SPI2_CS1_PORT, S_SPI2_CS1_PIN, GPIO_PIN_RESET);
#define S_SPI2_CS2_H HAL_GPIO_WritePin(S_SPI2_CS2_PORT, S_SPI2_CS2_PIN, GPIO_PIN_SET);
#define S_SPI2_CS2_L HAL_GPIO_WritePin(S_SPI2_CS2_PORT, S_SPI2_CS2_PIN, GPIO_PIN_RESET);
#define S_SPI2_SCK_H HAL_GPIO_WritePin(S_SPI2_SCK_PORT, S_SPI2_SCK_PIN, GPIO_PIN_SET);
#define S_SPI2_SCK_L HAL_GPIO_WritePin(S_SPI2_SCK_PORT, S_SPI2_SCK_PIN, GPIO_PIN_RESET);
#define S_SPI2_MOSI_H HAL_GPIO_WritePin(S_SPI2_MOSI_PORT, S_SPI2_MOSI_PIN, GPIO_PIN_SET);
#define S_SPI2_MOSI_L HAL_GPIO_WritePin(S_SPI2_MOSI_PORT, S_SPI2_MOSI_PIN, GPIO_PIN_RESET);
#define S_SPI2_READ_MISO HAL_GPIO_ReadPin(S_SPI2_MISO_PORT, S_SPI2_MISO_PIN);

uint8_t h_spi2_read_write_byte(uint8_t txdata);
void spi_delay_us(uint16_t us);
void spi_delay_ms(uint16_t ms);

#endif
