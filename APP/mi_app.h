//==============================
#include "main.h"
#include "cmsis_os2.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <stdbool.h>
#include "stm32f429i_discovery.h" 
#include "stm32f429i_discovery_lcd.h" 
#include "stm32f429i_discovery_ts.h" 
#include "stm32f429i_discovery_sdram.h"

#include "pcf8574.h"
#include "mpu9250.h"
#include "graph_imu.h"


//==============================
extern CRC_HandleTypeDef hcrc; 
extern DMA2D_HandleTypeDef hdma2d; 
extern I2C_HandleTypeDef hi2c3; 
extern LTDC_HandleTypeDef hltdc; 
extern SPI_HandleTypeDef hspi5; 
extern TIM_HandleTypeDef htim1; 
extern UART_HandleTypeDef huart1; 
extern UART_HandleTypeDef huart5;
extern SDRAM_HandleTypeDef hsdram1;

//==============================
