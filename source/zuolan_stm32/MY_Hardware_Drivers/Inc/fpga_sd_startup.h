#ifndef __FPGA_SD_STARTUP_H__
#define __FPGA_SD_STARTUP_H__

#include "stm32f4xx_hal.h"

void FPGA_SD_BootBlocking(UART_HandleTypeDef *log_uart);

#endif
