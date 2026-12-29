#ifndef __FPGA_SD_BOOT_H__
#define __FPGA_SD_BOOT_H__

#include "stm32f4xx_hal.h"

#define FPGA_SD_RBF_PATH "0:/IAP_FPGA/FPGA.RBF"

typedef enum
{
  FPGA_SD_BOOT_OK = 0,
  FPGA_SD_BOOT_MOUNT_FAILED,
  FPGA_SD_BOOT_OPEN_FAILED,
  FPGA_SD_BOOT_BAD_SIZE,
  FPGA_SD_BOOT_STATUS_STUCK_HIGH,
  FPGA_SD_BOOT_READ_FAILED,
  FPGA_SD_BOOT_INIT_NOT_DONE
} FPGA_SD_BootResult;

FPGA_SD_BootResult FPGA_SD_Boot(void);
const char *FPGA_SD_BootResultString(FPGA_SD_BootResult result);
uint32_t FPGA_SD_BootByteCount(void);

#endif
