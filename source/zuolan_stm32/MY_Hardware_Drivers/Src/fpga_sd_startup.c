#include "fpga_sd_startup.h"

#include "fpga_sd_boot.h"
#include "my_usart.h"

void FPGA_SD_BootBlocking(UART_HandleTypeDef *log_uart)
{
  FPGA_SD_BootResult result;

  do
  {
    result = FPGA_SD_Boot();
    if (result != FPGA_SD_BOOT_OK)
    {
      my_printf(log_uart, "FPGA_SD_BOOT error=%s path=%s\r\n",
                FPGA_SD_BootResultString(result), FPGA_SD_RBF_PATH);
      HAL_Delay(1000U);
    }
  } while (result != FPGA_SD_BOOT_OK);

  my_printf(log_uart, "FPGA_SD_BOOT ok bytes=%lu\r\n",
            (unsigned long)FPGA_SD_BootByteCount());
}
