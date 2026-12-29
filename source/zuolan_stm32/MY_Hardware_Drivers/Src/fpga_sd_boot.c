#include "fpga_sd_boot.h"

#include "ff.h"
#include "main.h"

#define FPGA_RBF_MIN_SIZE_BYTES  (64UL * 1024UL)
#define FPGA_RBF_MAX_SIZE_BYTES  (512UL * 1024UL)
#define FPGA_RBF_CHUNK_BYTES     1024U
#define FPGA_INIT_TIMEOUT_MS     100U

static FATFS g_fpga_fs;
static FIL g_fpga_file;
static uint8_t g_fpga_buffer[FPGA_RBF_CHUNK_BYTES] __attribute__((aligned(4)));
static uint32_t g_fpga_byte_count;

static void fpga_set_data(uint32_t high)
{
  FPGA_PS_DATA0_GPIO_Port->BSRR = high ? FPGA_PS_DATA0_Pin :
      ((uint32_t)FPGA_PS_DATA0_Pin << 16U);
}

static void fpga_clock_pulse(void)
{
  FPGA_PS_DCLK_GPIO_Port->BSRR = FPGA_PS_DCLK_Pin;
  __NOP();
  __NOP();
  FPGA_PS_DCLK_GPIO_Port->BSRR = (uint32_t)FPGA_PS_DCLK_Pin << 16U;
  __NOP();
  __NOP();
}

static void fpga_hold_reset(void)
{
  HAL_GPIO_WritePin(FPGA_NCONFIG_GPIO_Port, FPGA_NCONFIG_Pin, GPIO_PIN_RESET);
  fpga_set_data(0U);
  FPGA_PS_DCLK_GPIO_Port->BSRR = (uint32_t)FPGA_PS_DCLK_Pin << 16U;
}

static void fpga_send_byte(uint8_t value)
{
  uint32_t bit;

  for (bit = 0U; bit < 8U; ++bit)
  {
    fpga_set_data(value & 0x01U);
    fpga_clock_pulse();
    value >>= 1U;
  }
}

FPGA_SD_BootResult FPGA_SD_Boot(void)
{
  FPGA_SD_BootResult result = FPGA_SD_BOOT_OK;
  FRESULT fr;
  UINT bytes_read;
  uint32_t i;
  uint32_t start;

  g_fpga_byte_count = 0U;
  fr = f_mount(&g_fpga_fs, "0:", 1U);
  if (fr != FR_OK)
  {
    return FPGA_SD_BOOT_MOUNT_FAILED;
  }

  fr = f_open(&g_fpga_file, FPGA_SD_RBF_PATH, FA_READ);
  if (fr != FR_OK)
  {
    (void)f_mount(NULL, "0:", 0U);
    return FPGA_SD_BOOT_OPEN_FAILED;
  }

  if ((f_size(&g_fpga_file) < FPGA_RBF_MIN_SIZE_BYTES) ||
      (f_size(&g_fpga_file) > FPGA_RBF_MAX_SIZE_BYTES))
  {
    result = FPGA_SD_BOOT_BAD_SIZE;
    goto close_file;
  }

  fpga_hold_reset();
  HAL_Delay(1U);
  if (HAL_GPIO_ReadPin(FPGA_INIT_DONE_GPIO_Port, FPGA_INIT_DONE_Pin) != GPIO_PIN_RESET)
  {
    result = FPGA_SD_BOOT_STATUS_STUCK_HIGH;
    goto close_file;
  }

  HAL_GPIO_WritePin(FPGA_NCONFIG_GPIO_Port, FPGA_NCONFIG_Pin, GPIO_PIN_SET);
  HAL_Delay(1U);

  do
  {
    fr = f_read(&g_fpga_file, g_fpga_buffer, sizeof(g_fpga_buffer), &bytes_read);
    if (fr != FR_OK)
    {
      result = FPGA_SD_BOOT_READ_FAILED;
      goto abort_config;
    }

    for (i = 0U; i < bytes_read; ++i)
    {
      fpga_send_byte(g_fpga_buffer[i]);
    }
    g_fpga_byte_count += bytes_read;
  } while (bytes_read != 0U);

  fpga_set_data(0U);
  for (i = 0U; i < 64U; ++i)
  {
    fpga_clock_pulse();
  }

  start = HAL_GetTick();
  while (HAL_GPIO_ReadPin(FPGA_INIT_DONE_GPIO_Port, FPGA_INIT_DONE_Pin) == GPIO_PIN_RESET)
  {
    if ((HAL_GetTick() - start) >= FPGA_INIT_TIMEOUT_MS)
    {
      result = FPGA_SD_BOOT_INIT_NOT_DONE;
      goto abort_config;
    }
  }
  goto close_file;

abort_config:
  fpga_hold_reset();

close_file:
  (void)f_close(&g_fpga_file);
  (void)f_mount(NULL, "0:", 0U);
  return result;
}

const char *FPGA_SD_BootResultString(FPGA_SD_BootResult result)
{
  static const char *const names[] = {
    "ok",
    "sd_mount_failed",
    "rbf_open_failed",
    "rbf_bad_size",
    "init_done_stuck_high",
    "rbf_read_failed",
    "fpga_init_not_done"
  };

  if ((uint32_t)result >= (sizeof(names) / sizeof(names[0])))
  {
    return "unknown";
  }
  return names[result];
}

uint32_t FPGA_SD_BootByteCount(void)
{
  return g_fpga_byte_count;
}
