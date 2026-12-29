from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]
STM32 = ROOT / "zuolan_stm32"
FPGA = ROOT / "zuolan_FPGA"


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8", errors="ignore")


def main() -> None:
    main_h = read(STM32 / "Core/Inc/main.h")
    main_c = read(STM32 / "Core/Src/main.c")
    loader_h = read(STM32 / "MY_Hardware_Drivers/Inc/fpga_sd_boot.h")
    loader_c = read(STM32 / "MY_Hardware_Drivers/Src/fpga_sd_boot.c")
    startup_h = read(STM32 / "MY_Hardware_Drivers/Inc/fpga_sd_startup.h")
    project = read(STM32 / "MDK-ARM/zuolan_STM32.uvprojx")
    qsf = read(FPGA / "prj/ZUOLAN_FPGA_OBJECT.qsf")

    pin_contracts = (
        "FPGA_NCONFIG_Pin GPIO_PIN_13",
        "FPGA_NCONFIG_GPIO_Port GPIOC",
        "FPGA_PS_DATA0_Pin GPIO_PIN_6",
        "FPGA_PS_DATA0_GPIO_Port GPIOH",
        "FPGA_PS_DCLK_Pin GPIO_PIN_7",
        "FPGA_PS_DCLK_GPIO_Port GPIOH",
        "FPGA_INIT_DONE_Pin GPIO_PIN_8",
        "FPGA_INIT_DONE_GPIO_Port GPIOI",
    )
    for contract in pin_contracts:
        assert contract in main_h, f"missing PS pin contract: {contract}"

    assert '#define FPGA_SD_RBF_PATH "0:/IAP_FPGA/FPGA.RBF"' in loader_h
    assert "FPGA_SD_Boot(void)" in loader_h
    assert "FPGA_SD_BootResultString" in loader_h
    assert "FPGA_SD_BootByteCount" in loader_h
    assert "FPGA_SD_BootBlocking" in startup_h

    for call in ("f_mount", "f_open", "f_read", "f_close"):
        assert call in loader_c, f"FatFs call missing: {call}"
    assert "value & 0x01U" in loader_c, "RBF must be sent LSB-first"
    assert "value >>= 1U" in loader_c, "RBF bit progression must be LSB-first"
    assert "FPGA_INIT_DONE" in loader_c
    assert "FPGA_RBF_MAX_SIZE_BYTES  (512UL * 1024UL)" in loader_c

    assert "RCC_OscInitStruct.PLL.PLLQ = 8;" in main_c
    assert main_c.index("FPGA_SD_BootBlocking(&huart1)") < main_c.index("MX_FMC_Init()")
    assert "ENABLE_INIT_DONE_OUTPUT ON" in qsf

    project_files = (
        "sdio.c",
        "fpga_sd_boot.c",
        "fpga_sd_startup.c",
        "ff.c",
        "diskio.c",
        "stm32f4xx_hal_sd.c",
        "stm32f4xx_ll_sdmmc.c",
    )
    for filename in project_files:
        assert f"<FileName>{filename}</FileName>" in project

    print("FPGA SD passive-serial boot contracts passed")


if __name__ == "__main__":
    main()
