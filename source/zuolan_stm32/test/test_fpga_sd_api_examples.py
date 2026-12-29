"""Static usage examples consumed by the public API coverage check."""


def fpga_sd_api_examples():
    result = FPGA_SD_Boot()
    FPGA_SD_BootResultString(result)
    FPGA_SD_BootByteCount()
    FPGA_SD_BootBlocking(None)
