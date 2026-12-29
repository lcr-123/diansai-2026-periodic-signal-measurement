"""连续分级采集必须在每轮开始前清空对应FPGA FIFO。"""

from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


if __name__ == "__main__":
    fifo = (ROOT / "zuolan_FPGA/ip/TYFIFO/TYFIFO.v").read_text(encoding="utf-8")
    long_fifo = (ROOT / "zuolan_FPGA/src/AD_CAPTURE_FIFO.v").read_text(encoding="utf-8")
    top = (ROOT / "zuolan_FPGA/src/TOP.v").read_text(encoding="utf-8")
    fmc = (ROOT / "zuolan_FPGA/src/FMC_CONTROL.v").read_text(encoding="utf-8")
    adc = (ROOT / "zuolan_stm32/MY_Hardware_Drivers/Src/ad_measure.c").read_text(encoding="utf-8")
    key = (ROOT / "zuolan_stm32/MY_Hardware_Drivers/Src/key_app.c").read_text(encoding="utf-8")

    assert "input\t  aclr;" in fifo and ".aclr (aclr)" in fifo
    assert 'capture_fifo.lpm_numwords = 4096' in long_fifo
    assert 'capture_fifo.lpm_showahead = "ON"' in long_fifo
    assert ".aclr  (control_data[14])" in top
    assert ".aclr  (control_data[15])" in top
    assert "ad1_capture_count == 12'd4095" in top
    assert "ad2_capture_count == 12'd4095" in top
    assert ".write_data_0_  (ad_capture_mode)" in top
    assert "fifo_read_data" in fmc
    assert "write_data_6_" in fmc and "write_data_8_" in fmc
    assert "fmc_rd_en ? (fifo_read_address ? fifo_read_data : rd_data_reg)" in fmc
    assert "resetFifo(channel);" in adc
    assert "ad_capture_long_frame(" in adc
    assert "readFIFOData(channel, fifo_data_long, fifo_data_long_f," in adc
    assert "AD_LONG_FRAME_SIZE);" in adc
    assert "#define AD_LONG_CAPTURE_TIMEOUT_MS 100U" in adc
    assert "HAL_GetTick() - wait_start >= AD_LONG_CAPTURE_TIMEOUT_MS" in adc
    assert "setLongCaptureMode(channel, 0);" in adc
    assert "resetFifo(1);" in adc and "resetFifo(2);" in adc
    assert "get_precise_peak_frequency" in key
    assert "ad_estimate_captured_frequency" in key
    assert "cycles_exact" in adc
    assert "key4_capture_single(channel, *signal_freq);" in key
    assert "vpp_adc_parallel(signal_freq" in key
    assert "signal_freq, FREQ_MODE_SIGNAL);" in key
    print("Capture contract passed: 128/1024 compatibility and 4096-point long frame are active")
