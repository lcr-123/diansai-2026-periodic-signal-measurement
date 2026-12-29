"""Lock the AD9226 board-level conversion to its 10 Vpp bipolar range."""

import re
from pathlib import Path


ROOT = Path(__file__).resolve().parents[2]


if __name__ == "__main__":
    source = (
        ROOT / "zuolan_stm32/MY_Hardware_Drivers/Src/ad_measure.c"
    ).read_text(encoding="utf-8")

    scale_match = re.search(r"#define\s+ADC_SCALE\s+([0-9.]+)f", source)
    offset_match = re.search(r"#define\s+VOLTAGE_OFFSET\s+([0-9.]+)f", source)
    assert scale_match is not None
    assert offset_match is not None

    scale = float(scale_match.group(1))
    offset = float(offset_match.group(1))

    assert scale == 2048.0
    assert offset == 5.0
    assert 0 * offset / scale - offset == -5.0
    assert 2048 * offset / scale - offset == 0.0
    assert 4.997 < 4095 * offset / scale - offset < 5.0
    assert "fifo_data[i] * VOLTAGE_OFFSET / ADC_SCALE - VOLTAGE_OFFSET" in source
    assert "#define AD_LONG_FRAME_REVERSE_12BIT_DIAGNOSTIC 0U" in source
    assert "static u16 reverse12Bits(u16 value)" in source
    assert "fifo_data_long[i] = reverse12Bits(fifo_data_long[i]);" in source
    print("ADC voltage scale contract passed: 12-bit codes map to -5 V..+5 V")
