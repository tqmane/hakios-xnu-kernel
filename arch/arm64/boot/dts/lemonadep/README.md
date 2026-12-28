# OnePlus 9 Pro (`lemonadep` / `LE2120`)

Board package for the OnePlus 9 Pro (`SM8350` / Lahaina, 12 GiB RAM) running completely from RAM (`fastboot boot`, Zero-Flash).

## Key hardware notes (from live LE2120 FDT)

- **RAM map:** `0x80000000` (885 MiB), `0xc0000000` (5 GiB), `0x200000000` (6 GiB).
- **Reserved tail below 4 GiB:** `0xef000000..0xffbfffff` overlaps the default `PAYLOAD_BASE` (`0xF0000000`), so builds for `lemonadep` set `PAYLOAD_BASE=0x100000000ULL` (`0x104000000..0x370000000` = 9.69 GiB contiguous window).
- **Framebuffer:** `0xe4d00000` (`splash_region`, size `0x2300000`), panel `qcom,mdss_dsi_samsung_amb670yf01_dsc_cmd` (`1440x3216` DSC command mode).
- **Touch:** `synaptics-s3908` on I2C (`i2c@990000`, address `0x4b`, reset GPIO 22, IRQ GPIO 23, `ldoc3` 2.8 V).
- **USB:** `a600000.dwc3` (`0x0a60c100`).
- **GPU:** Adreno 660 (`chip-id = 0x06060001`, `highest-bank-bit = 16`, `gpu_speed_bin` at `0x78417b`).
- **Fastboot restart register:** PMK8350 SID 0 SDAM `0x7148` (`sdam@7100/restart@48`).
