# Display integration

Base: BPMonitor(4).zip. Display source: CufflessBPMonitorTeam26(1).zip.

- Existing sensor acquisition, EXTI callbacks, heartbeat, signal quality, PTT, BP estimation, calibration, and SWV output are retained. Algorithm source/header files are unchanged.
- Display uses SPI2: PB13 SCK, PB15 MOSI, PD3 CS, PD4 DC, PD5 reset. SPI1, I2C1, I2C2 and original DRDY pins remain unchanged. BPMonitor.ioc incorporates the teammate's additive SPI2/DMA configuration. Other historical .ioc files are unchanged.
- SPI2 DMA channel 5 and IRQ setup are retained from the teammate, although the imported display driver uses blocking HAL SPI transfers.
- LCD initializes before sensor startup; live UI updates run after Measurement_Stop and batch processing, not in the acquisition loop. Last completed batch remains visible during the next acquisition. Invalid results are cleared rather than displayed as valid. Battery is unknown, not fabricated. BP values are experimental estimates, not medically validated.
- Corrected undeclared x0 in teammate's newline handling; replaced breakpoint and infinite SPI timeouts with bounded transfers and a latched LCD transfer fault (reset required to retry).
- All Core/Src C files passed host GCC syntax-only checking with STM32F303xC HAL/CMSIS headers. ARM compiler/linker and physical hardware were unavailable; target build, memory usage and actual operation remain to be verified.
- Imported project excludes old Debug binaries, embedded .git history, and obsolete nested Core.zip snapshot. Rebuild in STM32CubeIDE before flashing. Use BPMonitor.ioc if editing CubeMX settings; avoid regenerating code until changes are committed and reviewed.
