# Milestone M9 Design: H743 Bus/Analog, F2/F4 USB Host, SDHCI SDMA

**Status:** Implemented. At the end of M9, STM32 and ZedBoard silicon were still `Pending-HW`. M11 later recorded H743 common-suite and `bdma-m2m` / `adc-tim3-dma` results. F207, F407, and ZedBoard remain `Pending-HW`.
**Authoritative references:**
- `ST-RM0433` Rev 9: §15 (DMA), §17 (DMAMUX), §25 (ADC), §47 (I2C), §50 (SPI)
- `ST-RM0033` §28 and `ST-RM0090` §34 (OTG_FS, host and device)
- `XILINX-UG585` Ch. 13 (SD/SDIO) and App. B.29
- `XILINX-EN247`: ADMA2 4-byte burst alignment; SDHCI `SWRST` interconnect hang

## 1. What the silicon supports that was still a stub

| Block | Silicon | Previous Hephaestus state | M9 |
|---|---|---|---|
| STM32H743 SPI1-3 | New SPI IP, not the F4 register map (`RM0433` §50) | Facade returned `k_no_sys` | Polled master, software NSS, 8/16-bit |
| STM32H743 I2C1-3 | I2C v2 (`RM0433` §47) | Facade returned `invalid` | Polled master, timing, filters, reload |
| STM32H743 DMA1/2 | Same stream controller as F2/F4, request mux moved (`RM0433` §15, §17) | Facade returned `k_no_sys` | `stm32_dma_v2` + DMAMUX1 |
| STM32H743 ADC1-3 | 16/12/10/8-bit SAR (`RM0433` §25). No 6-bit encoding | Facade returned `k_no_sys` | Single-shot poll after calibration |
| STM32F207/F407 USB host | OTG_FS host is the same DWC2 core as the device | Facade returned `k_no_sys` | Bind existing `dwc2_host` |
| Zynq SDHCI SDMA | SDMA system address + transfer-mode DMA enable (`UG585` Ch. 13) | `set_transfer_mode(dma)` returned `unsupported` | Single-block SDMA. ADMA2 stays unsupported |

Left unimplemented because they are outside the current HAL id set, or because the spec forbids the combination:

- H743 SPI4-6 and I2C4 exist on the die. `hal::spi_id` / `hal::i2c_id` stop at instance 3.
- H743 SPI/I2C async, slave, and SPI DMA sequence (`RXDMAEN`/`TXDMAEN`) return `k_no_sys`.
- H743 ADC DMA and 6-bit resolution return `k_no_sys`.
- H743 MDMA is a different controller and is not this DMA driver.
- Zynq ADMA2 stays unsupported (`EN247` alignment plus the `SWRST` hang).
- Zynq has no CRC, RNG, RTC, or internal flash block. Those stubs stay.

## 2. Register contracts

### 2.1 DMA + DMAMUX (`stm32_dma_v2`)

- H743 descriptor: DMA1 `0x40020000`, DMA2 `0x40020400`, DMAMUX1 `0x40020800`, `dma1_m2m = true`.
- `SxCR[31:25]` stay zero. `DMAMUX1_CxCR.DMAREQ_ID` is bits [6:0] at `0x000 + 4*channel`. Channels 0-7 are DMA1 streams 0-7; 8-15 are DMA2 streams 0-7.
- A peripheral direction with `dmamux_request == 0` is rejected. Zero means no request (`RM0433` §17.6.1).
- DMA2 init also enables the DMA1 clock. `RCC_AHB1ENR.DMA1EN` clocks DMA1 and DMAMUX1 together.
- F2/F4 keep channel select in `SxCR` and still reject DMA1 memory-to-memory.
- Published request ids used by callers: SPI1_RX 37, SPI1_TX 38, I2C1_RX 33, I2C1_TX 34, ADC1 9, ADC3 115. The driver does not start a peripheral DMA sequence by itself.

### 2.2 SPI (`stm32_spi_h7`)

- Instances: SPI1 `0x40013000`, SPI2 `0x40003800`, SPI3 `0x40003C00`.
- Program `CFG1`/`CFG2`/`CR1.SSI` only while `SPE` is clear. `CFG1.DSIZE` 7 is 8-bit and 15 is 16-bit. `CFG1.MBR` uses the existing `spi_baud_prescaler` encoding. `CFG2` carries `MASTER`, `SSM`, `CPHA`, `CPOL`, `LSBFRST`.
- A master transfer writes `CR2.TSIZE`, sets `SPE`, then `CSTART`, and polls `SR.TXP` / `SR.RXP` / `SR.EOT`. `IFCR` clears `EOT`.
- Hardware NSS returns `k_no_sys`. `transfer_async` fires the callback with an invalid status and returns `k_no_sys`. `transfer_dma` returns `k_no_sys`.

### 2.3 I2C (`stm32_i2c_v2`)

- Instances: I2C1 `0x40005400`, I2C2 `0x40005800`, I2C3 `0x40005C00`.
- `TIMINGR` follows §47.4.10: `tSCLL = (SCLL+1)*(PRESC+1)*tI2CCLK` and the same for `SCLH`. The programmed rate is required to be at or below the requested 100 kHz or 400 kHz.
- `CR1.DNF` and `CR1.ANFOFF` are programmed while `PE` is clear. Digital filter coefficients above 15 are rejected.
- Transfers use `CR2.NBYTES` chunks of at most 255, `RELOAD` on intermediate chunks, and `AUTOEND` on the last chunk of the last direction. A write-then-read waits for `TC` and issues a repeated `START`.
- `NACKF`, `ARLO`, `BERR`, and `OVR` map to the existing `i2c_error` values. Async returns `k_no_sys` and invokes the callback with `invalid`. Slave entry points stay empty at the HAL facade.

### 2.4 ADC (`stm32_adc_h7`)

- ADC1 `0x40022000`, ADC2 `0x40022100`, shared common `0x40022300`. ADC3 `0x58026000`, common `0x58026300`.
- Bring-up follows §25.4.6: clear `DEEPPWD`, set `ADVREGEN`, wait 10 us, run `ADCAL` until the hardware clears it, select synchronous `CKMODE` HCLK/2, then `ADEN` until `ADRDY`. `BOOST` is set because HCLK/2 on this part is above 20 MHz.
- `CFGR.RES` uses the revision-Y encoding (16/12/10/8). `bits6` returns `k_no_sys`.
- A conversion programs `PCSEL`, `SMPR1`/`SMPR2`, and `SQR1`, then polls `EOC`. `OVR` returns `k_io` and does not write `*out_value`.
- `dma_init` / `dma_start` / `dma_stop` return `k_no_sys`. `DMNGT` stays at data-register-only.

### 2.5 F2/F4 USB host

- `k_stm32f207_usb_fs_host_desc` and `k_stm32f407_usb_fs_host_desc`: base `0x50000000`, TRDT 9, HFIR 48000, `vbus_model::f2_f4_vbusasen`.
- Facades call the existing `dwc2_host`. Board hooks enable the USB FS clock and PA11/PA12 AF10, matching the device adapter.
- Descriptor parse that is not MSC still returns `k_no_sys` inside `dwc2_host`. That is a class-driver limit, not a missing controller.

### 2.6 Zynq SDHCI SDMA

- `set_transfer_mode(dma)` now succeeds and `transfer_mode()` reports it. Poll remains the default.
- `read_block_sdma` / `write_block_sdma` take the buffer before the command, which the split `begin_*` / `complete_*` API cannot do.
- One 512-byte block, CMD17 or CMD24. SDMA system address at offset `0x00`. Host control DMA select is `00`. Block-size bits [14:12] are 7 (512 KiB boundary) so a 512-byte block does not cross it.
- The buffer must be 4-byte aligned (`EN247`). Cache clean (write) or invalidate (read) runs when the environment allows privileged cache ops.
- The path does not call `soft_reset_all`.
- `sdio_hw_idma_read_block` / `sdio_hw_idma_write_block` call this path. ADMA2 is not implemented.

## 3. Validation tiers

| Evidence | What it shows | What it does not show |
|---|---|---|
| `Reg-Sim` | Register programming, honest `k_no_sys`, NACK, overrun, alignment, and a 2-second SPI soak | Pin timing, analog accuracy, or a real DMA handshake |
| ARM cross-compile | The H743/F2/F4/Zynq facades and IRQ symbols link | Silicon behavior |
| `Phys-PYNQ` | Only cases whose UART log is captured on the PYNQ-Z2 | H743 drivers, F2/F4 USB host, or ZedBoard |
| `Pending-HW` | STM32F207, STM32F407, STM32H743, and ZedBoard are not claimed | Historical Elysium logs remain `Hist-HW` |

## 4. Soak and footprint

- Host: `SpiDriverTest.Stm32h7TenThousandFrameStress` (10 000 frames) and `SpiDriverTest.Stm32h7TwoSecondRegisterSimSoak` (passed in 2037 ms, floor 1.5 s and 10 000 frames).
- PYNQ-Z2 `soak-long` on 6 Dec 2026: 16773 mixed DMA/GPIO/watchdog operations in 5000096 us, 4996 TTC IRQs, 0 errors (`MSOS_CASE soak-long PASS`). The short `soak-mixed` case stayed (296218 us, 0 errors). Suite result `18/18 PASS` on `/dev/ttyUSB1`.
- SDHCI SDMA was not part of that physical suite. `sdhci-ro` still passed with the card inserted, which exercises the poll path only.
- Debug (`-g`, unoptimized) `.text` / `.data` / `.bss` from `arm-none-eabi-size` on the cross objects:

| Object | text | data | bss |
|---|---:|---:|---:|
| `stm32_spi_h7.cpp.obj` | 1291 | 0 | 0 |
| `stm32_i2c_v2.cpp.obj` | 1792 | 0 | 0 |
| `stm32_adc_h7.cpp.obj` | 1024 | 0 | 0 |
| `stm32_dma_v2.cpp.obj` | 2698 | 0 | 0 |
| `stm32f407zgt6/usb_host.cpp.obj` | 530 | 8 | 100 |
| `stm32f207zgt6/usb_host.cpp.obj` | 530 | 8 | 100 |
| `zynq_sdhci.cpp.obj` | 5352 | 0 | 0 |

The USB host `.data`/`.bss` is the facade's static `dwc2_host` object, not a heap. The portable driver objects have no `.data` or `.bss`. These are not MinSizeRel archive totals.
