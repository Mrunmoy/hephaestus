# Hephaestus Peripheral Capability & Validation Matrix

This matrix strictly distinguishes **implemented capabilities**, **honest unsupported interfaces**, **historical Elysium physical silicon validation** (preserved from `ms-os` prior to extraction), **new Hephaestus physical validation** (live **PYNQ-Z2** `XC7Z020` silicon in M7), **emulator validation** (Renode 1.17.1 & QEMU 8.2.7), **register-level simulation & fault injection**, and **outstanding physical hardware validation**.

> **Rule:** Neither host mock tests, register simulators, nor QEMU/Renode emulation are claimed as physical silicon validation.

## Validation Legend

| Tag | Meaning |
|---|---|
| `Impl` | Full register-level driver implementation present |
| `Stub-NoSys` | Peripheral absent or intentionally unimplemented; returns explicit `k_no_sys` / `invalid` |
| `Phys-PYNQ` | Validated directly on physical **PYNQ-Z2** (`XC7Z020`) silicon with Hephaestus (`tools/run_pynq_hw.py`). Recorded regression `18/18 PASS` in 10.93 s, a 120 s endurance image, and the corrected eight-hour pass in `docs/evidence/pynq-soak-ab7f75e-8h/` |
| `Phys-HW` | Validated on physical STM32H743. The earlier common suite was `7/7` (RNG skipped) and the silicon image was `2/2`. The SDMMC multi-block IDMA endurance is `docs/evidence/h743-sdmmc-8h/` |
| `Renode` | Verified in independent **Renode 1.17.1** register model (`tools/run_emulation.py`: Zynq `6/6`, F207 `8/8`, F407 `8/8`, H743 `8/8`) |
| `QEMU` | Verified in **QEMU 8.2.7** where the QEMU machine models the block (`xilinx-zynq-a9` `5/6`, `netduino2`/`netduinoplus2` `4/7`) |
| `Reg-Sim` | Production driver code verified on host via `sim_mmio_bus` register simulator + fault injection (485 host tests on GCC Debug, GCC MinSizeRel, Clang, ASan+UBSan, and TSan) |
| `Hist-HW` | Validated on physical board during Elysium development (`ms-os/docs/design/`) — requires Hephaestus re-validation when hardware connected |
| `Pending-HW` | Physical Hephaestus board validation still outstanding (STM32F207, STM32F407, ZedBoard, and the H743 paths that this session did not exercise) |

## Per-SoC Peripheral & Validation Matrix (Post-M11)

| Driver / IP | `stm32f207zgt6` | `stm32f407zgt6` | `stm32h743iit6` | `zynq7000` (PYNQ-Z2 / ZedBoard) |
|---|---|---|---|---|
| **GPIO** | `Impl` (`A..I`) · `Reg-Sim` · `Renode` (`gpio-bsrr-readback`) · `Hist-HW` · `Pending-HW` | `Impl` (`A..I`) · `Reg-Sim` · `Renode` (`gpio-bsrr-readback`) · `Hist-HW` · `Pending-HW` | `Impl` (`A..K`) · `Reg-Sim` · `Renode` (`gpio-bsrr-readback`) · `Hist-HW` · **`Phys-HW`** (`gpio-bsrr-readback`) | `Impl` (MIO atomic `MASK_DATA`; EMIO configurable) · `Reg-Sim` · `Renode` (`gpio-mio`) · **`Phys-PYNQ`** (`398 us` / 1k toggles) · ZedBoard `Pending-HW` |
| **RCC / SLCR** | `Impl` (readback-safe) · `Reg-Sim` · `Renode` · `Hist-HW` · `Pending-HW` | `Impl` (readback-safe) · `Reg-Sim` · `Renode` · `Hist-HW` · `Pending-HW` | `Impl` (D1/D2/D3 + `APB4` + readback) · `Reg-Sim` · `Renode` · `Hist-HW` · `Pending-HW` | `Impl` (SLCR unlock/lock RAII) · `Reg-Sim` · `Renode` · **`Phys-PYNQ`** · ZedBoard `Pending-HW` |
| **UART / USART** | `Impl` (1-6) · `Reg-Sim` · `Renode` · `QEMU` (`netduino2`) · `Hist-HW` · `Pending-HW` | `Impl` (1-6) · `Reg-Sim` · `Renode` · `QEMU` (`netduinoplus2`) · `Hist-HW` (`5/5`) · `Pending-HW` | `Impl` (1-8; v2 CR/ISR/ICR) · `Reg-Sim` · `Renode` · `Hist-HW` · **`Phys-HW`** (`usart1-console`) | `Impl` (Cadence 0/1; standalone `uart1-owner`) · `Reg-Sim` · `Renode` · `QEMU` (`xilinx-zynq-a9`) · **`Phys-PYNQ`** (`115200` UART0 console) |
| **SPI** | `Impl` (1-3 + DMA) · `Reg-Sim` · `Pending-HW`. `spi4`..`spi6` return `k_invalid`. `bdma_copy` is `k_no_sys` | `Impl` (1-3 + SPI1-3 DMA) · `Reg-Sim` · `Hist-HW` (`5/5`) · `Pending-HW`. `spi4`..`spi6` return `k_invalid`. `bdma_copy` is `k_no_sys` | `Impl` (SPI1-6, `RM0433` §50: polled, IRQ async, slave RX, hardware NSS, SPI1-5 DMA via DMAMUX1, SPI6 DMA via independent BDMA/DMAMUX2) · `Reg-Sim` · `Pending-HW` (no SPI pin loopback) | `Impl` (Cadence SPI0/1 + board hooks) · `Reg-Sim` · `Hist-HW` (`4/4`, `2/2`) · **`Phys-PYNQ`** (`spi0-bus`, 9 B in `31 us`). `bdma_copy` is `k_no_sys` |
| **I2C** | `Impl` (1-3; NVIC + recovery) · `Reg-Sim` · `Renode` · `QEMU` · `Pending-HW`. `i2c4` returns `k_invalid` | `Impl` (1-3; NVIC + recovery) · `Reg-Sim` · `Renode` · `QEMU` · `Hist-HW` (`8/8` + BME680) · `Pending-HW`. `i2c4` returns `k_invalid` | `Impl` (I2C1-4, `RM0433` §47: polled, IRQ async, 32-byte slave, I2C4 `transfer_bdma`) · `Reg-Sim` (I2C4 DMA) · **`Phys-HW`** (`i2c-error-contract`) · `Pending-HW` (no I2C4 pin loopback) | `Impl` (Cadence Master EN247 + abort; Async/Slave `unsupported`) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`i2c0-nack-recovery`) |
| **DMA / PL330** | `Impl` (DMA1/2; M2M guard) · `Reg-Sim` · `Pending-HW`. `bdma_copy` is `k_no_sys` | `Impl` (DMA1/2; M2M guard) · `Reg-Sim` · `Hist-HW` (`9/9`) · `Pending-HW`. `bdma_copy` is `k_no_sys` | `Impl` (DMA1/2 + DMAMUX1, independent MDMA software block copy, independent BDMA + DMAMUX2). BDMA masters D3 SRAM only; AXI SRAM `0x24000000` is `k_invalid`. MDMA linked-list mode is not offered · `Reg-Sim` · **`Phys-HW`** (`bdma-m2m`, SRAM4 `0x38000000`, `dst0=0xA0`) | `Impl` (PL330 nested `DMALP` + `DMAKILL` + async IRQ) · `Reg-Sim` · **`Phys-PYNQ`** (`28.05 MB/s` 64K, `DMAKILL` recovery, 120 s stress `0` errs). `bdma_copy` is `k_no_sys` |
| **Timer / TTC** | `Impl` (TIM2-7; ARPE latch + CNT reset) · `Reg-Sim` · `Renode` (`tim2-nvic-irq` `5/5`) · `Pending-HW` | `Impl` (TIM2-7; ARPE latch + CNT reset) · `Reg-Sim` · `Renode` (`tim2-nvic-irq` `5/5`) · `Hist-HW` · `Pending-HW` | `Impl` (TIM2-7 + TRGO; ARPE latch + CNT reset) · `Reg-Sim` · `Renode` (`tim2-nvic-irq` `5/5`) · `Hist-HW` · **`Phys-HW`** (`tim2-nvic-irq` 5 IRQs; TIM3 TRGO drives `adc-tim3-dma`) | `Impl` (TTC0/1 + Ch1 PWM; interval 846, prescaler /128, 999.237 Hz) · `Reg-Sim` · `Renode` (`508` IRQs) · `QEMU` (`338..441` IRQs) · **`Phys-PYNQ`** (`199 IRQs`/200 ms; 120 s window `119955` vs `119954` expected) |
| **`clock_us`** | `Impl` (TIM5) · `Reg-Sim` · `Renode` (`2001 us`) · `QEMU` · `Pending-HW` | `Impl` (TIM5) · `Reg-Sim` · `Renode` (`2001 us`) · `QEMU` · `Hist-HW` · `Pending-HW` | `Impl` (TIM5) · `Reg-Sim` · `Renode` (`2003 us`) · `Hist-HW` · **`Phys-HW`** (`2 ms` wait measured `2012 us`) | `Impl` (A9 Global Timer `HI-LO-HI` + 64-bit divider scaling) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`10 ms` -> `10002 us`) |
| **Watchdog** | `Impl` (IWDG bounded PVU/RVU) · `Reg-Sim` · `Pending-HW` | `Impl` (IWDG bounded PVU/RVU) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (IWDG1 bounded PVU/RVU) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (SWDT unlock/lock) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`swdt-safe`) |
| **CRC** | `Impl` · `Reg-Sim` · `Renode` (MPEG-2 golden) · `Pending-HW` | `Impl` · `Reg-Sim` · `Renode` (MPEG-2 golden) · `Hist-HW` (`5/5`) · `Pending-HW` | `Impl` (RM0433 §21 + init/poly) · `Reg-Sim` · `Renode` (MPEG-2 golden) · **`Phys-HW`** (`crc-mpeg2-golden`) | `Stub-NoSys` (no HW block) |
| **RNG** | `Impl` (TRNG + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Renode` · `Pending-HW` | `Impl` (TRNG + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Renode` · `Hist-HW` (`4/4`) · `Pending-HW` | `Impl` (RM0433 §34 + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Renode` · `Pending-HW` (this board's suite skipped `rng_init`) | `Stub-NoSys` (no PS TRNG on 7000) |
| **RTC** | `Impl` (ES0182/bounds/bounded) · `Reg-Sim` · `Pending-HW` | `Impl` (ES0182/bounds/bounded) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (RM0433 §46 + `APB4`/`EXTI`) · `Reg-Sim` · `Pending-HW` | `Stub-NoSys` (no PS RTC on 7000) |
| **ADC / XADC** | `Impl` (ADC1-3) · `Reg-Sim` · `Pending-HW` | `Impl` (ADC1-3) · `Reg-Sim` · `Hist-HW` (`3/3`) · `Pending-HW` | `Impl` (ADC1-3 single-shot, continuous, DMNGT DMA, and timer-triggered circular DMA for TIM2/3/4 TRGO and TIM4 CC4, `RM0433` §25.6.4 Table 212). 6-bit and TIM5 CC1 return `k_no_sys`; edge `none` returns `k_invalid`. ADC3 timer and one-shot DMA use DMA2 and DMAMUX1 request 115 (`RM0433` Table 103 and Table 124). DMAMUX2 request 17 is the BDMA alternate and is not armed here because that path is 8-bit and not circular · `Reg-Sim` · **`Phys-HW`** (`adc-tim3-dma` flags `12`, sample0 `482`; ADC3 VREFINT DMA `1450..1456`) | `Impl` (PS XADCIF + `DEVCFG` hook) · `Reg-Sim` · `Hist-HW` (`2/2`) · **`Phys-PYNQ`** (`51.9..52.2 C`, `1020 mV`, `1812 mV`) |
| **Flash / QSPI** | `Impl` (NOR) · `Reg-Sim` · `Renode` (`12` sectors) · `QEMU` · `Pending-HW` | `Impl` (NOR) · `Reg-Sim` · `Renode` (`12` sectors) · `QEMU` · `Hist-HW` · `Pending-HW` | `Impl` (Dual-bank 256b + D-cache inv) · `Reg-Sim` · `Renode` (`16` sectors) · `Hist-HW` · **`Phys-HW`** (`flash-ro-contract`, 16 sectors) | `flash`: `Stub-NoSys`; `qspi`: `Impl` (S25FL128S/256S + SLCR hook + boot guard) · `Reg-Sim` · `Hist-HW` (`3/3`) · **`Phys-PYNQ`** (`0x012018`, `1130 KB/s` RO) |
| **SDIO / SDMMC** | `Impl` (`stm32_sdio`; ES0182 compliant) · `Reg-Sim` · `Pending-HW` | `Impl` (`stm32_sdio`; **CMD8 board limit**) · `Reg-Sim` · `Pending-HW` | `Impl` (SDMMC1 multi-block IDMA and polled CMD25, D-cache clean/inv) · `Reg-Sim` · `Hist-HW` · **`Phys-HW`** (eight-hour IDMA endurance, `docs/evidence/h743-sdmmc-8h/`) | `Impl` (SDHCI poll + single- and multi-block SDMA, CMD12 on error; ADMA2 `unsupported`; SDMA buffer must own its cache lines, 32 bytes on Cortex-A9, in addition to the 4-byte controller alignment) · `Reg-Sim` · `Hist-HW` · **`Phys-PYNQ`** (`sdhci-ro` poll, plus read-only CMD18 of 2 blocks, `status=0`, first byte `250`) |
| **SD-SPI** | `Impl` (SPI1; 60 MHz APB2 div256/div8) · `Reg-Sim` · `Pending-HW` | `Impl` (SPI1; 84 MHz APB2 div256/div8) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Stub-NoSys` | `Stub-NoSys` |
| **Ethernet (GEM)** | N/A | N/A | N/A | `Impl` (GEM0 + MDIO + DMA + SLCR lock + local loopback) · `Reg-Sim` · `Hist-HW` (`4/4`, `20/20`) · **`Phys-PYNQ`** (RTL8211E `0x001C:0xC915`, `128/128` 1K LBL frames, `7.5 MB/s`, `0` overruns; 120 s endurance `480/480` frames) |
| **USB Device** | `Impl` (DWC2 FS + protocol bridge) · `Reg-Sim` · `Pending-HW` | `Impl` (DWC2 FS + protocol bridge) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (USB2 OTG FS + protocol bridge) · `Reg-Sim` · `Pending-HW` | `Impl` (ChipIdea USB0/USB1; `SRCSEL`/`PFSC` safe) · `Reg-Sim` · **`Phys-PYNQ`** (ULPI probe) + ZedBoard `Pending-HW` |
| **USB Host** | `Impl` (DWC2 FS host facade, `0x50000000`, `f2_f4_vbusasen`; `configure_bulk_pipe` owns the data pipe; `enumerate_device` has no class parse) · `Pending-HW` | `Impl` (DWC2 FS host facade, `0x50000000`, `f2_f4_vbusasen`; `configure_bulk_pipe` owns the data pipe; `enumerate_device` has no class parse) · `Pending-HW` | `Impl` (USB2 OTG FS; `configure_bulk_pipe` owns the data pipe; `enumerate_device` has no class parse; `enumerate_msc` is a legacy helper that programs the same pipe) · `Reg-Sim` · `Hist-HW` (`2/2`) · `Pending-HW` | `Impl` (ChipIdea USB0 EHCI; `configure_bulk_pipe` owns the data pipe; legacy MSC programs the same pipe) · `Reg-Sim` · `Hist-HW` · **`Phys-PYNQ`** (TI TUSB1210 `0x51040715`) |
| **GIC / IRQ / Cache / Ownership** | NVIC + `cortex_m_barrier_cache_ops` + `ownership_registry` · `Reg-Sim` · `Renode` | NVIC + `cortex_m_barrier_cache_ops` + `ownership_registry` · `Reg-Sim` · `Renode` | NVIC + `cortex_m7_dcache_ops` + `ownership_registry` · `Reg-Sim` · `Renode` | `Impl` (GICv1 w/ spurious level-SPI guard + L1 `cache_a9` + `ownership_registry`) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`ownership-isolation`) |

## STM32F746 (NUCLEO-F746ZG)

The F746 port has its own inventory with PASS / FAIL / NOT APPLICABLE / NOT PRESENT / FIXTURE REQUIRED / BLOCKED / NOT RUN states in `docs/design/stm32f746-port.md`. The logs are in `docs/evidence/f746-nucleo/`.

On hardware, PASS:
- System: sysinfo, the 216 MHz clock tree, caches, GPIO, EXTI, DMA2 with the D-cache on.
- Analog and timers: DAC1 to ADC1, TIM3 PWM, TIM5 LSI capture.
- Communication:
  - bxCAN1/2 in silent loopback.
  - USART6 RS-485 DE timing.
  - SPI3 master pads and DMA receive.
  - I2C1 NACK on an empty bus.
  - Ethernet ARP/ICMP/UDP with a DTCM and a SRAM1 arena.
  - Charon v0.2.0 ARP/ICMP/UDP/TCP over the installed package.
- Other: CRC, RNG, IWDG/WWDG resets, flash sector program/erase, RTC on LSE.

FIXTURE REQUIRED: USB OTG FS, Iris, a CAN bus, RS-485 traffic, SPI and I2C with a device.
NOT PRESENT on the Nucleo: SDMMC, OTG HS, FMC, QSPI, DCMI, SAI.

## H743 SDMMC multi-block IDMA

The production driver is `ac3ecda`. The eight-hour image is `eb587d3` (hardware-test harness only on top of that driver). UART log: `docs/evidence/h743-sdmmc-8h/uart.log`, SHA-256 `02188f8344b23312d8a7878dc4a8123e4667bfd555a4dd5f3c86b067972853bf`.

The functional cases passed 6/6, including polled CMD25 and IDMA guard, interop, and error-abort recovery. At 64 sectors the printed rates were 5.20 MiB/s read and 4.00 MiB/s write after IDMA, against 1.82 MiB/s and 0.35 MiB/s on the single-block path. The endurance line at 28800 s is `ops=1428828`, `idma_xfers=1428859`, `fallbacks=0`, `injected_errs=47`, `recovered_errs=47`, `unexpected_errs=0`, `integrity_violations=0`, `sentinel_violations=0`, verdict PASS. That log is the silicon record for this driver. It is not evidence for F207, F407, or ZedBoard SD.

## M11 evidence and the later eight-hour result

- H743 timer ADC uses RM0433 Table 212. TIM3 TRGO is EXTSEL 4. An earlier silicon image reported `adc-tim3-dma` flags `5` (half and complete) and sample0 `485`. The current image reports flags `12` (half and full while the stream is enabled) and sample0 `482`. Calibration writes ADC common CCR CKMODE before ADCAL. ADC3 VREFINT is VINP[19] (RM0433 Table 209). With VREFEN set, a polled read was `1463` and a four-sample DMA transfer was `1450`, `1452`, `1454`, `1456`.
- BDMA is a separate controller at `0x58025400` with DMAMUX2 at `0x58025800`. DIR=1 makes CM0AR the source and CPAR the destination. The master reaches SRAM4 `0x38000000` and backup SRAM; AXI SRAM `0x24000000` is rejected before the bus. Silicon `bdma-m2m` returned `0` and `dst0=160`. SPI6 and I2C4 peripheral DMA are register-simulated; those pins are not looped back.
- USB bulk transfers read `configure_bulk_pipe` state. `enumerate_msc` still parses a legacy MSC snapshot and programs that same pipe. Iris is not linked.
- The earlier 599921 versus 600000 TTC count is the interval-mode period of 847 prescaled clocks (999.237 Hz) plus IRQs counted before the timed window. The 120 s image zeros the counter at the window start and expects `elapsed_us * 846354 / 847 / 1000000`. It observed 119955 against 119954.
- The same 120 s image sent 480 local-loopback GEM frames with 0 frame errors and read 2 SDMA blocks (`status=0`, first byte 250). No erase and no write.
- The first eight-hour PYNQ soak failed its wrapped TTC expect. That log stays FAIL (`docs/evidence/pynq-soak-579225c-8h/`). The corrected image passed: 28788704 IRQs against 28788698, elapsed 28814.03 s (`docs/evidence/pynq-soak-ab7f75e-8h/`). That pass is evidence for the image that produced the log, not for every later commit. The development commit ids used in those folder names are not ancestors of published `main`.
- A DMA error is quiesced only when the engine was observed idle (`k_io`, `k_timed_out`). `k_device_owned` keeps the buffer leased until `release_stream`, `release`, `release_buffer`, or BDMA `stop` returns `k_ok`. Circular `k_dma_flag_half` and `k_dma_flag_full` publish one half while `EN` stays 1. SDHCI SDMA checks DAT Line Active and the 512 KB boundary (SD Host Controller Spec v3.00 §2.2.9 and §2.2.19). H7 IDMA checks `SDMMC_STA.DPSMACT` (RM0433 bit 12). GEM shutdown leaves a TX descriptor alone until bit 31 is set (UG585 §16.3.2).

## Historical evidence provenance

These counts come from earlier Elysium work. The phase documents are not in this repository. They are not Hephaestus on-target passes.

- **STM32F407**: `phase-01..26`, `phase-19` (SPI+DMA `5/5`), `phase-20` (ADC `3/3`), `phase-21..26` (I2C `8/8`, DMA `9/9`, RNG `4/4`, CRC `5/5`, USB device), `phase-sd-f407-protocol-split.md` (SDIO native CMD8 hardware limitation documented).
- **STM32H743**: `phase-35-stm32h743-fk743m2.md`, `phase-36` (USB2 OTG FS host MSC `2/2`), `phase-33` (SDMMC1+IDMA), `phase-41a/b` (Flash dual-bank smoke).
- **Zynq-7000 (PYNQ-Z2 & ZedBoard)**: `phase-42` (USB0 host), `phase-43` (GEM0), `phase-44b` (XADC `2/2`), `phase-45` (USB1 device), `phase-45b` (QSPI `3/3`), `phase-46*` (SPI grant `4/4`, soak `2/2`, I2C `1/1`, GEM soak `4/4` & `20/20`, PL330 DMAC).
