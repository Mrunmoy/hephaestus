# Hephaestus Peripheral Capability & Validation Matrix

This matrix strictly distinguishes **implemented capabilities**, **honest unsupported interfaces**, **historical Elysium physical silicon validation** (preserved from `ms-os` prior to extraction), **new Hephaestus physical validation** (live **PYNQ-Z2** `XC7Z020` silicon in M7), **emulator validation** (Renode 1.17.1 & QEMU 8.2.7), **register-level simulation & fault injection**, and **outstanding physical hardware validation**.

> **Rule:** Neither host mock tests, register simulators, nor QEMU/Renode emulation are claimed as physical silicon validation.

## Validation Legend

| Tag | Meaning |
|---|---|
| `Impl` | Full register-level driver implementation present |
| `Stub-NoSys` | Peripheral absent or intentionally unimplemented; returns explicit `k_no_sys` / `invalid` |
| `Phys-PYNQ` | Validated directly on physical **PYNQ-Z2** (`XC7Z020`) silicon with Hephaestus (`tools/run_pynq_hw.py`, `17/17 PASS` x2 warm iterations) |
| `Renode` | Verified in independent **Renode 1.17.1** register model (`tools/run_emulation.py`: Zynq `6/6`, F207 `8/8`, F407 `8/8`, H743 `8/8`) |
| `QEMU` | Verified in **QEMU 8.2.7** where the QEMU machine models the block (`xilinx-zynq-a9` `5/6`, `netduino2`/`netduinoplus2` `4/7`) |
| `Reg-Sim` | Production driver code verified on host via `sim_mmio_bus` register simulator + fault injection (`433/433` ctest across GCC/Clang/ASan+UBSan/TSan) |
| `Hist-HW` | Validated on physical board during Elysium development (`ms-os/docs/design/`) — requires Hephaestus re-validation when hardware connected |
| `Pending-HW` | Physical Hephaestus board validation pending board availability (STM32F207 / STM32F407 / STM32H743 / ZedBoard; runners ready in `tools/run_stm32_hw.py`) |

## Per-SoC Peripheral & Validation Matrix (Post-M8)

| Driver / IP | `stm32f207zgt6` | `stm32f407zgt6` | `stm32h743iit6` | `zynq7000` (PYNQ-Z2 / ZedBoard) |
|---|---|---|---|---|
| **GPIO** | `Impl` (`A..I`) · `Reg-Sim` · `Renode` (`gpio-bsrr-readback`) · `Hist-HW` · `Pending-HW` | `Impl` (`A..I`) · `Reg-Sim` · `Renode` (`gpio-bsrr-readback`) · `Hist-HW` · `Pending-HW` | `Impl` (`A..K`) · `Reg-Sim` · `Renode` (`gpio-bsrr-readback`) · `Hist-HW` · `Pending-HW` | `Impl` (MIO atomic `MASK_DATA`; EMIO configurable) · `Reg-Sim` · `Renode` (`gpio-mio`) · **`Phys-PYNQ`** (`398 us` / 1k toggles) · ZedBoard `Pending-HW` |
| **RCC / SLCR** | `Impl` (readback-safe) · `Reg-Sim` · `Renode` · `Hist-HW` · `Pending-HW` | `Impl` (readback-safe) · `Reg-Sim` · `Renode` · `Hist-HW` · `Pending-HW` | `Impl` (D1/D2/D3 + `APB4` + readback) · `Reg-Sim` · `Renode` · `Hist-HW` · `Pending-HW` | `Impl` (SLCR unlock/lock RAII) · `Reg-Sim` · `Renode` · **`Phys-PYNQ`** · ZedBoard `Pending-HW` |
| **UART / USART** | `Impl` (1-6) · `Reg-Sim` · `Renode` · `QEMU` (`netduino2`) · `Hist-HW` · `Pending-HW` | `Impl` (1-6) · `Reg-Sim` · `Renode` · `QEMU` (`netduinoplus2`) · `Hist-HW` (`5/5`) · `Pending-HW` | `Impl` (1-8; v2 CR/ISR/ICR) · `Reg-Sim` · `Renode` · `Hist-HW` · `Pending-HW` | `Impl` (Cadence 0/1; standalone `uart1-owner`) · `Reg-Sim` · `Renode` · `QEMU` (`xilinx-zynq-a9`) · **`Phys-PYNQ`** (`115200` UART0 console) |
| **SPI** | `Impl` (1-3 + DMA) · `Reg-Sim` · `Pending-HW` | `Impl` (1-3 + SPI1-3 DMA) · `Reg-Sim` · `Hist-HW` (`5/5`) · `Pending-HW` | `Stub-NoSys` (RM0433 SPI v2 parked -> returns `k_no_sys`) | `Impl` (Cadence SPI0/1 + board hooks) · `Reg-Sim` · `Hist-HW` (`4/4`, `2/2`) · **`Phys-PYNQ`** (`spi0-bus`, 9 B in `31 us`) |
| **I2C** | `Impl` (1-3; NVIC + recovery) · `Reg-Sim` · `Renode` · `QEMU` · `Pending-HW` | `Impl` (1-3; NVIC + recovery) · `Reg-Sim` · `Renode` · `QEMU` · `Hist-HW` (`8/8` + BME680) · `Pending-HW` | `Stub-NoSys` (`DRV-02` fixed -> `invalid`) · `Reg-Sim` · `Renode` (`i2c-error-contract`) | `Impl` (Cadence Master EN247 + abort; Async/Slave `unsupported`) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`i2c0-nack-recovery`) |
| **DMA / PL330** | `Impl` (DMA1/2; M2M guard) · `Reg-Sim` · `Pending-HW` | `Impl` (DMA1/2; M2M guard) · `Reg-Sim` · `Hist-HW` (`9/9`) · `Pending-HW` | `Stub-NoSys` (DMA/MDMA parked) | `Impl` (PL330 nested `DMALP` + `DMAKILL` + async IRQ) · `Reg-Sim` · **`Phys-PYNQ`** (`28.05 MB/s` 64K, `DMAKILL` recovery, 8 MiB soak `0` errs) |
| **Timer / TTC** | `Impl` (TIM2-7; ARPE latch + CNT reset) · `Reg-Sim` · `Renode` (`tim2-nvic-irq` `5/5`) · `Pending-HW` | `Impl` (TIM2-7; ARPE latch + CNT reset) · `Reg-Sim` · `Renode` (`tim2-nvic-irq` `5/5`) · `Hist-HW` · `Pending-HW` | `Impl` (TIM2-7 + TRGO; ARPE latch + CNT reset) · `Reg-Sim` · `Renode` (`tim2-nvic-irq` `5/5`) · `Hist-HW` · `Pending-HW` | `Impl` (TTC0/1 + Ch1 PWM) · `Reg-Sim` · `Renode` (`508` IRQs) · `QEMU` (`338..441` IRQs) · **`Phys-PYNQ`** (`199 IRQs`/200 ms, `2 us` jitter) |
| **`clock_us`** | `Impl` (TIM5) · `Reg-Sim` · `Renode` (`2001 us`) · `QEMU` · `Pending-HW` | `Impl` (TIM5) · `Reg-Sim` · `Renode` (`2001 us`) · `QEMU` · `Hist-HW` · `Pending-HW` | `Impl` (TIM5) · `Reg-Sim` · `Renode` (`2003 us`) · `Hist-HW` · `Pending-HW` | `Impl` (A9 Global Timer `HI-LO-HI` + 64-bit divider scaling) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`10 ms` -> `10002 us`) |
| **Watchdog** | `Impl` (IWDG bounded PVU/RVU) · `Reg-Sim` · `Pending-HW` | `Impl` (IWDG bounded PVU/RVU) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (IWDG1 bounded PVU/RVU) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (SWDT unlock/lock) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`swdt-safe`) |
| **CRC** | `Impl` · `Reg-Sim` · `Renode` (MPEG-2 golden) · `Pending-HW` | `Impl` · `Reg-Sim` · `Renode` (MPEG-2 golden) · `Hist-HW` (`5/5`) · `Pending-HW` | `Impl` (RM0433 §21 + init/poly) · `Reg-Sim` · `Renode` (MPEG-2 golden) · `Pending-HW` | `Stub-NoSys` (no HW block) |
| **RNG** | `Impl` (TRNG + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Renode` · `Pending-HW` | `Impl` (TRNG + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Renode` · `Hist-HW` (`4/4`) · `Pending-HW` | `Impl` (RM0433 §34 + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Renode` · `Pending-HW` | `Stub-NoSys` (no PS TRNG on 7000) |
| **RTC** | `Impl` (ES0182/bounds/bounded) · `Reg-Sim` · `Pending-HW` | `Impl` (ES0182/bounds/bounded) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (RM0433 §46 + `APB4`/`EXTI`) · `Reg-Sim` · `Pending-HW` | `Stub-NoSys` (no PS RTC on 7000) |
| **ADC / XADC** | `Impl` (ADC1-3) · `Reg-Sim` · `Pending-HW` | `Impl` (ADC1-3) · `Reg-Sim` · `Hist-HW` (`3/3`) · `Pending-HW` | `Stub-NoSys` | `Impl` (PS XADCIF + `DEVCFG` hook) · `Reg-Sim` · `Hist-HW` (`2/2`) · **`Phys-PYNQ`** (`51.9..52.2 C`, `1020 mV`, `1812 mV`) |
| **Flash / QSPI** | `Impl` (NOR) · `Reg-Sim` · `Renode` (`12` sectors) · `QEMU` · `Pending-HW` | `Impl` (NOR) · `Reg-Sim` · `Renode` (`12` sectors) · `QEMU` · `Hist-HW` · `Pending-HW` | `Impl` (Dual-bank 256b + D-cache inv) · `Reg-Sim` · `Renode` (`16` sectors) · `Hist-HW` · `Pending-HW` | `flash`: `Stub-NoSys`; `qspi`: `Impl` (S25FL128S/256S + SLCR hook + boot guard) · `Reg-Sim` · `Hist-HW` (`3/3`) · **`Phys-PYNQ`** (`0x012018`, `1130 KB/s` RO) |
| **SDIO / SDMMC** | `Impl` (`stm32_sdio`; ES0182 compliant) · `Reg-Sim` · `Pending-HW` | `Impl` (`stm32_sdio`; **CMD8 board limit**) · `Reg-Sim` · `Pending-HW` | `Impl` (SDMMC1+IDMA + D-cache clean/inv) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (SDHCI Poll; DMA `unsupported`) · `Reg-Sim` · `Hist-HW` · **`Phys-PYNQ`** (`sdhci_card_inserted=1`) |
| **SD-SPI** | `Impl` (SPI1; 60 MHz APB2 div256/div8) · `Reg-Sim` · `Pending-HW` | `Impl` (SPI1; 84 MHz APB2 div256/div8) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Stub-NoSys` | `Stub-NoSys` |
| **Ethernet (GEM)** | N/A | N/A | N/A | `Impl` (GEM0 + MDIO + DMA + SLCR lock) · `Reg-Sim` · `Hist-HW` (`4/4`, `20/20`) · **`Phys-PYNQ`** (RTL8211E `0x001C:0xC915`, `128/128` 1K LBL frames, `7.5 MB/s`, `0` overruns) |
| **USB Device** | `Impl` (DWC2 FS + Iris bridge) · `Reg-Sim` · `Pending-HW` | `Impl` (DWC2 FS + Iris bridge) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (USB2 OTG FS + Iris bridge) · `Reg-Sim` · `Pending-HW` | `Impl` (ChipIdea USB0/USB1; `SRCSEL`/`PFSC` safe) · `Reg-Sim` · **`Phys-PYNQ`** (ULPI probe) + ZedBoard `Pending-HW` |
| **USB Host** | `Stub-NoSys` | `Stub-NoSys` | `Impl` (USB2 OTG FS MSC) · `Reg-Sim` · `Hist-HW` (`2/2`) · `Pending-HW` | `Impl` (ChipIdea USB0 EHCI; `DRV-09` fixed) · `Reg-Sim` · `Hist-HW` · **`Phys-PYNQ`** (TI TUSB1210 `0x51040715`) |
| **GIC / IRQ / Cache / Ownership** | NVIC + `cortex_m_barrier_cache_ops` + `ownership_registry` · `Reg-Sim` · `Renode` | NVIC + `cortex_m_barrier_cache_ops` + `ownership_registry` · `Reg-Sim` · `Renode` | NVIC + `cortex_m7_dcache_ops` + `ownership_registry` · `Reg-Sim` · `Renode` | `Impl` (GICv1 w/ spurious level-SPI guard + L1 `cache_a9` + `ownership_registry`) · `Reg-Sim` · `Renode` · `QEMU` · **`Phys-PYNQ`** (`ownership-isolation`) |

## Historical Evidence Provenance (Elysium `ms-os/docs/design/`)

- **STM32F407**: `phase-01..26`, `phase-19` (SPI+DMA `5/5`), `phase-20` (ADC `3/3`), `phase-21..26` (I2C `8/8`, DMA `9/9`, RNG `4/4`, CRC `5/5`, USB device), `phase-sd-f407-protocol-split.md` (SDIO native CMD8 hardware limitation documented).
- **STM32H743**: `phase-35-stm32h743-fk743m2.md`, `phase-36` (USB2 OTG FS host MSC `2/2`), `phase-33` (SDMMC1+IDMA), `phase-41a/b` (Flash dual-bank smoke).
- **Zynq-7000 (PYNQ-Z2 & ZedBoard)**: `phase-42` (USB0 host), `phase-43` (GEM0), `phase-44b` (XADC `2/2`), `phase-45` (USB1 device), `phase-45b` (QSPI `3/3`), `phase-46*` (SPI grant `4/4`, soak `2/2`, I2C `1/1`, GEM soak `4/4` & `20/20`, PL330 DMAC).
