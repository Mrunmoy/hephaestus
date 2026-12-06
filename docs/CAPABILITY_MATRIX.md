# Hephaestus Peripheral Capability & Validation Matrix

This matrix strictly distinguishes **implemented capabilities**, **honest unsupported interfaces**, **historical Elysium physical silicon validation** (preserved from `ms-os` prior to extraction), **new Hephaestus physical validation** (PYNQ-Z2 in this mission), **emulator validation** (QEMU / Renode), **register-level simulation & fault injection**, and **outstanding physical hardware validation**.

> **Rule:** Neither host mock tests, register simulators, nor QEMU/Renode emulation are claimed as physical silicon validation.

## Validation Legend

| Tag | Meaning |
|---|---|
| `Impl` | Full register-level driver implementation present |
| `Stub-NoSys` | Peripheral absent or intentionally unimplemented; returns explicit `k_no_sys` / `unsupported` |
| `Hist-HW` | Validated on physical board during Elysium development (`ms-os/docs/design/`) — requires Hephaestus re-validation when hardware connected |
| `Phys-PYNQ` | Validated on physical **PYNQ-Z2** hardware directly with Hephaestus firmware (updated during M7) |
| `Pending-HW` | Physical validation pending board availability (STM32F207 / STM32F407 / STM32H743 / ZedBoard) |
| `Reg-Sim` | Production driver code verified on host via register-level simulator + fault injection (updated M2..M6) |
| `QEMU` / `Renode` | Verified in independent QEMU / Renode silicon emulation (updated M7) |

## Per-SoC Peripheral Matrix (Baseline M0 -> Target M8)

| Driver / IP | `stm32f207zgt6` | `stm32f407zgt6` | `stm32h743iit6` | `zynq7000` (PYNQ-Z2 / ZedBoard) |
|---|---|---|---|---|
| **GPIO** | `Impl` (`A..I`) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (`A..I`) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (`A..K`) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (MIO atomic `MASK_DATA`; EMIO configurable) · `Reg-Sim` · `Hist-HW` (`1/1`) · Target: `Phys-PYNQ` |
| **RCC / SLCR** | `Impl` (readback-safe) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (readback-safe) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (D1/D2/D3 + `APB4` + readback) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (SLCR unlock/lock) · `Reg-Sim` · `Hist-HW` · Target: `Phys-PYNQ` |
| **UART / USART** | `Impl` (1-6) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (1-6) · `Reg-Sim` · `Hist-HW` (`5/5`) · `Pending-HW` | `Impl` (1-8; v2 CR/ISR/ICR) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (Cadence 0/1; standalone `uart1-owner`) · `Reg-Sim` · `Hist-HW` (`2/2`+`4/4`) · Target: `Phys-PYNQ` + `QEMU` |
| **SPI** | `Impl` (1-3 + DMA) · `Reg-Sim` · `Pending-HW` | `Impl` (1-3 + SPI1-3 DMA) · `Reg-Sim` · `Hist-HW` (`5/5`) · `Pending-HW` | `Stub-NoSys` (RM0433 SPI v2 parked) | `Impl` (Cadence SPI0/1 + hooks) · `Reg-Sim` · `Hist-HW` (`4/4`, `2/2`) · Target: `Phys-PYNQ` |
| **I2C** | `Impl` (1-3; NVIC + recovery) · `Reg-Sim` · `Pending-HW` | `Impl` (1-3; NVIC + recovery) · `Reg-Sim` · `Hist-HW` (`8/8` + BME680) · `Pending-HW` | `Stub-NoSys` (honest `invalid` — `DRV-02` fixed) | `Impl` (Cadence Master EN247 + abort; Async/Slave `Unsupported`) · `Reg-Sim` · `Hist-HW` (`1/1`) · Target: `Phys-PYNQ` |
| **DMA / PL330** | `Impl` (DMA1/2; M2M guard) · `Reg-Sim` · `Pending-HW` | `Impl` (DMA1/2; M2M guard) · `Reg-Sim` · `Hist-HW` (`9/9`) · `Pending-HW` | `Stub-NoSys` (DMA/MDMA parked) | `Impl` (PL330 M2M nested `DMALP` + `DMAKILL` + async IRQ — `DRV-01` fixed) · `Reg-Sim` · `Hist-HW` · Target: `Phys-PYNQ` |
| **Timer / TTC** | `Impl` (TIM2-7) · `Reg-Sim` · `Pending-HW` | `Impl` (TIM2-7) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (TIM2-7 + TRGO) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (TTC0/1 + Ch1 PWM) · `Reg-Sim` · `Hist-HW` · Target: `Phys-PYNQ` + `QEMU` |
| **`clock_us`** | `Impl` (TIM5) · `Pending-HW` | `Impl` (TIM5) · `Hist-HW` · `Pending-HW` | `Impl` (TIM5) · `Hist-HW` · `Pending-HW` | `Impl` (A9 Global Timer atomic `HI-LO-HI`) · `Reg-Sim` · `Hist-HW` · Target: `Phys-PYNQ` + `QEMU` |
| **Watchdog** | `Impl` (IWDG bounded PVU/RVU) · `Reg-Sim` · `Pending-HW` | `Impl` (IWDG bounded PVU/RVU) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (IWDG1 bounded PVU/RVU) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (SWDT unlock/lock) · `Reg-Sim` · `Hist-HW` · Target: `Phys-PYNQ` |
| **CRC** | `Impl` · `Reg-Sim` · `Pending-HW` | `Impl` · `Reg-Sim` · `Hist-HW` (`5/5`) · `Pending-HW` | `Impl` (RM0433 §21 + init/poly) · `Reg-Sim` · `Pending-HW` | `Stub-NoSys` (no HW block) |
| **RNG** | `Impl` (TRNG + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Pending-HW` | `Impl` (TRNG + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Hist-HW` (`4/4`) · `Pending-HW` | `Impl` (RM0433 §34 + `SEIS`/`CEIS` recovery) · `Reg-Sim` · `Pending-HW` | `Stub-NoSys` (no PS TRNG on 7000) |
| **RTC** | `Impl` (ES0182/bounds/bounded) · `Reg-Sim` · `Pending-HW` | `Impl` (ES0182/bounds/bounded) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (RM0433 §46 + `APB4`/`EXTI`) · `Reg-Sim` · `Pending-HW` | `Stub-NoSys` (no PS RTC on 7000) |
| **ADC / XADC** | `Impl` (ADC1-3) · `Reg-Sim` · `Pending-HW` | `Impl` (ADC1-3) · `Reg-Sim` · `Hist-HW` (`3/3`) · `Pending-HW` | `Stub-NoSys` | `Impl` (PS XADCIF + `DEVCFG` hook) · `Reg-Sim` · `Hist-HW` (`2/2`) · Target: `Phys-PYNQ` |
| **Flash / QSPI** | `Impl` (NOR) · `Reg-Sim` · `Pending-HW` | `Impl` (NOR) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (Dual-bank 256b + D-cache invalidation) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `flash`: `Stub-NoSys`; `qspi`: `Impl` (S25FL128S/256S + SLCR hook + boot guard) · `Reg-Sim` · `Hist-HW` (`3/3`) · Target: `Phys-PYNQ` (RO ID/read check) |
| **SDIO / SDMMC** | `Impl` (`stm32_sdio`; ES0182 compliant) · `Reg-Sim` · `Pending-HW` | `Impl` (`stm32_sdio`; **CMD8 board limit**) · `Reg-Sim` · `Pending-HW` | `Impl` (SDMMC1+IDMA + D-cache clean/inv) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (SDHCI Poll; DMA `Unsupported`) · `Reg-Sim` · `Hist-HW` · Target: `Phys-PYNQ` + `QEMU` |
| **SD-SPI** | `Impl` (SPI1; 60 MHz APB2 div256/div8) · `Reg-Sim` · `Pending-HW` | `Impl` (SPI1; 84 MHz APB2 div256/div8) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Stub-NoSys` | `Stub-NoSys` |
| **Ethernet (GEM)** | N/A | N/A | N/A | `Impl` (GEM0 + MDIO + DMA + SLCR lock) · `Reg-Sim` · `Hist-HW` (`4/4`, `20/20`) · Target: `Phys-PYNQ` + `QEMU` |
| **USB Device** | `Impl` (DWC2 FS + Iris bridge) · `Reg-Sim` · `Pending-HW` | `Impl` (DWC2 FS + Iris bridge) · `Reg-Sim` · `Hist-HW` · `Pending-HW` | `Impl` (USB2 OTG FS + Iris bridge) · `Reg-Sim` · `Pending-HW` | `Impl` (ChipIdea USB0/USB1) · `Reg-Sim` · Target: `Phys-PYNQ` (ULPI probe) + `Pending-HW` |
| **USB Host** | `Stub-NoSys` | `Stub-NoSys` | `Impl` (USB2 OTG FS MSC) · `Reg-Sim` · `Hist-HW` (`2/2`) · `Pending-HW` | `Impl` (ChipIdea USB0 EHCI; `DRV-09` fixed) · `Reg-Sim` · `Hist-HW` · Target: `Phys-PYNQ` + `QEMU` |
| **GIC / IRQ / Cache** | `gic_spi`: no-op (uses NVIC); `cortex_m_barrier_cache_ops` · `Reg-Sim` | `gic_spi`: no-op (uses NVIC); `cortex_m_barrier_cache_ops` · `Reg-Sim` | `gic_spi`: no-op (uses NVIC); `cortex_m7_dcache_ops` · `Reg-Sim` | `Impl` (GICv1 + L1 `cache_a9` validated + user/GIC IRQ adapters) · Target: `Phys-PYNQ` + `QEMU` |

## Historical Evidence Provenance (Elysium `ms-os/docs/design/`)

- **STM32F407**: `phase-01..26`, `phase-19` (SPI+DMA `5/5`), `phase-20` (ADC `3/3`), `phase-21..26` (I2C `8/8`, DMA `9/9`, RNG `4/4`, CRC `5/5`, USB device), `phase-sd-f407-protocol-split.md` (SDIO native CMD8 hardware limitation documented).
- **STM32H743**: `phase-35-stm32h743-fk743m2.md`, `phase-36` (USB2 OTG FS host MSC `2/2`), `phase-33` (SDMMC1+IDMA), `phase-41a/b` (Flash dual-bank smoke).
- **Zynq-7000 (PYNQ-Z2 & ZedBoard)**: `phase-42` (USB0 host), `phase-43` (GEM0), `phase-44b` (XADC `2/2`), `phase-45` (USB1 device), `phase-45b` (QSPI `3/3`), `phase-46*` (SPI grant `4/4`, soak `2/2`, I2C `1/1`, GEM soak `4/4` & `20/20`, PL330 DMAC).
