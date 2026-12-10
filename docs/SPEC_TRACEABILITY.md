# Hephaestus Specification Traceability Matrix

Maps every driver family and critical silicon errata workaround to authoritative chapters/sections in `docs/SPEC_MANIFEST.md`.

## 1. Core Architecture, Barriers & Interrupts

| Component | Spec ID | Cited Sections | Design / Code Requirements |
|---|---|---|---|
| Cortex-M3 NVIC / Barriers | `ST-PM0056` | §4.2 (NVIC), §2.5 (DMB/DSB/ISB) | DSB after NVIC enable/priority changes; bounded IRQ enable/disable guards. |
| Cortex-M4 NVIC / Barriers | `ST-PM0214` | §4.2 (NVIC), §2.5 (DMB/DSB/ISB) | Explicit PRIMASK save/restore only in bare-metal/kernel policy; DSB after peripheral/DMA config. |
| Cortex-M7 Cache / Barriers | `ST-PM0253` | §2.3 (Memory Ordering), §4.8 (System Control / Cache) | Clean D-cache before DMA TX; invalidate D-cache after DMA RX & flash erase/program; 32-byte alignment. |
| Zynq GICv1 / A9 Cache | `XILINX-UG585` | Ch. 7 (GIC), §3.2 (L1/SCU/L2), App. B.17 | `ICDDCR`/`ICCEOIR` active-only EOI; L1 32-byte line alignment; SCU/non-cacheable DMA coherency. |

## 2. STM32F207 (`ST-RM0033`, `ST-ES0005`) & STM32F407 (`ST-RM0090`, `ST-ES0182`)

| Driver | Spec Sections | Key Errata (`ES0005` / `ES0182`) | Verified Driver Requirements |
|---|---|---|---|
| `rcc` | `RM0033 §6`, `RM0090 §7` | Slowing APB clock during DMA transfer | Validated bus/enable bit offsets; clock gate separation for user-space safety. |
| `gpio` | `RM0033 §7`, `RM0090 §8` | — | Pin `< 16`, AF `< 16`, port bounds `A..I`, atomic `BSRR` set/clear. |
| `uart` | `RM0033 §24`, `RM0090 §30` | USART SR/DR overrun clear order | Validated `baud > 0`, word/stop/parity config, bounded TX/RX loops, RX overrun telemetry. |
| `spi` | `RM0033 §25`, `RM0090 §28` | `BSY` stays high when `SPE` cleared prematurely; full-duplex DMA CRC | Wait `TXE && !BSY` before closing; SPI1-3 DMA table; bounded waits; TEIF/DMEIF checks. |
| `i2c` | `RM0033 §23`, `RM0090 §27` | STOP/START race; `I2C_FLTR` absent on F207/F407 (`§27.6.10`) | Reject `I2C_FLTR` on F207/F407; enable NVIC in async TX/RX; STOP+SWRST recovery on hang; `apb1` range `2..42` MHz (`RM0090 §27.6.2`). |
| `dma` | `RM0033 §9`, `RM0090 §10`, `ST-AN4031` | DMA2 AHB+APB concurrent corruption | Bounded wait on `CR.EN` clear; stream/channel/direction validation; `TEIF`/`DMEIF`/`FEIF` propagation. |
| `timer` / `clock_us` | `RM0033 §13-15`, `RM0090 §18-19`, `ST-AN4013` | — | Reject PWM on basic timers `TIM6`/`TIM7` (no CCMR/CCER); clear `CR1.ARPE` (`§18.4.1`) & zero `CNT` before `EGR.UG` (`§18.4.5`) on re-init; bounded `delay_us` deadline; TIM5 prescaler bounds. |
| `watchdog` | `RM0033 §18`, `RM0090 §21` | MPU attribute to IWDG/RTC registers | Bounded `PVU`/`RVU` poll; reload `<= 0x0FFF`; explicit timeout error. |
| `adc` | `RM0033 §10`, `RM0090 §13` | Sequencer modification; DMA underrun | Channel `<= 18`, timeout `> 0`, contention guard, no silenced registers. |
| `crc` / `rng` / `rtc` | `RM0033 §4,19,20`, `RM0090 §4,24,26` | RTC lock/mask errata; RNG `SEIS`/`CEIS` recovery | Nullptr/length guards on CRC; RNG `SEIS`/`CEIS` recovery + bounded wait; RTC calendar bounds + bounded flags. |
| `flash` | `RM0033 §3`, `RM0090 §3` | — | Overflow-safe `[addr, addr+len)`, alignment, lock restore, `DSB` after erase/program, F2/F4 PSIZE parity. |
| `sdio` / `sd_spi` | `RM0033 §26`, `RM0090 §29` | Avoid `BYPASS`, `NEGEDGE`, HW flow control | Null/block bounds; DMA error check; F207 APB2 60 MHz clock divider (not F407 84 MHz). |
| `usb` (DWC2) | `RM0033 Ch. 29`, `RM0090 Ch. 34`, `ST-AN4879` | FIFO interruption during register access; `DCFG` readback | Unified DWC2 core + the in-tree protocol bridge (`usb_protocol_bridge.hpp`); FIFO word budget validation; bounded soft-reset/flush. F207 and F407 host facades bind the same `dwc2_host` at `0x50000000` with PA11/PA12 AF10. |

## 3. STM32H743 (`ST-RM0433`, `ST-ES0392`)

| Driver | Spec Sections | Key Errata (`ES0392`) | Verified Driver Requirements |
|---|---|---|---|
| `rcc_gate` / `gpio` | `RM0433 §8, §11-12` | `ES0182 §2.1.13` (RCC readback) | Validated D1/D2/D3 + `APB4` (`RTCAPBEN`) + `APB2RSTR=0x98` + `APB4RSTR=0x9C` + readback; GPIO port bounds `A..K`. |
| `uart` / `timer` / `watchdog` | `RM0433 §39/42, §45, §48` | DMA stream lock on USART; TIM system breaks | Reject `baud == 0` / `TIM6-7` PWM; `TIMx_CR2.MMS` TRGO; bounded `PVU`/`RVU` & `delay_us`. |
| `crc` / `rng` / `rtc` | `RM0433 §21, §34, §46` | `ES0182 §2.4.3` (shadow read), `§34.3.7` (`SEIS`) | Implemented in M3 (`0x58024C00` CRC init/poly, `0x48021800` RNG `SEIS`/`CEIS`, `0x58004000` RTC + `APB4`/`EXTI`). |
| `flash` | `RM0433 §4` | Dual-bank word write alignment | 256-bit write granularity; overflow-safe erase; D-cache invalidate (`PM0253`). |
| `sdio` (SDMMC1+IDMA) | `RM0433 §55` | Bus clocks started via `DTEN` | D-cache clean/invalidate around IDMA AXI bounce; bounded data/cmd waits. |
| `usb` / `usb_host` (OTG_FS) | `RM0433 §57`, `USBIF-USB20` | PHY drive on DP/DM; false `CIDSCHG`; ZLP glitch | `TRDT=9` at 200 MHz HCLK; channel halt recovery; bounded flush. `enumerate_device` stops at SET_CONFIGURATION. MSC class matching lives in `usb_msc_legacy.hpp` and is used only by the legacy `enumerate_msc` helper. There is no Iris link. |
| `i2c`/`spi`/`dma`/`adc`/`mdma`/`bdma` | `RM0433 §14.5, §15, §16, §17, §25.6.4 Table 212, §47, §50` | SPI/I2C are new IP blocks. SPI6 and I2C4 DMA requests are DMAMUX2/BDMA and stay on an independent controller. BDMA masters D3 SRAM only. ADC EXTSEL is Table 212, not the F4 encoding. ADC has no 6-bit encoding | SPI1-6 and I2C1-4 polled plus IRQ. SPI1-5 DMA, SPI6 BDMA, I2C4 `transfer_bdma`, hardware NSS, slave. ADC continuous, DMNGT DMA, and timer-triggered circular DMA with half/full callbacks. MDMA remains a separate software-triggered block copy. TIM5 CC1, 6-bit ADC, and MDMA linked lists stay `k_no_sys`. BDMA M2M and TIM3 ADC DMA are `Phys-HW`; SPI6 and I2C4 peripheral DMA stay `Reg-Sim` |

## 4. Zynq-7000 (`XILINX-UG585`, `XILINX-EN247`, `TUL-PYNQ-Z2`, `DIGILENT-ZEDBOARD`)

| Driver | Spec Sections | Key Errata (`EN247`) | Verified Driver Requirements |
|---|---|---|---|
| `slcr` (`rcc`) / `gpio` | `UG585 Ch. 14, Ch. 25, App. B.28` | — | Lock/unlock RAII; MIO/EMIO pin bounds; `clock_gate*` DI. |
| `clock_us` / `ttc` / `swdt` | `UG585 Ch. 8, Ch. 9, §2.2` | Global Timer dual-IRQ in single-shot mode | Global Timer 64-bit `HI-LO-HI` double read + overflow-safe `ticks_to_us()` scaling when 8-bit `PRESCALER` saturates at 255 (`PERIPHCLK > 256 MHz`, e.g. `325 MHz` on PYNQ-Z2); TTC dynamic rate; SWDT register key `0xABC`. |
| `uart` | `UG585 Ch. 19, App. B.33` | — | Guard `baud == 0` / `ref_clk == 0`; exact CD/BDIV math; bounded poll; RX overflow counter. |
| `spi` | `UG585 Ch. 17, App. B.30` | `RX_FIFO_not_empty` update delay | Decouple ZedBoard MIO18 CS hack into board hook; poll TX/RX safely with bounded timeout. |
| `i2c` | `UG585 Ch. 20, App. B.20` | `tHD;STA` >90 kHz Std; `tLOW`/`tBUF` >384 kHz Fast; missing COMP IRQ; slave lockup | Clamp Std `<= 90 kHz` & Fast `<= 384 kHz`; abort before `I2C_ADDR` on TX FIFO timeout; clear FIFO on recovery; explicit `unsupported` for async/slave. |
| `dma` (PL330) | `UG585 Ch. 9 (DMAC)`, `App. B.16` | — | Fix `g_prog[128]` overflow using bounded nested `DMALP` + length check; `INT_EVENT_RIS` + `CPC0` fast poll completion; real `DMAKILL` in `dma_stop`; `gic_spi_disable` on unclaimed level SPIs; shared `cache_a9`. |
| `adc` (XADCIF) | `UG585 Ch. 30, §6` | — | Decouple `devcfg` PROG_B unlock policy; validate channels `0..3`; preserve `*out` on timeout. |
| `qspi_flash` | `UG585 Ch. 12, App. B.27` | `RX_FIFO_not_empty` update delay | Decouple MIO[1:6] pinmux hook; overflow-safe `addr+len`; protect boot region `< 1 MiB`. |
| `sdio` (SDHCI) | `UG585 Ch. 13, App. B.29` | SWRST interconnect hang; ADMA2 4-byte burst alignment | Single- and multi-block SDMA (CMD17/18 and CMD24/25, system address rewrite on the DMA boundary, CMD12 on a data error, 4-byte alignment, no `soft_reset_all`). ADMA2 stays unsupported. Poll remains the default. SDMA is `Reg-Sim`; the physical suite still runs the poll probe. |
| `gem` | `UG585 Ch. 16, §25.6.2, App. B.18`, `RTL8211E`, `88E151X`, `RFC894` | Heavy 64 B frame TX stall | DMB/DSB around BD `OWN` bits (`§16.3.4`); `.dma_nc`/cache boundaries; bounded MDIO polls; clean stop/IRQ disable. |
| `usb` / `usb_host` (ChipIdea) | `UG585 Ch. 15, App. B.34`, `INTEL-EHCI-10`, `ULPI-11`, `USB20` | Post-reset ULPI settle before `USBCMD.RS`; suspend quirks | Fix `APER_CLK_CTRL` bit 2 (`USB0`) vs bit 3 (`USB1`); preserve/recover `USB0_CLK_CTRL.SRCSEL=0x4` & `[13:8]=0x19` (`App. B.28`); clear `PORTSC1.PFSC` on PHY clock release; shared `cache_a9`. |
