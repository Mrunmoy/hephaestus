# Milestone M7: Emulation, Physical Hardware Validation, Stress/Soak & Performance

## 1. Objective and Constraints

Milestone M7 adds independent, opt-in bare-metal hardware test suites, emulation runners,
and physical validation tooling for Hephaestus without introducing any OS, heap, exception,
or RTTI dependencies into the library, and without modifying Elysium, Charon, Iris, or Atlas.

All validation output strictly separates evidence tiers:

| Evidence Tag | Source | Claimed Guarantees |
|---|---|---|
| `Phys-PYNQ` | Live PYNQ-Z2 (`XC7Z020`) via OpenOCD + `/dev/ttyUSB1` (`0403:6010` if01) | Real silicon clocking, Global Timer calibration, GIC IRQ delivery, PL330 DMA, ownership isolation, XADC, QSPI RO, SDHCI RO, SPI0, I2C0 NACK, SWDT, GEM0 MDIO/LBL DMA, USB0 ULPI PHY |
| `Emulated-QEMU` | `qemu-system-arm` 8.2.7 (`xilinx-zynq-a9`, `netduino2`, `netduinoplus2`) | Cortex-A9/M3/M4 startup, MMU/vector init, Cadence UART / STM32 USART console, TTC GIC IRQ (`xilinx-zynq-a9`), TIM/Flash/I2C contracts where modeled |
| `Emulated-Renode` | Renode 1.17.1 (`zynq-7000`, `stm32f207`, `stm32f4_discovery`, `stm32h743`) | SoC register models (`UART`/`USART`, `TTC`/`TIM` + NVIC/GIC IRQ, `CRC`, `RNG`, `IWDG`/`SWDT`, `GPIO`, `I2C`, `Flash`) |
| `Pending-HW` | Targets not exercised in this milestone (STM32F207, STM32F407, STM32H743, ZedBoard) | Cross-compiled ready-to-flash `.elf`/`.bin`/`.hex` suites + automated runners (`tools/run_stm32_hw.py`); prior Elysium physical proof recorded as `Hist-HW`. M11 later recorded H743 silicon. F207, F407, and ZedBoard stay `Pending-HW`. |

**Destructive storage guard:** No QSPI erase/program or SD block write is executed unless
explicitly requested on an identified expendable medium. Live PYNQ-Z2 runs read-only JEDEC
ID / sector-0 readback and SDHCI read-only card detection only.

---

## 2. Build Integration (`HEPHAESTUS_BUILD_HW_TESTS`)

Root `CMakeLists.txt` exposes:

```cmake
option(HEPHAESTUS_BUILD_HW_TESTS "Build standalone bare-metal hardware & emulation test suites" OFF)
```

- Default is `OFF` so standard host builds, CI `cross-*` matrix builds, `cmake --install`,
  and `examples/consume_package` remain unaffected.
- When `HEPHAESTUS_BUILD_HW_TESTS=ON` and `CMAKE_CROSSCOMPILING=ON`, `add_subdirectory(hw_tests)`
  builds freestanding bare-metal ELFs/BINs/HEXs (`-nostartfiles --specs=nosys.specs --specs=nano.specs`)
  linked against `hephaestus_hal` and `hephaestus_drivers`.
- Zero dynamic allocation (`tools/check_no_alloc.py`) applies to both the Hephaestus archives
  and the compiled bare-metal test executables.

---

## 3. Target Startup & Clock Contracts

### 3.1 Zynq-7000 / PYNQ-Z2 (`hw_tests/startup/zynq7000/`)
- **Entry & MMU (`startup.s`, `linker.ld`)**: Link at `0x00100000` (511 MiB DDR); CPU1 parked
  with `wfe`; disables/invalidates L1 I/D, PL310 L2 (`0xF8F02100`), SCU duplicate tags
  (`0xF8F0000C`), and TLBs before building a flat 1:1 L1 translation table:
  - `0x00000000..0x1FFFFFFF`: Normal WB/WA Shareable (`0x00011C0E`)
  - `.dma_nc` (1 MiB aligned): Strongly-ordered Execute-Never (`0x00000C12`, UG585 Ch. 16)
  - `0x20000000..0xFFFFFFFF`: Device Shareable (`0x00000C06`)
- **IRQ wiring**: `_vector_table` references `irq_handler` / `svc_handler` strongly so
  `src/zynq7000/bare_irq.s` and `bare_irq_dispatch.cpp` are pulled from `libhephaestus_hal.a`,
  unmasking CPSR `I/F` before `main()`. `hephaestus_hal_irq_dispatch` clears/masks unclaimed
  level-triggered GIC SPIs (`32 <= irq_id < 1020`) via `gic_spi_disable()` to prevent IRQ storms
  after DMA cancellation.
- **Clocking (`system_init.cpp`, `board_pynq_z2.cpp`)**:
  - Reads live SLCR `ARM_PLL_CTRL`, `ARM_CLK_CTRL`, `CLK_621_TRUE`, and `UART_CLK_CTRL`
    (`PS_CLK = 50 MHz` per PYNQ-Z2 User Manual v1.1 §12 / UG585 §25.3 -> `system_core_clock = 650 MHz`,
    `CPU_1x = 108.33 MHz`). Clamps cleanly in emulators where SLCR registers reset to `0`.
  - Supplies `hephaestus::hal::gem_mac_bot/top` and RTL8211E PHY hooks (`gem_phy_prefer100`,
    `gem_phy_read_speed_duplex`, RTL8211E datasheet v1.8 PHYSR reg 17).

### 3.2 STM32F207 / STM32F407 / STM32H743 (`hw_tests/startup/stm32*/`)
- **Vector table & link map**:
  - F207 (`RM0033`): `FLASH 1024K @ 0x08000000`, `SRAM 128K @ 0x20000000`, `120 MHz` PLL
    (HSE 25 MHz -> M=25, N=240, P=2, Q=5) with bounded wait and clean fallback to `16 MHz` HSI
    under QEMU/Renode.
  - F407 (`RM0090`): `FLASH 1024K @ 0x08000000`, `SRAM 128K @ 0x20000000`, `168 MHz` PLL
    (HSE 8 MHz -> M=8, N=336, P=2, Q=7) with bounded wait and clean fallback to `16 MHz` HSI.
  - H743 (`RM0433`): `FLASH 2048K @ 0x08000000`, `SRAM 512K @ 0x24000000`, `400 MHz` PLL1
    (VOS1, HSE 25 MHz -> M=5, N=160, P=2) with bounded wait and clean fallback to `64 MHz` HSI.
- All STM32 test executables configure `PA9`/`PA10` (`AF7`, push-pull, very high speed) before
  initializing `USART1` (`115200` baud).

---

## 4. Silicon & Emulation Bugs Diagnosed and Fixed in M7

Every defect below was uncovered by real PYNQ-Z2 register inspection or emulation bring-up, fixed
in the driver with unit-test regression coverage first, and re-verified on target:

1. **Zynq Global Timer `clock_us()` 1.2695x Rate Bug (`zynq_global_timer.cpp`)**:
   - On PYNQ-Z2 (`CPU_6x4x = 650 MHz`, `PERIPHCLK = 325 MHz`), the 8-bit `PRESCALER` saturates at
     `255` (`/256 = 1,269,531.25 Hz`, not `1.000 MHz`). Returning raw counter ticks made `10 ms`
     read `12,697 us`. Added overflow-safe 64-bit `ticks_to_us()` scaling (`((raw / den) * 1000000) +
     (((raw % den) * 1000000) / den)`), bringing `10 ms` elapsed to `10,002 us` on silicon.
2. **PL330 Fast Polling Completion & Unclaimed Level-SPI Storm (`pl330_dma.cpp`, `bare_irq_dispatch.cpp`)**:
   - Small/fast transfers could finish and return `CS0 == 0` before the first polling read;
     added `INT_EVENT_RIS` (`0x024`) + `CPC0` (`0x104`) completion tracking with `INTCLR` hygiene.
   - Added `gic_spi_disable(irq_id)` in `hephaestus_hal_irq_dispatch` when no peripheral driver
     claims an active SPI so post-`DMAKILL` or spurious level-triggered SPIs never storm CPU0.
3. **Zynq USB0 `USB0_CLK_CTRL` & ChipIdea `PORTSC1.PFSC` (`src/zynq7000/usb.cpp`, `chipidea_device.cpp`)**:
   - `enable_controller_clock()` cleared `USB0_CLK_CTRL.SRCSEL[6:4]` (`0x4` = ULPI 60 MHz input
     clock) and modified `[13:8]` (`0x19`), causing intermittent `0xFFFFFFFF` ULPI reads on warm
     runs; `release_phy_clock()` also set `PORTSC1.PFSC` (bit 24). Preserved valid `SRCSEL`/`[13:8]`
     (recovering if zeroed) and cleared `PFSC`.
4. **STM32 Timer Re-init `ARPE` Shadow & `CNT` Reset (`stm32_timer.cpp`)**:
   - When reconfiguring a previously-used `TIM2` (`ARR=0xFFFF`, `ARPE=1`) to a shorter period (`ARR=200`),
     leaving `ARPE=1` kept the old shadow limit active until overflow and left `CNT` non-zero on
     models that do not zero `CNT` on `EGR.UG`. Clearing `CR1.ARPE` before `PSC`/`ARR` (`RM0090 §18.4.1`)
     and zeroing `CNT` before `EGR.UG` resolved `tim2-nvic-irq` across all STM32 targets (`5/5` IRQs).

---

## 5. Validated Test Suites & Live Results

Machine-parseable lines on serial output:
- `MSOS_CASE:<suite>:<case>:PASS|FAIL|SKIP`
- `MSOS_METRIC:<suite>:<metric>=<value>:<unit>`
- `MSOS_SUMMARY:<suite>:pass=<n>:total=<m>:result=PASS|FAIL`

### 5.1 Live PYNQ-Z2 Silicon Results (`17/17 PASS`, Two Back-to-Back Warm Iterations)

Captured via `python3 tools/run_pynq_hw.py --build --iterations 2` (`build/hw-reports/pynq_z2_report.{json,txt}`):

| Case | Result (`Run 1` / `Run 2`) | Measured Live Silicon Metrics |
|---|---|---|
| `clock-us` | `PASS` / `PASS` | `clock_us_10ms_elapsed = 10002 us` (both runs) |
| `gpio-mio` | `PASS` / `PASS` | `gpio_toggle_1k_time = 398 us` (both runs) |
| `timer-start-stop` | `PASS` / `PASS` | Run counter increments, stop freezes cleanly |
| `ttc-gic-irq` | `PASS` / `PASS` | `199 IRQs` in `200 ms`, avg `1005 us`, jitter `2 us` |
| `pl330-dma-sizes` | `PASS` / `PASS` | `64B=9..10 us`, `4K=153 us`, `64K=2336..2337 us`, `28042..28054 KB/s` |
| `pl330-dmakill-recovery` | `PASS` / `PASS` | Clean `DMAKILL` abort + recovery into subsequent transfer |
| `pl330-dma-soak` | `PASS` / `PASS` | 500 x 16 KiB (8 MiB), `0` errors, `13872..13894 KB/s` |
| `ownership-isolation` | `PASS` / `PASS` | Multi-domain contention rejected, clean release & reacquire |
| `xadc-live` | `PASS` / `PASS` | `51.92..52.17 C`, `VCCINT=1020 mV`, `VCCAUX=1812 mV` |
| `qspi-ro` | `PASS` / `PASS` | Spansion JEDEC `0x012018` (`73752`), RO `100x256 B` at `1130..1131 KB/s` |
| `sdhci-ro` | `PASS` / `PASS` | `sdhci_card_inserted=1:bool` (read-only) |
| `spi0-bus` | `PASS` / `PASS` | `9` bytes in `31 us` |
| `i2c0-nack-recovery` | `PASS` / `PASS` | Unoccupied `0x77` NACK + bus recovery (`EN247`) |
| `swdt-safe` | `PASS` / `PASS` | SWDT IRQ-only config + feed without reset |
| `gem0-mdio-lbl-dma` | `PASS` / `PASS` | RTL8211E `0x001C:0xC915`, `128/128` 1 KiB frames, `7497..7512 KB/s`, `0` RX overruns |
| `usb0-ulpi-phy` | `PASS` / `PASS` | TI TUSB1210 `0x51040715` (`1359218453`) |
| `soak-mixed` | `PASS` / `PASS` | 1000 mixed ops + `301` concurrent 1 kHz TTC GIC IRQs in `302.1 ms`, `0` errors |

### 5.2 Emulation Matrix (`tools/run_emulation.py` -> `build/emu-reports/emulation_report.{json,txt}`)

| Engine | Target | Raw Result | Modeled Gate | Notes / Attribution |
|---|---|---|---|---|
| **Renode 1.17.1** | `zynq7000` | **6/6 (`PASS`)** | **PASS** | `uart0-console`, `clock-us`, `gpio-mio`, `ttc-gic-irq` (`508 IRQs`), `i2c-nack-safe`, `swdt-safe` |
| **Renode 1.17.1** | `stm32f207` | **8/8 (`PASS`)** | **PASS** | `usart1-console`, `crc-mpeg2-golden`, `gpio-bsrr-readback`, `timer-clockus` (`2001 us`), `tim2-nvic-irq` (`5 IRQs`), `flash-ro-contract` (`12` sectors), `i2c-error-contract`, `rng-read` |
| **Renode 1.17.1** | `stm32f407` | **8/8 (`PASS`)** | **PASS** | All 8 cases pass (`tim2_nvic_irqs=5`, `clock_us_2ms_delta=2001 us`, `flash_sectors=12`) |
| **Renode 1.17.1** | `stm32h743` | **8/8 (`PASS`)** | **PASS** | All 8 cases pass (`tim2_nvic_irqs=5`, `clock_us_2ms_delta=2003 us`, `flash_sectors=16` dual bank, `DRV-02` `i2c-error-contract`) |
| **QEMU 8.2.7** | `xilinx-zynq-a9` | 5/6 (`FAIL`) | **PASS** | Modeled `uart0`, `clock-us`, `ttc-gic-irq` (`338..446 IRQs`), `i2c-nack-safe`, `swdt-safe` pass; QEMU omits `xlnx,ps7-gpio` (`0xE000A000`) |
| **QEMU 8.2.7** | `netduino2` (`stm32f207`) | 4/7 (`FAIL`) | **PASS** | Modeled `usart1`, `timer-clockus`, `flash-ro-contract`, `i2c-error-contract` pass; QEMU omits `CRC`, `GPIOA..I`, `RNG`, `TIM7` and compresses `TIM5` |
| **QEMU 8.2.7** | `netduinoplus2` (`stm32f407`) | 4/7 (`FAIL`) | **PASS** | Same QEMU STM32 peripheral stub limitations as `netduino2` |

---

## 6. Automation Runners

- `tools/run_emulation.py`: Executes Renode (`tests/emulation/renode/*.resc`) on all 4 targets
  and QEMU 8.2.7 on Zynq/F207/F407, parses `MSOS_*` output, attributes unmodeled QEMU blocks
  honestly, and writes `build/emu-reports/emulation_report.{json,txt}`.
- `tools/run_pynq_hw.py`: Auto-detects PYNQ-Z2 FT2232HQ Channel B (`0403:6010` interface `01`),
  configures `115200 8N1` raw `termios`, cleans `cpu0`/`cpu1`/PL310/GIC via OpenOCD, loads
  `hephaestus_zynq_hw_suite.elf`, resumes `cpu0` cleanly before exit, supports `--iterations N`
  and `--build`, and writes `build/hw-reports/pynq_z2_report.{json,txt}`.
- `tools/run_stm32_hw.py`: Reusable runner for future `Pending-HW` validation on STM32F207,
  STM32F407, and STM32H743 via `--probe stlink|jlink|cmsis-dap|dfu`, `--uart`, `--allow-missing`.
- `tools/test_runners.py`: Python `unittest` suite covering `MSOS_*` parsing, QEMU modeled
  gating, sysfs FTDI channel selection, and STM32 USB probe detection.
