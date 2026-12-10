# Hephaestus Initial Baseline Audit Report

**Audit date:** 2026-12-06  
**Audited tree:** the extraction baseline. Commit `6c475d7` is not an ancestor of published `main`.

This report is the baseline finding list. Section 5 records that `AUD-01..04`, `DRV-01..13`, and `M7-01..04` were closed. The summary below is the state at audit time, not an open defect list.

## 1. Executive Summary

The extraction established the independent repository layout (`include/hephaestus/hal/`, `src/{stm32f207zgt6,stm32f407zgt6,stm32h743iit6,zynq7000}`, CMake export targets, and basic presets). At that baseline, code and test inspection against Charon/Iris engineering standards and the silicon manuals found structural, reliability, safety, and verification gaps. Those findings are closed in section 5.

## 2. Structural, Build & Verification Findings

| ID | Severity | Area | Evidence / Root Cause | Impact |
|---|---|---|---|---|
| **AUD-01** | **Critical** | Test strategy | `src/CMakeLists.txt` converts `hephaestus_hal` into an empty `INTERFACE` library when `HEPHAESTUS_SOC=host`. All 354 tests in `tests/host/test_*.cpp` link against `mock_*.cpp` call recorders rather than real driver `.cpp` code (only `test_uart_tx_ring.cpp` tests 2 cases of one ring class). | Zero production driver code runs on host, ASan/UBSan, Clang, or TSan. |
| **AUD-02** | **High** | Build hygiene | `cmake/hephaestus.cmake` omits `-Wconversion -Wsign-conversion -Wshadow`. No `.clang-tidy`, no `check_no_alloc.py`, no `report_footprint.py`, no `host-release`/`host-tsan`/`clang` presets, no `tools/release.sh`. | Implicit integer truncations, unused globals, non-const methods, and potential runtime bloat go undetected. |
| **AUD-03** | **High** | Duplication | 17 of 21 `.cpp` files in `src/stm32f207zgt6/` and `src/stm32f407zgt6/` are byte-for-byte identical copies, and the remaining F207 files contain stale F407 comments (`flash.cpp`: `"F407 1 MiB"`, `sd_spi.cpp`: `"APB2 ~84 MHz"` when F207 APB2 is 60 MHz max). | Maintenance drift and wrong clock/wait assumptions on STM32F207. |
| **AUD-04** | **High** | Architecture / User-space | All drivers store mutable state in file-local `static` globals, hardcode raw MMIO addresses via `reinterpret_cast`, and execute privileged instructions (`cpsid i`, `mrs primask`, `mrc`/`mcr`, raw RCC/SLCR writes) directly inside driver code (except partial `irq_adapter.hpp` on Zynq). | Prevents multi-instance reuse, dependency injection, register-level host simulation, and safe user-space device-window execution. |

## 3. Critical & High-Severity Driver Bugs Identified

| ID | Severity | Target(s) | File / Symbol | Defect & Authoritative Spec Violation |
|---|---|---|---|---|
| **DRV-01** | **Critical** | `zynq7000` | `dma.cpp` (`PL330`) | `g_prog[128]` holds ~7 B per 256-byte `DMALP` chunk. Any `count > ~3840` overflows `g_prog[128]` into adjacent `.bss`. Also `dma_stop()` only sets `g_busy = false` without issuing PL330 `DMAKILL`; `dma_start()` blocks synchronously even with async callback; `exec_debug()` spins unbounded; D-cache helpers duplicate `cache_a9.cpp`. |
| **DRV-02** | **Critical** | `stm32h743iit6` | `i2c.cpp` | Stub returns `i2c_error::ok` on `i2c_write`, `i2c_read`, and `i2c_write_read` while performing zero I/O, leaving caller RX buffers uninitialized and masking missing driver support. |
| **DRV-03** | **Critical** | `stm32f2/f4/h7`, `zynq7000` | `uart.cpp` | Missing `baud_rate == 0` (and Zynq `g_apb1_clock == 0`) divide-by-zero checks; unbounded `while` TX/RX polling loops; STM32 ignores `word_length`, `stop_bits`, `parity_enable`; `uart_id::uart0` (=0) falls through to `usart1` registers while indexing `s_rx_state[0]`; RX ring overflows silently drop bytes without telemetry. |
| **DRV-04** | **Critical** | `stm32f2/f4` | `i2c.cpp` | `i2c_write_async` / `i2c_read_async` never call `nvic_enable_irq(...)`, lack critical sections around async state setup, and do not guard concurrent `active` busy state. `i2c_write`/`i2c_read` leave bus hung in `BUSY` on timeout without STOP/SWRST recovery. `analog_filter` / `digital_filter_coeff` are silently ignored (`RM0090 §27.6.10` / `RM0033 §23.6.10`: `I2C_FLTR` does NOT exist on F207/F407!). |
| **DRV-05** | **High** | `zynq7000` | `i2c.cpp` | On TX FIFO full timeout (`i2c_write`), execution breaks out of wait loop and proceeds to write `k_data` and trigger `k_addr` anyway, issuing corrupted I2C transactions. Fixed `div_a`/`div_b` assumes 111 MHz `CPU_1x`; Standard mode targets 100 kHz / Fast 400 kHz violating **EN247** (`<=90 kHz` / `<=384 kHz`); `write_async`/`read_async` return `invalid`; slave functions are silent no-ops. |
| **DRV-06** | **High** | `stm32f2/f4` | `spi.cpp` | Unbounded `while` loops in `spi_transfer`; `spi_transfer_dma` hardcodes SPI1 DMA2 Stream0/3 only, truncates `length > 65535` via `uint16_t` cast, ignores DMA transfer/FIFO error flags (`TEIF`/`DMEIF`), fails to stop streams cleanly on timeout, and shares global `dummy_tx`/`dummy_rx`; `spi_transfer_async` lacks busy contention check. |
| **DRV-07** | **High** | `stm32f2/f4/h7` | `timer.cpp` | `timer_pwm_init` writes CCMR/CCER/CCR registers on basic timers `tim6`/`tim7` (which have no capture/compare hardware per `RM0090 §19`, `RM0433 §41`); `timer_delay_us` uses unbounded busy-wait overwriting `TIM7->CNT`; `clock_us.cpp` uses unguarded global `g_clock_ready` without `deinit`/overflow checks. |
| **DRV-08** | **High** | `stm32f2/f4` | `dma.cpp` | Unbounded `while` loops waiting for `CR.EN == 0` in `dma_init()` and `dma_stop()`; no controller/stream/channel/direction bounds checks; `dma_start` allows `count == 0` or overwriting active stream; silent error paths. |
| **DRV-09** | **High** | `zynq7000` | `usb_host.cpp` | Sets `SLCR APER_CLK_CTRL` bit 3 (`USB1_CPU_1XCLKACT`) for USB0 instead of bit 2 (`USB0_CPU_1XCLKACT` per `UG585 §25` / Table B-1); duplicates `cache_a9.cpp` L1 cache loops; `usb.cpp` mixes board-specific ULPI behavior with controller logic. |
| **DRV-10** | **High** | `stm32f2/f4/h7` | `flash.cpp` | Missing integer overflow guard on `address + length` in `flash_erase_range`; H7 omits D-cache invalidation after flash program/erase and misses error status propagation on `WRPERR`/`PGSERR`; F2/F4 assumes fixed 1 MiB capacity and lacks `DSB` barriers / lock-state hygiene. |
| **DRV-11** | **High** | `stm32f2/f4/h7` | `watchdog.cpp`, `rtc.cpp` | Unbounded `while` loops on `PVU`/`RVU` (`watchdog.cpp`) and `INITF`/`LSIRDY`/`LSERDY`/`ALRAWF` (`rtc.cpp`); `void` APIs hide timeouts; `rtc.cpp` lacks range validation (`hours`, `minutes`, `month`, `day`); `watchdog` silently truncates `reload_value`. |
| **DRV-12** | **Medium** | `stm32f2/f4/h7`, `zynq7000` | `gpio.cpp`, `rcc.cpp`, `adc.cpp`, `crc.cpp`, `rng.cpp` | Missing pin `< 16` / AF `< 16` / port bounds validation; `(void)k_cr2_cont` hygiene violation in `adc.cpp`; `crc_compute` misses `data == nullptr && length > 0` check; `stm32f207` `sd_spi.cpp` uses wrong F407 84 MHz APB2 assumption; `zynq7000/sdio.cpp` sets unsupported DMA mode silently to polled and leaks debug global `g_msos_sdio_debug_stage`; `zynq7000/spi.cpp` hardcodes ZedBoard MIO18 `borrow_spi0_ss0()`; `zynq7000/gem.cpp` couples `gem_rx_probe` debug fields and misses clean IRQ disable/teardown. |
| **DRV-13** | **Medium** | `stm32f207` vs `stm32f407` | `usb.cpp`, `usb_ep0.cpp` | Iris external protocol bridge (`usb_protocol_bridge.hpp`) exists in F407 only (`f207/usb.cpp` lacks external protocol dispatch). |

## 4. Prioritized Remediation Roadmap

1. **M0**: Authoritative specs + manifest (`tools/fetch_specs.py`, `docs/SPEC_MANIFEST.md`, `SPEC_TRACEABILITY.md`, `CAPABILITY_MATRIX.md`).
2. **M1**: Upgrade warnings (`-Wconversion -Wsign-conversion -Wshadow -Werror`), `.clang-tidy`, `check_no_alloc.py`, `report_footprint.py`, presets (`Debug/Release/Sanitizers/TSan/Clang/Cross`), `build.sh`, `release.sh`, CI workflow.
3. **M2**: Core DI abstractions (`mmio_bus`, `platform_env`, `ownership`, `ring_buffer`) + reusable register-level hardware simulator & fault injector (`tests/sim/`) tested on host.
4. **M3**: Refactor & fix Core/Common peripherals (`gpio`, `rcc/slcr`, `clock_us`, `timer/ttc`, `watchdog/swdt`, `crc`, `rng`, `rtc`, `cache_a9`) with full register-sim production tests.
5. **M4**: Refactor & fix Bus & DMA drivers (`uart`, `dma` incl. PL330 overflow fix, `spi`, `i2c` incl. H7 honest `unsupported` & F2/F4 NVIC/recovery & Zynq EN247/abort fix) with register-sim + fault injection + TSan.
6. **M5**: Refactor & fix Memory/Storage/Analog (`flash`, `qspi_flash`, `adc/xadc`, `sdio/sdmmc/sdhci`, `sd_spi`).
7. **M6**: Refactor & fix High-Speed Connectivity (`zynq_gem`, `dwc2` device/host, `chipidea` device/host incl. `APER_CLK_CTRL` bit 2 fix).
8. **M7**: Independent QEMU & Renode silicon model verification + live **PYNQ-Z2** physical hardware validation, stress, soak & performance measurement + reusable cross-compiled STM32 hardware test runners.
9. **M8**: Full verification matrix, footprint report, `find_package` consumer validation, local release tarball packaging, and final engineering reports.

## 5. Remediation Status (M0-M8)

All 17 initial structural and driver audit findings (`AUD-01..04`, `DRV-01..13`), plus 4 additional defects uncovered during M7 silicon and emulation validation (`M7-01..04`), have been closed and verified:

- **AUD-01..04**: Closed in M1-M6 (`hephaestus_drivers` compiled on host & ARM with `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror`, zero-alloc checks, `sim_mmio_bus`/`sim_env` production testing, unified IP drivers with SoC/board hooks, no raw MMIO/IRQ globals in drivers).
- **DRV-01..08, DRV-10..12**: Closed in M3-M5 (`pl330_dma` nested `DMALP`/`DMAKILL`, `stm32h743` I2C honest `invalid`, UART baud/frame/bounds/overrun telemetry, STM32 I2C NVIC/recovery & `I2C_FLTR` rejection, Cadence I2C EN247 & abort-before-address, SPI1-3 DMA & bounds, basic-timer PWM guard, DMA2 `CR.EN` timeouts & stream/channel validation, flash overflow + H7 D-cache invalidate, bounded watchdog/RTC/ADC/CRC/RNG, F207 60 MHz SD-SPI divider, Zynq SDHCI honest `unsupported` DMA, ZedBoard SPI0 hook decoupling).
- **DRV-09 & DRV-13**: Closed in M6 (`k_zynq7000_usb0_cfg.clk_bit == 2U` vs `k_zynq7000_usb1_cfg.clk_bit == 3U` + SLCR lock restoration; `usb_protocol_bridge.hpp` unified across `stm32f207zgt6`, `stm32f407zgt6`, and `stm32h743iit6`; `zynq_gem` SLCR re-lock + IRQ/deinit cleanup + DMB/DSB BD `OWN` barriers).
- **M7-01 (`zynq_global_timer.cpp`)**: Fixed `1.2695x` microsecond drift when `PERIPHCLK = 325 MHz` saturates the 8-bit `PRESCALER` (`255`) using overflow-safe 64-bit `ticks_to_us()` scaling (live `10 ms` verified at `10,002 us` on PYNQ-Z2).
- **M7-02 (`pl330_dma.cpp`, `bare_irq_dispatch.cpp`)**: Added `INT_EVENT_RIS` + `CPC0` fast polling completion tracking, `INTCLR` reset hygiene, and `gic_spi_disable(irq_id)` masking for unclaimed level-triggered SPIs.
- **M7-03 (`src/zynq7000/usb.cpp`, `chipidea_device.cpp`)**: Preserved/recovered `SLCR USB0_CLK_CTRL.SRCSEL[6:4]=0x4` and `[13:8]=0x19` across clock enables and cleared `PORTSC1.PFSC` on PHY clock release (TI TUSB1210 ULPI `0x51040715` deterministic across warm re-runs).
- **M7-04 (`src/drivers/timer/stm32_timer.cpp`)**: Cleared `CR1.ARPE` before `PSC`/`ARR` and zeroed `CNT` before `EGR.UG` on timer reconfiguration (`RM0090 §18.4.1`), resolving `tim2-nvic-irq` across all 3 STM32 targets in Renode (`5/5` IRQs).
- **M7 static hygiene (`stm32_flash_h7.cpp`, `stm32_sdio.cpp`, `stm32_sdmmc_h7.cpp`, `zynq_sdhci.cpp`)**: Resolved all 7 `bugprone-implicit-widening-of-multiplication-result` pointer arithmetic warnings via `static_cast<std::size_t>(...)`.

