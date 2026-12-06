# Milestone M5 Design: Memory, Storage & Analog Drivers

**Status:** Approved for implementation (M5)  
**Authoritative References:**
- `ST-RM0033` (§3 Embedded Flash, §10 ADC, §25 SPI, §26 SDIO) + `ST-ES0005`
- `ST-RM0090` (§3 Embedded Flash, §13 ADC, §28 SPI, §29 SDIO) + `ST-ES0182`
- `ST-RM0433` (§4 Embedded Flash, §54/55 SDMMC1 + IDMA) + `ST-ES0392`
- `ST-PM0056`, `ST-PM0214`, `ST-PM0253` (§2.3 Memory Ordering, §4.8 Cortex-M7 D-Cache Maintenance)
- `XILINX-UG585` (Ch. 6 Boot/DevCfg Table 6-20/6-22, Ch. 12 QSPI, Ch. 13 SD/SDIO, Ch. 25 SLCR, Ch. 30 XADC) + `XILINX-EN247`

## 1. Objectives & Defects Resolved

| Audit ID | Defect / Gap | M5 Resolution |
|---|---|---|
| **DRV-10** | STM32 `flash_erase_range` lacks `address + length` overflow guard; F207 carries hardcoded F407 comment; H7 lacks D-cache invalidation after flash program/erase and lacks privilege domain validation; raw volatile pointer loops lack `mmio_bus` DI. | `stm32_flash_v1` & `stm32_flash_h7` validate `address + length` overflow, execute DSB/ISB + `env.cache->invalidate_dcache_range()` on H7, enforce privilege boundary, clear `PG`/`SER` on errors, and operate through `core::mmio_bus`. |
| **DRV-12** | `adc.cpp` had silenced `(void)k_cr2_cont`, zero ownership/bus injection, and raw MMIO; Zynq `adc.cpp` coupled `DEVCFG` `PROG_B` into XADCIF init; `qspi_flash.cpp` left SLCR unlocked and lacked `addr+len` overflow guard; `f207`/`f407` `sdio.cpp` were duplicate 600-line raw-MMIO drivers; `f207`/`f407` `sd_spi.cpp` had wrong APB2 84 MHz assumption on F207; `h743/sdio.cpp` lacked D-cache clean/invalidate around `g_idma_bounce`; `zynq7000/sdio.cpp` leaked `g_msos_sdio_debug_stage` into driver logic and accepted `sdio_transfer_mode::dma` silently. | Decoupled `zynq_qspi` + `zynq_qspi_board_hooks`, `stm32_adc_v2` + `zynq_xadc` + `zynq_xadc_board_hooks`, unified `stm32_sdio`, `stm32_sdmmc_h7` (with explicit D-cache clean/invalidate around IDMA bounce), `zynq_sdhci` (explicit `unsupported` on DMA mode), and `stm32_sd_spi` (SoC-specific `init_prescaler`/`data_prescaler`). |

## 2. Driver Interfaces & Specifications

### 2.1 Flash & QSPI (`include/hephaestus/drivers/flash_driver.hpp`)

- **`stm32_flash_v1`** (`RM0033 §3`, `RM0090 §3`):
  - Parameterized by `stm32_flash_v1_desc` (`base`, `flash_start`, `total_bytes`, `sector_sizes[12]`, `sector_count`).
  - Privilege check: `env.domain == authorized_userspace` -> `k_perm`.
  - `erase_range(address, length)`: validates `length > 0`, rejects overflow (`length - 1 > UINT32_MAX - address`), rejects ranges outside `[flash_start, flash_start + total_bytes)`.
  - `program(address, data, length)`: validates 4-byte alignment, bounds without overflow, clears `CR.PG` on error/timeout, issues `DSB` + `ISB`.
  - Dual-bank helpers return `k_no_sys`.
- **`stm32_flash_h7`** (`RM0433 §4`, `PM0253 §4.8`):
  - Dual-bank (`KEYR1`/`CR1`/`SR1`/`CCR1` & `KEYR2`/`CR2`/`SR2`/`CCR2`), 16 sectors x 128 KiB (`0x08000000` / `0x08100000`), 32-byte flashword (`256-bit`) write granularity, `OPTSR_CUR.SWAP_BANK` (`bit 31`).
  - Overflow-safe `erase_range` & `program`; D-cache invalidation over erased sector / programmed range followed by `DSB` + `ISB`.
- **`zynq_qspi`** (`UG585 Ch. 12`, `App. B.27`):
  - `k_qspi_base = 0xE000D000U`, auto-start IO mode (`IFMODE | HOLD_B | MANUAL_CS | SS_MASK | FIFO_WIDTH_32 | MSTREN | BAUD/16`).
  - Drains stale RX FIFO before writing `TXD0/1/2/3`; pads 4-byte RDSR/RDID via `TXD0`; protects `< 1 MiB` boot region (`k_protected_end = 0x00100000U`) from erase/program; checks `addr + len` overflow on `read()`.
  - Board MIO[1:6] pinmux and SLCR clock config via optional `zynq_qspi_board_hooks*` (SLCR locked after setup).

### 2.2 Analog (`include/hephaestus/drivers/adc_driver.hpp`)

- **`stm32_adc_v2`** (`RM0033 §10`, `RM0090 §13`):
  - `ADC1..ADC3` (`0x40012000`, `0x40012100`, `0x40012200`) + shared common CCR (`0x40012304`, `ADCPRE=/4`, `TSVREFE`).
  - Validates `id < 3`, `channel <= 18`, `timeout_loops > 0`, `out_value != nullptr`. Preserves `*out_value` on error/timeout.
  - Supports single-shot `read()`, timer-triggered `dma_init()` / `dma_start()` / `dma_stop()`, `data_register()`, and `deinit()`.
- **`zynq_xadc`** (`UG585 Ch. 30`, `Table 6-20`, `Table 6-22`):
  - PS `XADCIF` (`0xF8007100U`): optional `zynq_xadc_board_hooks` handles `DEVCFG` unlock (`0x757BDF0DU`) + PL `PROG_B` / `PCFG_INIT`.
  - Resets `MCTL`, sets `CFG = 0x80001114U`, issues `0x08030000U` DRP reset, 16-word NOOP flush, drains RD FIFO.
  - Logical channels `0..3` -> DRP `{0x00, 0x01, 0x02, 0x06}`; read command + dummy discard + NOOP + `(raw >> 4) & 0x0FFF`.
  - Preserves `*out_value` on error/timeout; `dma_*` return `k_no_sys`.

### 2.3 Storage (`include/hephaestus/drivers/sd_driver.hpp`)

- **`stm32_sdio`** (`RM0033 §26`, `RM0090 §29`, `ES0182`):
  - Shared F207/F407 SDIO `hal::sd_host` implementation (`0x40012C00U`) with `alignas(32)` 512 B bounce buffer inside instance, `clock_gate*`, `stm32_dma_v2*`, and `stm32_sdio_board_hooks*`.
  - Avoids `CLKCR.BYPASS`, `NEGEDGE`, and HW flow control (`ES0182`). Cleans up `DCTRL` & drains RX FIFO on any data error/timeout; checks overflow and `nullptr` on `read_blocks`/`write_blocks`.
- **`stm32_sdmmc_h7`** (`RM0433 §54/55`, `PM0253 §4.8`):
  - SDMMC1 (`0x52007000U`) + internal IDMA (`IDMACTRL`/`IDMABASE0`) with explicit `env.cache->clean_for_device` before IDMA writes and `env.cache->invalidate_from_device` after IDMA reads on `alignas(32)` bounce buffer.
- **`zynq_sdhci`** (`UG585 Ch. 13`, `App. B.29`):
  - SD0 (`0xE0100000U`, GIC SPI 24 = ID 56) with `zynq_sdhci_board_hooks*` decoupling MIO 40..47, `SD0_WP_CD_SEL`, and SLCR clocks.
  - Rejects unsupported DMA mode (`set_transfer_mode(dma)` returns `sdio_error::unsupported`, `get_transfer_mode()` remains `poll`).
  - Tracks initialization stage internally (`stage()`) without polluting portable drivers with global symbols.
- **`stm32_sd_spi`** (`RM0033 §25`, `RM0090 §28`, `AUD-03`):
  - Implements `hal::sd_spi_host` using `stm32_spi&`, `stm32_gpio&`, `clock_gate*`, and `stm32_sd_spi_desc` (`init_prescaler`, `data_prescaler`, pins).
  - F207 documents APB2 60 MHz (`div256` ~234 kHz init, `div8` ~7.5 MHz data) vs F407 APB2 84 MHz (`div256` ~328 kHz init, `div8` ~10.5 MHz data).
