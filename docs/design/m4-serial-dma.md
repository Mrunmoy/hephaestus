# Milestone M4 Design: Serial/Bus Drivers and DMA

**Status:** Implemented. This note is the M4 design record. The `userapps/uart1-owner` check below was a monorepo compile. In this repository the same UART object is built by `./tools/build.sh`.  
**Applies to:** `hephaestus::drivers` (`uart`, `spi`, `i2c`, `stm32_dma_v2`, `pl330_dma`) and SoC bindings (`stm32f207zgt6`, `stm32f407zgt6`, `stm32h743iit6`, `zynq7000`)  
**Governing Specs:** `ST-RM0033`, `ST-ES0005`, `ST-RM0090`, `ST-ES0182`, `ST-RM0433`, `ST-ES0392`, `ST-AN4031`, `ST-PM0253`, `XILINX-UG585`, `XILINX-EN247`

---

## 1. Objectives & Defect Remediations

Milestone M4 eliminates all `DRV-01` through `DRV-08` defects identified in `docs/AUDIT_REPORT.md` by migrating UART, SPI, I2C, and DMA into portable, dependency-injected C++20 IP drivers under `include/hephaestus/drivers/` and `src/drivers/`.

| Audit ID | Affected IP / Target | Root Cause Fixed in M4 |
|---|---|---|
| **DRV-01** | `pl330_dma` (`zynq7000`) | Replaced unbounded `DMALP` linear emission in `g_prog[128]` (which overflowed for `count > ~3840`) with nested `DMALP lc0` + `DMALP lc1` + tail loop (`<= 37` B for `1..65535` B) and explicit bounds guards; added real `DMAKILL` channel-thread abort in `stop()`; bounded `DBGSTATUS` polling; separated non-blocking `start_async()` from explicit `wait_for_completion()`; delegated D-cache clean/invalidate to `core::dma_cache_ops`. |
| **DRV-02** | `stm32h743iit6` I2C | Eliminated deceptive `i2c_error::ok` return values in `i2c_write` / `i2c_read` / `i2c_write_read`; unimplemented H743 I2C now fails explicitly (`i2c_error::invalid` / `k_no_sys` in driver API and `i2c_error::invalid` callback in async calls). |
| **DRV-03** | `uart` (All SoCs) | Added `baud_rate == 0` and peripheral clock `== 0` validation before division; implemented `word_length`, `stop_bits`, and `parity_enable` configuration; rejected invalid `uart0` on STM32 (`usart1..usart6` only); bounded all TX/RX register polling loops; replaced raw ring arrays with `core::spsc_ring_buffer` with atomic `dropped_count()` and overrun counters (`ORE`/`ROVR`). |
| **DRV-04** | `stm32_i2c_v1` (`f207`/`f407`) | Enabled both EV and ER NVIC interrupts in `write_async`/`read_async` under `irq_lock_guard`; added active contention checks; added STOP + `SWRST` bus-hang recovery on timeout; validated `apb1_mhz` (`2..42` MHz); rejected unsupported `I2C_FLTR` (`analog_filter == false || digital_filter_coeff > 0`) on F207/F407 (`RM0090 §27.6.10`, `RM0033 §23.6.10`). |
| **DRV-05** | `cadence_i2c` (`zynq7000`) | Aborted immediately with `CR.CLR_FIFO` on TX FIFO full timeout before writing `I2C_ADDR` (preventing corrupted frames); solved `div_a`/`div_b` dynamically from live `CPU_1x` clamped to **EN247** limits (`<= 90 kHz` Std, `<= 384 kHz` Fast); validated `length <= 255`; reported explicit `k_no_sys`/`invalid` for unimplemented async/slave operations. |
| **DRV-06** | `spi` (`f207`/`f407`/`zynq7000`) | Extended STM32 DMA support to all 3 SPI instances (`SPI1/2/3`, `RM0090 Table 43-44` / `RM0033 Table 21-22`); rejected `length > 65535` instead of truncating; bounded TXE/RXNE/BSY polls following `ES0182 §2.12.1` (`RXNE -> TXE -> !BSY`); propagated DMA errors (`TEIF`/`DMEIF`); moved Cadence ZedBoard MIO18 CS / `devcfg` policy behind an optional injected board hook. |
| **DRV-08** | `stm32_dma_v2` (`f207`/`f407`) | Bounded `CR.EN` clear polling during `init`/`stop`; validated controller, stream, channel, count `> 0`, non-zero addresses, DMA2-only `memory_to_memory`, and non-circular M2M (`RM0090 §10.3.7`); prevented overwriting an active stream (`k_busy`); checked `TEIF` and `DMEIF` flags; integrated `core::dma_cache_ops` + `dsb`. |

---

## 2. Standalone & User-Space Constraints

1. **Elysium `userapps/uart1-owner` standalone compilation**:
   Elysium compiles `src/zynq7000/uart.cpp` + `src/zynq7000/irq_adapter_user.cpp` directly without linking `hephaestus_drivers` or `soc_env.cpp`.
   To preserve single-source-of-truth logic with zero code duplication and zero link regressions, the portable Cadence UART core lives in `include/hephaestus/drivers/detail/cadence_uart_core.hpp` using only header-inline operations and pure-virtual `core::mmio_bus` / `core::irq_guard_policy` / `core::irq_controller` calls. Both `src/drivers/uart/cadence_uart.cpp` (`hephaestus_drivers`) and `src/zynq7000/uart.cpp` instantiate this identical core.
2. **Trivial destructibility & zero allocation**:
   Every driver and SoC adapter singleton carries `static_assert(std::is_trivially_destructible_v<...>)`, compiles cleanly with `-fno-exceptions -fno-rtti`, and emits zero `__cxa_atexit` or `operator delete` references.

---

## 3. Specification Mapping & Register Semantics

### 3.1 UART (`stm32_uart` & `cadence_uart`)
- **STM32 USART v1 (`RM0033 §24`, `RM0090 §30`)**:
  - `SR=0x00`, `DR=0x04`, `BRR=0x08`, `CR1=0x0C`, `CR2=0x10`, `CR3=0x14`.
  - Word length `8` (`CR1.M=0`) or `9` (`CR1.M=1`), `CR1.PCE=bit 10` (even parity), `CR2.STOP[13:12]` (`00=1 stop`, `10=2 stop`).
  - `BRR`: `div_x16 = (pclk_hz + baud_rate / 2U) / baud_rate`; validates `div_x16 >= 16U` (oversampling-by-16 minimum divider).
  - Overrun clear (`RM0090 §30.6.1`): read `SR`, read `DR`.
- **STM32 USART v2 (`RM0433 §48`)**:
  - `CR1=0x00`, `CR2=0x04`, `CR3=0x08`, `BRR=0x0C`, `ISR=0x1C`, `ICR=0x20`, `RDR=0x24`, `TDR=0x28`.
  - Word length `7` (`M1=bit 28, M0=0`), `8` (`00`), `9` (`01`); `CR1.PCE=bit 10`; `CR2.STOP[13:12]`; `BRR = (pclk_hz + baud_rate / 2U) / baud_rate` (`>= 16U`).
  - Overrun clear: write `ICR.ORECF` (`1U << 3`).
- **Cadence UART (`UG585 Ch. 19`, `App. B.33`)**:
  - `CR=0x00`, `MR=0x04`, `IER=0x08`, `IDR=0x0C`, `ISR=0x14`, `BRGR=0x18`, `RXWM=0x20`, `SR=0x2C`, `FIFO=0x30`, `BDIV=0x34`.
  - `MR.CHRL[2:1]`: `00=8b`, `10=7b`, `11=6b`; `MR.PAR[5:3]`: `100=none`, `000=even`; `MR.NBSTOP[7:6]`: `00=1`, `10=2`; `MR.CHMODE[9:8]`: `10=local_loopback`.
  - `baud = ref_clk / (CD * (BDIV + 1))` with `BDIV = 4` (`div = 5`) and rounded `CD in [1..65535]`.

### 3.2 DMA (`stm32_dma_v2` & `pl330_dma`)
- **STM32 DMA v2 (`RM0033 §9`, `RM0090 §10`, `ST-AN4031`)**:
  - `DMA1` (`0x40026000`) & `DMA2` (`0x40026400`), 8 streams at `+0x10 + stream * 0x18`.
  - Enforces `DMA2` only for `memory_to_memory` and `!circular` for M2M (`RM0090 §10.3.7`).
  - Handles `HTIF (+4)`, `TCIF (+5)`, `TEIF (+3)`, `DMEIF (+2)` within each stream's 6-bit `LISR`/`HISR` slice.
- **Zynq PL330 (`UG585 Ch. 9`, `App. B.16`, `ARM DDI0424`)**:
  - Base `0xF8003000`, `INTEN=0x020`, `INTSTATUS=0x028`, `INTCLR=0x02C`, `CFG=0x030`, `FTR0=0x040`, `CS0=0x100`, `DBGSTATUS=0xD00`, `DBGCMD=0xD04`, `DBGINST0=0xD08`, `DBGINST1=0xD0C`.
  - Microcode emitter encodes any `count in [1..65535]` using `DMAMOV` (`0xBC`), nested `DMALP lc0` (`0x20`) + `DMALP lc1` (`0x22`) + `DMALD` (`0x04`) + `DMAST` (`0x08`) + `DMALPEND lc1` (`0x3C`) + `DMALPEND lc0` (`0x38`), tail `DMALP lc0`, `DMASEV 0` (`0x34`), `DMAEND` (`0x00`) within `<= 37` bytes of a 64-byte cache-aligned buffer.
  - `stop()` issues `DMAKILL` (`instruction_byte0 = 0x01`, `channel_num = ch`, `debug_thread = 1`) via `DBGINST0`/`DBGCMD` and polls `CS` boundedly.

### 3.3 SPI (`stm32_spi` & `cadence_spi`)
- **STM32 SPI v1 (`RM0033 §25`, `RM0090 §28`, `ES0182 §2.12.1`)**:
  - DMA stream map: `SPI1` (`DMA2`, Ch3, S0/S3), `SPI2` (`DMA1`, Ch0, S3/S4), `SPI3` (`DMA1`, Ch0, S0/S5).
  - Full-duplex DMA validates `length in [1..65535]`, checks stream contention, cleans TX / invalidates RX cache, polls `!rx_busy && !tx_busy && TXE && !BSY`, propagates DMA/SPI error flags, and stops streams cleanly on timeout.
- **Cadence SPI (`UG585 Ch. 17`, `App. B.30`, `EN247 AR47575`)**:
  - Prescaler mapping ensures `BAUD_RATE_DIV >= 1` (`001=/4 .. 111=/256`; `000` is reserved per `UG585 App. B.30`).
  - Double-checks `RX_FIFO_not_empty` awareness and checks overflow/underflow flags (`TX_FIFO_underflow`, `RX_OVERFLOW`).
  - Optional `cadence_spi_board_hooks` separates ZedBoard MIO18 CS borrowing / `devcfg` release from Cadence IP logic.

### 3.4 I2C (`stm32_i2c_v1` & `cadence_i2c`)
- **STM32 I2C v1 (`RM0033 §23`, `RM0090 §27`)**:
  - `apb1_mhz` checked against `[2..42]` MHz; `CCR` & `TRISE` clamped to minimum hardware values (`CCR >= 4` Std, `>= 1` Fast).
  - `I2C_FLTR` (`has_fltr_reg == false` on F207/F407 per `RM0090 §27.6.10`) causes `init()` to reject `!analog_filter || digital_filter_coeff > 0` with `k_no_sys`.
  - Timeout triggers `STOP` followed by `SWRST` and full re-configuration if `SR2.BUSY` persists.
  - Async transfers lock via `irq_guard`, prevent busy re-entry, and arm both `EV` and `ER` IRQ lines via `core::irq_controller`.
- **Cadence I2C (`UG585 Ch. 20`, `EN247 AR59366 / AR60693 / AR60694`)**:
  - Divisor solver iterates `(div_a in 0..3, div_b in 0..63)` over `CPU_1x` to select highest SCL `<= 90000` Hz (Std) or `<= 384000` Hz (Fast).
  - TX FIFO timeout aborts cleanly with `CR.CLR_FIFO` before writing `I2C_ADDR`.
  - Validates `length <= 255` (`Transfer_size_reg0[7:0]`).

---

## 4. TDD Test Plan (`tests/drivers/`)

- `test_uart_driver.cpp`: STM32 v1/v2 & Cadence baud math, `word_length`/`stop_bits`/`parity_enable`, `uart0` rejection on STM32, zero baud/clock guards, bounded TX/RX timeouts, RX IRQ ring buffering + overflow telemetry + `ORE`/`ROVR` recovery, bus-fault propagation, ownership leases, concurrency.
- `test_dma_driver.cpp`: STM32 DMA v2 stream/channel/M2M validation, `CR.EN` bounded timeout, `TEIF`/`DMEIF`/`HTIF`/`TCIF` ISR dispatch, cache clean/invalidate verification, busy contention; PL330 nested microcode for `1`, `255`, `256`, `257`, `4096`, `65535` bytes with zero overflow, `DMAKILL` on `stop()`, async IRQ completion, fault register `FTR0` reporting, bounded `DBGSTATUS` timeout.
- `test_spi_driver.cpp`: STM32 SPI1/2/3 init/transfer/DMA across `DMA1` & `DMA2`, `TXE && !BSY` closing sequence, `length > 65535` rejection, async contention & ISR, slave RX & TX preload, DMA error/timeout cleanup; Cadence SPI config, `BAUD_RATE_DIV` clamp/validation, board hook isolation, bounded transfer, async pump, slave RX.
- `test_i2c_driver.cpp`: STM32 I2C v1 `CCR`/`TRISE`, `FLTR` rejection on F207/F407, STOP+SWRST recovery, async NVIC EV/ER arming + 1/2/N-byte TX/RX + error ISR, slave RX/TX/AF handling; Cadence I2C `EN247` divisor checks across 111/133/166 MHz, TX FIFO timeout abort prior to `ADDR`, `length > 255` rejection, NACK/ARLO/TO errors, async/slave `k_no_sys`.
