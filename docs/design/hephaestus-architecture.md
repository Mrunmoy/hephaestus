# Hephaestus Driver Library Architecture & Design

Status: Approved Autonomous Architecture (Milestone M2)  
Applies to: `include/hephaestus/core/`, `include/hephaestus/hal/`, `src/core/`, `src/drivers/`, `src/<soc>/`

## 1. Objectives & Constraints

Hephaestus is an independent, freestanding C++20 hardware driver library supporting four SoC families (`stm32f207zgt6`, `stm32f407zgt6`, `stm32h743iit6`, `zynq7000`) across three execution environments:

1. **Bare-metal firmware** (privileged ARMv7-M / Cortex-A9 SVC/SYS, direct physical MMIO).
2. **RTOS kernel** (Elysium or third-party RTOS providing IRQ masking, clocks, and GIC/NVIC adapters).
3. **Authorised user-space drivers** (bounded virtual MMIO windows via `mapped_mmio_bus`, no privileged CP15/CPSID instructions).

Hard constraints derived from `docs/CODING_STANDARD.md`, Charon, and Iris:
- Zero dynamic heap allocation (`check_no_alloc.py` enforced on all archives).
- `-fno-exceptions -fno-rtti -fno-unwind-tables`.
- Zero `#ifdef` conditional compilation in `.cpp` files (platform selection lives in CMake directory binding).
- Explicit error propagation everywhere (`std::int32_t` canonical codes in `hephaestus::hal::error` or `hephaestus::core::result<T>`; zero silenced `(void)` error returns).
- Authoritative specification traceability (`docs/SPEC_MANIFEST.md` + `docs/SPEC_TRACEABILITY.md`). Local PDFs are gitignored under `references/` and are reproduced by `python3 tools/fetch_specs.py`.

## 2. Layered Dependency Architecture

```
+-------------------------------------------------------------------+
| Compatibility Procedural Facade (include/hephaestus/hal/*.hpp)   |
|  hephaestus::hal (uart_init, gem_*, sdio_hw_bringup, ...)         |
+----------------------------------+--------------------------------+
                                   | binds SoC tables & environment
                                   v
+-------------------------------------------------------------------+
| SoC Binding Layer (src/<soc>/*.cpp)                               |
|  stm32f207zgt6 | stm32f407zgt6 | stm32h743iit6 | zynq7000         |
|  Memory maps, IRQn/GIC IDs, pin/ALT tables, clock-tree lookups    |
+----------------------------------+--------------------------------+
                                   | instantiates & drives
                                   v
+-------------------------------------------------------------------+
| Portable IP Drivers (src/drivers/<ip>/*.cpp)                      |
|  Compiled for BOTH host simulation tests AND all 4 ARM targets    |
|  Depends ONLY on hephaestus::core interfaces & IP register defs   |
+----------------------------------+--------------------------------+
                                   | uses injected seams
                                   v
+-------------------------------------------------------------------+
| Core DI & Resource Layer (include/hephaestus/core/ + src/core/)   |
|  mmio_bus | platform_env | ownership_registry | ring_buffer | bar |
+-------------------------------------------------------------------+
```

### Key Architectural Wins
1. **Production code tested on host**: `src/core/` and `src/drivers/` compile into `hephaestus_drivers` on host as well as on ARM targets. Unit tests exercise real driver state machines, bitfields, errata workarounds, and timeout paths against `sim_mmio_bus` — not fake stub mocks.
2. **Duplication eliminated safely**: STM32F207 and STM32F407 share identical IP drivers in `src/drivers/stm32/` parameterized by SoC descriptors (`has_i2c_fltr = false` on F207/F407 per `RM0090 §27.6.10`, `apb2_hz`, `dma_request_map`), while keeping `src/stm32f207zgt6/` and `src/stm32f407zgt6/` directories distinct per repository layout rules.
3. **Stable link names**: `hephaestus::hal::*`, the startup symbols (`system_core_clock`, `g_apb1_clock`, `g_apb2_clock`, `hephaestus_hal_irq_dispatch`), and the `gem_mac` / `gem_phy` hooks stay the names a final image links. SD bring-up is `sdio_hw_bringup`.

## 3. Core Abstractions (`hephaestus::core`)

### 3.1 `result<T>` (`include/hephaestus/core/result.hpp`)
- Discriminated storage holding either `T` (via aligned placement new, `std::launder`) or a non-zero error code `std::int32_t`.
- `[[nodiscard]]` enforces caller inspection without exceptions.

### 3.2 `mmio_bus` (`include/hephaestus/core/mmio_bus.hpp`, `src/core/mmio_bus.cpp`)
- `read8`/`write8`, `read16`/`write16`, `read32`/`write32`: explicit bus access widths are mandatory because STM32 SPI (`RM0090 §28.3.3`) and CRC (`RM0090 §4.4.1`) behave differently on 8-bit vs 16-bit vs 32-bit APB accesses.
- `had_bus_fault()` / `clear_bus_fault()`: surfaces out-of-window, unaligned, read-only write, or injected simulator faults as `error::k_io` / `error::k_perm`.
- `direct_mmio_bus`: zero-allocation physical MMIO for bare-metal/RTOS; guards against null base addresses.
- `mapped_mmio_bus`: translates `(phys_base, offset)` against a bounded static table (`k_max_regions = 16`) of authorized `(phys_base, virt_base, size_bytes, writable)` windows, enforcing bounds, alignment, and write policy for user-space drivers (or test isolation).

### 3.3 `platform_env` (`include/hephaestus/core/platform_env.hpp`, `src/core/platform_env.cpp`)
Explicit dependency-injection interfaces eliminating hidden global coupling:
- `irq_guard_policy` + RAII `irq_lock_guard`: masks/restores critical sections (`cpsid`/`cpsie` via `irq_adapter`, RTOS critical section, or host mutex/no-op).
- `irq_controller`: enables/disables peripheral IRQ lines and priority (GIC/NVIC in kernel/bare-metal, no-op in unprivileged user space).
- `clock_gate`: enables/disables peripheral clock gates and queries exact peripheral clock frequency (`Hz`). Prevents divide-by-zero when clock is unconfigured (`0 Hz` returns `error::k_invalid` / `error::k_no_sys`).
- `dma_cache_ops`: cache clean (`clean_for_device`), cache invalidate (`invalidate_from_device`), and memory barriers (`data_memory_barrier`, `data_sync_barrier`). Checks execution domain: user-space environments lacking privileged CP15 ops cannot silently skip cache maintenance when non-coherent DMA is requested.
- `monotonic_clock`: microsecond timebase (`now_us()`, `delay_us()`).
- `wait_register_bits(...)`: bounded polling helper combining `monotonic_clock` deadline AND hard `max_polls` guard plus `bus.had_bus_fault()` abort.

### 3.4 `ownership_registry` (`include/hephaestus/core/ownership.hpp`, `src/core/ownership.cpp`)
- Tracks exclusive ownership per peripheral instance (`instance_id`, `owner_id`, `execution_domain`).
- Prevents concurrent multi-caller/multi-domain corruption (`acquire()` returns `error::k_busy` if already leased; `release()` checks `owner_id` and returns `error::k_perm` on unauthorized release).
- `scoped_lease` provides RAII automatic release.

### 3.5 `ring_buffer` & `spsc_ring_buffer` (`include/hephaestus/core/ring_buffer.hpp`)
- Fixed power-of-two capacity, zero allocation, explicit drop counter (`dropped_count()`) on overflow.
- `spsc_ring_buffer` uses `std::atomic<std::uint32_t>` with `acquire`/`release` memory ordering for race-free ISR-producer / thread-consumer queues (`TSan`-verified on host, native `ldr`/`dmb`/`str` on ARMv7-M/A without `libatomic`).

## 4. DMA, Cache Coherency & Barrier Contracts

- **Zynq-7000 (`UG585 §3.3`, `§16.3.4`, `§13.4`)**:
  - RX buffers: `invalidate_from_device` covering aligned `[addr, addr + size)` before CPU reads descriptor/payload, paired with `DSB`.
  - TX descriptors/buffers: `clean_for_device` + `DMB`/`DSB` BEFORE writing descriptor ownership bit (`OWN=0` for GEM TX) or ringing doorbell (`USBCMD`/doorbell).
  - Unaligned DMA buffer addresses in non-cache-coherent regions must be explicitly rejected or safely handled without corrupting adjacent cache lines during invalidation.
- **STM32F2/F4 (`RM0033 §9`, `RM0090 §10`, `ES0005`, `ES0182`)**:
  - `DMB` before enabling `DMA_SxCR.EN`, `DSB` after clearing `EN` and polling `EN == 0` before buffer reuse.
- **STM32H7 (`RM0433 §15`, `PM0253 §4.8`)**:
  - Cortex-M7 D-cache maintenance via `SCB->DCCMVAC` / `SCB->DCIMVAC` + `DSB`/`ISB` when enabled, or non-cacheable MPU/SRAM1-3/D2 placement enforced explicitly.

## 5. Specification Citations & Errata Mitigation Map

Every driver refactor in M3-M6 embeds section citations directly in code comments and matches `docs/SPEC_TRACEABILITY.md`:
- `EN247` (Zynq-7000): PS I2C max rate workarounds (`<= 90 kHz` std, `<= 384 kHz` fast), QSPI/SPI RX FIFO delay, SDIO `SWRST` and ADMA2 alignment, USB ULPI settle delay, GEM heavy small-frame RX recovery, Global Timer single-shot IRQ.
- `ES0005` / `ES0182` (F207 / F407): DMA2 FIFO/APB rules, SPI `BSY` disable order, SDIO clock-bypass/HWFC prohibition, RNG `SEIS`/`CEIS` recovery, OTG_FS FIFO/DCFG rules.
- `ES0392` (H743): SDMMC `DTEN`, OTG_FS PHY/CIDSCHG/ZLP rules.
- `RM0090 §27.6.10` / `RM0033`: Absence of `I2C_FLTR` (`0x24`) on F207/F407 -> explicit `unsupported` instead of reserved-address write.
