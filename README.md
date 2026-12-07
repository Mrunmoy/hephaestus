# Hephaestus

[![CI](https://img.shields.io/badge/CI-self--hosted-lightgrey)](.github/workflows/ci.yml)
![C++20](https://img.shields.io/badge/C%2B%2B-20-blue)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

Production-grade, register-level hardware abstraction and driver library for
**STM32F207ZGT6**, **STM32F407ZGT6**, **STM32H743IIT6**, and **Zynq-7000
(Cortex-A9 / PYNQ-Z2 / ZedBoard)**. Extracted from the Elysium / ms-os
monorepo and refactored onto freestanding C++20 dependency injection
(`-fno-exceptions -fno-rtti -fno-unwind-tables`, zero dynamic allocation).

Namespaces: `hephaestus::core`, `hephaestus::drivers`, `hephaestus::hal`.

## Architecture & Design Pillars

- **Portable IP drivers + thin SoC/board adapters:** Reusable IP drivers
  (`src/drivers/*`) take injected `mmio_bus`, `irq_guard_policy`,
  `irq_controller`, `clock_gate`, `cache_ops`, `monotonic_clock`, and optional
  `ownership_registry` via `core::environment`. SoC directories
  (`src/{stm32f207zgt6,stm32f407zgt6,stm32h743iit6,zynq7000}/`) bind only
  board/chip descriptors, clock queries, IRQ dispatch, and the public
  `hephaestus::hal` facade.
- **Mechanisms only:** Clocks, pins, MMIO, DMA/IRQ, flash/QSPI, SDIO/IDMA/SDHCI,
  GEM/MDIO, and USB OTG/EHCI primitives. Application/board policy (MAC/PHY IDs,
  network stacks, filesystems, USB descriptors) remains with consumers.
- **Zero hidden heap & strict compiler gates:** Compiled with
  `-Wall -Wextra -Wpedantic -Wconversion -Wsign-conversion -Wshadow -Werror`,
  checked by `tools/check_no_alloc.py` across Debug & MinSizeRel ARM archives,
  and verified on host across GCC, Clang, ASan+UBSan, and ThreadSanitizer.

## Quick Start

```bash
nix develop
./tools/build.sh all        # Format/hygiene, Python tests, GCC/Clang/ASan+UBSan/TSan, 4x ARM Debug+MinSizeRel, no-alloc, footprint, install+consume
./tools/build.sh tidy       # clang-tidy across host-compiled production drivers
./tools/release.sh package  # Local MinSizeRel tarballs + SHA256SUMS.txt in dist/
```

Build and install a single SoC package:

```bash
cmake --preset cross-zynq7000-release && cmake --build --preset cross-zynq7000-release
cmake --install build/cross-zynq7000-release --prefix /tmp/hephaestus
cmake -S examples/consume_package -B build/consume -DCMAKE_TOOLCHAIN_FILE=cmake/toolchains/arm-none-eabi-gcc.cmake -DCMAKE_PREFIX_PATH=/tmp/hephaestus
cmake --build build/consume
```

## Emulation & Hardware Validation

Bare-metal test suites live under `hw_tests/` (opt-in via
`-DHEPHAESTUS_BUILD_HW_TESTS=ON`, zero effect on library builds):

```bash
python3 tools/run_emulation.py --build             # Renode 1.17.1 (4/4 SoCs) + QEMU 8.2.7 modeled subsets
python3 tools/run_pynq_hw.py --build --iterations 1 # Live PYNQ-Z2 OpenOCD + /dev/ttyUSB1 (18/18 PASS, includes 5 s soak-long)
python3 tools/run_pynq_hw.py --endurance-seconds 180 # Separate mixed timer/DMA/GPIO/Ethernet workload
HEPHAESTUS_WORKLOAD_SECONDS=60 ./build/host-debug/tests/drivers/hephaestus_driver_tests --gtest_filter='SpiDriverTest.Stm32h7WorkloadProfiles'
python3 tools/run_stm32_hw.py --target stm32f407 --allow-missing
```

### Verification Summary

| Verification Layer | Result | Scope & Honesty Attribution |
|---|---|---|
| Host unit & register-sim suites (`ctest`) | **451/451 PASS** | GCC Debug, GCC MinSizeRel, Clang, ASan+UBSan, and TSan (`setarch x86_64 -R`). Includes H743 timer-ADC, BDMA, and USB pipe tests. Default smoke stays under a few seconds; `HEPHAESTUS_WORKLOAD_SECONDS` extends the host SPI workload |
| Python tooling tests (`tools/test_*.py`) | **7/7 PASS** | `check_no_alloc.py` (ILP32 ARM + GLIBC symbols) and `run_*` parser / FTDI sysfs / probe detection tests; `28/28` reference specs verified (`tools/fetch_specs.py --verify`) |
| **Live PYNQ-Z2 silicon (`Phys-PYNQ`)** | **18/18 PASS** (10.93 s) plus a 120 s endurance image | Regression includes the 5 s `soak-long`. The 120 s image ran 389705 DMA ops, 1558850 KiB, 13.30 MB/s, max latency 156 us, 119955 TTC IRQs against 119954 expected, 480/480 local-loopback frames, 0 errors, and a read-only 2-block SDMA read. The eight-hour soak is running and is not yet a result |
| **Renode 1.17.1 (`Emulated-Renode`)** | **30/30 PASS** | `zynq7000` (`6/6`), `stm32f207` (`8/8`), `stm32f407` (`8/8`), `stm32h743` (`8/8`) incl. NVIC/GIC timer IRQ delivery, MPEG-2 CRC, RNG, Flash dual-bank, I2C error contracts |
| **QEMU 8.2.7 (`Emulated-QEMU`)** | Modeled gates PASS | `xilinx-zynq-a9` (`5/6`: UART0, clock, TTC GIC IRQ, I2C, SWDT; omits `ps7-gpio`), `netduino2`/`netduinoplus2` (`4/7`: USART1, TIM2, Flash, I2C; omits CRC/GPIO/RNG/TIM7) |
| **STM32H743 silicon (`Phys-HW`)** | Common suite **7/7 PASS**, silicon image **2/2 PASS** | ST-Link plus FT232 `/dev/ttyUSB0`. USART1, CRC, GPIO, TIM2 IRQ, `clock_us` 2012 us, flash read-only, and the I2C error contract passed. RNG was skipped. BDMA copied `0xA0` through SRAM4. TIM3 TRGO ADC DMA reported half and full flags. SPI6 and I2C4 DMA stay register-simulated. F207, F407, and ZedBoard remain pending |

## Static Binary Footprint (`MinSizeRel`, `arm-none-eabi-gcc` 12.3.1)

`libhephaestus_drivers.a` contributes **0 bytes** of `.data` and **0 bytes** of `.bss` on all four targets:

| SoC Target | `libhephaestus_hal.a` (`.text`) | `libhephaestus_drivers.a` (`.text`) | Total `.text` | `.data` | `.bss` |
|---|---:|---:|---:|---:|---:|
| `stm32f207zgt6` (Cortex-M3) | 5,280 B | 76,409 B | **81,689 B** | 124 B | 4,349 B |
| `stm32f407zgt6` (Cortex-M4) | 5,284 B | 76,541 B | **81,825 B** | 124 B | 4,349 B |
| `stm32h743iit6` (Cortex-M7) | 4,508 B | 76,563 B | **81,071 B** | 116 B | 2,141 B |
| `zynq7000` (Cortex-A9) | 12,780 B | 124,593 B | **137,373 B** | 672 B | 101,985 B |

## Repository Layout

```
include/hephaestus/{core,drivers,hal}/   Public DI core, driver, and HAL headers
src/{core,drivers,<soc>}/                Portable IP drivers + thin SoC adapters
tests/{core,drivers,host,sim,emulation}/ Host unit tests, MMIO sim, Renode scripts
hw_tests/                                Opt-in bare-metal suites & startup code
cmake/                                   Compiler warnings, footprint, ARM toolchain
tools/                                   build.sh, release.sh, check_no_alloc, runners
docs/                                    Audit, traceability, capability & design docs
examples/consume_package/                Standalone find_package(hephaestus) consumer
```

## Documentation

- [docs/CAPABILITY_MATRIX.md](docs/CAPABILITY_MATRIX.md) — Honest per-SoC validation tiers (`Phys-PYNQ`, `Renode`, `QEMU`, `Reg-Sim`, `Hist-HW`, `Pending-HW`)
- [docs/AUDIT_REPORT.md](docs/AUDIT_REPORT.md) — Closed baseline (`AUD-01..04`, `DRV-01..13`) and M7 silicon/emulation findings (`M7-01..04`)
- [docs/SPEC_TRACEABILITY.md](docs/SPEC_TRACEABILITY.md) — Driver requirements & errata mapped to TRM/RFC sections
- [docs/DEPENDENCY_CONTRACT.md](docs/DEPENDENCY_CONTRACT.md) — Consumer clock/board/IRQ/bridge contracts
- [docs/PROGRESS.md](docs/PROGRESS.md) — Milestone-by-milestone completion record (`M0..M8`)
