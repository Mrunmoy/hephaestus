# Hephaestus

[![CI](https://img.shields.io/badge/CI-self--hosted-lightgrey)](.github/workflows/ci.yml)
![C++20](https://img.shields.io/badge/C%2B%2B-20-blue)
![License: MIT](https://img.shields.io/badge/license-MIT-green)

Register-level hardware abstraction library (**HAL**) for STM32F207, STM32F407,
STM32H743, and Zynq-7000 (Cortex-A9). Extracted from the Elysium / ms-os
monorepo; freestanding C++20 (`-fno-exceptions -fno-rtti`).

Namespace: `hephaestus::hal`.

## Design pillars

- **Mechanisms only:** clocks, pins, MMIO, DMA/IRQ, FIFO/IDMA/SDHCI buffers.
- **No product policy:** board MAC/PHY, startup, FS, networking stacks, and SD
  card protocol live with the consumer (Elysium / Atlas / Iris / Charon).
- **Independent package:** configure, build, install, and `find_package(hephaestus)`.

## Quick start

```bash
nix develop
cmake --preset host-debug && cmake --build --preset host-debug
ctest --preset host-debug --output-on-failure
```

Cross-build one SoC:

```bash
cmake --preset cross-zynq7000 && cmake --build --preset cross-zynq7000
# also: cross-stm32f207, cross-stm32f407, cross-stm32h743
```

Install and consume:

```bash
cmake --install build/cross-stm32f407 --prefix /tmp/hephaestus
cmake -S examples/consume_package -B build/consume -DCMAKE_PREFIX_PATH=/tmp/hephaestus
cmake --build build/consume
```

## Repository layout

```
include/hephaestus/hal/   Public headers
src/<soc>/                SoC implementations
tests/host/               GoogleTest driver mocks/tests
cmake/                    Helpers + arm-none-eabi toolchain
docs/                     Design notes + dependency contract
examples/consume_package/ find_package smoke
```

## Consumer contracts

See [docs/DEPENDENCY_CONTRACT.md](docs/DEPENDENCY_CONTRACT.md) for clock symbols,
board GEM hooks, and items intentionally left outside this repository.

## History

Git history for `hal/` and `test/hal/` was preserved from ms-os via
`git filter-repo`. USB MSC protocol sources were removed from the active tree
(remain in Elysium until Iris). Original HAL sources remain in Elysium until
reintegration is validated.
