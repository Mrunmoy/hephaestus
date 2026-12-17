![Hephaestus](assets/banner.png)

[![CI](https://github.com/Mrunmoy/hephaestus/actions/workflows/ci.yml/badge.svg)](https://github.com/Mrunmoy/hephaestus/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/Mrunmoy/hephaestus?label=release)](https://github.com/Mrunmoy/hephaestus/releases)
![C++20](https://img.shields.io/badge/C%2B%2B-20-blue)
![Platforms](https://img.shields.io/badge/platforms-STM32F207%20%7C%20STM32F407%20%7C%20STM32F746%20%7C%20STM32H743%20%7C%20Zynq--7000-informational)
![Zero Heap Alloc](https://img.shields.io/badge/heap%20alloc-0%20bytes-brightgreen)
![Sanitizers](https://img.shields.io/badge/sanitizers-ASan%20%2B%20UBSan%20%2B%20TSan-brightgreen)
[![License: MIT](https://img.shields.io/badge/license-MIT-green)](LICENSE)

Register-level C++20 drivers for STM32F207ZGT6, STM32F407ZGT6, STM32F746ZGT6, STM32H743IIT6, and Zynq-7000 (PYNQ-Z2 and ZedBoard). The library is freestanding: no exceptions, no RTTI, and no heap in the core.

Public namespaces are `hephaestus::core`, `hephaestus::drivers`, and `hephaestus::hal`. Installed CMake targets are `hephaestus::hal` and `hephaestus::drivers`.

## Obtain and build

Nix is optional. If `cmake`, `g++`, `ninja`, and `arm-none-eabi-g++` are on `PATH`, the scripts use them.

```bash
./tools/build.sh debug
./tools/build.sh arm
./tools/build.sh examples
cmake --preset cross-stm32f407-release
cmake --build --preset cross-stm32f407-release
cmake --install build/cross-stm32f407-release --prefix /tmp/hephaestus
```

`./tools/build.sh` does not flash a board. `./tools/release.sh package` writes local tarballs under `dist/` and does not publish.

## Smallest application

This is the host-side installed-package check. It does not touch device memory.

```cpp
#include "hephaestus/hal/error.hpp"

int main()
{
    return hephaestus::hal::error::k_ok == 0 ? 0 : 1;
}
```

```cmake
find_package(hephaestus REQUIRED CONFIG)
add_executable(app main.cpp)
target_link_libraries(app PRIVATE hephaestus::hal)
```

A board application enables the clock, then uses the HAL. STM32F407 PC13 is the LED used by `examples/gpio_blink`:

```cpp
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/rcc.hpp"

int main()
{
    hephaestus::hal::rcc_enable_gpio_clock(hephaestus::hal::gpio_port::C);
    hephaestus::hal::gpio_config led{};
    led.port = hephaestus::hal::gpio_port::C;
    led.pin = 13;
    led.mode = hephaestus::hal::pin_mode::output;
    hephaestus::hal::gpio_init(led);
    hephaestus::hal::gpio_set(led.port, led.pin);
}
```

Cross examples, startup, and linker scripts are under `examples/`. See [examples/README.md](examples/README.md) for the per-SoC matrix, wiring, and which calls are read-only.

DMA examples call `release_stream`, `release_buffer`, or BDMA `stop`. When the status is `k_device_owned`, the buffer stays with the engine.

## What is implemented

Peripheral support and the difference between silicon, Renode, QEMU, and register simulation are in [docs/CAPABILITY_MATRIX.md](docs/CAPABILITY_MATRIX.md).

Host tests, sanitizers, and the five-SoC cross build are run by `./tools/build.sh`. Renode and QEMU are `./tools/build.sh emulate`. Physical logs are under `docs/evidence/`. A passing host test or a link is not a silicon result.

STM32H743 SDMMC1 multi-block IDMA was qualified on silicon for eight hours (`docs/evidence/h743-sdmmc-8h/`). The final line is `idma_xfers=1428859`, `injected_errs=47`, `recovered_errs=47`, `fallbacks=0`, `unexpected_errs=0`, `integrity_violations=0`, `sentinel_violations=0`, verdict PASS. The same image's 64-sector write rate was 4.00 MiB/s after IDMA and 0.35 MiB/s on the single-block path. Production driver commit `ac3ecda`. Qualification image `eb587d3`. F207, F407, and ZedBoard SD remain outstanding.

STM32F746 was qualified on a NUCLEO-F746ZG from RAM images only (`docs/evidence/f746-nucleo/`). The per-peripheral PASS, FIXTURE REQUIRED and NOT PRESENT states are in `docs/design/stm32f746-port.md`. The Nucleo has no SD socket, so F746 SDMMC is not qualified.

`./tools/build.sh arm` prints the MinSizeRel footprint. `libhephaestus_drivers.a` contributes no `.data` or `.bss`. The table below is the v0.1.0 measurement, which predates the F746 port. v0.2.0 footprints, F746 included, are the ones the release package prints.

| SoC | `.text` | `.data` | `.bss` | Flash | RAM |
|---|---:|---:|---:|---:|---:|
| STM32F207 | 98715 | 132 | 4837 | 98847 | 4969 |
| STM32F407 | 98921 | 132 | 4837 | 99053 | 4969 |
| STM32H743 | 99157 | 136 | 3905 | 99293 | 4041 |
| Zynq-7000 | 164585 | 672 | 102073 | 165257 | 102745 |

## Layout

```
include/hephaestus/     public headers
src/drivers/            portable drivers
src/<soc>/              SoC adapters
examples/               applications
hw_tests/startup/       startup and linker scripts used by the examples
tools/build.sh          build, test, examples, emulation
tools/release.sh        local packages and the publication gate
```

Further contracts: [docs/DEPENDENCY_CONTRACT.md](docs/DEPENDENCY_CONTRACT.md), [docs/CODING_STANDARD.md](docs/CODING_STANDARD.md), [CONTRIBUTING.md](CONTRIBUTING.md).
