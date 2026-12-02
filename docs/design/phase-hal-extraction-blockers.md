# HAL (Hephaestus) repository extraction — blockers

Status: **resolved for independent Hephaestus build** (2026-12-02). Do not create
the Hephaestus repository until review sign-off.

## Decisions applied

1. **Error contract** — `hal/inc/hal/error.hpp` (`hephaestus::hal::error`). Elysium
   keeps `common/inc/elysium/error_code.hpp` with identical numerics;
   `elysium/hal_error_compat.hpp` static_asserts the match.
2. **Clocks** — `hal/inc/hal/platform_clock.hpp`; HAL no longer links startup.
   Startup re-exports the contract and defines the symbols.
3. **Board GEM** — `boards/*/gem_{mac,phy}.cpp` build as `elysium::board_gem`,
   linked via the Elysium `elysium::hal` INTERFACE aggregator (not core `libhal`).
4. **CMake package** — `hal/` is a standalone project (`-DHEPHAESTUS_SOC=…`) with
   install/export (`hephaestus::hal`), helpers patterned on
   `~/sandbox/cpp/network-stack/cmake/charon.cmake`.
5. **SD façades** — public `hal::sdio_*` / `sd_spi_*` live in
   `platform/sd` (Elysium). Hephaestus exposes `hal::sd_host` /
   `sdio_hw_*` only and does **not** link Atlas (`storage/sd`).

## Validation

| Check | Result |
|-------|--------|
| `python3 build.py -t` | Pass |
| Cross F207 / F407 / H743 / pynq-z2 | Pass |
| Standalone `cmake -S hal -DHEPHAESTUS_SOC=<soc>` → `libhal.a` | Pass (all four SoCs) |

## Soft / non-blocking follow-ups (not extract blockers)

| Item | Notes |
|------|-------|
| `src/usb_msc.cpp` in HAL | MSC/BOT glue; not Iris. Peel to Iris later if desired. |
| Namespace still `elysium::hal` | Rename to `hephaestus::` can wait for repo cut. |
| Clock / GEM undefineds in `libhal.a` | By design: final image links startup + `board_gem`. |
| Host HAL mocks under `test/hal` | Stay with Elysium monorepo until Hephaestus grows its own tests. |
| F407 SDIO on-target `unsupported` | Validation limitation; see `phase-sd-f407-protocol-split.md`. |

## Standalone build

```bash
cmake -S hal -B build-hephaestus \
  -DCMAKE_TOOLCHAIN_FILE=cmake/arm-none-eabi-gcc.cmake \
  -DHEPHAESTUS_SOC=zynq7000   # or stm32f207zgt6 / stm32f407zgt6 / stm32h743iit6
cmake --build build-hephaestus
```

Elysium monorepo: `elysium::hal` = `hephaestus::hal` + `elysium::sd_facade`
(+ `elysium::board_gem` on Zynq).
