# HAL (Hephaestus) repository extraction — blockers

Status: **closed.** The independent repository is published. GitHub release
`v0.1.0` is the initial release. The public namespace is `hephaestus`.
Build and test with `./tools/build.sh`. The notes below are the extraction
decisions, not the current tree layout.

## Decisions recorded at extraction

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

## What changed after the cut

| Earlier note | Current tree |
|---|---|
| `python3 build.py` and `cmake -S hal` | `./tools/build.sh` from the repository root |
| Namespace still `elysium::hal` | `hephaestus::core`, `hephaestus::drivers`, `hephaestus::hal` |
| Host mocks stay in another repository | `tests/host` and `tests/drivers` are in this repository |
| Public `sdio_*` façades live elsewhere | Bring-up in this tree is `sdio_hw_bringup` |
| F407 SDIO on-target `unsupported` | Still a validation limit; see `phase-sd-f407-protocol-split.md` |

Clock symbols and the four GEM board hooks are supplied by the final image.
`docs/DEPENDENCY_CONTRACT.md` is the current contract.
