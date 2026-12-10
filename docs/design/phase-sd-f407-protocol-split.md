# SD protocol / controller split (in-tree Atlas component)

This is the split record from before the repository cut. The published tree
does not contain `storage/sd` or `elysium::sd`. Bring-up is `sdio_hw_bringup`.

## Goal

Extract controller-independent SD card protocol into `storage/sd` (Atlas-bound).
HAL keeps registers, clocks, FIFO/DMA/IRQ. Public `hal/sdio.hpp` /
`hal/sd_spi.hpp` façades unchanged for Elysium consumers.

Architectural ownership (accepted):

| Concern | Owner |
|---------|-------|
| Generic block-device / FS / diskio / board policy | **Atlas** long-term for block_device; **Elysium** for board + diskio/FS today |
| Card protocol (native SD + SPI-mode) | **Atlas** (`storage/sd`) |
| Controller mechanisms | **Hephaestus** (HAL per SoC) |

## Specs

| Doc | Use |
|-----|-----|
| SD Physical Layer Simplified Specification v2.0 | CMD sequencing, R1/R3/R6/R7, CSD capacity |
| RM0090 §29 / RM0433 §54 / UG585 SDHCI | Host registers only (Hephaestus) |

## Seam

```
hal::sdio_* / hal::sd_spi_*   (façade, Elysium-facing)
    -> elysium::sd::* protocol (storage/sd)
    -> host_controller / spi_host (HAL implements)
    -> MMIO / DMA / SPI pipe
```

## Outstanding validation limitation (F407 SDIO)

On 2026-12-02, FK407 + ST-Link + `/dev/ttyUSB0`:

| Image | Result |
|-------|--------|
| Pre-split monolithic `sdio.cpp` | `sdio_init` → `unsupported` (-4) |
| Separated protocol + HAL host | identical failure |

CMD0 completed; CMD8 did not (CTIMEOUT/CCRCFAIL path → `unsupported`). This is
recorded as an **outstanding hardware validation limitation**, not a separation
regression. Extraction proceeds on host tests + independent `storage/sd` build.
Comprehensive on-target validation is deferred to the independent projects.

Destructive writes in `app/sdio-test` remain gated
(`MSOS_SDIO_ALLOW_DESTRUCTIVE_WRITES`); DTB `crash-dump-start-block = 16` is not
a verified safe region.

## Platform status

| Target | Native SDIO | SPI SD |
|--------|-------------|--------|
| F407 | Init + block I/O via `storage/sd` | Init + block I/O via `storage/sd` |
| F207 | Same | Same |
| H743 | Init + block I/O via `storage/sd` (IDMA/FIFO host) | Stub (`unsupported`) |
| Zynq | Init + block I/O via `storage/sd` (SDHCI host) | Stub (`unsupported`) |

The repository cut is done. Host and cross checks for this tree are
`./tools/build.sh`. See `phase-hal-extraction-blockers.md` for the closed
extraction notes.
