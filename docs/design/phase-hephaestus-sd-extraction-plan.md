# Hephaestus / Atlas SD extraction plan (investigation only)

The extraction is finished. This file is the investigation record. SD bring-up
in the published tree is `sdio_hw_bringup`. Card-protocol code is not in this
repository.

## Goal

Separate SD/SDIO responsibilities for Hephaestus extraction **without** changing
on-target behaviour. No implementation in this phase.

Naming used here:

| Layer | Role (USB analogy) |
|-------|--------------------|
| **Hephaestus** | Host-controller mechanisms (registers, clocks, pins, DMA/IRQ) |
| **Atlas** | SD/MMC (and SPI-mode) card protocol + block sequencing |
| **Elysium** | Board/DTB, `block_device` adapters, FS, apps, recovery policy |

## Current inventory (exact sources)

### Shared public HAL surface

| API | File |
|-----|------|
| SDIO block + card info + transfer mode | `hal/inc/hal/sdio.hpp` |
| SPI SD (reuses `sdio_error` / `sdio_card_info`) | `hal/inc/hal/sd_spi.hpp` |

### Per-SoC monolithic drivers (mechanism + protocol mixed)

| Target | SDIO host | SPI SD |
|--------|-----------|--------|
| F407 | `hal/src/stm32f407zgt6/sdio.cpp` (~995 LOC) | `hal/src/stm32f407zgt6/sd_spi.cpp` (~525 LOC) |
| F207 | `hal/src/stm32f207zgt6/sdio.cpp` | `hal/src/stm32f207zgt6/sd_spi.cpp` |
| H743 | `hal/src/stm32h743iit6/sdio.cpp` (~823 LOC) | `hal/src/stm32h743iit6/sd_spi.cpp` |
| Zynq | `hal/src/zynq7000/sdio.cpp` (~1093 LOC) | `hal/src/zynq7000/sd_spi.cpp` |

Typical F407 SDIO TU contents today:

- **Mechanism:** GPIO AF (`config_gpio_pins`), POWER/CLKCR, `send_command` / STA poll,
  FIFO fill/drain, `start_sdio_dma` / `stop_sdio_dma` (DMA2 S6 Ch4) —
  `hal/src/stm32f407zgt6/sdio.cpp` (~L132–609).
- **Protocol:** `card_init` (CMD0/8/ACMD41/CID/RCA/CSD/SELECT/ACMD6), `parse_csd_capacity`,
  CMD17/24/18/25 sequencing, `block_to_addr` — same file (~L255+, `card_init`, public
  `sdio_read_*` / `sdio_write_*`).
- **IRQ:** F4/F2/H7 SDIO paths are **polled** (STA / DATAEND). Zynq uses
  **IRQ-assisted** waits (`arm_sdio_irq`, `irq_adapter_line_enable`) —
  `hal/src/zynq7000/sdio.cpp`, design `docs/design/phase-46g-zynq-sdio-irq.md`.

### Block device + filesystem

| Piece | File |
|-------|------|
| `block_device` vtable | `fs/inc/fs/types.hpp` (~L144–162) |
| SDIO → block | `fs/inc/fs/diskio_sdio.hpp`, `fs/src/diskio_sdio.cpp` (retry + `sdio_init` recover) |
| SPI → block | `fs/inc/fs/diskio_spi.hpp`, `fs/src/diskio_spi.cpp` |
| FS consumers | `fs/src/fat.cpp`, LittleFS, HFS+; apps `fs-service` / `fs-cli` / `fs-test` |

DTB transport select: `boards/stm32f407zgt6.dts` `/sdio/bus` (`"sdio"` | `"spi"`);
documented in `docs/design/phase-spi-sd.md`.

### Design / validation anchors

| Evidence | Where |
|----------|--------|
| F407 SDIO 5/5 on-target | `docs/design/phase-sdio.md` (`MSOS_SUMMARY:sdio:5/5:PASS`) |
| F407 SPI SD 5/5 + FS demos | `docs/design/phase-spi-sd.md` |
| DMA mode + poll fallback | `docs/design/phase-33-latency-sdio-dma.md`; `app/sdio-test` |
| Host unit tests | `test/hal/test_sdio.cpp` (26 cases), `test/hal/test_sd_spi.cpp` (7) |
| Diskio unit tests | `test/fs/test_diskio_sdio.cpp` (7), `test/fs/test_diskio_spi.cpp` (4) |
| HW apps | `app/sdio-test`, `app/spi-sd-test`, `app/pynq-sdio-test` |
| Zynq SDHCI + IRQ | `docs/design/phase-41-path-a-zynq-sdio.md`, `phase-46g-zynq-sdio-irq.md` |

## Separation boundaries

```
[App / fs-cli / fs-service]          Elysium
        |
[fs::block_device + diskio_*]        Elysium (integration)
        |
[Atlas: card init + CMD R/W policy]  Atlas (portable)
        |
[Hephaestus: host controller ops]    Hephaestus (per SoC)
        |
   SDMMC/SDIO/SDHCI or SPI byte pipe
```

| Concern | Today | Target owner |
|---------|-------|--------------|
| Clocks, pins, POWER/CLKCR or SDHCI base, FIFO/IDMA/SDHCI buffer | Inside each `sdio.cpp` | **Hephaestus** |
| `send_command` / response / data engine / DMA start+wait / IRQ latch | Same | **Hephaestus** |
| CMD0…ACMD6 init, CSD parse, RCA, capacity, CMD17/24/18/25(+CMD12) | Duplicated per SoC (+ SPI variant) | **Atlas** |
| SPI CS/clocks/R1 framing | `sd_spi.cpp` | **Hephaestus** SPI pipe + **Atlas** SPI-mode protocol |
| `sdio_set_transfer_mode` / DMA fallback counters | HAL public | Hephaestus capability; Atlas requests mode |
| `diskio_*` LBA window, retries, latency L1 hooks | `diskio_sdio.cpp` | **Elysium** |
| FAT/LittleFS/HFS+, DTB `bus=` | `fs/`, boards | **Elysium** |

## Ownership summary

### Hephaestus

- STM32 SDIO/SDMMC register host (F2/F4/F7-class + H7 IDMA).
- Zynq SD0 SDHCI host (incl. existing IRQ-assisted complete path).
- Optional SPI master + CS GPIO as a **byte/block pipe** (no card policy).
- DMA channel binding, bounce buffers, IRQ enable/W1C — chip-local.
- No `#include` of Iris/Atlas FS types; no FAT knowledge.

### Atlas

- SD Physical Layer init / identify / select / bus-width / block R/W sequencing.
- Shared `parse_csd_capacity` (today copy-pasted F407/H743/Zynq).
- SPI-mode command set (CMD0/8/ACMD41/58/16/17/24) as an alternate protocol
  front-end over a Hephaestus SPI pipe.
- Portable unit tests (mock host controller), independent of Elysium.

### Elysium (stays)

- `elysium::fs::block_device` and `diskio_sdio` / `diskio_spi` (and USB diskio).
- Transient bus recovery policy (`recover_sdio` → re-init) in `diskio_sdio.cpp`.
- Board DTS `bus` selection, apps (`sdio-test`, `spi-sd-test`, `fs-*`).
- Thin shims preserving today’s `hal::sdio_*` / `hal::sd_spi_*` symbols during
  migration so existing tests and HW apps keep linking.

## Minimum change sequence (preserve HW validation)

Do **not** rewrite all four `sdio.cpp` trees in one step.

1. **Freeze contracts** — Keep `hal/inc/hal/sdio.hpp` and `sd_spi.hpp` as the
   Elysium-facing façade until Atlas APIs are proven.
2. **Extract Atlas pure helpers first** — Move `parse_csd_capacity` (+ optional
   CMD index constants / response helpers) to a shared TU with host tests; call
   from F407/H743/Zynq (behaviour-identical). Cite optional note already in
   `phase-41-path-a-zynq-sdio.md` (~L367).
3. **Define Hephaestus host ops (narrow)** — Mechanism-only interface, e.g.
   set_power/clock/bus_width, submit_cmd, start_block_xfer, poll/wait complete,
   read/write FIFO or DMA. Implement by **lifting** existing private helpers out
   of F407 `sdio.cpp` first (smallest proven target: `docs/design/phase-sdio.md`
   5/5 PASS).
4. **Rebind Atlas card_init + block I/O** onto that F407 Hephaestus ops object;
   façade `sdio_init` / `sdio_read_block` become one-liners. Re-run
   `test/hal/test_sdio.cpp` + `app/sdio-test` on F407 before touching H743/Zynq.
5. **Port H743** (IDMA default per `phase-33`) and **Zynq** (IRQ wait per
   `phase-46g`) as alternate Hephaestus backends behind the same ops.
6. **SPI path** — Hephaestus SPI pipe; Atlas SPI-mode protocol; keep
   `sd_spi_*` façade + `diskio_spi` + `app/spi-sd-test` 5/5 gate
   (`phase-spi-sd.md`).
7. **Leave diskio/FS untouched** until façades are stable; only then optionally
   point diskio at Atlas directly and deprecate HAL card APIs.

## Non-goals (this extraction)

- USB / Iris / MSC.
- New SD features (UHS, 8-bit MMC, SDIO function cards).
- Forcing Zynq on-target enum if still environment-blocked (`phase-41` notes).
- Moving FAT/HFS+ into Atlas or Hephaestus.

## Risks / preserve-function checklist

| Risk | Mitigation |
|------|------------|
| F407 1-bit vs 4-bit board quirk | Keep F407 bus-width policy in Atlas config fed by Elysium/DTB; do not “fix” in Hephaestus |
| H743 FIFO write broken / IDMA required | Hephaestus H7 backend keeps IDMA default (`phase-33`) |
| DMA bounce / CCM vs AXI | Stay in Hephaestus; Atlas only sees buffers |
| diskio retry re-init | Remains Elysium; must still call façade `sdio_init` |
| Mock HAL tests only record calls | Keep link-time mocks on façade until Atlas has its own mocks |

## Acceptance for a later implementation PR

- Host: existing `test/hal/test_sdio.cpp` / `test_sd_spi.cpp` / diskio tests green.
- Target: F407 `app/sdio-test` still `MSOS_SUMMARY:sdio:…:PASS`; SPI path
  `spi-sd-test` 5/5 if exercised; H743 DMA read/write cases from `sdio-test`
  still pass where hardware is available.
- No public FS API break (`block_device`, `sdio_block_device*`).

## Cite

- SD Physical Layer Simplified Spec (init / CMD set) — already reflected in
  `docs/design/phase-sdio.md`, `phase-spi-sd.md`
- RM0090 SDIO; RM0433 SDMMC; UG585 SDIO/SDHCI
- On-target evidence files listed above
