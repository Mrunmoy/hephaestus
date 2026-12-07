# M12 boundaries: USB, storage, and PCIe

The eight-hour PYNQ endurance image was built from the tree committed as `579225c`.
This note does not treat that run as evidence for later commits.

## USB

Iris (`usb-stack`) already owns USB protocol and its own controllers:

- `iris::pal::host_controller` / `device_controller` are the stack-facing contracts.
- `iris::drivers::dwc2::dwc2_hcd` and `dwc2_dcd` program Synopsys DWC2.
- `iris::drivers::chipidea::chipidea_hcd` and `chipidea_dcd` program ChipIdea.
- `iris::host::host_stack` owns enumeration, addressing, configuration, and class dispatch.

Iris states that PHY and VBUS setup belong to the board. That is the Hephaestus side
of the boundary: clocks, pin mux, PHY power, and VBUS, through `dwc2_board_hooks` and
the ChipIdea board hooks. Hephaestus does not need to grow another HCD, and Iris does
not need to link Hephaestus to enumerate a device.

Hephaestus still has a standalone DWC2 and ChipIdea host for firmware that does not
use Iris. A caller that wants raw pipes, and not the legacy MSC helper, uses:

- `enumerate_device` or its own control transfers via `control`
- `configure_bulk_pipe(in, max_packet)`
- `bulk_in` / `bulk_out`

`enumerate_msc` remains a legacy helper. It is not required. The host test
`BulkPipeIsConfiguredWithoutMscState` covers the pipe primitive. No Iris headers
are included. Neither library depends on the other.

No further USB controller API is added in this pass.

## Storage

`hal::sd_host` is the controller contract a future MMC/eMMC stack would call.
Hephaestus does not implement card protocol.

Already exposed, and sufficient as the controller surface:

- `send_command` / `response` for none, short, R3, and 136-bit responses
- `set_data_clock`
- `begin_read_transfer` / `complete_read_transfer`
- `begin_write_transfer` / `complete_write_transfer`
- `finish_transfer` / `abort_transfer`
- Zynq multi-block SDMA read (`sdio_hw_sdma_read_blocks`), read-only on the card

Not a Hephaestus protocol feature, and not added here: CID/CSD parsing, RCA
assignment, bus-width switching policy, HS200/HS400 training, or RPMB. Those belong
with the card stack. Zynq-7000, STM32F207, STM32F407, and STM32H743 have no
Hephaestus PCIe controller. None is added. An NVMe stack would sit on a future
PCIe endpoint driver that this tree does not pretend to have.

## Cache

BDMA and MDMA now use the same `dma_cache_ops` seam as DMA2 and PL330. The H743
hardware image enables the instruction cache only, so the earlier SRAM4 copy did
not prove data-cache coherency. Host register simulation records the clean and
invalidate calls.

## Selective link

Zynq-7000 MinSizeRel archives, linked with `--gc-sections` and a caller that
references one HAL entry point:

| Caller | `.text` | `.data` | `.bss` | Drivers pulled |
|---|---:|---:|---:|---|
| `gpio_init` only | 3448 | 64 | 44 | `zynq_gpio` |
| `usb_host_init` only | 5884 | 72 | 2308 | `chipidea_host` |

The GPIO image does not contain GEM, SDHCI, SPI, I2C, PL330, or USB. The USB
image does not contain GPIO or GEM. The USB `.bss` is the controller's static
queue-head arena. `check_no_alloc.py` is clean on both archives. Selecting an
SoC is the CMake `HEPHAESTUS_SOC` switch. Unused drivers inside that SoC's
static archives are left out of the link when the caller does not reference them.
