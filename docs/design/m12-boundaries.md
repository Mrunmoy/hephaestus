# M12 boundaries: USB, storage, and PCIe

The first eight-hour PYNQ endurance log is a FAIL and is stored in
`docs/evidence/pynq-soak-579225c-8h/`. The analysis is
`docs/design/pynq-soak-579225c-analysis.md`. That FAIL is not evidence for a
later image. The corrected pass is `docs/evidence/pynq-soak-ab7f75e-8h/`.
The development commit ids in those folder names are not ancestors of
published `main`.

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
use Iris. Those primitives live on `dwc2_host` and `chipidea_host`:

- `init` enables clocks, pins, PHY, and port power through the board hooks
- `wait_device` waits for connect and drives the port reset
- `control` moves a setup packet and its data stage
- `configure_bulk_pipe(in, max_packet)` stores that direction's packet size and clears its toggle
- `bulk_in` / `bulk_out` use the stored size

`hal::usb_host_*` forwards init, wait, control, and bulk. It does not declare
`configure_bulk_pipe`. The HAL bulk sizes are whatever `usb_host_enumerate_msc`
programmed. A caller that owns enumeration uses the driver object. `control` and
bulk return `k_invalid` until `wait_device` has seen a device. ChipIdea `control`
accepts at most 256 data bytes, the arena control buffer. DWC2 `control` uses the
caller buffer.

`enumerate_msc` remains a legacy helper. The host test
`BulkPipeIsConfiguredWithoutMscState` covers the pipe primitive. No Iris headers
are included. Neither library depends on the other.

No further USB controller API is added in this pass.

## Storage

`hal::sd_host` is the controller contract a future MMC/eMMC stack would call.
Hephaestus does not implement card protocol.

Already exposed, and sufficient as the controller surface:

- `send_command` / `response` for none, short, R3, and 136-bit responses
- `set_data_clock`. On F2, F4, and H7 this rewrites the clock divider and leaves the bus 1-bit. On Zynq it also sends CMD55+ACMD6 with argument 2 and, when that succeeds, sets the host 4-bit bit. An MMC caller has to treat that Zynq call as SD bus-width setup plus the data clock.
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

## Correctness fixes on this branch

Register-simulation tests cover each item. None of them has been flashed, and
none of them is claimed as silicon evidence.

- MDMA writes `CxIFCR` before programming a copy and again on completion or
  timeout, so a sticky `CTCIF` cannot complete the next transfer (RM0433 §14.5.2).
- BDMA polls `CCR.EN` after writing it to 0 before touching `CNDTR`, `CPAR`, or
  `CMAR` (RM0433 §16.6.3).
- PL330 treats a channel that is still Stopped as complete only when
  `INT_EVENT_RIS` is set. A program counter left inside the reused microcode is
  the previous run. A timeout invalidates the destination.
- ChipIdea queue-head horizontal link type is `01b` (QH). The previous constant
  was `10b`, which is a split-transaction isochronous TD (EHCI §3.3.1).
- ADC3 timer and one-shot DMA use DMA2 with DMAMUX1 request 115 (RM0433 Table 103
  and Table 124). The DMA2 peripheral master can read the AHB4 data register.
  DMAMUX2 request 17 is the BDMA alternate. `arm()` stays 8-bit and one-shot, so
  circular 16-bit ADC3 is not routed onto BDMA. The request id is recorded as
  `k_bdma_req_adc3` and is not written by that one-shot path.
- DWC2 bulk OUT writes the non-periodic FIFO in chunks of the words `HNPTXSTS`
  currently has free, so a 512-byte packet does not wait for the whole buffer to
  fit. A NAK clears the flag and sets `CHENA` again inside the same transfer budget.
- Zynq SDMA reads clean the caller buffer, invalidate it, then invalidate it
  again after the transfer. Controller bursts accept 4-byte alignment (EN247).
  Cache maintenance does not. With a 32-byte line, a buffer that does not own
  every line it touches is rejected before any clean or invalidate. A 512-byte
  block is a multiple of 32, so the pointer must be 32-byte aligned. GEM packet
  bytes are rounded up only inside the driver-owned 1536-byte buffer.

## H743 data-cache image

`hw_tests/stm32h743_dcache.cpp` builds `hephaestus_stm32h743_dcache.elf`. It turns
on the Cortex-M7 data cache, copies 32 bytes through BDMA inside SRAM4, and
checks the whole destination and the whole next dirty line (`0xC3` in every
byte). It repeats the copy with a second pattern, arms DMAMUX2 request 17
(RM0433 Table 128) on a spare SRAM4 line so the channel stays enabled, stops
that channel, and copies a third pattern. The earlier one-byte flash (destination
`0xA0`, sentinel byte `0xC3`, CCR.DC set) is a different image and stays in
`docs/evidence/phys-h743/stm32h743_dcache_uart.txt`. The expanded image passed
on the attached H743: three copies returned 0, every destination mismatch
index was 32, every sentinel mismatch index was 32, the armed channel showed
EN=1, stop returned 0 with EN=0, and CCR.DC was set. Log:
`docs/evidence/phys-h743/stm32h743_dcache_full_uart.txt`. The shared
`system_init` still enables the instruction cache only.

ADC3 sample acquisition uses the internal reference, not a pin. RM0433 Table
209 connects VREFINT to ADC3 VINP[19]. `enable_vrefint` sets ADC3_CCR.VREFEN
(bit 22, §25.7.2) in the same write as CKMODE, before ADEN. The silicon image
read 1463 from that channel and DMA delivered 1450, 1452, 1454, and 1456
(spread 6, delta from the polled read 13). That is
`docs/evidence/phys-h743/stm32h743_silicon_vrefint_uart.txt`. The earlier
route-only log does not record these samples.

## Buffer lease

`hal::error::k_io` and `k_timed_out` are quiesced failures: the engine was
observed idle, and the caller may reuse the buffer. `k_device_owned` (`-2002`)
means the device may still access that memory. The same split is
`sdio_error::device_owned` for SD hosts, and `k_dma_flag_held` for a DMA
interrupt. `k_dma_flag_half` and `k_dma_flag_full` publish one half of a
circular buffer while `EN` stays set. `k_dma_flag_complete` is only the
terminal case, after `EN` has been observed clear. That split does not depend
on `invalidate_on_done`. A memory-to-peripheral circular transfer reports
`k_dma_flag_full` while `EN` is set and does not invalidate the buffer the CPU
wrote. If a transfer error is set and disabling the stream does not show `EN`
clear, the handler reports `k_dma_flag_held` alone.

Each half is its own CPU window. A buffer whose base and length are multiples
of the cache line can still have halves that are not. A 96-byte buffer aligned
to 32 bytes is the example: each half is 48 bytes, and the second half starts
16 bytes into a line. `start_transfer` rejects that before it sets `EN`. An
odd element count is rejected for the same reason. If a half or full interrupt
arrives for a window that does not own its lines, the handler reports
`k_dma_flag_held` and does not invalidate that range.

`deinit_stream` and PL330 `deinit` release the ownership slot only after the
engine is observed idle. A failed stop leaves the callback, the buffer
identity, and the slot in place. `start_transfer` does not return `k_io` for a
bus fault after the enable store until a following disable has observed `EN`
clear. The same rule applies to H7 `dma_start` and `transfer_dma` after
`ADSTART`: if the DMA stream cannot be stopped, the result is `k_device_owned`.

SDHCI SDMA follows SD Host Controller Spec v3.00 §2.2.19 (DMA status enable,
bit 3), §2.2.9 (DAT Line Active) and the 512 KB boundary restart. H7 IDMA
waits for `SDMMC_STA.DPSMACT` (RM0433, bit 12) after `IDMAEN` is cleared. GEM
shutdown waits for TX descriptor bit 31 (UG585 §16.3.2) before the ring is
rewritten.

## Selective link

`examples/standalone/gpio_only.cpp` and `usb_host_only.cpp` link as
`hephaestus_zynq_gpio_only` and `hephaestus_zynq_usb_host_only` on the Zynq-7000
MinSizeRel preset, with the real startup and `--gc-sections`. Unused peripheral
IRQ handlers are weak and return false, so the shared GIC fan-out does not pull
a driver the caller never references. A full suite that calls the driver still
gets the strong handler. Measured with `arm-none-eabi-size`:

| Caller | `.text` | `.data` | `.bss` | Drivers in the image |
|---|---:|---:|---:|---|
| `gpio_init` only | 5744 | 72 | 59720 | `zynq_gpio` |
| `usb_host_init` only | 9688 | 80 | 71680 | ChipIdea host and the device object that shares `usb.cpp` |

The GPIO image contains no GEM, SDHCI, SPI, I2C, PL330, or USB symbols. The USB
image contains no GEM, SDHCI, PL330, GPIO, or Cadence SPI/I2C symbols. `.bss`
includes the startup stack reservation. Selecting an SoC is the CMake
`HEPHAESTUS_SOC` switch.
