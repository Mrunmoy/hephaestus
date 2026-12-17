# STM32F746 port (NUCLEO-F746ZG)

This document covers the STM32F746ZGT6 port: what is implemented, what was qualified on hardware, what needs a fixture, and what changed in shared code. The work lives on the `feature/stm32f746-support` branch. It starts from v0.2.0, `11b77d36b8ffef08f225d82f356f9316404b8417`.

The port is a plain Hephaestus SoC: descriptors, a HAL binding (`src/stm32f746zgt6/`), and portable drivers that take a descriptor and a `core::environment`. It has no dependency on Elysium, an OS, a scheduler, or any application. Library and HAL code never allocate, throw, or use RTTI. The `arm` build checks this for every SoC.

## Qualification states

| State | Meaning here |
|---|---|
| PASS | Ran on the NUCLEO-F746ZG and checked by something other than the driver under test: host traffic, pad sampling, an independent timer, the console after a reset, or an SWD read-back. |
| FAIL | Ran and did not meet the check. |
| NOT APPLICABLE | The F746 has no such block, or the block does not fit this HAL. |
| NOT PRESENT | The silicon has it, but the Nucleo has nothing attached to it (no socket, no device, no transceiver). |
| FIXTURE REQUIRED | A hardware run is possible, but only with external wiring or a device that is not on the bench. None was invented. |
| BLOCKED | Could not proceed for a reason outside this port. |
| NOT RUN | Not attempted in this work. |

"Reg-Sim" means the production driver ran against `sim_mmio_bus` in the host suite. It is never counted as hardware evidence.

## Board and probe identity

| Item | Observed |
|---|---|
| Target | STM32F746ZGT6. DBGMCU IDCODE `0x10016449` (DEV_ID `0x449`, REV_ID `0x1001`); flash size register 1024 KiB. |
| Probe | Onboard ST-LINK/V2.1, USB `0483:374b`, serial `0670FF505453707867236025`. The runners refuse any other serial and check IDCODE before loading. |
| Console | ST-LINK VCP, `/dev/serial/by-id/usb-STMicroelectronics_STM32_STLink_0670FF505453707867236025-if02`, USART3 at 115200. |
| PHY | LAN8742A at MDIO address 0, ID `0x0007:0xC131`; RMII, 100 Mbit/s full duplex to host interface `enp0s31f6`. |
| Flash firmware | The Charon qualification firmware was in flash before this work and is still there. See "Persistent modifications". |

Every image is RAM-loaded (`hw_tests/startup/stm32f746zgt6/linker_ram.ld`). The vector table, code and data are in SRAM1, and the stack and DMA arena are in DTCM. The runners use ST's OpenOCD from STM32CubeIDE with `connect_assert_srst`: `reset halt`, then `load_image` + `verify_image`, then MSP/PC from the image vector table, then `resume`. They finish with `reset run`, which returns the board to its flash firmware. Every serial read and OpenOCD call has a timeout, and each load has one bounded retry.

## Platform capability inventory

| Area | Implementation | State | Evidence |
|---|---|---|---|
| RCC clock tree | `stm32f7_clock_tree`: HSE bypass 8 MHz (ST-LINK MCO), PLL to 216 MHz with over-drive, AHB 216, APB1 54, APB2 108, 48 MHz from PLLQ. | PASS | `clock-tree-216mhz`; CPU clock measured against TIM5 at 216.00 MHz. |
| Clock gating / reset | `stm32_rcc` F7 table (AHB1/2/3, APB1/2 enable and reset). Additive tokens in `clock_control.hpp`. | PASS (every qualified peripheral is gated through it) | All suite cases. |
| GPIO / AF | `stm32_gpio` ports A..K, AF0..15. | PASS | `gpio-leds-pad-readback`, AF use in the TIM/SPI/I2C/CAN/USART/ETH cases. |
| IRQ / NVIC | `nvic_controller`; lowercase weak vector names in `startup.s` (for example `eth_irq_handler`, `exti15_10_irq_handler`). | PASS | EXTI, DMA2, ETH, SPI3 IRQ and WWDG EWI paths dispatched on hardware. |
| DMA | `stm32_dma_v2` DMA1/DMA2 streams (F4-style IP). | PASS | `dma2-m2m-sram1-cached`, `dma2-m2m-dtcm-to-sram1`, `dma2-irq-complete`, SPI3 DMA rx. |
| Memory reachability | `stm32f746_memory.hpp`: DTCM, SRAM1, SRAM2, ITCM, flash AXIM/ITCM views, with each DMA master's reach. | PASS | `dma-memory-map`; ETH on a DTCM arena and on a SRAM1 arena. |
| Cache maintenance | `cortex_m7_dcache_ops`, 32-byte lines; refuses ranges that do not cover whole lines. | PASS | `cache-ic-dc-enabled`. Two driver bugs this check exposed were fixed (see "Defects found"). |
| Barriers | DSB/ISB through the cache ops and around the MPU/VTOR setup in `system_init`. | PASS (implied by every DMA-plus-cache case) | — |
| Ownership | `ownership_registry`; drivers return `k_device_owned` when a failed stop leaves hardware owning memory. | Reg-Sim; on hardware every stop/deinit returned `k_ok` | `eth-stop-deinit`; consumer `eth_stop_rc=0`, `eth_deinit_rc=0`. |
| Device ID | `stm32_system_info`: DEV_ID, REV_ID, flash size, 96-bit UID, reset cause from RCC_CSR. | PASS | `sysinfo-device-id`. |

## Peripheral capability inventory

| Peripheral | Implementation | State | Evidence and notes |
|---|---|---|---|
| GPIO | All ports | PASS | LD1/LD2/LD3 driven and read back on the pad. |
| EXTI | `stm32_exti` with SYSCFG EXTICR; lines 0..23 (16..23 internal: PVD, RTC, OTG/ETH wake-up, LPTIM1) | PASS | Software trigger, NVIC dispatch through `exti15_10`, release. |
| Timers / PWM | `stm32_tim_channels` TIM1..TIM14 | PASS | TIM3 CH3 PWM on PB0, duty measured on the pad: 247 per mille for a 25 % setting. |
| Timer capture | Same driver | PASS | TIM5 CH4 captures LSI through the remap: 31280 Hz (31341 Hz on an earlier run). |
| RTC | `stm32_rtc` on LSE | PASS | LSE start, time set to 23:59:57, rolls over midnight to the next day. The backup domain is reset afterwards. |
| IWDG | `stm32_iwdg` | PASS | Refresh keeps it alive for 1500 ms. The host sees the first boot byte 255.9 ms after refreshing stops. RCC_CSR afterwards is `0x24000000` (IWDGRSTF set). |
| WWDG | `stm32_wwdg` | PASS | Timeout 19418 µs, window 4854 µs. A closed-window refresh is refused, 104 open-window refreshes, 16 early-wakeup refreshes, and deinit is refused once started. The host sees the first boot byte 64.0 ms after refreshing stops. RCC_CSR is `0x44000000` (WWDGRSTF). |
| U(S)ART | `stm32_uart` v2 IP, USART1..6 | PASS | USART3 is the console for every image. |
| RS-485 driver enable | `stm32_uart::configure_rs485` / `disable_rs485` (new) | PASS (DE timing on the pad) | USART6 DE on PG8: 103.9 µs pulse for DEAT = DEDT = 1 bit plus a 10-bit frame (104.2 µs expected), active high and active low. Bus traffic through a transceiver: FIXTURE REQUIRED. |
| UART7 / UART8 | Clock-gateable only | NOT RUN | `hal::uart_id` has no UART7/8. See the proposals. |
| SPI | `stm32_spi` F7 variant (FIFO, DS field, FRXTH), SPI1..6 | PASS (master side) | SPI3: MOSI decoded from the SCK/MOSI pads matches the 8 bytes sent; MISO reads `0xFF` with a pull-up and, through a cached DMA buffer, `0x00` with a pull-down. A data exchange with a slave: FIXTURE REQUIRED. |
| I2C | `stm32_i2c_v2`, I2C1..4 | PASS (error contract) | I2C1 scan of 0x08..0x77 on an empty bus returns NACK 112/112 and the controller stays usable. A transfer to a device: FIXTURE REQUIRED. |
| bxCAN | `stm32_bxcan` CAN1/CAN2 with shared filter bank | PASS (silent loopback) | 16 frames on each instance in silent-loopback mode. CAN_RX needs a pull-up for the 11-recessive-bit sync even in loopback; this is documented in `can_driver.hpp`. Physical bus: FIXTURE REQUIRED (no transceiver). |
| Ethernet | `stm32_eth` MAC + DMA descriptors, `eth_phy` clause 22 | PASS | See "Ethernet". |
| USB OTG FS | `dwc2_device` / `dwc2_host` on `0x50000000` | FIXTURE REQUIRED | Core ID read on hardware: GSNPSID `0x4F54320A`, CID `0x00002000`. GOTGCTL.BSVLD = 0: CN13 has no cable, so there is no VBUS. Enumeration not run. |
| USB OTG HS | Not bound | NOT PRESENT | Core ID read: GSNPSID `0x4F54320A`, CID `0x00002100`. The Nucleo has no ULPI PHY, and the HS core's embedded FS PHY pins are not brought to a connector. |
| Iris (USB) | — | NOT RUN | Needs the OTG FS fixture above. No Iris build was linked. |
| SDMMC1 | `k_stm32f746_sdmmc1_desc` with the F4-style SDIO protocol driver | NOT PRESENT | The Nucleo has no SD socket. Reg-Sim only. |
| ADC | `stm32_adc` ADC1..3 | PASS | DAC1 to ADC1 on PA4 at three codes, worst error 28 LSB. |
| DAC | `stm32_dac` DAC1 CH1/CH2 | PASS | Same case. |
| CRC | `stm32_crc` | PASS | MPEG-2 golden value. |
| RNG | `stm32_rng` | PASS | 64 words, no seed or clock error, not stuck. |
| Flash | `stm32_flash_v1` F7 sector map (4x32, 1x128, 3x256 KiB) | PASS | Sector 7 (blank on entry): 4 KiB program in 15.7 ms, verified through the D-cache, then erased (1088 ms) and blank again. |
| FMC | Not implemented | NOT PRESENT | No external memory on the Nucleo. |
| QUADSPI | Not implemented | NOT PRESENT | No QSPI flash on the Nucleo. |
| DCMI | Not implemented | NOT PRESENT | No camera connector. |
| SAI | Not implemented | NOT PRESENT | No codec. |
| LTDC, DMA2D, SPDIFRX, HDMI-CEC, LPTIM | Not implemented | NOT RUN | Outside this assignment. |
| BDMA | — | NOT APPLICABLE | H7 only. `bdma_*` returns `k_no_sys`. |

## Ethernet

The driver uses DMA descriptor rings, store-and-forward, and an RX IRQ notification. Checksum offload is configurable, and the qualification images keep it off so the host checks software checksums. The arena can be in DTCM (uncached, reachable by the ETH master) or SRAM1 (cached; the driver cleans and invalidates whole lines).

| Run | Target | Host (independent) |
|---|---|---|
| `hephaestus_stm32f746_eth`, DTCM arena | 11/11 PASS; 0 TX, RX, overflow or fatal errors | ping 100x56 and 20x1472 with DF set: all replied. UDP echo port 7: 400/400 content-checked. Burst of 2000x1024: 2000 echoed, 13.92 Mbit/s goodput. `ip neigh` MAC `02:43:48:46:07:46`. |
| `hephaestus_stm32f746_eth_sram1`, SRAM1 arena | 11/11 PASS | Same checks pass. Burst: 1987/2000 echoed, `rx_buffer_unavailable` counted during the burst (informational; the burst has no flow control). |
| Charon v0.2.0 consumer (`qualification/charon_consumer`) | 20/20 PASS | ARP resolves the board MAC. Ping 50x56 and 10x1472 with DF set. UDP echo 200 content-checked plus 1472-byte payloads. TCP echo of 5x64 KiB, every byte checked, about 2.47 Mbit/s per connection. 0 retransmits. |

The Charon consumer is a separate CMake project. It finds the installed Hephaestus package and the published `charon-v0.2.0-arm-cortex-m4` release through `find_package` and does not use the Hephaestus source tree, apart from the RAM startup files (see its README). Its adapter implements `charon::pal::frame_driver` on `stm32_eth`: `send_frame`, `recv_frame`, `link_up`, `mac_address`, `mtu`, `capabilities`. Charon was not modified. The M4F archives link into the M7 image because the ABI matches (hard-float, VFP argument passing, single precision).

## Defects found during qualification

| Defect | Where | Fix | Commit |
|---|---|---|---|
| ETH TX cleaned `length` bytes from the buffer start. A partial line made `cortex_m7_dcache_ops` refuse the clean as a no-op, so the MAC sent stale bytes from a SRAM1 arena. | `stm32_eth::send` | Clean `round_up(length, line)`, capped at the buffer size; static_assert on the buffer size. | `3a2b712` |
| Flash program invalidated a partial line, so the same refusal left stale cached reads after programming. | `stm32_flash_v1::program` | Widen to whole lines. | `3a2b712` |
| DMA ownership check sized a non-incrementing memory side as `count` elements, so every half-duplex SPI DMA returned `k_invalid` with the D-cache on. | `stm32_dma_v2::start_transfer`, `stm32_spi` | A fixed address owns one whole line. The SPI dummies are 32-byte aligned objects. | `c99eb63` |
| The RAM-image stack sat above `.dma_buffers` and grew into the ETH descriptors. The Charon stack used more than 8 KiB, and the result was an ETH DMA fatal bus error. | `hw_tests/startup/stm32f746zgt6/linker*.ld` | Stack first in DTCM, `_stack_size` overridable with `--defsym`. The consumer uses 16 KiB and measured 9400 bytes used. | `19d13e7` |

Each fix has a host test (Reg-Sim) except the linker script, which the consumer run and the reruns of the suite and ETH images cover.

## Changes to shared code

The port avoided changing shared interfaces where it could. The changes outside `src/stm32f746zgt6/`, `hw_tests/`, `qualification/` and the new F746-only headers are:

| File | Change | Compatibility | Other consumers |
|---|---|---|---|
| `include/hephaestus/drivers/uart_driver.hpp`, `src/drivers/uart/stm32_uart.cpp` | Added `stm32_uart_rs485_config`, `configure_rs485`, `disable_rs485`. | Additive. The v1 IP returns `k_no_sys`. | F207, F407 (v1, `k_no_sys`), H743 (v2, usable, not run on hardware). |
| `include/hephaestus/drivers/dma_driver.hpp`, `src/drivers/dma/stm32_dma_v2.cpp` | Records per-stream increment flags; a non-incrementing side is checked and maintained as one owned line. | Behaviour change only for non-incrementing memory sides, which previously failed with a cache and over-sized the range without one. | F207, F407, F746, H743. H743 is Reg-Sim only for this change. |
| `include/hephaestus/drivers/spi_driver.hpp`, `src/drivers/spi/stm32_spi.cpp` | F7 FIFO/DS variant; line-sized DMA dummies (private layout). | Private members only, plus additive F7 handling selected by descriptor. | F207, F407, F746. |
| `src/drivers/eth/stm32_eth.cpp`, `src/drivers/flash/stm32_flash_v1.cpp` | Whole-line maintenance. | No API change. Without a cache there is no effect. | ETH: F746 (new driver). Flash: F207, F407, F746. |
| `include/hephaestus/drivers/clock_control.hpp`, `src/drivers/clock/stm32_rcc.cpp` | Additive clock tokens and an F7 gate table. | Additive. | All STM32. |
| `include/hephaestus/drivers/flash_driver.hpp`, `sd_driver.hpp`, `adc_driver.hpp`, `usb_dwc2.hpp`, `crc/gpio/i2c/rng/rtc/timer/watchdog_driver.hpp` | F746 descriptor declarations and F7 variants. | Additive. | — |
| New portable drivers: `can_driver.hpp`, `dac_driver.hpp`, `eth_driver.hpp`, `eth_phy.hpp`, `exti_driver.hpp`, `system_info.hpp`, `tim_channel_driver.hpp`, `wwdg_driver.hpp`, `stm32f7_clock_tree.hpp` | New headers and sources. | Additive; descriptors exist only for F746 so far. | — |
| `CMakeLists.txt`, `CMakePresets.json`, `cmake/toolchains/arm-none-eabi-gcc.cmake`, `src/CMakeLists.txt`, `examples/CMakeLists.txt`, `hw_tests/CMakeLists.txt` | Added `stm32f746zgt6` to the SoC list, presets `cross-stm32f746[-release]`, the Cortex-M7 FPv5-SP ABI, sources, examples board, hw images. | Additive entries in lists other ports also edit, which can conflict textually with the RP2040 branch. | RP2040 work (not merged or modified here). |
| `tools/build.sh`, `tools/release.sh`, `tools/test_release.py` | F746 added to the cross-build, consume and package loops. | Additive list entries; same conflict note. | Same. |
| `tools/fetch_specs.py` | F746 reference definitions (section 2b). | Additive. | — |

### Proposals not implemented (owner decision)

1. **UART7/UART8 in `hal::uart_id`.** The F746 and H743 have them. Adding enumerators changes a public enum that every port switches on. Proposal: append `uart7 = 7`, `uart8 = 8`. Ports without them return `k_invalid`, as they already do for out-of-range ids. Consumers: all HAL `uart.cpp` bindings, examples.
2. **RTC wakeup/alarm EXTI line ownership.** EXTI lines 17 (RTC alarm) and 22 (wakeup) are shared between `stm32_exti` and `stm32_rtc`. Today neither claims them. Proposal: the RTC driver claims its line in `ownership_registry` when it enables an alarm or wakeup IRQ.
3. **Public per-SoC environment.** `soc::env()` is internal. An external integrator (the Charon consumer, Elysium) has to rebuild the IRQ guard, NVIC and microsecond clock. Proposal: install a small `hephaestus/soc/stm32f746zgt6/env.hpp` exposing a `core::environment&` and the board clock values.
4. **Installed startup files.** `startup.s`, `system_init.cpp` and the linker scripts are reused by path. Proposal: install them under `share/hephaestus/stm32f746zgt6/` as examples, not as library code.

None of these was done, because each changes a shared interface or the package layout that other ports also own.

## Elysium integration contract

What an RTOS such as Elysium has to provide or respect to use this port:

- **Environment.** Construct drivers with a `core::environment` whose `irq_guard` is the kernel's critical section, whose `irqs` is the kernel's NVIC owner, and whose `clock` is the kernel tick or a 64-bit microsecond source. `hal::clock_us()` is 32-bit and wraps after about 71.6 minutes.
- **Vectors.** Handlers are weak, lowercase symbols in `startup.s` (for example `eth_irq_handler`, `dma2_stream0_irq_handler`, `exti15_10_irq_handler`, `can1_rx0_irq_handler`). The kernel either defines them or installs its own vector table and calls the driver IRQ entry points.
- **Memory.** DMA buffers in DTCM need no maintenance. Buffers in SRAM1/SRAM2 must own whole 32-byte lines; the drivers return `k_invalid` rather than maintain a shared line. ITCM RAM is reachable only by the CPU (RM0385 §2.1.6); `stm32f746_memory.hpp` gives the reach of every region.
- **Ownership.** `k_device_owned` from `stop`, `release` or a DMA abort means hardware may still write the buffer. The kernel must not free or reuse it until a later call returns `k_ok`.
- **Clocks.** `system_init` (or the kernel's equivalent) must set the tree that `stm32f7_clock_tree` describes. The drivers read bus frequencies from the clock-control interface and never assume them.
- **No hidden threads, heap, or exceptions.** Everything is polled or IRQ-driven through the injected environment. IRQ callbacks run in handler context.

## Persistent modifications and restoration

| What | Change | Restoration | Verified |
|---|---|---|---|
| Flash sector 7 (`0x080C0000`, 256 KiB) | Erased, programmed 4 KiB, erased again. It was blank on entry; the Charon firmware ends at offset `0x5B690`. | Erased to blank. | The full 1 MiB flash was read before and after over SWD. SHA-256 `2371c663399ce6f2475f09cc6542f67a7d9bfab53c694e38563b73c28c0e9a38` both times. |
| Backup domain (RTC, LSE, BKP registers) | LSE on, RTC set. | `RCC_BDCR.BDRST` at the end of the image. | BDCR was `0` on entry and after the run. |
| RCC_CSR reset flags | IWDG/WWDG flags left set by the reset tests. | Not restored; these are status flags cleared by software (Charon does not clear them). | Volatile; read in the reports. |
| Option bytes, RDP, write protection | Not touched. | — | — |
| Everything else | RAM images only. | `reset run` after each run returns to the flash firmware. | Each runner checks that the Charon console banner comes back. |

The board was not power-cycled. No full-chip erase was done. The probe identity and IDCODE were checked before every load.

## Fixtures that would close the remaining items

| Item | Fixture |
|---|---|
| USB OTG FS device/host, Iris | USB cable on CN13 (and a host-side Iris peer). |
| CAN bus | Two CAN transceivers on CAN1/CAN2, or one transceiver and a bus analyser. |
| RS-485 traffic | An RS-485 transceiver on USART6 (TX PC6, RX PC7, DE PG8). |
| SPI data exchange | A slave device, or a jumper from PC12 (MOSI) to PC11 (MISO) for loopback. |
| I2C device transfer | Any I2C target on PB8/PB9. |
| SDMMC | An SD card breakout on the SDMMC1 pins. |

## References

The reference PDFs are gitignored and fetched by `tools/fetch_specs.py`, which has the source URLs. Hashes below are from the copies used for this work.

| ID | Document | Revision | Pages | SHA-256 |
|---|---|---|---:|---|
| ST-RM0385 | STM32F75xxx/F74xxx reference manual | Rev 9, February 2025 | 1713 | `125e7ef09c12132d8a32febf4dfafe7ac8aeed33e0d396a0959461f7b8959995` |
| ST-ES0290 | STM32F74xxx/F75xxx errata | Rev 7, July 2019 | 28 | `e70ab05c8aea6e3d0df590e5c17e2838a9936c85f83ad48af9f6390b5e174113` |
| ST-DS10916 | STM32F745xx/F746xx datasheet | Rev 5, July 2025 | 230 | `23a9ec5dfd13ea2ec9d776f75a03e32d25a7bf49ef2d5438a36157e6d97c23fa` |
| ST-AN4667 | STM32F7 system architecture and performance | Rev 4, February 2017 | 56 | `3a785580a090ef00bd2139b7d415e57879fb3717fefa7aca21c862ab62ef71da` |
| ST-AN4839 | Level 1 cache on STM32F7 and STM32H7 | Rev 2, March 2018 | 13 | `01734d24d506926e110f7e43dc993b05ad1a9f11ceeaf06b474e3e585e9f5d93` |
| ST-UM1974 | STM32 Nucleo-144 boards user manual | Rev 11, August 2025 | 88 | `f65943a7382eeb3e59524abb0ac0d7ae9843fdc87840cfa526f97f9fcea21d5e` |
| MCHP-LAN8742A | LAN8742A datasheet, DS00001989A | 2015 | 124 | `6bba9e47b1297f53069e8a9336cf8a719f3ed0a2a1f6a00eba83fcb006e07554` |

The Charon F746 harness was used only as a reference for board facts (pins, PHY address, TIME-WAIT setting); no code was copied from it. `docs/SPEC_MANIFEST.md` has not been regenerated for these entries in this work; run `python3 tools/fetch_specs.py` to regenerate it.

Hardware logs: `docs/evidence/f746-nucleo/`.
