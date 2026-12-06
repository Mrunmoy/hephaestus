# Milestone M6 Design: High-Speed Connectivity (`zynq_gem`, `dwc2`, `chipidea`)

**Status:** Implementing  
**Target drivers:**
- `hephaestus::drivers::zynq_gem` (`include/hephaestus/drivers/gem_driver.hpp`, `src/drivers/eth/zynq_gem.cpp`) -> `src/zynq7000/gem.cpp`
- `hephaestus::drivers::dwc2_device` & `hephaestus::drivers::dwc2_host` (`include/hephaestus/drivers/usb_dwc2.hpp`, `src/drivers/usb/dwc2_device.cpp`, `src/drivers/usb/dwc2_host.cpp`) -> `src/stm32{f207zgt6,f407zgt6,h743iit6}/{usb,usb_ep0,usb_bulk,usb_host}.cpp`
- `hephaestus::drivers::chipidea_device` & `hephaestus::drivers::chipidea_host` (`include/hephaestus/drivers/usb_chipidea.hpp`, `src/drivers/usb/chipidea_device.cpp`, `src/drivers/usb/chipidea_host.cpp`) -> `src/zynq7000/{usb,usb_ep0,usb_bulk,usb_host}.cpp`

---

## 1. Authoritative Specifications & Traceability

| Driver | Specification Sections | Key Hardware Requirements & Errata |
|---|---|---|
| `zynq_gem` | `UG585 §16` (Gigabit Ethernet Controller), `UG585 Table B-1` (`SLCR.GEM0_CLK_CTRL`), `RTL8211E-VL` §8 | Clause-22 MDIO (`PHY_MAINT`), BMSR double-read for latched link-down, Realtek `INER`/`INSR` (regs `18`/`19`), TX/RX BD `USED`/`OWN`/`WRAP` bits with `DSB` ordering, `NET_CFG` speed/duplex + SLCR TX ref clock sync + re-lock (`0x767B`), `.dma_nc` descriptors + `core::dma_cache_ops` TX clean / RX invalidate, clean `deinit()` masking `IDR` & GIC line `54`. |
| `dwc2_device` / `dwc2_host` | `RM0033 §29`, `RM0090 §34`, `RM0433 §57` (`OTG_FS` / `USB2_OTG_FS`), `ES0005`, `ES0182`, `ES0392`, `USB 2.0 §9` | `GAHBCFG`/`GUSBCFG.PHYSEL+FDMOD+TRDT`/`GRSTCTL.CSRST+AHBIDL`, `GCCFG` F2/F4 (`PWRDWN/VBUSBSEN/NOVBUSSENS`) vs H7 (`PWRDWN/VBDEN` + `GOTGCTL BVALOEN/BVALOVAL` + `PWR_CR3 USB33DEN`), `DOEPINT.STUP` dispatch after `GRXSTSP PKTSTS=6` (and harvest completed IN ZLP on overlapping `SETUP` per USB 2.0 §5.5.5), EP0/EP1 `EPDISD` abort + TX FIFO flush, Iris `usb_protocol_bridge` parity across STM32F2/F4/H7. |
| `chipidea_device` / `chipidea_host` | `UG585 §15` (`USB Controller`), `UG585 Table B-1` (`APER_CLK_CTRL`), `EHCI 1.0 §3.5–3.6`, `TUSB1210`/`USB3320` ULPI | Fix **DRV-09**: `APER_CLK_CTRL` bit `2` = `USB0_CPU_1XCLKACT`, bit `3` = `USB1_CPU_1XCLKACT`; board hook isolation for SLCR unlock/relock + MIO46 `USB0_RESET_B` + ZedBoard `USB0_CLK_CTRL`; `PORTSC1.PHCD` wake before ULPI viewport ops; SLCR USB reset recovery for stuck `ULPI_VIEW.RUN`; `SUTW` setup tripwire before `ENDPTSETUPSTAT` W1C; `core::dma_cache_ops` (`clean_for_device` / `invalidate_from_device`) + aligned bounce buffer preventing stack cacheline tearing; EHCI QH/qTD enumeration & bulk MSC transfers with explicit error/timeout recovery. |

---

## 2. Audit Fixes Addressed in M6

1. **DRV-09 (`zynq7000/usb_host.cpp`)**:
   - Fixes wrong `SLCR.APER_CLK_CTRL` clock gate bit for USB0 (`bit 2` instead of `bit 3`).
   - Removes duplicated inline CP15 D-cache clean/invalidate assembly loops (`dcache_clean`/`dcache_invalidate`) in both `zynq7000/usb.cpp` and `zynq7000/usb_host.cpp`; replaces them with `core::dma_cache_ops` via `core::environment`.
   - Re-locks `SLCR` after clock/reset writes and separates board-specific MIO46 `USB0_RESET_B` and `USB0_CLK_CTRL` setup into `chipidea_board_hooks`.
   - Adds cache-aligned bulk bounce buffer inside `chipidea_host_arena` so caller unaligned buffers never tear adjacent stack variables during Cortex-A9 cache invalidation.
2. **DRV-12 (`zynq7000/gem.cpp`)**:
   - Extracts portable `zynq_gem` driver using injected `core::environment`, `zynq_gem_board_hooks`, and `gem_dma_arena` (non-coherent `.dma_nc` descriptor rings on Zynq, standard aligned buffers in host simulation, decoupled from raw physical address casts on 64-bit hosts).
   - Moves SLCR TX ref-clock setup into `board_hooks` and re-locks `SLCR`.
   - Adds full `deinit()` stopping MAC TX/RX (`NET_CTRL`), disabling all GEM IRQs (`IDR = 0x7FF`), disabling GIC IRQ `54`, and clearing PHY `INER`.
   - Exposes standard `hal::gem_rx_probe` telemetry cleanly without leaking Zynq-only global debug structures inside portable IP code.
3. **DRV-13 (`stm32f207` vs `stm32f407` vs `stm32h743`)**:
   - Unifies STM32F207 (`0x50000000`, IRQ `67`), STM32F407 (`0x50000000`, IRQ `67`), and STM32H743 (`0x40080000`, IRQ `101`) onto one portable `dwc2_device` driver with parameterized `dwc2_device_desc` (`dwc2_vbus_model::{f2_f4_vbusasen, h7_vbden}`).
   - Brings full Iris `usb_protocol_bridge.hpp` external Chapter 9 support to STM32F207 and STM32H743 alongside STM32F407, eliminating ~2,400 lines of duplicated DWC2 C++ files.
   - Refactors STM32H743 USB2 OTG FS Host onto portable `dwc2_host` with injected `core::environment` and `dwc2_host_board_hooks`.

---

## 3. Host / SoC Arena Design for 64-bit Simulation Safety

On 32-bit ARM targets, DMA descriptors carry 32-bit physical addresses (`static_cast<std::uint32_t>(uintptr)`). On 64-bit host test builds, stack/fixture buffer addresses may exceed 32 bits. Therefore:
- Portable drivers (`zynq_gem`, `chipidea_device`, `chipidea_host`) accept explicit pointer/arena structs (`gem_dma_arena`, `chipidea_device_arena`, `chipidea_host_arena`).
- Drivers write `static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(buf_ptr))` into hardware descriptor fields for target DMA execution AND always access CPU payload/descriptor memory through the typed arena pointers, never by dereferencing a truncated 32-bit hardware field.
- All driver and SoC facade classes remain trivially destructible (`static_assert(std::is_trivially_destructible_v<...>)`), zero-allocation, exception-free, and RTTI-free.
