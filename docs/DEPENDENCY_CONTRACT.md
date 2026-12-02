# Hephaestus dependency contract

Hephaestus has **no** mandatory dependency on Elysium, Atlas, Iris, or Charon.

Consuming firmware must supply the following at **final link** (and board policy
at configure/link as noted).

## Platform clock symbols

Declared in `hephaestus/hal/platform_clock.hpp`:

| Symbol | Role |
|--------|------|
| `system_core_clock` | Core clock Hz (CMSIS-style) |
| `g_apb1_clock` | APB1 peripheral clock Hz |
| `g_apb2_clock` | APB2 peripheral clock Hz |

Typically defined by the product startup / `system_init` (Elysium today).

## Board GEM policy (Zynq-7000 only)

`gem.cpp` references board-provided symbols declared in
`hephaestus/hal/gem_mac.hpp` and `hephaestus/hal/gem_phy.hpp`:

| Symbol | Role |
|--------|------|
| `gem_mac_bot()` / `gem_mac_top()` | Station address words |
| `gem_phy_prefer100(phy_addr)` | PHY bring-up policy |
| `gem_phy_read_speed_duplex(...)` | Link status decode |

Supply these from the board package (Elysium `boards/<board>/gem_*.cpp`).

## IRQ bare-metal dispatch (Zynq HAL-only images)

`bare_irq.s` calls `hephaestus_hal_irq_dispatch`. Kernel images override the
IRQ entry; HAL-only images link the Hephaestus dispatch object.

## Configuration CMake cache

| Variable | Values |
|----------|--------|
| `HEPHAESTUS_SOC` | `stm32f207zgt6`, `stm32f407zgt6`, `stm32h743iit6`, `zynq7000`, or `host` (tests) |

## Intentionally outside Hephaestus

| Concern | Owner |
|---------|-------|
| SD card protocol (`storage/sd`) | Atlas (via Elysium façades today) |
| Public `sdio_*` / `sd_spi_*` façades | Elysium `platform/sd` |
| USB MSC BOT/SCSI (`usb_msc`) | Elysium compat until Iris |
| Startup, DTB, kernel, apps | Elysium |

## Hardware validation limitation

F407 SDIO on-target `unsupported` after CMD0/CMD8 remains documented in
`docs/design/phase-sd-f407-protocol-split.md` — not a Hephaestus extraction
regression.
