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

The examples and `hw_tests/startup/<soc>/system_init.cpp` define them. A product image can supply its own definitions at link time.

## Board GEM policy (Zynq-7000 only)

`gem.cpp` references board-provided symbols declared in
`hephaestus/hal/gem_mac.hpp` and `hephaestus/hal/gem_phy.hpp`:

| Symbol | Role |
|--------|------|
| `gem_mac_bot()` / `gem_mac_top()` | Station address words |
| `gem_phy_prefer100(phy_addr)` | PHY bring-up policy |
| `gem_phy_read_speed_duplex(...)` | Link status decode |

The application supplies them. `examples/gem_link` defines the four hooks in the example itself.

## IRQ bare-metal dispatch (Zynq HAL-only images)

`bare_irq.s` calls `hephaestus_hal_irq_dispatch`. Kernel images override the
IRQ entry; HAL-only images link the Hephaestus dispatch object.

## Configuration CMake cache

| Variable | Values |
|----------|--------|
| `HEPHAESTUS_SOC` | `stm32f207zgt6`, `stm32f407zgt6`, `stm32h743iit6`, `zynq7000`, or `host` (tests) |

## STM32F746 integration

The environment, vector-name, DMA-memory and `k_device_owned` rules for an RTOS using the F746 port are in `docs/design/stm32f746-port.md` ("Elysium integration contract").

## Intentionally outside Hephaestus

| Concern | Owner |
|---------|-------|
| SD card filesystem protocol | Not in this repository. Bring-up is `sdio_hw_bringup` |
| USB class protocols | Not in this repository. Host and device primitives stay on the Hephaestus drivers |
| Example startup and linker scripts | `hw_tests/startup/<soc>/`, shipped in a release archive as `startup/` |

## Hardware validation limitation

F407 SDIO on-target `unsupported` after CMD0/CMD8 remains documented in
`docs/design/phase-sd-f407-protocol-split.md` — not a Hephaestus extraction
regression.
