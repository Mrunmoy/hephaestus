# Milestone M3 Design: Core and Common Peripherals

**Status:** Implemented. This note is the M3 design record. Build with `./tools/build.sh`.  
**Applies to:** `hephaestus::drivers` (portable C++20 IP drivers) and SoC bindings (`stm32f207zgt6`, `stm32f407zgt6`, `stm32h743iit6`, `zynq7000`)  
**Governing Specs:** `ST-RM0033`, `ST-ES0005`, `ST-RM0090`, `ST-ES0182`, `ST-RM0433`, `ST-ES0392`, `ST-PM0253`, `XILINX-UG585`, `XILINX-EN247`

---

## 1. Objectives & Defect Remediations

Milestone M3 extracts every core/common peripheral driver into portable, dependency-injected C++20 classes in `include/hephaestus/drivers/` and `src/drivers/`, eliminating F207/F407/H743 code duplication while preserving the existing `hephaestus::hal::*` procedural and interrupt-vector ABI.

Key defects from `docs/AUDIT_REPORT.md` resolved in M3:

1. **Unbounded hardware polling loops (`AUD-03`)**:
   - STM32 IWDG (`PVU`, `RVU`), STM32 RTC (`LSIRDY`, `LSERDY`, `INITF`, `ALRAWF`, `RSF`), STM32 RNG (`DRDY` loop), and STM32/Zynq `timer_delay_us` previously spun indefinitely or used raw un-timed loop counters.
   - Remediation: all register waits use `core::wait_register_bits` / `core::wait_register_any` bounded by `core::monotonic_clock` timeout and `max_polls`, returning `error::k_timed_out` or `error::k_io`.
2. **Duplicated IP logic across F207/F407/H743 (`AUD-02`) & missing H743 CRC/RNG**:
   - Remediation: one parameterized IP driver per peripheral family (`stm32_gpio`, `stm32_rcc`, `stm32_crc`, `stm32_rng`, `stm32_iwdg`, `stm32_rtc`, `stm32_timer`) driven by immutable SoC descriptors (`stm32f207`, `stm32f407`, `stm32h743`), unlocking real hardware CRC (`RM0433 §21`, `0x58024C00`) and RNG (`RM0433 §34`, `0x48021800`) on STM32H743.
3. **Undefined behavior, silent truncation & missing parameter validation**:
   - `gpio` previously shifted `1U << pin` for `pin >= 16` or out-of-range ports (`UB`). Now validated against `port_count`, `pin < 16`, `af < 16` (`STM32`), or `mio < 54` (`Zynq` MIO, or `54..117` when EMIO enabled).
   - `crc_compute(nullptr, len > 0)` previously dereferenced `nullptr`. Now guarded (`k_invalid`).
   - `timer_pwm_*` on basic timers (`TIM6`, `TIM7`, `RM0090 §19`, `RM0433 §42`) previously wrote reserved offsets (`CCMR`, `CCER`, `CCR`). Now explicitly rejected (`k_invalid` / `k_no_sys`).
   - 16-bit timers (`TIM3`, `TIM4`, `TIM6`, `TIM7`) previously truncated `period > 0xFFFF`. Now validated cleanly (`k_invalid` on class API).
   - `stm32_rtc` previously lacked bounds validation on calendar fields (`hours >= 24`, `month == 0 || month > 12`, etc.) and cleared `RTC_ISR.ALRAF` via RMW (`&= ~(1 << 8)`), risking unintentional clearing of `rc_w0` flags like `RSF` (`RM0090 §26.6.4`).
   - `stm32_rtc` now implements `ES0182 §2.4.3` / `RM0090 §26.3.6` shadow-register read sequence (`RTC_TR` followed by `RTC_DR`) and waits for `RSF` before reading.
4. **Non-atomic RMW & locking defects**:
   - `zynq_gpio` (`UG585 §14.2`, `B.19`) used non-atomic RMW on `DATA`; switched to hardware-atomic `MASK_DATA_LSW` / `MASK_DATA_MSW` (`0x00..0x1C`) and complete `reset_pin` tri-stating (`OEN`, `DIRM`).
   - `zynq_slcr` (`UG585 §25.2`, `B.28`) previously left SLCR unlocked (`0xDF0D`); now wraps unlock + RMW + readback + re-lock (`0x767B`) under `irq_lock_guard`, and implements `SPI0/1`, `I2C0/1`, `SDIO0/1`, `USB0/1`, `GEM0/1`, `QSPI`, `DMAC` clock gating plus clock-tree frequency queries (`CPU_1x`, `UART_REF`, `WDT_CLK`).
   - `zynq_swdt` (`UG585 §8.4`, `B.31`) preserves `MODE.IRQLN=3` and `MODE[6:4]=0x4`, checks `reload_value <= 0x0FFF`, and coordinates `WDT_CLK_SEL` through `clock_gate`/locked SLCR.
   - `stm32_rcc` implements the mandatory post-enable register readback delay (`ES0005 §2.1.11`, `ES0182 §2.1.13`, `RM0090 §5.2.12`).
   - `zynq_global_timer` (`UG585 §8.1`, `EN247 AR47545`) reads `HI-LO-HI` atomically for 64-bit time, rejects `periph_hz < 1 MHz`, and avoids single-shot comparator mode.
   - `cache_a9` (`zynq7000`) guards `size == 0`, integer overflow (`addr + size`), and checks `execution_domain::authorized_userspace` before privileged CP15 ops (`k_perm`).

---

## 2. Layered Ownership & ABI Compatibility

- `include/hephaestus/drivers/*.hpp` + `src/drivers/**/*.cpp` compile into `hephaestus_drivers` (both `host` and all 4 ARM SoCs, freestanding `-fno-exceptions -fno-rtti`, trivial destructors -> zero `__cxa_atexit` and zero `operator delete`).
- Each driver class accepts a `core::environment` reference (plus optional `core::ownership_registry*` and lease ID), enforces explicit `init()` / `deinit()` lifecycle, tracks error/recovery counters where appropriate, and propagates explicit `std::int32_t` / `core::result<T>` errors.
- Each `src/<soc>/*.cpp` holds only SoC-specific descriptors, architecture IRQ guard / NVIC / GIC / CP15 policies, and the legacy procedural `hephaestus::hal::*` wrappers and C IRQ handlers (`tim*_irq_handler`, `ttc_irq_handler`, `rtc_alarm_irq_handler`), keeping 100% compatibility with Elysium and `tests/host`.

---

## 3. Specification Traceability Summary

| Driver | Spec Sections | Key Hardware Semantics Applied |
|---|---|---|
| `stm32_rcc` | `RM0033 §6.3`, `RM0090 §7.3`, `RM0433 §8.7`, `ES0005 §2.1.11`, `ES0182 §2.1.13` | `irq_lock_guard` around RMW, mandatory register readback after clock enable, `bit_pos < 32` bounds check |
| `zynq_slcr` | `UG585 §25.2`, `Table 25-10`, `B.28` | `SLCR_UNLOCK=0xDF0D`, `APER_CLK_CTRL` bits `0..24`, `UART_CLK_CTRL`, `WDT_CLK_SEL`, `SLCR_LOCK=0x767B` |
| `stm32_gpio` | `RM0033 §7`, `RM0090 §8`, `RM0433 §11` | `A..I` (F2/F4) / `A..K` (H7), atomic `BSRR` set/clear, guarded `MODER/OTYPER/OSPEEDR/PUPDR/AFR` RMW |
| `zynq_gpio` | `UG585 Ch. 14`, `B.19` | MIO `0..53` (banks `0..1`), optional EMIO `54..117` (banks `2..3`), atomic `MASK_DATA_LSW/MSW`, `DATA_RO` input read |
| `stm32_crc` | `RM0033 §4`, `RM0090 §4`, `RM0433 §21` | `DR=0x00`, `IDR=0x04`, `CR=0x08` (`RESET=bit 0`), `nullptr` check, `clock_gate` + lease |
| `stm32_rng` | `RM0033 §20`, `RM0090 §24.3.2`, `RM0433 §34.3.5/34.3.7` | Bounded poll, `CEIS`/`SEIS` fault detection, TRM `RNGEN` toggle recovery, non-zero `DR` verification |
| `stm32_iwdg` | `RM0033 §19`, `RM0090 §21`, `RM0433 §45` | `KR=0x5555/0xAAAA/0xCCCC`, bounded `SR.PVU`/`SR.RVU` waits, `reload <= 0x0FFF`, `prescaler <= 6` |
| `zynq_swdt` | `UG585 §8.4`, `B.31` | `MODE[ZKEY=0xABC]`, `IRQLN=3`, reserved `[6:4]=0x4`, `CONTROL[CKEY=0x248]`, `RESTART=0x1999`, `STATUS` |
| `stm32_rtc` | `RM0033 §22`, `RM0090 §26`, `RM0433 §46`, `ES0182 §2.4.3`, `ES0392 §2.11.1` | Bounded `LSIRDY`/`LSERDY`/`INITF`/`RSF`/`ALRAWF`, `rc_w0` safe `RTC_ISR` clearing, `TR`->`DR` read sequence, EXTI 17 + NVIC 41 |
| `stm32_timer` | `RM0033 §14-16`, `RM0090 §18-19`, `RM0433 §39,42` | 32-bit (`TIM2,5`) vs 16-bit (`TIM3,4,6,7`), basic timer (`TIM6,7`) PWM rejection, TRGO `CR2.MMS`, bounded `delay_us` |
| `zynq_ttc` | `UG585 §8.5`, `B.32` | TTC0/TTC1 6x16-bit channels, `ISR` clear-on-read, `CPU_1x` query via `clock_gate`, optional waveform PWM via `MATCH_1`, bounded `delay_us` |
| `zynq_global_timer` | `UG585 §8.1`, `EN247 AR47545`, `A9 MPCore §4.4` | Atomic `HI-LO-HI` 64-bit read, `PERIPHCLK/2` validation (`>= 1 MHz`), free-running mode (avoids AR47545) |
| `cache` | `ARMv7-A/R TRM`, `PM0253 §4.8.4` | Zero-size and `uintptr_t` overflow guards, `authorized_userspace` `k_perm` rejection, Cortex-M7 `SCB->DCCMVAC/DCIMVAC` + A9 CP15 |

---

## 4. Test & Validation Plan (TDD)

Every driver class has standalone production-code GoogleTest coverage in `tests/drivers/` backed by `hephaestus::sim::sim_mmio_bus` and `sim_environment`:

- Initialization, double-init / re-init, deinit / shutdown lifecycle.
- Exact register offset, bitfield, unlock-key, W1C/W0C, and readback checks.
- Boundary conditions (`pin=0/15`, `mio=0/53/54`, `16-bit` vs `32-bit` timer periods, `reload=0/4095`, midnight/leap BCD dates, 64-bit counter rollover).
- Invalid parameters (`nullptr`, out-of-range ports/channels/IDs, PWM on `TIM6/7`, bad calendar values, insufficient `clock` frequency).
- Interrupt dispatch (`timer`, `ttc`, `rtc_alarm`) and single-shot / one-pulse disarming.
- Bounded timeouts and cancellation (`PVU`/`RVU`, `INITF`, `LSIRDY`, `RSF`, `ALRAWF`, `RNG DRDY`, `delay_us` stall).
- Contention and ownership isolation via `core::ownership_registry` (`k_busy`, cross-owner `k_perm`, release on `deinit`).
- Error injection & recovery (`SEIS` seed recovery + persistent `SEIS`/`CEIS` failure, `sim_mmio_bus` bus-fault injection, `sim_clock_gate` failure injection).
- Repeated operations & multi-thread concurrency stress under ThreadSanitizer.
