// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// NUCLEO-F746ZG platform and peripheral qualification image. Built for RAM loading
// (linker_ram.ld): nothing is written to flash, backup registers, or option bytes, and a
// reset returns to whatever firmware is in flash. Every case uses on-chip paths only (no
// external wiring): the console is the ST-LINK VCP on USART3 (PD8/PD9), observed by the host.
//
// Observations per case:
//   - sysinfo: DBGMCU_IDCODE, flash size, UID, compared with the host's SWD reads.
//   - clock: 216/54/108 MHz plan, DWT cycle count against the TIM5 microsecond clock, and the
//     console baud rate itself (the host decodes 115200 baud from the USART3 APB1 divider).
//   - gpio: LD1/LD2/LD3 (PB0/PB7/PB14) output data read back through the input buffer.
//   - exti: software trigger of line 13 (PC13, B1) dispatched through the EXTI15_10 vector.
//   - dma: DMA2 memory-to-memory copies cached SRAM1 -> SRAM1 and DTCM -> SRAM1 with the
//     D-cache on; the driver's clean/invalidate path is what makes the copy visible.
//   - adc/dac: DAC1 OUT1 drives PA4 and ADC1 IN4 samples the same pad.
//   - pwm: TIM3 CH3 drives PB0 (LD1) in AF2 and the pad is sampled through IDR.
//   - lsi: TIM5 CH4 captures LSI through TIM5_OR; LSI must lie in the DS10916 range.
//   - can: bxCAN1 and bxCAN2 in silent loopback (no transceiver involved).
//   - crc/rng: CRC-32/MPEG-2 golden vectors; RNG data ready and not constant.

#include "common/test_harness.hpp"
#include "hephaestus/drivers/can_driver.hpp"
#include "hephaestus/drivers/dac_driver.hpp"
#include "hephaestus/drivers/exti_driver.hpp"
#include "hephaestus/drivers/stm32f746_memory.hpp"
#include "hephaestus/drivers/system_info.hpp"
#include "hephaestus/drivers/tim_channel_driver.hpp"
#include "hephaestus/drivers/uart_driver.hpp"
#include "hephaestus/hal/adc.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/crc.hpp"
#include "hephaestus/hal/dma.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/i2c.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/rng.hpp"
#include "hephaestus/hal/spi.hpp"
#include "hephaestus/hal/uart.hpp"
#include "stm32f746zgt6/soc_env.hpp"

#include <array>
#include <cstdint>
#include <cstring>
#include <utility>

namespace
{

using namespace hephaestus;
namespace drv = hephaestus::drivers;

constexpr hal::uart_id k_console = hal::uart_id::usart3;

constexpr std::uintptr_t k_dwt_ctrl = 0xE0001000U;
constexpr std::uintptr_t k_dwt_cyccnt = 0xE0001004U;
constexpr std::uintptr_t k_dwt_lar = 0xE0001FB0U;
constexpr std::uintptr_t k_dbg_demcr = 0xE000EDFCU;
constexpr std::uintptr_t k_scb_ccr = 0xE000ED14U;
constexpr std::uintptr_t k_rcc_csr = 0x40023874U;
constexpr std::uintptr_t k_gpiob_idr = 0x40020410U;

volatile std::uint32_t& reg(std::uintptr_t addr) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void dwt_enable() noexcept
{
    reg(k_dbg_demcr) |= (1U << 24U); // TRCENA
    reg(k_dwt_lar) = 0xC5ACCE55U;    // CoreSight unlock; the M7 DWT is locked after reset.
    reg(k_dwt_cyccnt) = 0U;
    reg(k_dwt_ctrl) |= 1U;
}

void init_console() noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::D);
    for (std::uint8_t pin : {std::uint8_t{8U}, std::uint8_t{9U}})
    {
        hal::gpio_config cfg{};
        cfg.port = hal::gpio_port::D;
        cfg.pin = pin;
        cfg.mode = hal::pin_mode::alternate_function;
        cfg.speed = hal::output_speed::very_high;
        cfg.alternate_function = 7U;
        hal::gpio_init(cfg);
    }
    hal::rcc_enable_uart_clock(k_console);
    hal::uart_config cfg{};
    cfg.id = k_console;
    cfg.baud_rate = 115200U;
    hal::uart_init(cfg);
}

void busy_us(std::uint32_t us) noexcept
{
    const std::uint32_t start = hal::clock_us();
    while ((hal::clock_us() - start) < us)
    {
    }
}

// ── EXTI ──────────────────────────────────────────────────────

drv::stm32_exti_driver* g_exti = nullptr;
volatile std::uint32_t g_exti_hits = 0U;
volatile std::uint8_t g_exti_line = 0xFFU;

void on_exti(void* /*arg*/, std::uint8_t line) noexcept
{
    g_exti_hits = g_exti_hits + 1U;
    g_exti_line = line;
}

// ── DMA ───────────────────────────────────────────────────────

constexpr std::size_t k_dma_bytes = 256U;
alignas(32) std::uint8_t g_sram_src[k_dma_bytes];
alignas(32) std::uint8_t g_sram_dst[k_dma_bytes];
alignas(32) std::uint8_t g_dtcm_src[k_dma_bytes] __attribute__((section(".dma_buffers")));
volatile std::uint32_t g_dma_flags = 0U;

void on_dma(void* /*arg*/, std::uint8_t flags) noexcept
{
    g_dma_flags = g_dma_flags | flags;
}

bool dma_copy(const std::uint8_t* src, std::uint8_t* dst, std::uint8_t seed) noexcept
{
    for (std::size_t i = 0U; i < k_dma_bytes; ++i)
    {
        const_cast<std::uint8_t*>(src)[i] = static_cast<std::uint8_t>(seed + i * 7U);
        dst[i] = 0xA5U;
    }
    // Leave dst dirty in the cache on purpose: a missing invalidate shows up as 0xA5 bytes.
    g_dma_flags = 0U;
    hal::dma_config cfg{};
    cfg.controller = hal::dma_controller::dma2;
    cfg.stream = hal::dma_stream::stream0;
    cfg.channel = hal::dma_channel::channel0;
    cfg.direction = hal::dma_direction::memory_to_memory;
    cfg.peripheral_size = hal::dma_data_size::word;
    cfg.memory_size = hal::dma_data_size::word;
    cfg.peripheral_increment = true;
    cfg.memory_increment = true;
    hal::dma_init(cfg);
    hal::dma_interrupt_enable(cfg.controller, cfg.stream);
    hal::dma_start(cfg.controller, cfg.stream,
                   static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(src)),
                   static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(dst)),
                   static_cast<std::uint16_t>(k_dma_bytes / 4U), on_dma, nullptr);
    const std::uint32_t start = hal::clock_us();
    while (hal::dma_is_busy(cfg.controller, cfg.stream) && (hal::clock_us() - start) < 10000U)
    {
    }
    const bool finished = !hal::dma_is_busy(cfg.controller, cfg.stream);
    hal::dma_stop(cfg.controller, cfg.stream);
    hal::dma_interrupt_disable(cfg.controller, cfg.stream);
    return finished && (std::memcmp(src, dst, k_dma_bytes) == 0);
}

// ── Cases ─────────────────────────────────────────────────────

void case_sysinfo(hw_test::suite_runner& runner) noexcept
{
    drv::stm32_system_info info{drv::k_stm32f746_system_info_desc, soc::env()};
    drv::reset_cause cause{};
    drv::device_id id{};
    std::array<std::uint32_t, 3> uid{};
    std::uint16_t flash_kib = 0U;
    const bool ok = (info.read_reset_cause(cause) == hal::error::k_ok) &&
                    (info.read_device_id(id) == hal::error::k_ok) &&
                    (info.read_unique_id(uid) == hal::error::k_ok) &&
                    (info.read_flash_size_kib(flash_kib) == hal::error::k_ok) &&
                    (info.verify_device() == hal::error::k_ok);
    runner.metric_u32("dev_id", id.dev_id, "hex");
    runner.metric_u32("rev_id", id.rev_id, "hex");
    runner.metric_u32("flash_kib", flash_kib, "KiB");
    runner.metric_u32("uid0", uid[0], "u32");
    runner.metric_u32("uid1", uid[1], "u32");
    runner.metric_u32("uid2", uid[2], "u32");
    runner.metric_u32("reset_csr", cause.raw_csr, "u32");
    runner.record("sysinfo-device-id", ok && id.dev_id == 0x449U && flash_kib == 1024U);
}

void case_clock(hw_test::suite_runner& runner) noexcept
{
    runner.metric_u32("sysclk_hz", system_core_clock, "Hz");
    runner.metric_u32("pclk1_hz", g_apb1_clock, "Hz");
    runner.metric_u32("pclk2_hz", g_apb2_clock, "Hz");
    const bool plan_ok =
        system_core_clock == 216000000U && g_apb1_clock == 54000000U && g_apb2_clock == 108000000U;
    runner.record("clock-tree-216mhz", plan_ok);

    const std::uint32_t c0 = reg(k_dwt_cyccnt);
    const std::uint32_t t0 = hal::clock_us();
    busy_us(20000U);
    const std::uint32_t c1 = reg(k_dwt_cyccnt);
    const std::uint32_t t1 = hal::clock_us();
    const std::uint32_t mhz_x100 = static_cast<std::uint32_t>(
        (static_cast<std::uint64_t>(c1 - c0) * 100U) / static_cast<std::uint64_t>(t1 - t0));
    runner.metric_u32("cpu_mhz_x100_vs_tim5", mhz_x100, "MHz/100");
    runner.record("clock-dwt-vs-tim5", mhz_x100 >= 21384U && mhz_x100 <= 21816U);

    const std::uint32_t ccr = reg(k_scb_ccr);
    runner.record("cache-ic-dc-enabled", ((ccr >> 16U) & 0x3U) == 0x3U);
}

void case_gpio(hw_test::suite_runner& runner) noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::B);
    bool ok = true;
    for (std::uint8_t pin : {std::uint8_t{0U}, std::uint8_t{7U}, std::uint8_t{14U}})
    {
        hal::gpio_config cfg{};
        cfg.port = hal::gpio_port::B;
        cfg.pin = pin;
        cfg.mode = hal::pin_mode::output;
        hal::gpio_init(cfg);
        hal::gpio_set(hal::gpio_port::B, pin);
        busy_us(10U);
        const bool hi = hal::gpio_read(hal::gpio_port::B, pin);
        hal::gpio_clear(hal::gpio_port::B, pin);
        busy_us(10U);
        const bool lo = !hal::gpio_read(hal::gpio_port::B, pin);
        hal::gpio_toggle(hal::gpio_port::B, pin);
        busy_us(10U);
        const bool tog = hal::gpio_read(hal::gpio_port::B, pin);
        hal::gpio_clear(hal::gpio_port::B, pin);
        ok = ok && hi && lo && tog;
    }
    runner.record("gpio-leds-pad-readback", ok);
}

void case_exti(hw_test::suite_runner& runner) noexcept
{
    drv::stm32_exti_driver exti{drv::k_stm32f746_exti_desc, soc::env()};
    g_exti = &exti;
    g_exti_hits = 0U;
    bool ok = exti.init() == hal::error::k_ok;
    ok = ok && exti.configure_gpio_line(hal::gpio_port::C, 13U, drv::exti_edge::rising, on_exti,
                                        nullptr) == hal::error::k_ok;
    for (std::uint32_t i = 0U; ok && i < 4U; ++i)
    {
        ok = exti.software_trigger(13U) == hal::error::k_ok;
        busy_us(50U);
    }
    bool still_pending = true;
    ok = ok && exti.pending(13U, still_pending) == hal::error::k_ok;
    runner.metric_u32("exti_hits", g_exti_hits, "count");
    runner.record("exti-swier-nvic-dispatch",
                  ok && g_exti_hits == 4U && g_exti_line == 13U && !still_pending);
    ok = exti.disable_line(13U) == hal::error::k_ok;
    ok = (exti.deinit() == hal::error::k_ok) && ok;
    g_exti = nullptr;
    runner.record("exti-release", ok);
}

void case_dma(hw_test::suite_runner& runner) noexcept
{
    const bool reach = drv::stm32f746_dma_reachable(drv::stm32f7_bus_master::dma2,
                                                    reinterpret_cast<std::uintptr_t>(g_dtcm_src),
                                                    k_dma_bytes, false) &&
                       drv::stm32f746_needs_cache_maintenance(
                           reinterpret_cast<std::uintptr_t>(g_sram_dst), k_dma_bytes) &&
                       !drv::stm32f746_needs_cache_maintenance(
                           reinterpret_cast<std::uintptr_t>(g_dtcm_src), k_dma_bytes);
    runner.record("dma-memory-map", reach);
    hal::rcc_enable_dma_clock(hal::dma_controller::dma2);
    runner.record("dma2-m2m-sram1-cached", dma_copy(g_sram_src, g_sram_dst, 0x11U));
    runner.record("dma2-m2m-dtcm-to-sram1", dma_copy(g_dtcm_src, g_sram_dst, 0x5AU));
    runner.record("dma2-irq-complete", (g_dma_flags & hal::k_dma_flag_complete) != 0U);
}

void case_adc_dac(hw_test::suite_runner& runner) noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::A);
    hal::gpio_config pa4{};
    pa4.port = hal::gpio_port::A;
    pa4.pin = 4U;
    pa4.mode = hal::pin_mode::analog;
    hal::gpio_init(pa4);

    drv::stm32_dac_driver dac{drv::k_stm32f746_dac_desc, soc::env()};
    drv::dac_channel_config dcfg{};
    bool ok = dac.init_channel(drv::dac_channel::channel1, dcfg) == hal::error::k_ok;

    hal::rcc_enable_adc_clock(hal::adc_id::adc1);
    hal::adc_config acfg{};
    acfg.id = hal::adc_id::adc1;
    hal::adc_init(acfg);

    std::uint32_t worst = 0U;
    for (std::uint16_t code : {std::uint16_t{512U}, std::uint16_t{2048U}, std::uint16_t{3584U}})
    {
        ok = ok && dac.write(drv::dac_channel::channel1, code, drv::dac_alignment::right12) ==
                       hal::error::k_ok;
        busy_us(100U);
        std::uint32_t sum = 0U;
        for (std::uint32_t i = 0U; ok && i < 8U; ++i)
        {
            std::uint16_t sample = 0U;
            ok = hal::adc_read(hal::adc_id::adc1, 4U, &sample, 100000U) == hal::error::k_ok;
            sum += sample;
        }
        const std::uint32_t mean = sum / 8U;
        const std::uint32_t err = (mean > code) ? (mean - code) : (code - mean);
        worst = (err > worst) ? err : worst;
        runner.metric_u32(code == 512U ? "adc_at_dac512"
                                       : (code == 2048U ? "adc_at_dac2048" : "adc_at_dac3584"),
                          mean, "lsb");
    }
    runner.metric_u32("dac_adc_worst_error", worst, "lsb");
    // DS10916: DAC buffered offset up to ±10 mV plus ADC TUE; 64 LSB (~52 mV at 3.3 V) bound.
    runner.record("dac1-to-adc1-pa4", ok && worst <= 64U);
    runner.record("dac-release",
                  dac.deinit_channel(drv::dac_channel::channel1) == hal::error::k_ok);
}

void case_pwm_lsi(hw_test::suite_runner& runner) noexcept
{
    drv::stm32_tim_channel_driver tim{drv::k_stm32f746_tim_channels_desc, soc::env()};

    // TIM3 CH3 -> PB0 AF2 at 10 kHz, 25 % duty; sample the pad.
    hal::gpio_config pb0{};
    pb0.port = hal::gpio_port::B;
    pb0.pin = 0U;
    pb0.mode = hal::pin_mode::alternate_function;
    pb0.alternate_function = 2U;
    hal::gpio_init(pb0);
    bool ok = tim.init_timebase(3U, 107U, 99U) == hal::error::k_ok; // 108 MHz / 108 = 1 MHz
    drv::tim_pwm_config pwm{};
    pwm.compare = 25U;
    ok = ok && tim.configure_pwm(3U, 3U, pwm) == hal::error::k_ok;
    ok = ok && tim.start(3U) == hal::error::k_ok;
    std::uint32_t high = 0U;
    constexpr std::uint32_t k_samples = 200000U;
    for (std::uint32_t i = 0U; i < k_samples; ++i)
    {
        high += (reg(k_gpiob_idr) & 1U);
    }
    const std::uint32_t duty_permille = (high * 1000U) / k_samples;
    runner.metric_u32("pwm_duty_permille", duty_permille, "permille");
    runner.record("tim3-ch3-pwm-pad-duty", ok && duty_permille >= 230U && duty_permille <= 270U);
    runner.record("tim3-release", tim.deinit(3U) == hal::error::k_ok);
    hal::gpio_config out{};
    out.port = hal::gpio_port::B;
    out.pin = 0U;
    out.mode = hal::pin_mode::output;
    hal::gpio_init(out);
    hal::gpio_clear(hal::gpio_port::B, 0U);

    // LSI through TIM5_OR.TI4_RMP. TIM5 is also the HAL microsecond clock: reprogram it with
    // the same 1 MHz time base so clock_us keeps counting.
    reg(k_rcc_csr) |= 1U; // LSION; not part of the backup domain, cleared by any reset.
    const std::uint32_t t_on = hal::clock_us();
    while ((reg(k_rcc_csr) & 2U) == 0U && (hal::clock_us() - t_on) < 2000U)
    {
    }
    ok = (reg(k_rcc_csr) & 2U) != 0U;
    ok = ok && tim.init_timebase(5U, 107U, 0xFFFFFFFFU) == hal::error::k_ok;
    ok = ok && tim.set_input_remap(5U, drv::k_tim5_or_ti4_lsi) == hal::error::k_ok;
    drv::tim_capture_config cap{};
    cap.prescaler = drv::tim_capture_prescaler::div8;
    ok = ok && tim.configure_capture(5U, 4U, cap) == hal::error::k_ok;
    ok = ok && tim.start(5U) == hal::error::k_ok;
    std::uint32_t first = 0U;
    std::uint32_t last = 0U;
    std::uint32_t captures = 0U;
    const std::uint32_t t_cap = hal::clock_us();
    while (ok && captures < 65U && (hal::clock_us() - t_cap) < 100000U)
    {
        std::uint32_t value = 0U;
        const std::int32_t rc = tim.read_capture(5U, 4U, value);
        if (rc == hal::error::k_ok)
        {
            if (captures == 0U)
            {
                first = value;
            }
            last = value;
            ++captures;
        }
        else if (rc != hal::error::k_no_data)
        {
            ok = false;
        }
    }
    // 64 intervals of 8 LSI periods each, in 1 MHz ticks.
    const std::uint32_t ticks = last - first;
    const std::uint32_t lsi_hz =
        (ticks > 0U) ? static_cast<std::uint32_t>((512ULL * 1000000ULL) / ticks) : 0U;
    runner.metric_u32("lsi_hz", lsi_hz, "Hz");
    // DS10916 Table 39: LSI 17..47 kHz.
    runner.record("tim5-ch4-lsi-capture",
                  ok && captures == 65U && lsi_hz >= 17000U && lsi_hz <= 47000U);
    ok = tim.release_channel(5U, 4U) == hal::error::k_ok;
    ok = ok && tim.set_input_remap(5U, drv::k_tim5_or_ti4_gpio) == hal::error::k_ok;
    runner.record("tim5-capture-release", ok);
    reg(k_rcc_csr) &= ~1U;
}

void case_can(hw_test::suite_runner& runner) noexcept
{
    // Observed on this silicon: bxCAN leaves initialization mode only after 11 recessive bits
    // on the CAN_RX pad, even in silent loopback. Route CAN1_RX (PD0, UM1974 Zio D67) and
    // CAN2_RX (PB12, morpho) as AF9 with the internal pull-up; nothing external is attached.
    hal::rcc_enable_gpio_clock(hal::gpio_port::D);
    hal::rcc_enable_gpio_clock(hal::gpio_port::B);
    for (const auto& [port, pin] : {std::pair{hal::gpio_port::D, std::uint8_t{0U}},
                                    std::pair{hal::gpio_port::B, std::uint8_t{12U}}})
    {
        hal::gpio_config rx{};
        rx.port = port;
        rx.pin = pin;
        rx.mode = hal::pin_mode::alternate_function;
        rx.pull = hal::pull_mode::up;
        rx.alternate_function = 9U;
        hal::gpio_init(rx);
    }
    drv::stm32_bxcan can{drv::k_stm32f746_can_desc, soc::env()};
    for (std::uint8_t inst = 0U; inst < 2U; ++inst)
    {
        drv::can_config cfg{};
        cfg.mode = drv::can_mode::silent_loopback;
        cfg.bitrate = 500000U;
        cfg.kernel_hz = g_apb1_clock;
        std::int32_t step = can.init(inst, cfg);
        bool ok = step == hal::error::k_ok;
        drv::can_filter_config filter{};
        filter.bank = (inst == 0U) ? 0U : 14U;
        filter.masks[0].match_ide = false;
        if (ok)
        {
            step = can.configure_filter(inst, filter);
            ok = step == hal::error::k_ok;
        }
        if (ok)
        {
            step = can.start(inst);
            ok = step == hal::error::k_ok;
        }
        runner.metric_i32(inst == 0U ? "can1_setup_rc" : "can2_setup_rc", step, "rc");
        if (!ok)
        {
            const std::uintptr_t base = (inst == 0U) ? 0x40006400U : 0x40006800U;
            runner.metric_u32("can_mcr", reg(base + 0x00U), "hex");
            runner.metric_u32("can_msr", reg(base + 0x04U), "hex");
            runner.metric_u32("can_esr", reg(base + 0x18U), "hex");
            runner.metric_u32("can_btr", reg(base + 0x1CU), "hex");
            runner.metric_u32("rcc_apb1enr", reg(0x40023840U), "hex");
        }
        std::uint32_t matched = 0U;
        for (std::uint32_t n = 0U; ok && n < 16U; ++n)
        {
            drv::can_frame tx{};
            tx.extended = (n & 1U) != 0U;
            tx.id = tx.extended ? (0x1ABC000U + n) : (0x120U + n);
            tx.dlc = static_cast<std::uint8_t>(n % 9U);
            for (std::uint8_t b = 0U; b < 8U; ++b)
            {
                tx.data[b] = static_cast<std::uint8_t>(n * 16U + b + inst);
            }
            const std::int32_t mb = can.transmit(inst, tx);
            const std::int32_t wrc =
                (mb >= 0) ? can.wait_tx(inst, static_cast<std::uint8_t>(mb), 10000U) : mb;
            ok = wrc == hal::error::k_ok;
            if (!ok)
            {
                runner.metric_i32(inst == 0U ? "can1_tx_rc" : "can2_tx_rc", wrc, "rc");
                runner.metric_u32("can_tx_index", n, "frame");
            }
            std::uint8_t pending = 0U;
            const std::uint32_t t0 = hal::clock_us();
            while (ok && pending == 0U && (hal::clock_us() - t0) < 10000U)
            {
                ok = can.pending(inst, drv::can_fifo::fifo0, pending) == hal::error::k_ok;
            }
            drv::can_frame rx{};
            ok = ok && pending > 0U &&
                 can.receive(inst, drv::can_fifo::fifo0, rx) == hal::error::k_ok;
            const bool same = rx.id == tx.id && rx.extended == tx.extended && rx.dlc == tx.dlc &&
                              std::memcmp(rx.data.data(), tx.data.data(), tx.dlc) == 0;
            matched += same ? 1U : 0U;
        }
        const bool stopped = can.deinit(inst) == hal::error::k_ok;
        runner.record(inst == 0U ? "can1-silent-loopback-16" : "can2-silent-loopback-16",
                      ok && matched == 16U && stopped);
    }
}

// USART6 RS-485 driver enable: TX on PC6 (AF8), DE on PG8 (USART6_RTS/DE, AF8). Both pads
// are unconnected morpho pins; the DE pulse is timed on the pad through GPIOG_IDR.
std::uint32_t de_pulse_ns(drv::stm32_uart& uart, bool active_low, std::uint32_t& idle_ok) noexcept
{
    constexpr std::uintptr_t k_gpiog_idr = 0x40021810U;
    const auto de_active = [active_low]() noexcept
    { return ((reg(k_gpiog_idr) >> 8U) & 1U) != (active_low ? 1U : 0U); };
    // Re-enabling the USART in configure_rs485 sends an idle frame first (RM0385 §34.5.2);
    // let it finish so the pulse measured below belongs to the data byte alone.
    busy_us(200U);
    idle_ok = de_active() ? 0U : 1U;
    if (uart.put_char(hal::uart_id::usart6, 0x55) != hal::error::k_ok)
    {
        return 0U;
    }
    const std::uint32_t c0 = reg(k_dwt_cyccnt);
    std::uint32_t last_active = c0;
    while ((reg(k_dwt_cyccnt) - c0) < 216U * 400U)
    {
        if (de_active())
        {
            last_active = reg(k_dwt_cyccnt);
        }
    }
    idle_ok = idle_ok & (de_active() ? 0U : 1U);
    return ((last_active - c0) * 1000U) / 216U;
}

void case_rs485(hw_test::suite_runner& runner) noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::C);
    hal::rcc_enable_gpio_clock(hal::gpio_port::G);
    for (const auto& [port, pin] : {std::pair{hal::gpio_port::C, std::uint8_t{6U}},
                                    std::pair{hal::gpio_port::G, std::uint8_t{8U}}})
    {
        hal::gpio_config cfg{};
        cfg.port = port;
        cfg.pin = pin;
        cfg.mode = hal::pin_mode::alternate_function;
        cfg.speed = hal::output_speed::very_high;
        cfg.alternate_function = 8U;
        hal::gpio_init(cfg);
    }
    hal::rcc_enable_uart_clock(hal::uart_id::usart6);
    drv::stm32_uart uart{drv::k_stm32f746_uart_desc, soc::env()};
    hal::uart_config cfg{};
    cfg.id = hal::uart_id::usart6;
    cfg.baud_rate = 115200U;
    bool ok = uart.init(cfg) == hal::error::k_ok;
    // 16 sample times = 1 bit (8.68 us) on each side of the 10-bit frame (86.8 us).
    drv::stm32_uart_rs485_config de{};
    de.assertion_time = 16U;
    de.deassertion_time = 16U;
    ok = ok && uart.configure_rs485(cfg.id, de) == hal::error::k_ok;
    std::uint32_t idle_hi = 0U;
    const std::uint32_t high_ns = ok ? de_pulse_ns(uart, false, idle_hi) : 0U;
    runner.metric_u32("rs485_de_active_ns", high_ns, "ns");
    // The pulse is DEAT + frame + DEDT, about 104 us, minus the TDR-write latency.
    runner.record("usart6-rs485-de-active-high-pulse",
                  ok && idle_hi == 1U && high_ns >= 85000U && high_ns <= 125000U);
    de.active_low = true;
    ok = uart.configure_rs485(cfg.id, de) == hal::error::k_ok;
    std::uint32_t idle_lo = 0U;
    const std::uint32_t low_ns = ok ? de_pulse_ns(uart, true, idle_lo) : 0U;
    runner.metric_u32("rs485_de_active_low_ns", low_ns, "ns");
    runner.record("usart6-rs485-de-active-low-pulse",
                  ok && idle_lo == 1U && low_ns >= 85000U && low_ns <= 125000U);
    ok = uart.disable_rs485(cfg.id) == hal::error::k_ok;
    runner.record("usart6-rs485-disable-deinit", ok && uart.deinit(cfg.id) == hal::error::k_ok);
}

// ── SPI3 / I2C1 without a slave device ───────────────────────
// SPI3 master on PC10 SCK, PC11 MISO, PC12 MOSI (AF6, unconnected morpho pads). The image acts
// as its own logic analyser: it samples SCK and MOSI through GPIOC_IDR while an interrupt-driven
// transfer runs and decodes MOSI on each SCK rising edge (mode 0). MISO is held by the internal
// pull-up, then the pull-down, so received bytes must be all ones, then all zeros. A data
// exchange with a real slave needs a fixture.

volatile bool g_spi_done = false;

void on_spi_done(void* /*arg*/)
{
    g_spi_done = true;
}

alignas(32) std::uint8_t g_spi_rx_dma[32];

// Clock k_tx out of SPI3 (initialised by the caller) and decode MOSI on each SCK rising edge
// read back from GPIOC IDR. The loop has 2.4 us per SCK half-period at 211 kHz; any interrupt that
// long misses an edge, and with the IRQ-driven transfer whether one did depended on code layout.
// So the loop itself feeds SPI3 one byte at a time with interrupts masked: SCK only runs while a
// byte is in flight, and every rising edge of a byte comes before its RXNE.
std::uint32_t sample_spi3_pads(const std::uint8_t (&tx)[8], std::uint8_t (&decoded)[8]) noexcept
{
    constexpr std::uintptr_t k_spi3 = 0x40003C00U;
    constexpr std::uintptr_t k_gpioc_idr = 0x40020810U;
    constexpr std::uint32_t k_cr1_spe = 1U << 6U;
    constexpr std::uint32_t k_cr2_8bit = (7U << 8U) | (1U << 12U); // DS=8 bit, FRXTH
    constexpr std::uint32_t k_sr_rxne = 1U << 0U;
    constexpr std::uint32_t k_sr_txe = 1U << 1U;
    constexpr std::uint32_t k_sr_bsy = 1U << 7U;
    constexpr std::uint32_t k_byte_cycles = 216U * 200U; // 38 us per byte; allow 200 us
    auto* const dr = reinterpret_cast<volatile std::uint8_t*>(k_spi3 + 0x0CU);

    std::uint32_t primask = 0U;
    asm volatile("mrs %0, primask\n cpsid i" : "=r"(primask)::"memory");
    // spi_init() leaves a master with SPE set; restore CR1/CR2 so the driver finds them as it left.
    const std::uint32_t cr1 = reg(k_spi3 + 0x00U);
    const std::uint32_t cr2 = reg(k_spi3 + 0x04U);
    reg(k_spi3 + 0x04U) = k_cr2_8bit;
    reg(k_spi3 + 0x00U) = cr1 | k_cr1_spe;
    std::uint32_t bits = 0U;
    std::uint32_t prev_sck = 0U;
    bool stuck = false;
    for (std::uint32_t i = 0U; i < 8U && !stuck; ++i)
    {
        std::uint32_t t0 = reg(k_dwt_cyccnt);
        while ((reg(k_spi3 + 0x08U) & k_sr_txe) == 0U && !stuck)
        {
            stuck = (reg(k_dwt_cyccnt) - t0) > k_byte_cycles;
        }
        *dr = tx[i];
        t0 = reg(k_dwt_cyccnt);
        bool received = false;
        while (!received && !stuck)
        {
            const std::uint32_t idr = reg(k_gpioc_idr);
            const std::uint32_t sck = (idr >> 10U) & 1U;
            if (sck == 1U && prev_sck == 0U && bits < 64U)
            {
                const std::uint32_t mosi = (idr >> 12U) & 1U;
                decoded[bits / 8U] = static_cast<std::uint8_t>((decoded[bits / 8U] << 1U) | mosi);
                ++bits;
            }
            prev_sck = sck;
            received = (reg(k_spi3 + 0x08U) & k_sr_rxne) != 0U;
            stuck = (reg(k_dwt_cyccnt) - t0) > k_byte_cycles;
        }
        [[maybe_unused]] const std::uint8_t miso = *dr;
    }
    const std::uint32_t t_idle = reg(k_dwt_cyccnt);
    while ((reg(k_spi3 + 0x08U) & k_sr_bsy) != 0U && (reg(k_dwt_cyccnt) - t_idle) < k_byte_cycles)
    {
    }
    reg(k_spi3 + 0x04U) = cr2;
    reg(k_spi3 + 0x00U) = cr1;
    asm volatile("msr primask, %0" ::"r"(primask) : "memory");
    return bits;
}

void set_miso_pull(hal::pull_mode pull) noexcept
{
    hal::gpio_config miso{};
    miso.port = hal::gpio_port::C;
    miso.pin = 11U;
    miso.mode = hal::pin_mode::alternate_function;
    miso.pull = pull;
    miso.alternate_function = 6U;
    hal::gpio_init(miso);
}

void case_spi_i2c(hw_test::suite_runner& runner) noexcept
{
    hal::rcc_enable_gpio_clock(hal::gpio_port::C);
    for (std::uint8_t pin : {std::uint8_t{10U}, std::uint8_t{12U}})
    {
        hal::gpio_config cfg{};
        cfg.port = hal::gpio_port::C;
        cfg.pin = pin;
        cfg.mode = hal::pin_mode::alternate_function;
        cfg.speed = hal::output_speed::high;
        cfg.alternate_function = 6U;
        hal::gpio_init(cfg);
    }
    set_miso_pull(hal::pull_mode::up);
    hal::rcc_enable_spi_clock(hal::spi_id::spi3);
    hal::spi_config cfg{};
    cfg.id = hal::spi_id::spi3;
    cfg.prescaler = hal::spi_baud_prescaler::div256; // 54 MHz / 256 = 211 kHz
    hal::spi_init(cfg);

    static constexpr std::uint8_t k_tx[8]{0xA5U, 0x5AU, 0x00U, 0xFFU, 0x81U, 0x7EU, 0x3CU, 0xC3U};
    std::uint8_t decoded[8]{};
    const std::uint32_t bits = sample_spi3_pads(k_tx, decoded);

    // The interrupt-driven path on the same pads: MISO has only the pull-up, so it reads 0xFF.
    std::uint8_t rx[8]{};
    g_spi_done = false;
    hal::spi_transfer_async(cfg.id, k_tx, rx, sizeof(k_tx), on_spi_done, nullptr);
    const std::uint32_t t0 = reg(k_dwt_cyccnt);
    while (!g_spi_done && (reg(k_dwt_cyccnt) - t0) < 216U * 20000U)
    {
    }
    runner.metric_u32("spi3_sck_rising_edges", bits, "count");
    runner.record("spi3-mosi-sck-pad-decode",
                  bits == 64U && std::memcmp(decoded, k_tx, sizeof(k_tx)) == 0);
    bool ones = true;
    for (std::uint8_t b : rx)
    {
        ones = ones && b == 0xFFU;
    }
    runner.record("spi3-miso-pullup-reads-ff", g_spi_done && ones);

    set_miso_pull(hal::pull_mode::down);
    std::memset(g_spi_rx_dma, 0xA5, sizeof(g_spi_rx_dma));
    const std::int32_t drc =
        hal::spi_transfer_dma(cfg.id, nullptr, g_spi_rx_dma, sizeof(g_spi_rx_dma), 2000000U);
    bool zeros = true;
    for (std::uint8_t b : g_spi_rx_dma)
    {
        zeros = zeros && b == 0x00U;
    }
    runner.metric_i32("spi3_dma_rc", drc, "rc");
    runner.record("spi3-dma-rx-cached-buffer-pulldown-00", drc == hal::error::k_ok && zeros);

    // I2C1 on PB8 SCL / PB9 SDA (AF4, Zio D15/D14) with internal pull-ups and nothing attached:
    // every address must be NACKed and the controller must stay usable.
    hal::rcc_enable_gpio_clock(hal::gpio_port::B);
    for (std::uint8_t pin : {std::uint8_t{8U}, std::uint8_t{9U}})
    {
        hal::gpio_config i2c{};
        i2c.port = hal::gpio_port::B;
        i2c.pin = pin;
        i2c.mode = hal::pin_mode::alternate_function;
        i2c.output_type = hal::gpio_output_type::open_drain;
        i2c.pull = hal::pull_mode::up;
        i2c.alternate_function = 4U;
        hal::gpio_init(i2c);
    }
    hal::rcc_enable_i2c_clock(hal::i2c_id::i2c1);
    hal::i2c_config icfg{};
    icfg.id = hal::i2c_id::i2c1;
    hal::i2c_init(icfg);
    std::uint32_t nacks = 0U;
    std::uint32_t others = 0U;
    for (std::uint8_t addr = 0x08U; addr < 0x78U; ++addr)
    {
        const std::uint8_t probe = 0x00U;
        const hal::i2c_error err = hal::i2c_write(icfg.id, addr, &probe, 1U);
        nacks += (err == hal::i2c_error::nack) ? 1U : 0U;
        others += (err != hal::i2c_error::nack) ? 1U : 0U;
    }
    runner.metric_u32("i2c1_scan_nacks", nacks, "count");
    runner.metric_u32("i2c1_scan_other", others, "count");
    runner.record("i2c1-empty-bus-scan-all-nack", nacks == 0x70U && others == 0U);
}

void case_crc_rng(hw_test::suite_runner& runner) noexcept
{
    hal::rcc_enable_crc_clock();
    const bool init_ok = hal::crc_init() == hal::error::k_ok;
    static constexpr std::uint32_t k_v2[1]{0x12345678U};
    static constexpr std::uint32_t k_v3[3]{0x00000001U, 0x00000002U, 0x00000003U};
    const std::uint32_t c2 = hal::crc_compute(k_v2, 1U);
    const std::uint32_t c3 = hal::crc_compute(k_v3, 3U);
    hal::crc_deinit();
    runner.record("crc-mpeg2-golden", init_ok && c2 == 0xDF8A8A2BU && c3 == 0x64C51784U);

    hal::rcc_enable_rng_clock();
    bool ok = hal::rng_init() == hal::error::k_ok;
    std::uint32_t prev = 0U;
    std::uint32_t changes = 0U;
    for (std::uint32_t i = 0U; ok && i < 64U; ++i)
    {
        std::uint32_t value = 0U;
        ok = hal::rng_read(value) == hal::error::k_ok;
        changes += (i > 0U && value != prev) ? 1U : 0U;
        prev = value;
    }
    hal::rng_deinit();
    runner.record("rng-64-words", ok && changes == 63U);
}

} // namespace

extern "C" void exti15_10_irq_handler()
{
    if (g_exti != nullptr)
    {
        [[maybe_unused]] const std::int32_t rc = g_exti->handle_irq_group(10U, 15U);
    }
}

int main()
{
    hal::clock_us_init();
    dwt_enable();
    init_console();
    hw_test::suite_runner runner{k_console, "stm32f746"};
    runner.banner("Hephaestus STM32F746 (NUCLEO-F746ZG) qualification");
    case_sysinfo(runner);
    case_clock(runner);
    case_gpio(runner);
    case_exti(runner);
    case_dma(runner);
    case_adc_dac(runner);
    case_pwm_lsi(runner);
    case_can(runner);
    case_rs485(runner);
    case_spi_i2c(runner);
    case_crc_rng(runner);
    [[maybe_unused]] const bool all = runner.summarize();
    for (;;)
    {
        __asm volatile("wfi");
    }
}
