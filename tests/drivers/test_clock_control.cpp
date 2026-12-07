// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

namespace
{

TEST(ClockControlTest, Stm32F407EnableDisableReadbackAndClocks)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f407_rcc_desc;
    sim.bus.add_window(desc.base, 0x100U, "RCC_F4");

    std::uint32_t sysclk = 168000000U;
    std::uint32_t apb1 = 42000000U;
    std::uint32_t apb2 = 84000000U;
    hephaestus::drivers::stm32_rcc_clock_gate rcc(desc, sim.bus, sim.irq_guard, &sysclk, &apb1,
                                                  &apb2);

    const auto tok_gpioc = hephaestus::drivers::clock_token_gpio(hephaestus::hal::gpio_port::C);
    const auto tok_tim5 = hephaestus::drivers::clock_token_timer(hephaestus::hal::timer_id::tim5);
    const auto tok_usart1 = hephaestus::drivers::clock_token_uart(hephaestus::hal::uart_id::usart1);
    const auto tok_rng =
        hephaestus::drivers::make_clock_token(hephaestus::drivers::clock_domain_id::rng);
    const auto tok_crc =
        hephaestus::drivers::make_clock_token(hephaestus::drivers::clock_domain_id::crc);

    EXPECT_EQ(rcc.enable_peripheral(tok_gpioc), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x30U), (1U << 2U)); // AHB1ENR GPIOC

    EXPECT_EQ(rcc.enable_peripheral(tok_tim5), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x40U), (1U << 3U)); // APB1ENR TIM5
    EXPECT_EQ(rcc.peripheral_clock_hz(tok_tim5), 84000000U); // APB1 timer 2x

    EXPECT_EQ(rcc.enable_peripheral(tok_usart1), hephaestus::hal::error::k_ok);
    EXPECT_EQ(rcc.peripheral_clock_hz(tok_usart1), 84000000U);

    EXPECT_EQ(rcc.enable_peripheral(tok_rng), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x34U), (1U << 6U)); // AHB2ENR RNG
    EXPECT_EQ(rcc.peripheral_clock_hz(tok_rng), 48000000U);

    EXPECT_EQ(rcc.enable_peripheral(tok_crc), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x30U) & (1U << 12U), (1U << 12U));

    // Verify ES0182 §2.1.13 mandatory readback occurred after the write to APB1ENR.
    const auto trace = sim.bus.trace();
    bool saw_write = false;
    bool saw_readback_after_write = false;
    for (const auto& rec : trace)
    {
        if (rec.base == desc.base && rec.offset == 0x40U && rec.is_write)
        {
            saw_write = true;
        }
        else if (saw_write && rec.base == desc.base && rec.offset == 0x40U && !rec.is_write)
        {
            saw_readback_after_write = true;
            break;
        }
    }
    EXPECT_TRUE(saw_readback_after_write);
    EXPECT_EQ(sim.irq_guard.imbalanced_count(), 0U);

    EXPECT_EQ(rcc.disable_peripheral(tok_tim5), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x40U), 0U);
}

TEST(ClockControlTest, Stm32PortAndBitBoundsAndResetPulse)
{
    hephaestus::sim::sim_environment sim;
    const auto& f4_desc = hephaestus::drivers::k_stm32f407_rcc_desc;
    const auto& h7_desc = hephaestus::drivers::k_stm32h743_rcc_desc;
    sim.bus.add_window(f4_desc.base, 0x100U, "RCC_F4");
    sim.bus.add_window(h7_desc.base, 0x140U, "RCC_H7");

    std::uint32_t sysclk = 400000000U;
    std::uint32_t apb1 = 100000000U;
    std::uint32_t apb2 = 100000000U;

    hephaestus::drivers::stm32_rcc_clock_gate rcc_f4(f4_desc, sim.bus, sim.irq_guard, &sysclk,
                                                     &apb1, &apb2);
    hephaestus::drivers::stm32_rcc_clock_gate rcc_h7(h7_desc, sim.bus, sim.irq_guard, &sysclk,
                                                     &apb1, &apb2);

    const auto tok_gpio_k = hephaestus::drivers::clock_token_gpio(hephaestus::hal::gpio_port::K);
    EXPECT_EQ(rcc_f4.enable_peripheral(tok_gpio_k), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rcc_h7.enable_peripheral(tok_gpio_k), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(h7_desc.base, 0xE0U), (1U << 10U)); // AHB4ENR GPIOK

    EXPECT_EQ(rcc_f4.reset_register_bit(0x20U, 32U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rcc_f4.reset_peripheral(
                  hephaestus::drivers::clock_token_timer(hephaestus::hal::timer_id::tim2)),
              hephaestus::hal::error::k_ok);

    // Check reset pulse 1 -> 0 in trace on APB1RSTR (0x20).
    std::vector<std::uint32_t> writes;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.base == f4_desc.base && rec.offset == 0x20U)
        {
            writes.push_back(rec.value);
        }
    }
    ASSERT_EQ(writes.size(), 2U);
    EXPECT_EQ(writes[0], 1U);
    EXPECT_EQ(writes[1], 0U);

    EXPECT_EQ(rcc_f4.enable_peripheral(0xDEADBEEFU), hephaestus::hal::error::k_no_entry);

    const auto tok_adc1 = hephaestus::drivers::clock_token_adc(hephaestus::hal::adc_id::adc1);
    const auto tok_adc2 = hephaestus::drivers::clock_token_adc(hephaestus::hal::adc_id::adc2);
    EXPECT_EQ(rcc_h7.enable_peripheral(tok_adc1), hephaestus::hal::error::k_ok);
    EXPECT_EQ(rcc_h7.enable_peripheral(tok_adc2), hephaestus::hal::error::k_ok);
    EXPECT_EQ(rcc_h7.disable_peripheral(tok_adc1), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(h7_desc.base, 0xD8U) & (1U << 5U), 1U << 5U);
    EXPECT_EQ(rcc_h7.disable_peripheral(tok_adc2), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(h7_desc.base, 0xD8U) & (1U << 5U), 0U);
}

TEST(ClockControlTest, ZynqSlcrUnlocksAndRelocksEveryOperation)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_zynq7000_slcr_desc;
    sim.bus.add_window(desc.base, 0x400U, "SLCR");
    sim.bus.poke32(desc.base, 0x12CU, 0U);

    std::uint32_t cpu_hz = 650000000U;
    hephaestus::drivers::zynq_slcr_clock_gate slcr(desc, sim.bus, sim.irq_guard, &cpu_hz,
                                                   100000000U);

    const auto tok_spi0 = hephaestus::drivers::clock_token_spi(hephaestus::hal::spi_id::spi1);
    const auto tok_i2c1 = hephaestus::drivers::clock_token_i2c(hephaestus::hal::i2c_id::i2c2);
    const auto tok_uart0 = hephaestus::drivers::clock_token_uart(hephaestus::hal::uart_id::uart0);
    const auto tok_swdt =
        hephaestus::drivers::make_clock_token(hephaestus::drivers::clock_domain_id::watchdog);

    EXPECT_EQ(slcr.enable_peripheral(tok_spi0), hephaestus::hal::error::k_ok);
    EXPECT_EQ(slcr.enable_peripheral(tok_i2c1), hephaestus::hal::error::k_ok);
    EXPECT_EQ(slcr.enable_peripheral(tok_uart0), hephaestus::hal::error::k_ok);

    const std::uint32_t aper = sim.bus.peek32(desc.base, 0x12CU);
    EXPECT_NE(aper & (1U << 14U), 0U); // SPI0
    EXPECT_NE(aper & (1U << 19U), 0U); // I2C1
    EXPECT_NE(aper & (1U << 20U), 0U); // UART0
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x154U) & 1U, 1U);

    EXPECT_EQ(slcr.peripheral_clock_hz(tok_spi0), 650000000U / 6U);
    EXPECT_EQ(slcr.peripheral_clock_hz(tok_uart0), 100000000U);
    EXPECT_EQ(slcr.peripheral_clock_hz(tok_swdt), 650000000U / 6U);

    EXPECT_EQ(slcr.set_wdt_external_clock(true), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x304U), 1U);

    // SPI reference clock setup (UG585 §17.4.2 / §25.10.1): disables CLKACT, programs divisor,
    // re-enables CLKACT, and re-locks SLCR.
    sim.bus.poke32(desc.base, 0x158U, (63U << 8U));
    EXPECT_EQ(slcr.configure_spi_ref_clock(0U, 8U), hephaestus::hal::error::k_ok);
    const std::uint32_t spi_clk = sim.bus.peek32(desc.base, 0x158U);
    EXPECT_EQ((spi_clk >> 8U) & 0x3FU, 8U);
    EXPECT_EQ(spi_clk & 0x1U, 1U);
    EXPECT_EQ(slcr.configure_spi_ref_clock(2U, 8U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(slcr.configure_spi_ref_clock(0U, 0U), hephaestus::hal::error::k_invalid);
    sim.bus.poke32(desc.base, 0x158U, (8U << 8U) | 1U);
    EXPECT_EQ(slcr.configure_spi_ref_clock(1U, 4U), hephaestus::hal::error::k_busy);
    EXPECT_EQ(sim.bus.peek32(desc.base, 0x158U), (8U << 8U) | 1U);

    // Every SLCR transaction ends with SLCR_LOCK (0x004) = 0x767B.
    std::size_t unlock_count = 0U;
    std::size_t lock_count = 0U;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.base == desc.base && rec.offset == 0x008U && rec.value == 0xDF0DU)
        {
            ++unlock_count;
        }
        if (rec.is_write && rec.base == desc.base && rec.offset == 0x004U && rec.value == 0x767BU)
        {
            ++lock_count;
        }
    }
    EXPECT_EQ(unlock_count, lock_count);
    EXPECT_GT(lock_count, 0U);
    EXPECT_EQ(sim.irq_guard.imbalanced_count(), 0U);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(slcr.disable_peripheral(tok_spi0), hephaestus::hal::error::k_io);
}

} // namespace
