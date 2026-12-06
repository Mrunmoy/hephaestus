// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/gpio_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <thread>
#include <vector>

namespace
{

TEST(GpioDriverTest, Stm32ConfigureSetClearToggleReadResetAndBounds)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f407_gpio_desc;
    const std::uintptr_t port_d_base = desc.base + (3U * desc.port_stride);
    sim.bus.add_window(port_d_base, 0x40U, "GPIOD");
    // BSRR write hook reflects set/reset onto ODR (0x14).
    sim.bus.set_write_hook(port_d_base,
                           [](std::uint32_t offset, std::uint32_t value, std::uint32_t& reg_word)
                           {
                               if (offset == 0x18U)
                               {
                                   // Model BSRR effect in trace-only? Keep BSRR readable or mirror
                                   // directly by updating word (ODR handled below in test via poke)
                                   reg_word = value;
                               }
                               else
                               {
                                   reg_word = value;
                               }
                           });

    auto env = sim.as_env();
    hephaestus::drivers::stm32_gpio_driver gpio(desc, env);

    hephaestus::hal::gpio_config cfg{};
    cfg.port = hephaestus::hal::gpio_port::D;
    cfg.pin = 12U;
    cfg.mode = hephaestus::hal::pin_mode::output;
    cfg.pull = hephaestus::hal::pull_mode::up;
    cfg.speed = hephaestus::hal::output_speed::high;
    cfg.output_type = hephaestus::hal::gpio_output_type::push_pull;

    EXPECT_EQ(gpio.configure(cfg, true), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(sim.clocks.is_enabled(
        hephaestus::drivers::clock_token_gpio(hephaestus::hal::gpio_port::D)));
    EXPECT_EQ((sim.bus.peek32(port_d_base, 0x00U) >> 24U) & 0x3U, 1U); // MODER
    EXPECT_EQ((sim.bus.peek32(port_d_base, 0x08U) >> 24U) & 0x3U, 2U); // OSPEEDR
    EXPECT_EQ((sim.bus.peek32(port_d_base, 0x0CU) >> 24U) & 0x3U, 1U); // PUPDR

    // AF on pin >= 8 uses AFRH (0x24).
    cfg.mode = hephaestus::hal::pin_mode::alternate_function;
    cfg.alternate_function = 7U;
    EXPECT_EQ(gpio.configure(cfg, false), hephaestus::hal::error::k_ok);
    EXPECT_EQ((sim.bus.peek32(port_d_base, 0x24U) >> 16U) & 0xFU, 7U);

    // Atomic BSRR set/clear.
    EXPECT_EQ(gpio.set(hephaestus::hal::gpio_port::D, 12U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(port_d_base, 0x18U), (1U << 12U));
    EXPECT_EQ(gpio.clear(hephaestus::hal::gpio_port::D, 12U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(port_d_base, 0x18U), (1U << 28U));

    // Toggle reads ODR and writes BSRR.
    sim.bus.poke32(port_d_base, 0x14U, (1U << 12U));
    EXPECT_EQ(gpio.toggle(hephaestus::hal::gpio_port::D, 12U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(port_d_base, 0x18U), (1U << 28U));

    // Read IDR.
    sim.bus.poke32(port_d_base, 0x10U, (1U << 12U));
    bool high = false;
    EXPECT_EQ(gpio.read(hephaestus::hal::gpio_port::D, 12U, high), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(high);

    // Reset pin clears all config bits back to reset defaults.
    EXPECT_EQ(gpio.reset_pin(hephaestus::hal::gpio_port::D, 12U), hephaestus::hal::error::k_ok);
    EXPECT_EQ((sim.bus.peek32(port_d_base, 0x00U) >> 24U) & 0x3U, 0U);
    EXPECT_EQ((sim.bus.peek32(port_d_base, 0x24U) >> 16U) & 0xFU, 0U);

    // Invalid bounds must never perform MMIO writes.
    const std::size_t before = sim.bus.access_count();
    EXPECT_EQ(gpio.set(hephaestus::hal::gpio_port::D, 16U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(gpio.set(hephaestus::hal::gpio_port::J, 0U), hephaestus::hal::error::k_invalid);
    cfg.alternate_function = 16U;
    EXPECT_EQ(gpio.configure(cfg), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(sim.bus.access_count(), before);
}

TEST(GpioDriverTest, Stm32OwnershipContentionAndH7Ports)
{
    hephaestus::sim::sim_environment sim;
    sim.bus.add_window(hephaestus::drivers::k_stm32h743_gpio_desc.base + (10U * 0x400U), 0x40U,
                       "GPIOK");
    auto env = sim.as_env();

    hephaestus::core::ownership_table<176U> ownership(sim.irq_guard);
    hephaestus::drivers::stm32_gpio_driver owner1(hephaestus::drivers::k_stm32h743_gpio_desc, env,
                                                  &ownership, 10U);
    hephaestus::drivers::stm32_gpio_driver owner2(hephaestus::drivers::k_stm32h743_gpio_desc, env,
                                                  &ownership, 20U);

    hephaestus::hal::gpio_config cfg{};
    cfg.port = hephaestus::hal::gpio_port::K;
    cfg.pin = 5U;
    cfg.mode = hephaestus::hal::pin_mode::output;
    EXPECT_EQ(owner1.configure(cfg, false), hephaestus::hal::error::k_ok);
    EXPECT_EQ(owner2.set(hephaestus::hal::gpio_port::K, 5U), hephaestus::hal::error::k_busy);
    EXPECT_EQ(owner1.set(hephaestus::hal::gpio_port::K, 5U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(owner2.release_pin(hephaestus::hal::gpio_port::K, 5U),
              hephaestus::hal::error::k_perm);
    EXPECT_EQ(owner1.release_pin(hephaestus::hal::gpio_port::K, 5U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(owner2.configure(cfg, false), hephaestus::hal::error::k_ok);

    sim.clocks.inject_enable_error(
        hephaestus::drivers::clock_token_gpio(hephaestus::hal::gpio_port::A),
        hephaestus::hal::error::k_io);
    cfg.port = hephaestus::hal::gpio_port::A;
    EXPECT_EQ(owner1.configure(cfg, true), hephaestus::hal::error::k_io);
}

TEST(GpioDriverTest, ZynqUsesAtomicMaskDataAndSupportsEmioWhenConfigured)
{
    hephaestus::sim::sim_environment sim;
    sim.bus.add_window(hephaestus::drivers::k_zynq7000_mio_gpio_desc.base, 0x300U, "ZYNQ_GPIO");
    auto env = sim.as_env();

    hephaestus::drivers::zynq_gpio_driver mio(hephaestus::drivers::k_zynq7000_mio_gpio_desc, env);
    hephaestus::hal::gpio_config cfg{};
    cfg.port = hephaestus::hal::gpio_port::A;
    cfg.pin = 47U; // Bank 1, bit 15 -> MASK_DATA_1_LSW (0x08)
    cfg.mode = hephaestus::hal::pin_mode::output;

    EXPECT_EQ(mio.configure(cfg, true), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0xE000A000U, 0x244U), (1U << 15U)); // DIRM_1
    EXPECT_EQ(sim.bus.peek32(0xE000A000U, 0x248U), (1U << 15U)); // OEN_1

    EXPECT_EQ(mio.set(hephaestus::hal::gpio_port::A, 47U), hephaestus::hal::error::k_ok);
    const std::uint32_t expected_set = ((~(1U << 15U) & 0xFFFFU) << 16U) | (1U << 15U);
    EXPECT_EQ(sim.bus.peek32(0xE000A000U, 0x08U), expected_set);

    EXPECT_EQ(mio.clear(hephaestus::hal::gpio_port::A, 47U), hephaestus::hal::error::k_ok);
    const std::uint32_t expected_clr = ((~(1U << 15U) & 0xFFFFU) << 16U);
    EXPECT_EQ(sim.bus.peek32(0xE000A000U, 0x08U), expected_clr);

    // Read DATA_1_RO (0x64).
    sim.bus.poke32(0xE000A000U, 0x64U, (1U << 15U));
    bool state = false;
    EXPECT_EQ(mio.read(hephaestus::hal::gpio_port::A, 47U, state), hephaestus::hal::error::k_ok);
    EXPECT_TRUE(state);

    // Reset pin clears both OEN and DIRM.
    EXPECT_EQ(mio.reset_pin(hephaestus::hal::gpio_port::A, 47U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0xE000A000U, 0x244U), 0U);
    EXPECT_EQ(sim.bus.peek32(0xE000A000U, 0x248U), 0U);

    // EMIO pin 54 rejected on MIO-only descriptor, accepted on full descriptor.
    EXPECT_EQ(mio.set(hephaestus::hal::gpio_port::A, 54U), hephaestus::hal::error::k_invalid);

    hephaestus::drivers::zynq_gpio_driver emio(hephaestus::drivers::k_zynq7000_full_gpio_desc, env);
    cfg.pin = 70U; // Bank 2, bit 16 -> MASK_DATA_2_MSW (0x14), subbit 0
    EXPECT_EQ(emio.configure(cfg, false), hephaestus::hal::error::k_ok);
    EXPECT_EQ(emio.set(hephaestus::hal::gpio_port::A, 70U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(sim.bus.peek32(0xE000A000U, 0x14U), 0xFFFE0001U);
    EXPECT_EQ(emio.set(hephaestus::hal::gpio_port::A, 118U), hephaestus::hal::error::k_invalid);
}

TEST(GpioDriverTest, ConcurrentMultiThreadToggleStress)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f407_gpio_desc;
    sim.bus.add_window(desc.base, 0x40U, "GPIOA");
    auto env = sim.as_env();
    hephaestus::drivers::stm32_gpio_driver gpio(desc, env);

    std::vector<std::thread> threads;
    for (int t = 0; t < 4; ++t)
    {
        threads.emplace_back(
            [&, t]()
            {
                const auto pin = static_cast<std::uint8_t>(t);
                for (int i = 0; i < 250; ++i)
                {
                    EXPECT_EQ(gpio.set(hephaestus::hal::gpio_port::A, pin),
                              hephaestus::hal::error::k_ok);
                    EXPECT_EQ(gpio.toggle(hephaestus::hal::gpio_port::A, pin),
                              hephaestus::hal::error::k_ok);
                    EXPECT_EQ(gpio.clear(hephaestus::hal::gpio_port::A, pin),
                              hephaestus::hal::error::k_ok);
                }
            });
    }
    for (auto& th : threads)
    {
        th.join();
    }
    EXPECT_EQ(sim.irq_guard.imbalanced_count(), 0U);
}

} // namespace
