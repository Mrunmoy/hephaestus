// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/crc_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <memory>

namespace
{

void attach_crc32_model(hephaestus::sim::sim_mmio_bus& bus, std::uintptr_t base)
{
    auto crc_state = std::make_shared<std::uint32_t>(0xFFFFFFFFU);
    bus.add_window(base, 0x20U, "CRC");
    bus.poke32(base, 0x00U, 0xFFFFFFFFU);
    bus.set_write_hook(
        base,
        [crc_state](std::uint32_t offset, std::uint32_t value, std::uint32_t& reg_word)
        {
            if (offset == 0x08U && (value & 1U) != 0U)
            {
                *crc_state = 0xFFFFFFFFU;
                reg_word = 0U;
                return;
            }
            if (offset == 0x00U)
            {
                *crc_state ^= value;
                for (int b = 0; b < 32; ++b)
                {
                    if ((*crc_state & 0x80000000U) != 0U)
                    {
                        *crc_state = (*crc_state << 1U) ^ 0x04C11DB7U;
                    }
                    else
                    {
                        *crc_state <<= 1U;
                    }
                }
                reg_word = *crc_state;
                return;
            }
            reg_word = value;
        });
}

TEST(CrcDriverTest, F4AndH7InitComputeResetAndDeinit)
{
    for (const auto* desc :
         {&hephaestus::drivers::k_stm32f407_crc_desc, &hephaestus::drivers::k_stm32h743_crc_desc})
    {
        hephaestus::sim::sim_environment sim;
        attach_crc32_model(sim.bus, desc->base);
        auto env = sim.as_env();
        hephaestus::core::ownership_table<2U> ownership(sim.irq_guard);
        hephaestus::drivers::stm32_crc_driver crc(*desc, env, &ownership, 0U, 10U);

        // Using before init must fail explicitly.
        EXPECT_EQ(crc.accumulate(0x12345678U).error_code(), hephaestus::hal::error::k_invalid);
        EXPECT_EQ(crc.reset(), hephaestus::hal::error::k_invalid);

        EXPECT_EQ(crc.init(), hephaestus::hal::error::k_ok);
        EXPECT_TRUE(crc.is_initialized());
        EXPECT_TRUE(sim.clocks.is_enabled(desc->clock_token));

        const std::uint32_t words[2] = {0x11223344U, 0xAABBCCDDU};
        const auto r1 = crc.compute(words, 2U);
        ASSERT_TRUE(r1.has_value());

        EXPECT_EQ(crc.reset(), hephaestus::hal::error::k_ok);
        EXPECT_EQ(crc.accumulate(words[0]).error_code(), hephaestus::hal::error::k_ok);
        const auto r2 = crc.accumulate(words[1]);
        ASSERT_TRUE(r2.has_value());
        EXPECT_EQ(r1.value(), r2.value());

        EXPECT_EQ(crc.deinit(), hephaestus::hal::error::k_ok);
        EXPECT_FALSE(crc.is_initialized());
        EXPECT_FALSE(sim.clocks.is_enabled(desc->clock_token));
    }
}

TEST(CrcDriverTest, NullptrZeroLengthContentionAndFaults)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f207_crc_desc;
    attach_crc32_model(sim.bus, desc.base);
    auto env = sim.as_env();
    hephaestus::core::ownership_table<2U> ownership(sim.irq_guard);

    hephaestus::drivers::stm32_crc_driver crc1(desc, env, &ownership, 0U, 1U);
    hephaestus::drivers::stm32_crc_driver crc2(desc, env, &ownership, 0U, 2U);

    EXPECT_EQ(crc1.init(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(crc2.init(), hephaestus::hal::error::k_busy);

    EXPECT_EQ(crc1.compute(nullptr, 4U).error_code(), hephaestus::hal::error::k_invalid);
    const auto empty = crc1.compute(nullptr, 0U);
    EXPECT_TRUE(empty.has_value());

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(crc1.accumulate(0xCAFEBABEU).error_code(), hephaestus::hal::error::k_io);
    sim.bus.set_force_bus_fault(false);
    EXPECT_EQ(crc1.deinit(), hephaestus::hal::error::k_ok);

    sim.clocks.inject_enable_error(desc.clock_token, hephaestus::hal::error::k_io);
    EXPECT_EQ(crc2.init(), hephaestus::hal::error::k_io);
}

} // namespace
