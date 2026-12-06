// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/rng_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>

namespace
{

constexpr std::uint32_t k_rng_cr = 0x00U;
constexpr std::uint32_t k_rng_sr = 0x04U;
constexpr std::uint32_t k_rng_dr = 0x08U;

constexpr std::uint32_t k_cr_rngen = 1U << 2U;
constexpr std::uint32_t k_sr_drdy = 1U << 0U;
constexpr std::uint32_t k_sr_ceis = 1U << 5U;
constexpr std::uint32_t k_sr_seis = 1U << 6U;

TEST(RngDriverTest, F4AndH7NormalReadRepeatedSoakAndDeinit)
{
    for (const auto* desc :
         {&hephaestus::drivers::k_stm32f407_rng_desc, &hephaestus::drivers::k_stm32h743_rng_desc})
    {
        hephaestus::sim::sim_environment sim;
        sim.bus.add_window(desc->base, 0x20U, "RNG");
        sim.bus.set_register_rule(
            desc->base, k_rng_sr,
            hephaestus::sim::register_rule{0U, 0x1FU, 0U, k_sr_ceis | k_sr_seis});

        bool rng_enabled = false;
        std::uint32_t sample_seq = 0x10000001U;
        sim.bus.set_write_hook(
            desc->base,
            [&](std::uint32_t offset, std::uint32_t value, std::uint32_t& reg_word)
            {
                reg_word = value;
                if (offset == k_rng_cr)
                {
                    rng_enabled = (value & k_cr_rngen) != 0U;
                }
            });
        sim.bus.set_read_hook(desc->base,
                              [&](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                              {
                                  if (offset == k_rng_sr)
                                  {
                                      return rng_enabled ? (stored | k_sr_drdy) : stored;
                                  }
                                  if (offset == k_rng_dr)
                                  {
                                      sample_seq = sample_seq * 1664525U + 1013904223U;
                                      return (sample_seq == 0U) ? 1U : sample_seq;
                                  }
                                  return stored;
                              });

        auto env = sim.as_env();
        hephaestus::drivers::stm32_rng_driver rng(*desc, env);

        std::uint32_t val = 0U;
        EXPECT_EQ(rng.read(val), hephaestus::hal::error::k_invalid); // before init
        EXPECT_EQ(rng.init(), hephaestus::hal::error::k_ok);
        EXPECT_TRUE(rng.is_initialized());
        EXPECT_TRUE(sim.clocks.is_enabled(desc->clock_token));
        EXPECT_EQ(sim.bus.peek32(desc->base, k_rng_cr) & k_cr_rngen, k_cr_rngen);

        std::array<std::uint32_t, 64> buf{};
        EXPECT_EQ(rng.read_words(buf.data(), buf.size()), hephaestus::hal::error::k_ok);
        for (const auto w : buf)
        {
            EXPECT_NE(w, 0U);
        }
        EXPECT_EQ(rng.diagnostics().samples_read, 64U);

        EXPECT_EQ(rng.deinit(), hephaestus::hal::error::k_ok);
        EXPECT_FALSE(rng.is_initialized());
        EXPECT_EQ(sim.bus.peek32(desc->base, k_rng_cr) & k_cr_rngen, 0U);
        EXPECT_FALSE(sim.clocks.is_enabled(desc->clock_token));
    }
}

TEST(RngDriverTest, SeedErrorRecoveryZeroWordRetryAndClockFault)
{
    hephaestus::sim::sim_environment sim;
    const auto& desc = hephaestus::drivers::k_stm32f407_rng_desc;
    sim.bus.add_window(desc.base, 0x20U, "RNG");
    sim.bus.set_register_rule(desc.base, k_rng_sr,
                              hephaestus::sim::register_rule{0U, 0x1FU, 0U, k_sr_ceis | k_sr_seis});

    // Inject 1 transient SEIS, then 1 zero DR word, then valid random word.
    std::uint32_t dr_reads = 0U;
    std::uint32_t sr_polls = 0U;
    sim.bus.set_read_hook(desc.base,
                          [&](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                          {
                              if (offset == k_rng_sr)
                              {
                                  ++sr_polls;
                                  if (sr_polls == 1U)
                                  {
                                      return k_sr_seis;
                                  }
                                  return k_sr_drdy;
                              }
                              if (offset == k_rng_dr)
                              {
                                  ++dr_reads;
                                  return (dr_reads == 1U) ? 0U : 0xA5A55A5AU;
                              }
                              return stored;
                          });

    auto env = sim.as_env();
    hephaestus::drivers::stm32_rng_driver rng(desc, env);
    ASSERT_EQ(rng.init(), hephaestus::hal::error::k_ok);

    std::uint32_t out = 0U;
    EXPECT_EQ(rng.read(out), hephaestus::hal::error::k_ok);
    EXPECT_EQ(out, 0xA5A55A5AU);
    EXPECT_EQ(rng.diagnostics().seed_recoveries, 1U);
    EXPECT_EQ(rng.diagnostics().zero_word_retries, 1U);

    // Inject persistent CEIS -> clock_errors++ and returns k_io.
    sim.bus.set_read_hook(desc.base,
                          [](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                          { return (offset == k_rng_sr) ? k_sr_ceis : stored; });
    EXPECT_EQ(rng.read(out), hephaestus::hal::error::k_io);
    EXPECT_EQ(rng.diagnostics().clock_errors, 1U);

    // Persistent SEIS exceeding max_seed_recoveries -> returns k_io.
    sim.bus.set_read_hook(desc.base,
                          [](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                          { return (offset == k_rng_sr) ? k_sr_seis : stored; });
    EXPECT_EQ(rng.read(out), hephaestus::hal::error::k_io);
}

TEST(RngDriverTest, TimeoutContentionInvalidArgsAndBusFault)
{
    hephaestus::sim::sim_environment sim;
    hephaestus::drivers::stm32_rng_descriptor short_desc =
        hephaestus::drivers::k_stm32f407_rng_desc;
    short_desc.timeout_us = 25U;
    short_desc.max_polls = 50U;

    sim.bus.add_window(short_desc.base, 0x20U, "RNG");
    auto env = sim.as_env();
    hephaestus::core::ownership_table<1U> ownership(sim.irq_guard);

    hephaestus::drivers::stm32_rng_driver rng1(short_desc, env, &ownership, 0U, 1U);
    hephaestus::drivers::stm32_rng_driver rng2(short_desc, env, &ownership, 0U, 2U);

    EXPECT_EQ(rng1.init(), hephaestus::hal::error::k_ok);
    EXPECT_EQ(rng2.init(), hephaestus::hal::error::k_busy);

    // DRDY never sets -> bounded timeout, not infinite loop.
    std::uint32_t val = 0U;
    EXPECT_EQ(rng1.read(val), hephaestus::hal::error::k_timed_out);
    EXPECT_EQ(rng1.diagnostics().timeouts, 1U);

    EXPECT_EQ(rng1.read_words(nullptr, 4U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(rng1.read_words(nullptr, 0U), hephaestus::hal::error::k_ok);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(rng1.read(val), hephaestus::hal::error::k_io);
}

} // namespace
