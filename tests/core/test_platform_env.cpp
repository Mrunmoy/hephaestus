// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/platform_env.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

TEST(core_platform_env, environment_completeness_and_privilege_checks)
{
    ::hephaestus::sim::sim_environment sim;
    auto env = sim.as_env(::hephaestus::core::execution_domain::bare_metal);
    EXPECT_TRUE(env.is_complete());
    EXPECT_TRUE(env.allows_privileged_cache_ops());

    const auto user_env = sim.as_env(::hephaestus::core::execution_domain::authorized_userspace);
    EXPECT_TRUE(user_env.is_complete());
    EXPECT_FALSE(user_env.allows_privileged_cache_ops());

    env.clocks = nullptr;
    EXPECT_FALSE(env.is_complete());
}

TEST(core_platform_env, register_semantics_ro_w1c_w0c_and_delayed_polling)
{
    constexpr std::uintptr_t k_periph = 0x40010000U;
    ::hephaestus::sim::sim_environment sim;
    sim.bus.add_window(k_periph, 0x40U, "test_periph");

    // 0x00: mixed RO [31:24], W1C [7:4], W0C [3:0], normal [23:8]
    ::hephaestus::sim::register_rule sr_rule{};
    sr_rule.reset_value = 0xA50000FFU;
    sr_rule.read_only_mask = 0xFF000000U;
    sr_rule.w1c_mask = 0x000000F0U;
    sr_rule.w0c_mask = 0x0000000FU;
    sim.bus.set_register_rule(k_periph, 0x00U, sr_rule);

    // Attempt to overwrite RO, write 1 to bit 5 (W1C), write 0 to bit 1 (W0C), keep others.
    sim.bus.write32(k_periph, 0x00U, 0x0012342DU);
    const std::uint32_t after = sim.bus.peek32(k_periph, 0x00U);
    EXPECT_EQ(after & 0xFF000000U, 0xA5000000U); // RO preserved
    EXPECT_EQ(after & 0x00FFFF00U, 0x00123400U); // normal written
    EXPECT_EQ(after & 0x000000F0U, 0x000000D0U); // bit 5 cleared by W1C
    EXPECT_EQ(after & 0x0000000FU, 0x0000000DU); // bit 1 cleared by W0C

    // Schedule bit 24 set after 4 reads -> wait_register_bits succeeds cleanly.
    sim.bus.poke32(k_periph, 0x04U, 0U);
    sim.bus.schedule_bits_after_reads(k_periph, 0x04U, 0x01000000U, 0U, 4U);
    EXPECT_EQ(::hephaestus::core::wait_register_bits(sim.bus, k_periph, 0x04U, 0x01000000U,
                                                     0x01000000U, sim.clock, 100U, 100U),
              ::hephaestus::hal::error::k_ok);

    // Stuck bit times out cleanly via monotonic clock deadline.
    sim.clock.set_step_per_query(10U);
    EXPECT_EQ(::hephaestus::core::wait_register_bits(sim.bus, k_periph, 0x04U, 0x00000001U,
                                                     0x00000001U, sim.clock, 50U, 10000U),
              ::hephaestus::hal::error::k_timed_out);

    // Even with a frozen null_monotonic_clock, max_polls guarantees bounded termination.
    ::hephaestus::core::null_monotonic_clock frozen_clock;
    EXPECT_EQ(::hephaestus::core::wait_register_bits(sim.bus, k_periph, 0x04U, 0x00000001U,
                                                     0x00000001U, frozen_clock, 1000U, 8U),
              ::hephaestus::hal::error::k_timed_out);
}

TEST(core_platform_env, wait_register_any_and_bus_fault_injection)
{
    constexpr std::uintptr_t k_periph = 0x40020000U;
    ::hephaestus::sim::sim_environment sim;
    sim.bus.add_window(k_periph, 0x20U, "irq_stat");

    sim.bus.poke32(k_periph, 0x00U, 0U);
    sim.bus.schedule_bits_after_reads(k_periph, 0x00U, 0x00000004U, 0U, 3U);

    std::uint32_t out_status = 0U;
    EXPECT_EQ(::hephaestus::core::wait_register_any(sim.bus, k_periph, 0x00U, 0x00000001U,
                                                    0x00000004U, sim.clock, 100U, out_status, 100U),
              ::hephaestus::hal::error::k_io);
    EXPECT_EQ(out_status, 0x00000004U);

    // Inject bus fault on 2nd access -> wait aborts immediately with k_io.
    sim.bus.poke32(k_periph, 0x00U, 0U);
    sim.bus.inject_bus_fault_after(1U);
    EXPECT_EQ(::hephaestus::core::wait_register_bits(sim.bus, k_periph, 0x00U, 0x1U, 0x1U,
                                                     sim.clock, 100U, 100U),
              ::hephaestus::hal::error::k_io);
    EXPECT_TRUE(sim.bus.had_bus_fault());
}

namespace
{

class wrapping_us_clock final : public ::hephaestus::core::monotonic_clock
{
public:
    wrapping_us_clock(std::uint32_t start, std::uint32_t step) noexcept
        : m_now(start)
        , m_step(step)
    {
    }

    std::uint64_t now_us() noexcept override
    {
        const std::uint32_t sample = m_now;
        m_now = static_cast<std::uint32_t>(m_now + m_step);
        return sample;
    }

    void delay_us(std::uint32_t us) noexcept override
    {
        m_now = static_cast<std::uint32_t>(m_now + us);
    }

private:
    std::uint32_t m_now;
    std::uint32_t m_step;
};

} // namespace

TEST(core_platform_env, wait_register_times_out_across_a_32bit_microsecond_wrap)
{
    constexpr std::uintptr_t k_periph = 0x40020000U;
    ::hephaestus::sim::sim_environment sim;
    sim.bus.add_window(k_periph, 0x10U, "wrap");
    sim.bus.poke32(k_periph, 0x00U, 0U);
    sim.bus.clear_trace();

    wrapping_us_clock clock(0xFFFFFFF0U, 8U);
    EXPECT_EQ(::hephaestus::core::wait_register_bits(sim.bus, k_periph, 0x00U, 0x1U, 0x1U, clock,
                                                     32U, 20U),
              ::hephaestus::hal::error::k_timed_out);
    EXPECT_LT(sim.bus.trace().size(), 10U);
}
