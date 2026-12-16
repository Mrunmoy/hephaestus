// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/exti_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace
{

using hephaestus::drivers::exti_edge;
using hephaestus::drivers::exti_mode;
using hephaestus::drivers::k_stm32f746_exti_desc;
using hephaestus::drivers::stm32_exti_driver;
using hephaestus::hal::gpio_port;
namespace error = hephaestus::hal::error;

constexpr std::uint32_t k_imr = 0x00U;
constexpr std::uint32_t k_emr = 0x04U;
constexpr std::uint32_t k_rtsr = 0x08U;
constexpr std::uint32_t k_ftsr = 0x0CU;
constexpr std::uint32_t k_swier = 0x10U;
constexpr std::uint32_t k_pr = 0x14U;
constexpr std::uint32_t k_line_mask = 0x00FFFFFFU;

struct edge_log
{
    std::vector<std::uint8_t> lines;
};

void record_edge(void* arg, std::uint8_t line) noexcept
{
    static_cast<edge_log*>(arg)->lines.push_back(line);
}

void noop_edge(void* /*arg*/, std::uint8_t /*line*/) noexcept {}

class ExtiDriverTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        sim.bus.add_window(m_exti, 0x400U, "EXTI");
        sim.bus.add_window(m_syscfg, 0x400U, "SYSCFG");
        // PR modelled by the test so every PR write can be checked against what was pending.
        sim.bus.set_read_hook(m_exti,
                              [this](std::uint32_t offset, std::uint32_t stored) -> std::uint32_t
                              { return (offset == k_pr) ? pr_shadow : stored; });
        sim.bus.set_write_hook(
            m_exti,
            [this](std::uint32_t offset, std::uint32_t value, std::uint32_t& reg_word)
            {
                if (offset == k_pr)
                {
                    if ((value & ~pr_shadow) != 0U)
                    {
                        ++pr_violations;
                    }
                    pr_shadow &= ~value;
                    reg_word = 0U;
                    ++pr_writes;
                }
                else if (offset == k_swier)
                {
                    const std::uint32_t imr = sim.bus.peek32(m_exti, k_imr);
                    pr_shadow |= value & imr & k_line_mask;
                    reg_word = 0U;
                }
            });
        env = sim.as_env();
    }

    void TearDown() override
    {
        EXPECT_EQ(pr_violations, 0U) << "PR written with bits that were not pending";
    }

    [[nodiscard]] std::uint32_t reg(std::uint32_t offset) const
    {
        return sim.bus.peek32(m_exti, offset);
    }

    [[nodiscard]] std::uint32_t exticr(std::size_t index) const
    {
        return sim.bus.peek32(m_syscfg, k_stm32f746_exti_desc.exticr_offsets[index]);
    }

    hephaestus::sim::sim_environment sim;
    hephaestus::core::environment env{};
    std::uint32_t pr_shadow{0U};
    std::uint32_t pr_violations{0U};
    std::uint32_t pr_writes{0U};

private:
    std::uintptr_t m_exti{k_stm32f746_exti_desc.exti_base};
    std::uintptr_t m_syscfg{k_stm32f746_exti_desc.syscfg_base};
};

TEST(ExtiDescriptorTest, F746ValuesMatchRm0385)
{
    const auto& d = k_stm32f746_exti_desc;
    EXPECT_EQ(d.exti_base, 0x40013C00U);
    EXPECT_EQ(d.syscfg_base, 0x40013800U);
    EXPECT_EQ(d.exticr_offsets[0], 0x08U);
    EXPECT_EQ(d.exticr_offsets[1], 0x0CU);
    EXPECT_EQ(d.exticr_offsets[2], 0x10U);
    EXPECT_EQ(d.exticr_offsets[3], 0x14U);
    EXPECT_EQ(d.syscfg_clock_token,
              hephaestus::drivers::make_clock_token(hephaestus::drivers::clock_domain_id::syscfg));
    EXPECT_EQ(d.line_count, 24U);
    EXPECT_EQ(d.port_count, 11U);
    const std::array<std::uint32_t, 24> expected{
        6U,  7U,  8U,  9U,  10U, 23U, 23U, 23U, 23U, 23U, 40U, 40U,
        40U, 40U, 40U, 40U, 1U,  41U, 42U, 62U, 76U, 2U,  3U,  hephaestus::drivers::k_exti_no_irq};
    for (std::size_t i = 0U; i < expected.size(); ++i)
    {
        EXPECT_EQ(d.line_irq[i], expected[i]) << "line " << i;
    }
}

TEST_F(ExtiDriverTest, InitEnablesSyscfgClockAndDeinitReleasesIt)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    EXPECT_FALSE(exti.is_initialized());
    ASSERT_EQ(exti.init(), error::k_ok);
    EXPECT_TRUE(exti.is_initialized());
    EXPECT_TRUE(sim.clocks.is_enabled(k_stm32f746_exti_desc.syscfg_clock_token));
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::C, 13U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    ASSERT_EQ(exti.deinit(), error::k_ok);
    EXPECT_FALSE(exti.is_initialized());
    EXPECT_FALSE(sim.clocks.is_enabled(k_stm32f746_exti_desc.syscfg_clock_token));
    EXPECT_EQ(reg(k_imr), 0U);
    EXPECT_EQ(reg(k_rtsr), 0U);
    EXPECT_FALSE(sim.irqs.is_enabled(40U));
}

TEST_F(ExtiDriverTest, InitPropagatesClockFailureAndIncompleteEnvironment)
{
    sim.clocks.inject_enable_error(k_stm32f746_exti_desc.syscfg_clock_token, error::k_io);
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    EXPECT_EQ(exti.init(), error::k_io);
    EXPECT_FALSE(exti.is_initialized());

    hephaestus::core::environment no_guard = env;
    no_guard.irq_guard = nullptr;
    stm32_exti_driver bad(k_stm32f746_exti_desc, no_guard);
    EXPECT_EQ(bad.init(), error::k_invalid);
}

TEST_F(ExtiDriverTest, ExticrFieldPlacementForEveryPinAndPort)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    for (std::uint8_t pin = 0U; pin < 16U; ++pin)
    {
        for (std::uint8_t port = 0U; port <= static_cast<std::uint8_t>(gpio_port::K); ++port)
        {
            for (std::size_t r = 0U; r < 4U; ++r)
            {
                sim.bus.poke32(k_stm32f746_exti_desc.syscfg_base,
                               k_stm32f746_exti_desc.exticr_offsets[r], 0U);
            }
            ASSERT_EQ(exti.configure_gpio_line(static_cast<gpio_port>(port), pin, exti_edge::rising,
                                               noop_edge, nullptr),
                      error::k_ok)
                << "pin " << int{pin} << " port " << int{port};
            const std::size_t index = pin / 4U;
            const std::uint32_t shift = (pin % 4U) * 4U;
            for (std::size_t r = 0U; r < 4U; ++r)
            {
                const std::uint32_t expected =
                    (r == index) ? (static_cast<std::uint32_t>(port) << shift) : 0U;
                EXPECT_EQ(exticr(r), expected)
                    << "pin " << int{pin} << " port " << int{port} << " EXTICR" << r + 1U;
            }
            EXPECT_EQ(reg(k_imr), 1U << pin);
            ASSERT_EQ(exti.disable_line(pin), error::k_ok);
        }
    }
}

TEST_F(ExtiDriverTest, ExticrWritePreservesNeighbouringFields)
{
    sim.bus.poke32(k_stm32f746_exti_desc.syscfg_base, k_stm32f746_exti_desc.exticr_offsets[1],
                   0xFFFF0000U | 0x0A0AU);
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::D, 6U, exti_edge::falling, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(exticr(1), 0xFFFF0000U | 0x030AU);
}

TEST_F(ExtiDriverTest, EdgeRegisterBitsAndReconfigure)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    sim.bus.poke32(k_stm32f746_exti_desc.exti_base, k_rtsr, 0x00000100U);
    sim.bus.poke32(k_stm32f746_exti_desc.exti_base, k_ftsr, 0x00000100U);

    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 0U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 1U, exti_edge::falling, noop_edge, nullptr),
              error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 2U, exti_edge::both, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(reg(k_rtsr), 0x00000105U);
    EXPECT_EQ(reg(k_ftsr), 0x00000106U);
    EXPECT_EQ(reg(k_imr), 0x7U);
    EXPECT_EQ(reg(k_emr), 0U);

    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 0U, exti_edge::falling, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(reg(k_rtsr), 0x00000104U);
    EXPECT_EQ(reg(k_ftsr), 0x00000107U);
    EXPECT_EQ(sim.irqs.record(6U).enable_count, 1U);

    ASSERT_EQ(exti.disable_line(2U), error::k_ok);
    EXPECT_EQ(reg(k_rtsr), 0x00000100U);
    EXPECT_EQ(reg(k_ftsr), 0x00000103U);
    EXPECT_EQ(reg(k_imr), 0x3U);
}

TEST_F(ExtiDriverTest, NvicGroupStaysEnabledUntilLastLineOfGroupIsDisabled)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    for (const std::uint8_t pin : std::array<std::uint8_t, 5>{0U, 1U, 2U, 3U, 4U})
    {
        ASSERT_EQ(
            exti.configure_gpio_line(gpio_port::B, pin, exti_edge::rising, noop_edge, nullptr),
            error::k_ok);
        EXPECT_TRUE(sim.irqs.is_enabled(6U + pin));
        EXPECT_EQ(sim.irqs.record(6U + pin).priority, k_stm32f746_exti_desc.irq_priority);
    }
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::B, 5U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::C, 9U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::C, 10U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::C, 15U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(sim.irqs.record(23U).enable_count, 1U);
    EXPECT_EQ(sim.irqs.record(40U).enable_count, 1U);

    ASSERT_EQ(exti.disable_line(5U), error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(23U));
    ASSERT_EQ(exti.disable_line(9U), error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(23U));
    ASSERT_EQ(exti.disable_line(15U), error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(40U));
    ASSERT_EQ(exti.disable_line(10U), error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(40U));
    ASSERT_EQ(exti.disable_line(0U), error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(6U));
    EXPECT_TRUE(sim.irqs.is_enabled(7U));
}

TEST_F(ExtiDriverTest, LineRoutedToAnotherPortIsBusy)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 5U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(exti.configure_gpio_line(gpio_port::B, 5U, exti_edge::rising, noop_edge, nullptr),
              error::k_busy);
    EXPECT_EQ(exticr(1) & 0xF0U, 0x00U);
    EXPECT_EQ(exti.configure_gpio_line(gpio_port::A, 5U, exti_edge::both, noop_edge, nullptr),
              error::k_ok);
    ASSERT_EQ(exti.disable_line(5U), error::k_ok);
    EXPECT_EQ(exti.configure_gpio_line(gpio_port::B, 5U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(exticr(1) & 0xF0U, 0x10U);
}

TEST_F(ExtiDriverTest, OwnershipRegistryArbitratesLinesBetweenDrivers)
{
    hephaestus::core::ownership_table<24> table(sim.irq_guard);
    stm32_exti_driver first(k_stm32f746_exti_desc, env, &table, 0U, 7U);
    stm32_exti_driver second(k_stm32f746_exti_desc, env, &table, 0U, 8U);
    ASSERT_EQ(first.init(), error::k_ok);
    ASSERT_EQ(second.init(), error::k_ok);

    ASSERT_EQ(first.configure_gpio_line(gpio_port::E, 3U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(table.owner_of(3U), 7U);
    EXPECT_EQ(second.configure_gpio_line(gpio_port::E, 3U, exti_edge::rising, noop_edge, nullptr),
              error::k_busy);
    EXPECT_EQ(second.configure_internal_line(16U, exti_edge::rising, exti_mode::interrupt,
                                             noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(first.configure_internal_line(16U, exti_edge::rising, exti_mode::interrupt, noop_edge,
                                            nullptr),
              error::k_busy);
    EXPECT_EQ(second.software_trigger(3U), error::k_perm);
    EXPECT_EQ(second.clear_pending(3U), error::k_perm);
    EXPECT_EQ(second.disable_line(3U), error::k_no_entry);

    ASSERT_EQ(first.disable_line(3U), error::k_ok);
    EXPECT_EQ(table.owner_of(3U), hephaestus::core::k_unowned);
    EXPECT_EQ(second.configure_gpio_line(gpio_port::E, 3U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(table.owner_of(3U), 8U);
    ASSERT_EQ(second.deinit(), error::k_ok);
    EXPECT_EQ(table.active_count(), 0U);
    ASSERT_EQ(first.deinit(), error::k_ok);
}

TEST_F(ExtiDriverTest, GroupDispatchClearsOnlyHandledBitsAndCallsCallbacks)
{
    edge_log log;
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    for (const std::uint8_t pin : std::array<std::uint8_t, 4>{5U, 6U, 8U, 12U})
    {
        ASSERT_EQ(exti.configure_gpio_line(gpio_port::G, pin, exti_edge::rising, record_edge, &log),
                  error::k_ok);
    }
    // 5 and 8 belong to EXTI9_5, 12 to EXTI15_10, 7 is pending but masked.
    pr_shadow = (1U << 5U) | (1U << 7U) | (1U << 8U) | (1U << 12U);
    sim.bus.clear_trace();

    EXPECT_EQ(exti.handle_irq_group(5U, 9U), error::k_ok);
    ASSERT_EQ(log.lines.size(), 2U);
    EXPECT_EQ(log.lines[0], 5U);
    EXPECT_EQ(log.lines[1], 8U);
    EXPECT_EQ(pr_shadow, (1U << 7U) | (1U << 12U));

    std::size_t pr_write_count = 0U;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.offset == k_pr)
        {
            ++pr_write_count;
            EXPECT_EQ(rec.value, (1U << 5U) | (1U << 8U));
        }
    }
    EXPECT_EQ(pr_write_count, 1U);

    EXPECT_EQ(exti.handle_irq_group(10U, 15U), error::k_ok);
    ASSERT_EQ(log.lines.size(), 3U);
    EXPECT_EQ(log.lines[2], 12U);
    EXPECT_EQ(pr_shadow, 1U << 7U);
    EXPECT_EQ(exti.diagnostics().dispatched_edges, 3U);
    EXPECT_EQ(exti.diagnostics().spurious_irqs, 0U);
}

TEST_F(ExtiDriverTest, SpuriousIrqsAreCountedAndNothingIsWritten)
{
    edge_log log;
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 0U, exti_edge::rising, record_edge, &log),
              error::k_ok);
    const std::uint32_t writes_before = pr_writes;

    EXPECT_EQ(exti.handle_irq_line(0U), error::k_no_data);
    pr_shadow = 1U << 1U; // pending but masked and unregistered
    EXPECT_EQ(exti.handle_irq_line(1U), error::k_no_data);
    pr_shadow |= 1U << 0U; // pending on line 0, but a group handler for 5..9 runs
    EXPECT_EQ(exti.handle_irq_group(5U, 9U), error::k_no_data);
    EXPECT_EQ(exti.diagnostics().spurious_irqs, 3U);
    EXPECT_TRUE(log.lines.empty());
    EXPECT_EQ(pr_writes, writes_before);
    EXPECT_EQ(pr_shadow, (1U << 0U) | (1U << 1U));
}

TEST_F(ExtiDriverTest, UnmaskedLineOwnedElsewhereIsLeftPending)
{
    edge_log log;
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    ASSERT_EQ(exti.configure_internal_line(16U, exti_edge::rising, exti_mode::interrupt,
                                           record_edge, &log),
              error::k_ok);
    // Another component (for example the RTC driver) armed line 17 directly.
    sim.bus.poke32(k_stm32f746_exti_desc.exti_base, k_imr, reg(k_imr) | (1U << 17U));
    pr_shadow = 1U << 17U;
    EXPECT_EQ(exti.handle_irq_line(17U), error::k_no_data);
    EXPECT_EQ(pr_shadow, 1U << 17U);
    EXPECT_EQ(exti.diagnostics().unowned_pending, 1U);
    EXPECT_EQ(exti.diagnostics().spurious_irqs, 1U);

    pr_shadow |= 1U << 16U;
    EXPECT_EQ(exti.handle_irq_group(16U, 17U), error::k_ok);
    EXPECT_EQ(pr_shadow, 1U << 17U);
    ASSERT_EQ(log.lines.size(), 1U);
    EXPECT_EQ(log.lines[0], 16U);
}

TEST_F(ExtiDriverTest, ConfigureClearsStalePendingOnlyWhenSet)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 3U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(pr_writes, 0U);

    pr_shadow = (1U << 4U) | (1U << 9U);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 4U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    EXPECT_EQ(pr_writes, 1U);
    EXPECT_EQ(pr_shadow, 1U << 9U);
}

TEST_F(ExtiDriverTest, ConfigureMasksBeforeEdgesAndUnmasksLast)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    sim.bus.clear_trace();
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 2U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    std::vector<std::uint32_t> exti_writes;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.base == k_stm32f746_exti_desc.exti_base)
        {
            exti_writes.push_back(rec.offset);
        }
    }
    ASSERT_GE(exti_writes.size(), 4U);
    EXPECT_EQ(exti_writes.front(), k_imr);
    EXPECT_EQ(exti_writes.back(), k_imr);
    EXPECT_GT(sim.irq_guard.lock_count(), 0U);
}

TEST_F(ExtiDriverTest, SoftwareTriggerPendingAndClearPending)
{
    edge_log log;
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::H, 11U, exti_edge::falling, record_edge, &log),
              error::k_ok);

    bool is_pending = true;
    ASSERT_EQ(exti.pending(11U, is_pending), error::k_ok);
    EXPECT_FALSE(is_pending);
    sim.bus.clear_trace();
    ASSERT_EQ(exti.software_trigger(11U), error::k_ok);
    bool saw_swier = false;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.offset == k_swier)
        {
            saw_swier = true;
            EXPECT_EQ(rec.value, 1U << 11U);
        }
    }
    EXPECT_TRUE(saw_swier);
    ASSERT_EQ(exti.pending(11U, is_pending), error::k_ok);
    EXPECT_TRUE(is_pending);

    EXPECT_EQ(exti.handle_irq_group(10U, 15U), error::k_ok);
    ASSERT_EQ(log.lines.size(), 1U);
    EXPECT_EQ(log.lines[0], 11U);

    ASSERT_EQ(exti.software_trigger(11U), error::k_ok);
    ASSERT_EQ(exti.clear_pending(11U), error::k_ok);
    ASSERT_EQ(exti.pending(11U, is_pending), error::k_ok);
    EXPECT_FALSE(is_pending);
    const std::uint32_t writes = pr_writes;
    ASSERT_EQ(exti.clear_pending(11U), error::k_ok);
    EXPECT_EQ(pr_writes, writes);

    EXPECT_EQ(exti.software_trigger(12U), error::k_perm);
    EXPECT_EQ(exti.clear_pending(12U), error::k_perm);
}

TEST_F(ExtiDriverTest, InternalLinesInterruptAndEventModes)
{
    edge_log log;
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    ASSERT_EQ(exti.init(), error::k_ok);

    ASSERT_EQ(
        exti.configure_internal_line(16U, exti_edge::both, exti_mode::interrupt, record_edge, &log),
        error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(1U));
    EXPECT_EQ(reg(k_imr), 1U << 16U);
    EXPECT_EQ(reg(k_rtsr), 1U << 16U);
    EXPECT_EQ(reg(k_ftsr), 1U << 16U);

    ASSERT_EQ(
        exti.configure_internal_line(23U, exti_edge::rising, exti_mode::event, nullptr, nullptr),
        error::k_ok);
    EXPECT_EQ(reg(k_emr), 1U << 23U);
    EXPECT_EQ(reg(k_imr) & (1U << 23U), 0U);
    EXPECT_EQ(exti.configure_internal_line(23U, exti_edge::rising, exti_mode::interrupt,
                                           record_edge, &log),
              error::k_no_sys);

    ASSERT_EQ(exti.configure_internal_line(17U, exti_edge::rising, exti_mode::interrupt,
                                           record_edge, &log),
              error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(41U));
    ASSERT_EQ(
        exti.configure_internal_line(17U, exti_edge::rising, exti_mode::event, nullptr, nullptr),
        error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(41U));
    EXPECT_EQ(reg(k_imr) & (1U << 17U), 0U);
    EXPECT_NE(reg(k_emr) & (1U << 17U), 0U);

    // Event-mode lines are never dispatched.
    pr_shadow = 1U << 17U;
    EXPECT_EQ(exti.handle_irq_line(17U), error::k_no_data);

    for (std::uint8_t line = 18U; line <= 22U; ++line)
    {
        ASSERT_EQ(exti.configure_internal_line(line, exti_edge::rising, exti_mode::interrupt,
                                               record_edge, &log),
                  error::k_ok);
        EXPECT_TRUE(sim.irqs.is_enabled(k_stm32f746_exti_desc.line_irq[line]));
    }
    ASSERT_EQ(exti.deinit(), error::k_ok);
    EXPECT_EQ(reg(k_imr), 0U);
    EXPECT_EQ(reg(k_emr), 0U);
}

TEST_F(ExtiDriverTest, InvalidArgumentsAreRejected)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    EXPECT_EQ(exti.configure_gpio_line(gpio_port::A, 0U, exti_edge::rising, noop_edge, nullptr),
              error::k_invalid); // before init
    ASSERT_EQ(exti.init(), error::k_ok);

    EXPECT_EQ(exti.configure_gpio_line(gpio_port::A, 16U, exti_edge::rising, noop_edge, nullptr),
              error::k_invalid);
    EXPECT_EQ(exti.configure_gpio_line(static_cast<gpio_port>(11U), 0U, exti_edge::rising,
                                       noop_edge, nullptr),
              error::k_invalid);
    EXPECT_EQ(exti.configure_gpio_line(gpio_port::A, 0U, exti_edge::rising, nullptr, nullptr),
              error::k_invalid);
    EXPECT_EQ(
        exti.configure_gpio_line(gpio_port::A, 0U, static_cast<exti_edge>(0U), noop_edge, nullptr),
        error::k_invalid);
    EXPECT_EQ(
        exti.configure_gpio_line(gpio_port::A, 0U, static_cast<exti_edge>(4U), noop_edge, nullptr),
        error::k_invalid);
    EXPECT_EQ(exti.configure_internal_line(15U, exti_edge::rising, exti_mode::interrupt, noop_edge,
                                           nullptr),
              error::k_invalid);
    EXPECT_EQ(
        exti.configure_internal_line(24U, exti_edge::rising, exti_mode::event, nullptr, nullptr),
        error::k_invalid);
    EXPECT_EQ(exti.configure_internal_line(16U, exti_edge::rising, exti_mode::interrupt, nullptr,
                                           nullptr),
              error::k_invalid);
    EXPECT_EQ(
        exti.configure_internal_line(16U, exti_edge::rising, exti_mode::event, noop_edge, nullptr),
        error::k_invalid);
    EXPECT_EQ(exti.configure_internal_line(16U, exti_edge::rising, static_cast<exti_mode>(2U),
                                           nullptr, nullptr),
              error::k_invalid);

    EXPECT_EQ(exti.disable_line(4U), error::k_no_entry);
    EXPECT_EQ(exti.disable_line(24U), error::k_invalid);
    EXPECT_EQ(exti.software_trigger(24U), error::k_invalid);
    EXPECT_EQ(exti.clear_pending(24U), error::k_invalid);
    bool is_pending = true;
    EXPECT_EQ(exti.pending(24U, is_pending), error::k_invalid);
    EXPECT_FALSE(is_pending);
    EXPECT_EQ(exti.handle_irq_group(9U, 5U), error::k_invalid);
    EXPECT_EQ(exti.handle_irq_group(16U, 24U), error::k_invalid);
    EXPECT_EQ(exti.handle_irq_line(24U), error::k_invalid);
    EXPECT_EQ(reg(k_imr), 0U);
    EXPECT_EQ(pr_writes, 0U);
}

TEST_F(ExtiDriverTest, BusFaultDuringConfigureLeavesLineDisarmedAndReleased)
{
    hephaestus::core::ownership_table<24> table(sim.irq_guard);
    stm32_exti_driver exti(k_stm32f746_exti_desc, env, &table, 0U, 5U);
    ASSERT_EQ(exti.init(), error::k_ok);
    sim.bus.inject_bus_fault_after(2U);
    EXPECT_EQ(exti.configure_gpio_line(gpio_port::F, 7U, exti_edge::rising, noop_edge, nullptr),
              error::k_io);
    EXPECT_EQ(table.owner_of(7U), hephaestus::core::k_unowned);
    EXPECT_FALSE(sim.irqs.is_enabled(23U));
    EXPECT_EQ(reg(k_imr), 0U);
    EXPECT_EQ(exti.disable_line(7U), error::k_no_entry);

    ASSERT_EQ(exti.configure_gpio_line(gpio_port::F, 7U, exti_edge::rising, noop_edge, nullptr),
              error::k_ok);
    sim.bus.set_force_bus_fault(true);
    bool is_pending = true;
    EXPECT_EQ(exti.pending(7U, is_pending), error::k_io);
    EXPECT_FALSE(is_pending);
    EXPECT_EQ(exti.handle_irq_group(5U, 9U), error::k_io);
    EXPECT_EQ(exti.software_trigger(7U), error::k_io);
    EXPECT_EQ(exti.disable_line(7U), error::k_io);
    sim.bus.set_force_bus_fault(false);
    EXPECT_EQ(table.owner_of(7U), hephaestus::core::k_unowned);
    EXPECT_FALSE(sim.irqs.is_enabled(23U));
}

struct reentrant_ctx
{
    stm32_exti_driver* exti{nullptr};
    std::int32_t disable_rc{error::k_invalid};
    std::uint32_t calls{0U};
};

void disable_self(void* arg, std::uint8_t line) noexcept
{
    auto* ctx = static_cast<reentrant_ctx*>(arg);
    ++ctx->calls;
    ctx->disable_rc = ctx->exti->disable_line(line);
}

TEST_F(ExtiDriverTest, CallbackMayDisableItsOwnLine)
{
    stm32_exti_driver exti(k_stm32f746_exti_desc, env);
    reentrant_ctx ctx{&exti, error::k_invalid, 0U};
    ASSERT_EQ(exti.init(), error::k_ok);
    ASSERT_EQ(exti.configure_gpio_line(gpio_port::A, 4U, exti_edge::rising, disable_self, &ctx),
              error::k_ok);
    pr_shadow = 1U << 4U;
    EXPECT_EQ(exti.handle_irq_line(4U), error::k_ok);
    EXPECT_EQ(ctx.calls, 1U);
    EXPECT_EQ(ctx.disable_rc, error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(10U));
    EXPECT_EQ(sim.irq_guard.imbalanced_count(), 0U);
}

} // namespace
