// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dac_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace
{

namespace drv = hephaestus::drivers;
namespace err = hephaestus::hal::error;

constexpr std::uint32_t k_cr = 0x00U;
constexpr std::uint32_t k_swtrigr = 0x04U;
constexpr std::uint32_t k_dhr12r1 = 0x08U;
constexpr std::uint32_t k_dhr12l1 = 0x0CU;
constexpr std::uint32_t k_dhr8r1 = 0x10U;
constexpr std::uint32_t k_dhr12r2 = 0x14U;
constexpr std::uint32_t k_dhr12l2 = 0x18U;
constexpr std::uint32_t k_dhr8r2 = 0x1CU;
constexpr std::uint32_t k_dhr12rd = 0x20U;
constexpr std::uint32_t k_dhr12ld = 0x24U;
constexpr std::uint32_t k_dhr8rd = 0x28U;
constexpr std::uint32_t k_dor1 = 0x2CU;
constexpr std::uint32_t k_dor2 = 0x30U;
constexpr std::uint32_t k_sr = 0x34U;

constexpr std::uint32_t k_en1 = 1U << 0U;
constexpr std::uint32_t k_dmaen1 = 1U << 12U;
constexpr std::uint32_t k_dmaudrie1 = 1U << 13U;
constexpr std::uint32_t k_en2 = 1U << 16U;
constexpr std::uint32_t k_dmaen2 = 1U << 28U;
constexpr std::uint32_t k_dmaudr1 = 1U << 13U;
constexpr std::uint32_t k_dmaudr2 = 1U << 29U;

constexpr drv::dac_channel k_ch1 = drv::dac_channel::channel1;
constexpr drv::dac_channel k_ch2 = drv::dac_channel::channel2;

struct dac_fixture : ::testing::Test
{
    void SetUp() override
    {
        sim.bus.add_window(desc.base, 0x400U, "DAC");
        sim.bus.set_register_rule(
            desc.base, k_sr, hephaestus::sim::register_rule{0U, 0U, k_dmaudr1 | k_dmaudr2, 0U});
        // Hardware clears SWTRIGx once DOR is loaded (RM0385 §16.5.2).
        sim.bus.set_write_hook(desc.base,
                               [this](std::uint32_t offset, std::uint32_t, std::uint32_t& word)
                               {
                                   if (offset == k_swtrigr && swtrig_self_clears)
                                   {
                                       word = 0U;
                                   }
                               });
    }

    [[nodiscard]] std::vector<hephaestus::sim::access_record> dac_trace() const
    {
        std::vector<hephaestus::sim::access_record> out;
        for (const auto& rec : sim.bus.trace())
        {
            if (rec.base == desc.base)
            {
                out.push_back(rec);
            }
        }
        return out;
    }

    hephaestus::sim::sim_environment sim;
    drv::stm32_dac_descriptor desc{drv::k_stm32f746_dac_desc};
    bool swtrig_self_clears{true};
};

struct underrun_log
{
    std::size_t calls{0U};
    drv::dac_channel last{drv::dac_channel::channel1};
};

void record_underrun(void* arg, drv::dac_channel channel)
{
    auto* log = static_cast<underrun_log*>(arg);
    ++log->calls;
    log->last = channel;
}

drv::dac_channel_config timer_config(drv::dac_trigger trigger = drv::dac_trigger::tim6_trgo)
{
    drv::dac_channel_config cfg{};
    cfg.trigger = trigger;
    return cfg;
}

TEST(DacDescriptorTest, F746ValuesMatchRm0385)
{
    EXPECT_EQ(drv::k_stm32f746_dac_desc.base, 0x40007400U);
    EXPECT_EQ(drv::k_stm32f746_dac_desc.clock_token,
              drv::make_clock_token(drv::clock_domain_id::dac));
    EXPECT_EQ(drv::k_stm32f746_dac_desc.underrun_irq, 54U);
    EXPECT_TRUE(drv::k_stm32f746_dac_desc.irq_line_shared);
    EXPECT_EQ(drv::k_stm32f746_dac_desc.wakeup_us, 10U);
}

TEST_F(dac_fixture, InitChannelWritesConfigBeforeEnableAndWaitsWakeup)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);

    sim.bus.clear_trace();
    ASSERT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    EXPECT_TRUE(dac.is_channel_ready(k_ch1));
    EXPECT_FALSE(dac.is_channel_ready(k_ch2));
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), k_en1);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(sim.clock.total_delay_us(), 10U);

    std::vector<std::uint32_t> cr_writes;
    for (const auto& rec : dac_trace())
    {
        if (rec.is_write && rec.offset == k_cr)
        {
            cr_writes.push_back(rec.value);
        }
    }
    ASSERT_EQ(cr_writes.size(), 2U);
    EXPECT_EQ(cr_writes[0] & k_en1, 0U);
    EXPECT_EQ(cr_writes[1], k_en1);

    // Channel2: buffer off, TIM7 (TSEL 010), triangle, MAMP 9.
    drv::dac_channel_config cfg{};
    cfg.output_buffer = false;
    cfg.trigger = drv::dac_trigger::tim7_trgo;
    cfg.wave = drv::dac_wave::triangle;
    cfg.amplitude = 9U;
    ASSERT_EQ(dac.init_channel(k_ch2, cfg), err::k_ok);
    const std::uint32_t ch2 = (1U << 1U) | (1U << 2U) | (2U << 3U) | (2U << 6U) | (9U << 8U) | 1U;
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), k_en1 | (ch2 << 16U));
    EXPECT_EQ(sim.clocks.enable_count(desc.clock_token), 1U);
}

TEST_F(dac_fixture, TriggerSelectionTable)
{
    struct row
    {
        drv::dac_trigger trigger;
        std::uint32_t tsel;
    };
    const row rows[] = {{drv::dac_trigger::tim6_trgo, 0U}, {drv::dac_trigger::tim8_trgo, 1U},
                        {drv::dac_trigger::tim7_trgo, 2U}, {drv::dac_trigger::tim5_trgo, 3U},
                        {drv::dac_trigger::tim2_trgo, 4U}, {drv::dac_trigger::tim4_trgo, 5U},
                        {drv::dac_trigger::exti9, 6U},     {drv::dac_trigger::software, 7U}};
    auto env = sim.as_env();
    for (const row& r : rows)
    {
        drv::stm32_dac_driver dac(desc, env);
        drv::dac_channel_config cfg = timer_config(r.trigger);
        cfg.wave = drv::dac_wave::noise;
        cfg.amplitude = 11U;
        ASSERT_EQ(dac.init_channel(k_ch1, cfg), err::k_ok);
        const std::uint32_t expected = (1U << 2U) | (r.tsel << 3U) | (1U << 6U) | (11U << 8U) | 1U;
        EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), expected);
        EXPECT_EQ(dac.deinit_channel(k_ch1), err::k_ok);
        EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), 0U);
    }
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
}

TEST_F(dac_fixture, InvalidConfigurationsAreRejected)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);

    drv::dac_channel_config cfg = timer_config();
    cfg.wave = drv::dac_wave::triangle;
    cfg.amplitude = 12U;
    EXPECT_EQ(dac.init_channel(k_ch1, cfg), err::k_invalid);

    cfg = drv::dac_channel_config{};
    cfg.amplitude = 1U; // amplitude without a wave
    EXPECT_EQ(dac.init_channel(k_ch1, cfg), err::k_invalid);

    cfg = drv::dac_channel_config{};
    cfg.wave = drv::dac_wave::noise; // wave needs TENx
    EXPECT_EQ(dac.init_channel(k_ch1, cfg), err::k_invalid);

    cfg = drv::dac_channel_config{};
    cfg.trigger = static_cast<drv::dac_trigger>(99U);
    EXPECT_EQ(dac.init_channel(k_ch1, cfg), err::k_invalid);

    EXPECT_EQ(dac.init_channel(static_cast<drv::dac_channel>(2U), drv::dac_channel_config{}),
              err::k_invalid);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), 0U);

    ASSERT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    EXPECT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_busy);

    hephaestus::core::environment no_bus{};
    no_bus.irq_guard = &sim.irq_guard;
    drv::stm32_dac_driver broken(desc, no_bus);
    EXPECT_EQ(broken.init_channel(k_ch1, drv::dac_channel_config{}), err::k_invalid);
    EXPECT_FALSE(broken.handle_irq());
}

TEST_F(dac_fixture, WriteValidatesRangePerAlignment)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);

    EXPECT_EQ(dac.write(k_ch1, 1U, drv::dac_alignment::right12), err::k_invalid); // not ready
    ASSERT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    ASSERT_EQ(dac.init_channel(k_ch2, drv::dac_channel_config{}), err::k_ok);

    EXPECT_EQ(dac.write(k_ch1, 0x0FFFU, drv::dac_alignment::right12), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr12r1), 0x0FFFU);
    EXPECT_EQ(dac.write(k_ch1, 0x1000U, drv::dac_alignment::right12), err::k_invalid);
    EXPECT_EQ(dac.write(k_ch1, 0xFFF0U, drv::dac_alignment::left12), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr12l1), 0xFFF0U);
    EXPECT_EQ(dac.write(k_ch1, 0xFFF1U, drv::dac_alignment::left12), err::k_invalid);
    EXPECT_EQ(dac.write(k_ch1, 0x00FFU, drv::dac_alignment::right8), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr8r1), 0x00FFU);
    EXPECT_EQ(dac.write(k_ch1, 0x0100U, drv::dac_alignment::right8), err::k_invalid);
    EXPECT_EQ(dac.write(k_ch1, 1U, static_cast<drv::dac_alignment>(7U)), err::k_invalid);

    EXPECT_EQ(dac.write(k_ch2, 0x0000U, drv::dac_alignment::right12), err::k_ok);
    EXPECT_EQ(dac.write(k_ch2, 0x8000U, drv::dac_alignment::left12), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr12l2), 0x8000U);
    EXPECT_EQ(dac.write(k_ch2, 0x0080U, drv::dac_alignment::right8), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr8r2), 0x0080U);
    EXPECT_EQ(dac.write(k_ch2, 0x0ABCU, drv::dac_alignment::right12), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr12r2), 0x0ABCU);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(dac.write(k_ch1, 1U, drv::dac_alignment::right12), err::k_io);
}

TEST_F(dac_fixture, WriteDualPacksBothChannels)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);
    ASSERT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    EXPECT_EQ(dac.write_dual(1U, 2U, drv::dac_alignment::right12), err::k_invalid); // ch2 missing
    ASSERT_EQ(dac.init_channel(k_ch2, drv::dac_channel_config{}), err::k_ok);

    EXPECT_EQ(dac.write_dual(0x0123U, 0x0ABCU, drv::dac_alignment::right12), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr12rd), 0x0ABC0123U);
    EXPECT_EQ(dac.write_dual(0x1230U, 0xABC0U, drv::dac_alignment::left12), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr12ld), 0xABC01230U);
    EXPECT_EQ(dac.write_dual(0x12U, 0xABU, drv::dac_alignment::right8), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_dhr8rd), 0xAB12U);

    EXPECT_EQ(dac.write_dual(0x1000U, 0U, drv::dac_alignment::right12), err::k_invalid);
    EXPECT_EQ(dac.write_dual(0U, 0x0001U, drv::dac_alignment::left12), err::k_invalid);
    EXPECT_EQ(dac.write_dual(0U, 0x0100U, drv::dac_alignment::right8), err::k_invalid);
}

TEST_F(dac_fixture, SoftwareTriggerWaitsForSelfClearAndTimesOut)
{
    desc.max_polls = 20U;
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);

    ASSERT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    EXPECT_EQ(dac.software_trigger(k_ch1), err::k_invalid); // trigger none

    ASSERT_EQ(dac.init_channel(k_ch2, timer_config(drv::dac_trigger::software)), err::k_ok);
    sim.bus.clear_trace();
    EXPECT_EQ(dac.software_trigger(k_ch2), err::k_ok);
    bool wrote_bit = false;
    for (const auto& rec : dac_trace())
    {
        wrote_bit = wrote_bit || (rec.is_write && rec.offset == k_swtrigr && rec.value == 2U);
    }
    EXPECT_TRUE(wrote_bit);

    swtrig_self_clears = false;
    EXPECT_EQ(dac.software_trigger(k_ch2), err::k_timed_out);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(dac.software_trigger(k_ch2), err::k_io);
}

TEST_F(dac_fixture, ReadOutputMasksDor)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);
    std::uint16_t out = 7U;
    EXPECT_EQ(dac.read_output(k_ch1, out), err::k_invalid);
    EXPECT_EQ(out, 0U);

    ASSERT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    ASSERT_EQ(dac.init_channel(k_ch2, drv::dac_channel_config{}), err::k_ok);
    sim.bus.poke32(desc.base, k_dor1, 0xF123U);
    sim.bus.poke32(desc.base, k_dor2, 0x0FEDU);
    EXPECT_EQ(dac.read_output(k_ch1, out), err::k_ok);
    EXPECT_EQ(out, 0x0123U);
    EXPECT_EQ(dac.read_output(k_ch2, out), err::k_ok);
    EXPECT_EQ(out, 0x0FEDU);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(dac.read_output(k_ch1, out), err::k_io);
}

TEST_F(dac_fixture, EnableDmaNeedsHardwareTriggerAndClearsStaleUnderrun)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);

    EXPECT_EQ(dac.enable_dma(k_ch1), err::k_invalid); // not configured
    ASSERT_EQ(dac.init_channel(k_ch1, timer_config(drv::dac_trigger::software)), err::k_ok);
    EXPECT_EQ(dac.enable_dma(k_ch1), err::k_invalid); // RM0385 §16.3.7
    ASSERT_EQ(dac.deinit_channel(k_ch1), err::k_ok);

    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    sim.bus.poke32(desc.base, k_sr, k_dmaudr1 | k_dmaudr2);
    ASSERT_EQ(dac.enable_dma(k_ch1), err::k_ok);
    EXPECT_TRUE(dac.is_dma_enabled(k_ch1));
    EXPECT_EQ(sim.bus.peek32(desc.base, k_sr), k_dmaudr2); // only our flag cleared
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr) & (k_dmaen1 | k_dmaudrie1), k_dmaen1 | k_dmaudrie1);
    EXPECT_TRUE(sim.irqs.is_enabled(54U));
    EXPECT_EQ(sim.irqs.record(54U).priority, desc.irq_priority);
    EXPECT_EQ(dac.underrun_count(k_ch1), 0U);    // a stale flag is not this run's underrun
    EXPECT_EQ(dac.enable_dma(k_ch1), err::k_ok); // idempotent
}

TEST_F(dac_fixture, IrqClearsOnlyOwnedChannelFlagsAndCallsBack)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);
    underrun_log log;
    ASSERT_EQ(dac.set_underrun_callback(&record_underrun, &log), err::k_ok);
    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    ASSERT_EQ(dac.enable_dma(k_ch1), err::k_ok);

    EXPECT_FALSE(dac.handle_irq()); // nothing pending

    sim.bus.poke32(desc.base, k_sr, k_dmaudr1 | k_dmaudr2);
    EXPECT_TRUE(dac.handle_irq());
    EXPECT_EQ(log.calls, 1U);
    EXPECT_EQ(log.last, k_ch1);
    EXPECT_EQ(dac.underrun_count(k_ch1), 1U);
    // Channel2 is not held by this instance, so its flag is left for its owner.
    EXPECT_EQ(sim.bus.peek32(desc.base, k_sr), k_dmaudr2);
    EXPECT_FALSE(dac.handle_irq());

    ASSERT_EQ(dac.init_channel(k_ch2, timer_config(drv::dac_trigger::tim2_trgo)), err::k_ok);
    EXPECT_TRUE(dac.handle_irq());
    EXPECT_EQ(log.calls, 2U);
    EXPECT_EQ(log.last, k_ch2);
    EXPECT_EQ(dac.underrun_count(k_ch2), 1U);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_sr), 0U);

    ASSERT_EQ(dac.set_underrun_callback(nullptr, nullptr), err::k_ok);
    sim.bus.poke32(desc.base, k_sr, k_dmaudr1);
    EXPECT_TRUE(dac.handle_irq());
    EXPECT_EQ(log.calls, 2U);
    EXPECT_EQ(dac.underrun_count(k_ch1), 2U);
}

TEST_F(dac_fixture, DisableDmaFollowsEs0290Order)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);
    bool underrun = true;
    EXPECT_EQ(dac.disable_dma(k_ch1, underrun), err::k_invalid); // DMA never enabled
    EXPECT_FALSE(underrun);

    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    ASSERT_EQ(dac.enable_dma(k_ch1), err::k_ok);
    sim.bus.poke32(desc.base, k_sr, k_dmaudr1);
    const std::size_t enables_before = sim.clocks.enable_count(desc.clock_token);

    sim.bus.clear_trace();
    ASSERT_EQ(dac.disable_dma(k_ch1, underrun), err::k_ok);
    EXPECT_TRUE(underrun);
    EXPECT_EQ(dac.underrun_count(k_ch1), 1U);
    EXPECT_FALSE(dac.is_dma_enabled(k_ch1));
    EXPECT_FALSE(dac.is_channel_ready(k_ch1));

    // Step 1 read SR, clear DMAUDR1; step 2 clear DMAEN1 with EN1 still set; then EN1 off.
    const auto trace = dac_trace();
    std::vector<hephaestus::sim::access_record> steps;
    for (const auto& rec : trace)
    {
        if (rec.offset == k_sr || (rec.is_write && rec.offset == k_cr))
        {
            steps.push_back(rec);
        }
    }
    ASSERT_GE(steps.size(), 4U);
    EXPECT_FALSE(steps[0].is_write);
    EXPECT_EQ(steps[0].offset, k_sr);
    EXPECT_TRUE(steps[1].is_write);
    EXPECT_EQ(steps[1].offset, k_sr);
    EXPECT_EQ(steps[1].value, k_dmaudr1);
    EXPECT_EQ(steps[2].offset, k_cr);
    EXPECT_EQ(steps[2].value & (k_dmaen1 | k_dmaudrie1), 0U);
    EXPECT_EQ(steps[2].value & k_en1, k_en1);
    EXPECT_EQ(steps[3].offset, k_cr);
    EXPECT_EQ(steps[3].value & k_en1, 0U);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_sr), 0U);

    // Step 3: channel2 idle, so the DAC clock was gated and re-enabled.
    EXPECT_EQ(sim.clocks.enable_count(desc.clock_token), enables_before + 1U);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token));
    // TIM6_DAC is shared with TIM6: the line stays enabled.
    EXPECT_EQ(sim.irqs.record(54U).disable_count, 0U);

    // Step 4: reconfigure and restart.
    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    ASSERT_EQ(dac.enable_dma(k_ch1), err::k_ok);
    EXPECT_EQ(dac.disable_dma(k_ch1, underrun), err::k_ok);
    EXPECT_FALSE(underrun);
    EXPECT_EQ(dac.underrun_count(k_ch1), 1U);
    EXPECT_EQ(dac.deinit_channel(k_ch1), err::k_ok);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
}

TEST_F(dac_fixture, DisableDmaWithOtherChannelRunningDefersRestart)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);
    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    ASSERT_EQ(dac.init_channel(k_ch2, drv::dac_channel_config{}), err::k_ok);
    ASSERT_EQ(dac.enable_dma(k_ch1), err::k_ok);

    bool underrun = true;
    ASSERT_EQ(dac.disable_dma(k_ch1, underrun), err::k_ok);
    EXPECT_FALSE(underrun);
    EXPECT_EQ(sim.clocks.enable_count(desc.clock_token), 1U); // not cycled
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), k_en2);        // channel2 untouched

    EXPECT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_again);
    EXPECT_EQ(dac.deinit_channel(k_ch1), err::k_ok);
    EXPECT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_again);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(dac.deinit_channel(k_ch2), err::k_ok);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));

    EXPECT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
}

TEST_F(dac_fixture, DeinitWithDmaRunsStopSequenceAndNonSharedLineIsDisabled)
{
    desc.irq_line_shared = false;
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);
    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    ASSERT_EQ(dac.enable_dma(k_ch1), err::k_ok);
    ASSERT_EQ(dac.init_channel(k_ch2, timer_config(drv::dac_trigger::tim4_trgo)), err::k_ok);
    ASSERT_EQ(dac.enable_dma(k_ch2), err::k_ok);

    bool underrun = false;
    ASSERT_EQ(dac.disable_dma(k_ch2, underrun), err::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(54U)); // channel1 still uses it

    sim.bus.poke32(desc.base, k_sr, k_dmaudr1);
    sim.bus.clear_trace();
    EXPECT_EQ(dac.deinit_channel(k_ch1), err::k_ok);
    EXPECT_EQ(dac.underrun_count(k_ch1), 1U);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_sr), 0U);
    std::size_t dmaen_clear_at = 0U;
    std::size_t en_clear_at = 0U;
    const auto trace = dac_trace();
    for (std::size_t i = 0U; i < trace.size(); ++i)
    {
        if (trace[i].is_write && trace[i].offset == k_cr)
        {
            if (dmaen_clear_at == 0U && (trace[i].value & k_dmaen1) == 0U)
            {
                dmaen_clear_at = i + 1U;
            }
            if (en_clear_at == 0U && (trace[i].value & k_en1) == 0U)
            {
                en_clear_at = i + 1U;
            }
        }
    }
    ASSERT_NE(dmaen_clear_at, 0U);
    ASSERT_NE(en_clear_at, 0U);
    EXPECT_LT(dmaen_clear_at, en_clear_at);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr) & 0xFFFFU, 0U);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr) & k_dmaen2, 0U);

    EXPECT_EQ(dac.deinit_channel(k_ch2), err::k_ok);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
}

TEST_F(dac_fixture, PerChannelOwnershipAcrossInstances)
{
    auto env = sim.as_env();
    hephaestus::core::ownership_table<2U> ownership(sim.irq_guard);
    drv::stm32_dac_driver a(desc, env, &ownership, 0U, 10U);
    drv::stm32_dac_driver b(desc, env, &ownership, 0U, 20U);

    ASSERT_EQ(a.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    EXPECT_EQ(ownership.owner_of(0U), 10U);
    EXPECT_EQ(b.init_channel(k_ch1, drv::dac_channel_config{}), err::k_busy);
    EXPECT_FALSE(b.is_channel_ready(k_ch1));
    ASSERT_EQ(b.init_channel(k_ch2, drv::dac_channel_config{}), err::k_ok);
    EXPECT_EQ(ownership.owner_of(1U), 20U);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), k_en1 | k_en2);

    // b cannot drive channel1 through the dual register or a single write.
    EXPECT_EQ(b.write(k_ch1, 1U, drv::dac_alignment::right12), err::k_invalid);
    EXPECT_EQ(b.write_dual(1U, 1U, drv::dac_alignment::right12), err::k_invalid);

    EXPECT_EQ(a.deinit_channel(k_ch1), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), k_en2);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token)); // b still holds a reference
    EXPECT_EQ(b.init_channel(k_ch1, drv::dac_channel_config{}), err::k_ok);
    EXPECT_EQ(b.deinit_channel(k_ch1), err::k_ok);
    EXPECT_EQ(b.deinit_channel(k_ch2), err::k_ok);
    EXPECT_EQ(ownership.active_count(), 0U);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
}

TEST_F(dac_fixture, ClockAndBusFaultsReleaseLeaseAndClock)
{
    auto env = sim.as_env();
    hephaestus::core::ownership_table<2U> ownership(sim.irq_guard);
    drv::stm32_dac_driver dac(desc, env, &ownership, 0U, 3U);

    sim.clocks.inject_enable_error(desc.clock_token, err::k_io);
    EXPECT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_io);
    EXPECT_EQ(ownership.active_count(), 0U);
    sim.clocks.inject_enable_error(desc.clock_token, err::k_ok);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_io);
    EXPECT_FALSE(dac.is_channel_ready(k_ch1));
    EXPECT_EQ(ownership.active_count(), 0U);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
    sim.bus.set_force_bus_fault(false);

    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(dac.enable_dma(k_ch1), err::k_io);
    EXPECT_FALSE(dac.is_dma_enabled(k_ch1));
    EXPECT_EQ(dac.deinit_channel(k_ch1), err::k_io);
    EXPECT_EQ(ownership.active_count(), 0U);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
}

TEST_F(dac_fixture, LeaseSlotOverflowIsRejected)
{
    auto env = sim.as_env();
    hephaestus::core::ownership_table<2U> ownership(sim.irq_guard);
    drv::stm32_dac_driver dac(desc, env, &ownership, static_cast<std::size_t>(-1), 3U);
    sim.bus.clear_trace();
    // Channel 2 would need slot SIZE_MAX + 1: rejected by the overflow check.
    EXPECT_EQ(dac.init_channel(k_ch2, drv::dac_channel_config{}), err::k_invalid);
    // Channel 1 uses slot SIZE_MAX, which the two-entry table does not have.
    EXPECT_EQ(dac.init_channel(k_ch1, drv::dac_channel_config{}), err::k_invalid);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(sim.clocks.enable_count(desc.clock_token), 0U);
    EXPECT_TRUE(dac_trace().empty());
    EXPECT_EQ(ownership.active_count(), 0U);
}

TEST_F(dac_fixture, ClockCycleFailureKeepsTheClockStateTrue)
{
    auto env = sim.as_env();
    drv::stm32_dac_driver dac(desc, env);
    bool underrun = false;
    ASSERT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_ok);
    ASSERT_EQ(dac.enable_dma(k_ch1), err::k_ok);
    // Someone else gated the DAC clock, so the driver's own disable fails.
    ASSERT_EQ(sim.clocks.disable_peripheral(desc.clock_token), err::k_ok);
    EXPECT_EQ(dac.disable_dma(k_ch1, underrun), err::k_no_entry);
    // The cycle did not happen: the restart stays pending, so no reconfiguration yet.
    ASSERT_EQ(sim.clocks.enable_peripheral(desc.clock_token), err::k_ok);
    EXPECT_EQ(dac.init_channel(k_ch1, timer_config()), err::k_again);

    // Re-enable failure after a successful gate: the clock stays gated and init_channel()
    // enables it again.
    drv::stm32_dac_driver dac2(desc, env);
    ASSERT_EQ(sim.clocks.disable_peripheral(desc.clock_token), err::k_ok);
    ASSERT_EQ(dac2.init_channel(k_ch1, timer_config()), err::k_ok);
    ASSERT_EQ(dac2.enable_dma(k_ch1), err::k_ok);
    sim.clocks.inject_enable_error(desc.clock_token, err::k_io);
    EXPECT_EQ(dac2.disable_dma(k_ch1, underrun), err::k_io);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(dac2.init_channel(k_ch1, timer_config()), err::k_io);
    sim.clocks.inject_enable_error(desc.clock_token, err::k_ok);
    EXPECT_EQ(dac2.init_channel(k_ch1, timer_config()), err::k_ok);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token));
}

} // namespace
