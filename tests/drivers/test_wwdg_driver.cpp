// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/wwdg_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

namespace
{

namespace drv = hephaestus::drivers;
namespace err = hephaestus::hal::error;
using wwdg = drv::stm32_wwdg_driver;

constexpr std::uint32_t k_cr = 0x00U;
constexpr std::uint32_t k_cfr = 0x04U;
constexpr std::uint32_t k_sr = 0x08U;
constexpr std::uint32_t k_wdga = 1U << 7U;
constexpr std::uint32_t k_ewi = 1U << 9U;
constexpr std::uint32_t k_ewif = 1U << 0U;

constexpr std::uint32_t k_54mhz = 54000000U;
constexpr std::uint32_t k_16mhz = 16000000U;

struct wwdg_fixture : ::testing::Test
{
    void SetUp() override
    {
        sim.bus.add_window(desc.base, 0x400U, "WWDG");
        // RM0385 §28.5: CR and CFR reset to 0x7F; EWIF is rc_w0.
        sim.bus.set_register_rule(desc.base, k_cr,
                                  hephaestus::sim::register_rule{0x7FU, 0U, 0U, 0U});
        sim.bus.set_register_rule(desc.base, k_cfr,
                                  hephaestus::sim::register_rule{0x7FU, 0U, 0U, 0U});
        sim.bus.set_register_rule(desc.base, k_sr,
                                  hephaestus::sim::register_rule{0U, 0U, 0U, k_ewif});
        sim.bus.poke32(desc.base, k_cr, 0x7FU);
        sim.bus.poke32(desc.base, k_cfr, 0x7FU);
    }

    [[nodiscard]] std::vector<hephaestus::sim::access_record> writes() const
    {
        std::vector<hephaestus::sim::access_record> out;
        for (const auto& rec : sim.bus.trace())
        {
            if (rec.base == desc.base && rec.is_write)
            {
                out.push_back(rec);
            }
        }
        return out;
    }

    hephaestus::sim::sim_environment sim;
    drv::stm32_wwdg_descriptor desc{drv::k_stm32f746_wwdg_desc};
};

struct ewi_log
{
    std::size_t calls{0U};
    wwdg* driver{nullptr};
    std::int32_t refresh_rc{err::k_invalid};
};

void on_ewi(void* arg)
{
    auto* log = static_cast<ewi_log*>(arg);
    ++log->calls;
    if (log->driver != nullptr)
    {
        log->refresh_rc = log->driver->refresh();
    }
}

drv::wwdg_config make_config(std::uint8_t tb, std::uint8_t t, std::uint8_t w)
{
    drv::wwdg_config cfg{};
    cfg.prescaler_log2 = tb;
    cfg.counter = t;
    cfg.window = w;
    return cfg;
}

TEST(WwdgDescriptorTest, F746ValuesMatchRm0385)
{
    EXPECT_EQ(drv::k_stm32f746_wwdg_desc.base, 0x40002C00U);
    EXPECT_EQ(drv::k_stm32f746_wwdg_desc.clock_token,
              drv::make_clock_token(drv::clock_domain_id::wwdg));
    EXPECT_EQ(drv::k_stm32f746_wwdg_desc.early_wakeup_irq, 0U);
}

// ── Timing math ──────────────────────────────────────────────

TEST(WwdgTimingTest, Rm0385WorkedExample)
{
    // RM0385 §28.3.4: 48 MHz, WDGTB = 3, T[5:0] = 63 gives 43.69 ms.
    drv::wwdg_config cfg{};
    ASSERT_EQ(wwdg::compute_config(48000000U, 43691U, 0U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 3U);
    EXPECT_EQ(cfg.counter, 0x7FU);
    EXPECT_EQ(cfg.window, 0x7FU);
    EXPECT_EQ(cfg.timeout_us, 43690U);
    EXPECT_EQ(cfg.window_us, 0U);
    EXPECT_EQ(cfg.tick_us, 682U);
}

TEST(WwdgTimingTest, Pclk54MhzBoundaries)
{
    drv::wwdg_config cfg{};
    // One tick at WDGTB = 0 is 4096 / 54 MHz = 75.85 us.
    EXPECT_EQ(wwdg::compute_config(k_54mhz, 75U, 0U, cfg), err::k_invalid);
    ASSERT_EQ(wwdg::compute_config(k_54mhz, 76U, 0U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 0U);
    EXPECT_EQ(cfg.counter, 0x40U);
    EXPECT_EQ(cfg.timeout_us, 75U);
    EXPECT_EQ(cfg.tick_us, 75U);

    // 64 ticks at WDGTB = 3: 64 x 32768 / 54 MHz = 38836.15 us.
    ASSERT_EQ(wwdg::compute_config(k_54mhz, 39442U, 0U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 3U);
    EXPECT_EQ(cfg.counter, 0x7FU);
    EXPECT_EQ(cfg.timeout_us, 38836U);
    EXPECT_EQ(wwdg::compute_config(k_54mhz, 39443U, 0U, cfg), err::k_invalid);
    EXPECT_EQ(cfg.counter, 0x7FU); // out is reset to defaults on failure
    EXPECT_EQ(cfg.timeout_us, 0U);
}

TEST(WwdgTimingTest, Pclk16MhzBoundariesAndPrescalerSteps)
{
    drv::wwdg_config cfg{};
    EXPECT_EQ(wwdg::compute_config(k_16mhz, 255U, 0U, cfg), err::k_invalid);
    ASSERT_EQ(wwdg::compute_config(k_16mhz, 256U, 0U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 0U);
    EXPECT_EQ(cfg.counter, 0x40U);
    EXPECT_EQ(cfg.timeout_us, 256U);

    // WDGTB = 0 covers up to 64 x 256 us; 65 ticks moves to WDGTB = 1.
    ASSERT_EQ(wwdg::compute_config(k_16mhz, 16639U, 0U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 0U);
    EXPECT_EQ(cfg.counter, 0x7FU);
    EXPECT_EQ(cfg.timeout_us, 16384U);
    ASSERT_EQ(wwdg::compute_config(k_16mhz, 16640U, 0U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 1U);
    EXPECT_EQ(cfg.counter, 0x5FU);
    EXPECT_EQ(cfg.timeout_us, 16384U);
    EXPECT_EQ(cfg.tick_us, 512U);

    ASSERT_EQ(wwdg::compute_config(k_16mhz, 133119U, 0U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 3U);
    EXPECT_EQ(cfg.counter, 0x7FU);
    EXPECT_EQ(cfg.timeout_us, 131072U);
    EXPECT_EQ(cfg.tick_us, 2048U);
    EXPECT_EQ(wwdg::compute_config(k_16mhz, 133120U, 0U, cfg), err::k_invalid);
}

TEST(WwdgTimingTest, WindowSolving)
{
    drv::wwdg_config cfg{};
    // 16 MHz, 64 ticks of 256 us; close the window for 32 ticks.
    ASSERT_EQ(wwdg::compute_config(k_16mhz, 16384U, 8192U, cfg), err::k_ok);
    EXPECT_EQ(cfg.counter, 0x7FU);
    EXPECT_EQ(cfg.window, 0x5FU);
    EXPECT_EQ(cfg.window_us, 8192U);

    // A partial tick rounds down, so the window opens no later than requested.
    ASSERT_EQ(wwdg::compute_config(k_16mhz, 16384U, 8447U, cfg), err::k_ok);
    EXPECT_EQ(cfg.window, 0x5FU);

    // Shortest open window: W = 0x40.
    ASSERT_EQ(wwdg::compute_config(k_16mhz, 16639U, 16383U, cfg), err::k_ok);
    EXPECT_EQ(cfg.window, 0x40U);
    EXPECT_EQ(cfg.window_us, 16128U);
    // 64 closed ticks of a 64-tick timeout leave no open window.
    EXPECT_EQ(wwdg::compute_config(k_16mhz, 16639U, 16384U, cfg), err::k_invalid);

    // Less than one tick behaves as no window.
    ASSERT_EQ(wwdg::compute_config(k_16mhz, 16384U, 100U, cfg), err::k_ok);
    EXPECT_EQ(cfg.window, cfg.counter);
    EXPECT_EQ(cfg.window_us, 0U);

    EXPECT_EQ(wwdg::compute_config(k_16mhz, 16384U, 16384U, cfg), err::k_invalid);
    EXPECT_EQ(wwdg::compute_config(k_16mhz, 16384U, 20000U, cfg), err::k_invalid);
}

TEST(WwdgTimingTest, InvalidInputsAndOverflowSafety)
{
    drv::wwdg_config cfg{};
    EXPECT_EQ(wwdg::compute_config(0U, 1000U, 0U, cfg), err::k_invalid);
    EXPECT_EQ(wwdg::compute_config(k_54mhz, 0U, 0U, cfg), err::k_invalid);
    EXPECT_EQ(wwdg::compute_config(0xFFFFFFFFU, 0xFFFFFFFFU, 0U, cfg), err::k_invalid);
    // 4.29 GHz: one WDGTB = 3 tick is 7.6 us, so 64 ticks need 489 us.
    ASSERT_EQ(wwdg::compute_config(0xFFFFFFFFU, 489U, 0xFFU, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 3U);
    EXPECT_EQ(cfg.counter, 0x7FU);
}

// ── Start / refresh ──────────────────────────────────────────

TEST_F(wwdg_fixture, StartWritesCfrThenActivates)
{
    auto env = sim.as_env();
    wwdg dog(desc, env);
    drv::wwdg_config cfg{};
    ASSERT_EQ(wwdg::compute_config(k_54mhz, 30000U, 10000U, cfg), err::k_ok);
    EXPECT_EQ(cfg.prescaler_log2, 3U);

    sim.bus.clear_trace();
    ASSERT_EQ(dog.start(cfg), err::k_ok);
    EXPECT_TRUE(dog.is_started());
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token));

    const auto w = writes();
    ASSERT_EQ(w.size(), 3U);
    EXPECT_EQ(w[0].offset, k_sr);
    EXPECT_EQ(w[0].value, 0U);
    EXPECT_EQ(w[1].offset, k_cfr);
    EXPECT_EQ(w[1].value, (3U << 7U) | cfg.window);
    EXPECT_EQ(w[2].offset, k_cr);
    EXPECT_EQ(w[2].value, k_wdga | cfg.counter);
    EXPECT_FALSE(sim.irqs.is_enabled(desc.early_wakeup_irq));

    EXPECT_EQ(dog.start(cfg), err::k_busy);
}

TEST_F(wwdg_fixture, StartRejectsUnsafeRegisterValues)
{
    auto env = sim.as_env();
    wwdg dog(desc, env);
    EXPECT_EQ(dog.start(make_config(0U, 0x3FU, 0x7FU)), err::k_invalid); // T6 clear: reset
    EXPECT_EQ(dog.start(make_config(0U, 0x80U, 0x7FU)), err::k_invalid);
    EXPECT_EQ(dog.start(make_config(0U, 0x7FU, 0x3FU)), err::k_invalid); // window never opens
    EXPECT_EQ(dog.start(make_config(0U, 0x7FU, 0x80U)), err::k_invalid);
    EXPECT_EQ(dog.start(make_config(4U, 0x7FU, 0x7FU)), err::k_invalid);
    drv::wwdg_config ewi = make_config(0U, 0x7FU, 0x7FU);
    ewi.early_wakeup = true;
    EXPECT_EQ(dog.start(ewi), err::k_invalid); // no callback
    EXPECT_FALSE(dog.is_started());
    EXPECT_TRUE(writes().empty());
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));

    hephaestus::core::environment no_bus{};
    wwdg broken(desc, no_bus);
    EXPECT_EQ(broken.start(make_config(0U, 0x7FU, 0x7FU)), err::k_invalid);
    EXPECT_FALSE(broken.handle_irq());
}

TEST_F(wwdg_fixture, RefreshEnforcesWindowUnlessForced)
{
    auto env = sim.as_env();
    wwdg dog(desc, env);
    EXPECT_EQ(dog.refresh(), err::k_invalid); // not started
    ASSERT_EQ(dog.start(make_config(2U, 0x7FU, 0x50U)), err::k_ok);

    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x51U); // one above W
    sim.bus.clear_trace();
    EXPECT_EQ(dog.refresh(), err::k_again);
    EXPECT_TRUE(writes().empty());

    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x50U); // at W: allowed
    EXPECT_EQ(dog.refresh(), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), k_wdga | 0x7FU);

    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x40U);
    EXPECT_EQ(dog.refresh(), err::k_ok);

    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x7EU);
    sim.bus.clear_trace();
    EXPECT_EQ(dog.refresh(true), err::k_ok);
    const auto w = writes();
    ASSERT_EQ(w.size(), 1U);
    EXPECT_EQ(w[0].value, k_wdga | 0x7FU);

    std::uint8_t counter = 0U;
    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x63U);
    EXPECT_EQ(dog.read_counter(counter), err::k_ok);
    EXPECT_EQ(counter, 0x63U);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(dog.refresh(), err::k_io);
    EXPECT_EQ(dog.read_counter(counter), err::k_io);
    EXPECT_EQ(counter, 0U);
}

TEST_F(wwdg_fixture, DeinitCannotStopRunningWatchdog)
{
    auto env = sim.as_env();
    hephaestus::core::ownership_table<1U> ownership(sim.irq_guard);
    wwdg dog(desc, env, &ownership, 0U, 7U);

    EXPECT_EQ(dog.deinit(), err::k_ok); // nothing held yet
    ASSERT_EQ(dog.start(make_config(0U, 0x7FU, 0x7FU)), err::k_ok);
    sim.bus.clear_trace();
    EXPECT_EQ(dog.deinit(), err::k_perm);
    EXPECT_EQ(dog.deinit(), err::k_perm);
    EXPECT_TRUE(dog.is_started());
    EXPECT_TRUE(writes().empty());
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(ownership.owner_of(0U), 7U);
    EXPECT_EQ(dog.refresh(), err::k_ok);
}

TEST_F(wwdg_fixture, OwnershipConflictAndRelease)
{
    auto env = sim.as_env();
    hephaestus::core::ownership_table<1U> ownership(sim.irq_guard);
    wwdg a(desc, env, &ownership, 0U, 1U);
    wwdg b(desc, env, &ownership, 0U, 2U);

    ASSERT_EQ(a.start(make_config(0U, 0x7FU, 0x7FU)), err::k_ok);
    sim.bus.clear_trace();
    EXPECT_EQ(b.start(make_config(1U, 0x60U, 0x60U)), err::k_busy);
    EXPECT_TRUE(writes().empty());
    EXPECT_EQ(b.refresh(), err::k_invalid);
    EXPECT_EQ(ownership.owner_of(0U), 1U);
}

TEST_F(wwdg_fixture, EarlyWakeupArmsClearsAndCallsBack)
{
    auto env = sim.as_env();
    wwdg dog(desc, env);
    ewi_log log;
    log.driver = &dog;

    EXPECT_EQ(dog.enable_early_wakeup(), err::k_invalid); // not started
    ASSERT_EQ(dog.start(make_config(1U, 0x7FU, 0x60U)), err::k_ok);
    EXPECT_EQ(dog.enable_early_wakeup(), err::k_invalid); // no callback
    ASSERT_EQ(dog.set_early_wakeup_callback(&on_ewi, &log), err::k_ok);

    sim.bus.poke32(desc.base, k_sr, k_ewif);
    sim.bus.clear_trace();
    ASSERT_EQ(dog.enable_early_wakeup(), err::k_ok);
    const auto w = writes();
    ASSERT_EQ(w.size(), 2U);
    EXPECT_EQ(w[0].offset, k_sr); // clear stale EWIF first (RM0385 §28.4)
    EXPECT_EQ(w[0].value, 0U);
    EXPECT_EQ(w[1].offset, k_cfr);
    EXPECT_EQ(w[1].value, k_ewi | (1U << 7U) | 0x60U);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_sr), 0U);
    EXPECT_TRUE(sim.irqs.is_enabled(0U));
    EXPECT_TRUE(dog.config().early_wakeup);

    EXPECT_FALSE(dog.handle_irq());
    EXPECT_EQ(log.calls, 0U);

    // Counter reached 0x40: the ISR refresh is inside any window.
    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x40U);
    sim.bus.poke32(desc.base, k_sr, k_ewif);
    EXPECT_TRUE(dog.handle_irq());
    EXPECT_EQ(log.calls, 1U);
    EXPECT_EQ(log.refresh_rc, err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_sr), 0U);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cr), k_wdga | 0x7FU);
    EXPECT_FALSE(dog.handle_irq());
}

TEST_F(wwdg_fixture, StartWithEarlyWakeupSetsEwiAndLine)
{
    auto env = sim.as_env();
    wwdg dog(desc, env);
    ewi_log log;
    ASSERT_EQ(dog.set_early_wakeup_callback(&on_ewi, &log), err::k_ok);
    drv::wwdg_config cfg = make_config(3U, 0x70U, 0x70U);
    cfg.early_wakeup = true;
    ASSERT_EQ(dog.start(cfg), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cfr), k_ewi | (3U << 7U) | 0x70U);
    EXPECT_TRUE(sim.irqs.is_enabled(0U));
    EXPECT_EQ(sim.irqs.record(0U).priority, desc.irq_priority);

    sim.bus.poke32(desc.base, k_sr, k_ewif);
    EXPECT_TRUE(dog.handle_irq());
    EXPECT_EQ(log.calls, 1U);
}

TEST_F(wwdg_fixture, AlreadyActiveHardwareWatchdogReloadsBeforeNewWindow)
{
    auto env = sim.as_env();
    wwdg dog(desc, env);
    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x55U);
    sim.bus.poke32(desc.base, k_cfr, 0x7FU);

    sim.bus.clear_trace();
    ASSERT_EQ(dog.start(make_config(2U, 0x7FU, 0x50U)), err::k_ok);
    const auto w = writes();
    std::size_t cr_at = 0U;
    std::size_t cfr_at = 0U;
    for (std::size_t i = 0U; i < w.size(); ++i)
    {
        if (w[i].offset == k_cr)
        {
            cr_at = i + 1U;
        }
        if (w[i].offset == k_cfr)
        {
            cfr_at = i + 1U;
        }
    }
    ASSERT_NE(cr_at, 0U);
    ASSERT_NE(cfr_at, 0U);
    EXPECT_LT(cr_at, cfr_at);
    EXPECT_EQ(sim.bus.peek32(desc.base, k_cfr), (2U << 7U) | 0x50U);
}

TEST_F(wwdg_fixture, AlreadyActiveOutsideCurrentWindowIsDeferred)
{
    auto env = sim.as_env();
    hephaestus::core::ownership_table<1U> ownership(sim.irq_guard);
    wwdg dog(desc, env, &ownership, 0U, 4U);
    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x70U);
    sim.bus.poke32(desc.base, k_cfr, 0x60U);

    sim.bus.clear_trace();
    EXPECT_EQ(dog.start(make_config(0U, 0x7FU, 0x7FU)), err::k_again);
    EXPECT_TRUE(writes().empty());
    EXPECT_FALSE(dog.is_started());
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(ownership.active_count(), 0U);

    sim.bus.poke32(desc.base, k_cr, k_wdga | 0x60U);
    EXPECT_EQ(dog.start(make_config(0U, 0x7FU, 0x7FU)), err::k_ok);
}

TEST_F(wwdg_fixture, ClockErrorAndBusFaultBeforeActivation)
{
    auto env = sim.as_env();
    hephaestus::core::ownership_table<1U> ownership(sim.irq_guard);
    wwdg dog(desc, env, &ownership, 0U, 5U);

    sim.clocks.inject_enable_error(desc.clock_token, err::k_io);
    EXPECT_EQ(dog.start(make_config(0U, 0x7FU, 0x7FU)), err::k_io);
    EXPECT_EQ(ownership.active_count(), 0U);
    sim.clocks.inject_enable_error(desc.clock_token, err::k_ok);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(dog.start(make_config(0U, 0x7FU, 0x7FU)), err::k_io);
    EXPECT_FALSE(dog.is_started());
    EXPECT_FALSE(sim.clocks.is_enabled(desc.clock_token));
    EXPECT_EQ(ownership.active_count(), 0U);
    sim.bus.set_force_bus_fault(false);

    // After the faults above, a clean start still works, and a started WWDG cannot be stopped
    // (RM0385 §28.3.2: WDGA is set by software and cleared only by reset).
    ASSERT_EQ(dog.start(make_config(0U, 0x7FU, 0x7FU)), err::k_ok);
    EXPECT_EQ(dog.deinit(), err::k_perm);
}

// A fault on the activating CR write leaves the driver marked started: it may be running.
TEST_F(wwdg_fixture, FaultDuringActivationIsReportedAndIrreversible)
{
    auto env = sim.as_env();
    wwdg dog(desc, env);
    // Accesses in start(): read CR, read CFR, write SR, write CFR, write CR (5th faults).
    sim.bus.inject_bus_fault_after(4U);
    EXPECT_EQ(dog.start(make_config(0U, 0x7FU, 0x7FU)), err::k_io);
    EXPECT_TRUE(dog.is_started());
    EXPECT_EQ(dog.deinit(), err::k_perm);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.clock_token));
}

} // namespace
