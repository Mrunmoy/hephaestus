// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/tim_channel_driver.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <vector>

namespace
{

namespace drv = hephaestus::drivers;
namespace err = hephaestus::hal::error;

constexpr std::uint32_t k_cr1 = 0x00U;
constexpr std::uint32_t k_dier = 0x0CU;
constexpr std::uint32_t k_sr = 0x10U;
constexpr std::uint32_t k_egr = 0x14U;
constexpr std::uint32_t k_ccmr1 = 0x18U;
constexpr std::uint32_t k_ccmr2 = 0x1CU;
constexpr std::uint32_t k_ccer = 0x20U;
constexpr std::uint32_t k_cnt = 0x24U;
constexpr std::uint32_t k_psc = 0x28U;
constexpr std::uint32_t k_arr = 0x2CU;
constexpr std::uint32_t k_rcr = 0x30U;
constexpr std::uint32_t k_ccr1 = 0x34U;
constexpr std::uint32_t k_bdtr = 0x44U;
constexpr std::uint32_t k_or = 0x50U;

constexpr std::uint32_t k_sr_flags = 0x3FFFFU; // TIM1 SR bits 17:0 are all rc_w0.
constexpr std::uint32_t k_uif = 1U << 0U;

const drv::stm32_tim_channels_descriptor& desc()
{
    return drv::k_stm32f746_tim_channels_desc;
}

std::uintptr_t base_of(std::uint8_t tim)
{
    return desc().timers[tim].base;
}

constexpr std::uint32_t ccif(std::uint8_t ch)
{
    return 1U << ch;
}

constexpr std::uint32_t ccof(std::uint8_t ch)
{
    return 1U << (8U + ch);
}

constexpr std::uint32_t ccr(std::uint8_t ch)
{
    return k_ccr1 + 4U * (ch - 1U);
}

/// Simulates every F746 timer: SR flags are rc_w0, reserved SR bits read 0, and reading CCRx
/// clears CCxIF (RM0385 §22.4.5).
struct tim_channel_driver_test : ::testing::Test
{
    hephaestus::sim::sim_environment sim;
    hephaestus::core::environment env{};

    void SetUp() override
    {
        for (std::uint8_t t = 1U; t <= drv::k_stm32_tim_max_number; ++t)
        {
            const std::uintptr_t base = base_of(t);
            sim.bus.add_window(base, 0x400U, "TIM");
            sim.bus.set_register_rule(
                base, k_sr, hephaestus::sim::register_rule{0U, ~k_sr_flags, 0U, k_sr_flags});
            install_ccr_clear(base);
        }
        env = sim.as_env();
    }

    void install_ccr_clear(std::uintptr_t base)
    {
        sim.bus.set_read_hook(
            base,
            [this, base](std::uint32_t offset, std::uint32_t stored)
            {
                if (offset >= k_ccr1 && offset <= k_ccr1 + 12U)
                {
                    const std::uint8_t ch = static_cast<std::uint8_t>((offset - k_ccr1) / 4U + 1U);
                    sim.bus.poke32(base, k_sr, sim.bus.peek32(base, k_sr) & ~ccif(ch));
                }
                return stored;
            });
    }

    std::vector<std::uint32_t> sr_writes(std::uintptr_t base) const
    {
        std::vector<std::uint32_t> out;
        for (const auto& rec : sim.bus.trace())
        {
            if (rec.is_write && rec.base == base && rec.offset == k_sr)
            {
                out.push_back(rec.value);
            }
        }
        return out;
    }
};

struct capture_log
{
    std::uint8_t tim{0U};
    std::uint8_t channel{0U};
    std::uint32_t value{0U};
    int calls{0};
};

void on_capture(std::uint8_t tim, std::uint8_t channel, std::uint32_t value, void* arg)
{
    auto* log = static_cast<capture_log*>(arg);
    log->tim = tim;
    log->channel = channel;
    log->value = value;
    ++log->calls;
}

void on_update(std::uint8_t tim, void* arg)
{
    auto* count = static_cast<int*>(arg);
    *count += static_cast<int>(tim);
}

// ── Descriptor ──────────────────────────────────────────────

TEST(TimChannelDescriptor, MatchesRm0385MemoryMapAndVectorTable)
{
    struct expect
    {
        std::uint8_t tim;
        std::uintptr_t base;
        std::uint16_t up;
        std::uint16_t cc;
        std::uint8_t bits;
        std::uint8_t channels;
        bool advanced;
        bool apb2;
        std::uint8_t option;
    };
    const std::array<expect, 14> table{{
        {1U, 0x40010000U, 25U, 27U, 16U, 4U, true, true, 0U},
        {2U, 0x40000000U, 28U, 28U, 32U, 4U, false, false, 0x50U},
        {3U, 0x40000400U, 29U, 29U, 16U, 4U, false, false, 0U},
        {4U, 0x40000800U, 30U, 30U, 16U, 4U, false, false, 0U},
        {5U, 0x40000C00U, 50U, 50U, 32U, 4U, false, false, 0x50U},
        {6U, 0x40001000U, 54U, 54U, 16U, 0U, false, false, 0U},
        {7U, 0x40001400U, 55U, 55U, 16U, 0U, false, false, 0U},
        {8U, 0x40010400U, 44U, 46U, 16U, 4U, true, true, 0U},
        {9U, 0x40014000U, 24U, 24U, 16U, 2U, false, true, 0U},
        {10U, 0x40014400U, 25U, 25U, 16U, 1U, false, true, 0U},
        {11U, 0x40014800U, 26U, 26U, 16U, 1U, false, true, 0x50U},
        {12U, 0x40001800U, 43U, 43U, 16U, 2U, false, false, 0U},
        {13U, 0x40001C00U, 44U, 44U, 16U, 1U, false, false, 0U},
        {14U, 0x40002000U, 45U, 45U, 16U, 1U, false, false, 0U},
    }};
    EXPECT_EQ(desc().timers[0].base, 0U);
    for (const auto& e : table)
    {
        const auto& t = desc().timers[e.tim];
        SCOPED_TRACE(static_cast<int>(e.tim));
        EXPECT_EQ(t.base, e.base);
        EXPECT_EQ(t.clock_token, drv::clock_token_stm32_tim(e.tim));
        EXPECT_EQ(t.update_irq, e.up);
        EXPECT_EQ(t.cc_irq, e.cc);
        EXPECT_EQ(t.counter_bits, e.bits);
        EXPECT_EQ(t.channel_count, e.channels);
        EXPECT_EQ(t.advanced, e.advanced);
        EXPECT_EQ(t.on_apb2, e.apb2);
        EXPECT_EQ(t.option_offset, e.option);
    }
    EXPECT_EQ(desc().timers[2].option_mask, 0xC00U);
    EXPECT_EQ(desc().timers[5].option_mask, 0xC0U);
    EXPECT_EQ(desc().timers[11].option_mask, 0x3U);
    EXPECT_TRUE(desc().timers[9].has_slave_controller);
    EXPECT_FALSE(desc().timers[10].has_slave_controller);
}

TEST(TimChannelDescriptor, RemapConstantsMatchRm0385)
{
    EXPECT_EQ(drv::k_tim5_or_ti4_gpio, 0x00U);
    EXPECT_EQ(drv::k_tim5_or_ti4_lsi, 0x40U);
    EXPECT_EQ(drv::k_tim5_or_ti4_lse, 0x80U);
    EXPECT_EQ(drv::k_tim5_or_ti4_rtc_wakeup, 0xC0U);
    EXPECT_EQ(drv::k_tim11_or_ti1_gpio, 0U);
    EXPECT_EQ(drv::k_tim11_or_ti1_spdifrx_frame_sync, 1U);
    EXPECT_EQ(drv::k_tim11_or_ti1_hse_rtc, 2U);
    EXPECT_EQ(drv::k_tim11_or_ti1_mco1, 3U);
    EXPECT_EQ(drv::k_tim2_or_itr1_eth_ptp, 0x400U);
    EXPECT_EQ(drv::k_tim2_or_itr1_otg_hs_sof, 0xC00U);
}

// ── Free helpers ────────────────────────────────────────────

TEST(TimDeadTime, EncodingAtRangeBoundaries)
{
    struct sample
    {
        std::uint16_t ticks;
        std::uint8_t dtg;
        std::uint16_t programmed;
    };
    const std::array<sample, 13> samples{{
        {0U, 0x00U, 0U},
        {1U, 0x01U, 1U},
        {127U, 0x7FU, 127U},
        {128U, 0x80U, 128U},
        {129U, 0x81U, 130U},
        {254U, 0xBFU, 254U},
        {255U, 0xC0U, 256U},
        {256U, 0xC0U, 256U},
        {504U, 0xDFU, 504U},
        {505U, 0xE0U, 512U},
        {512U, 0xE0U, 512U},
        {1007U, 0xFFU, 1008U},
        {1008U, 0xFFU, 1008U},
    }};
    for (const auto& s : samples)
    {
        SCOPED_TRACE(s.ticks);
        std::uint8_t dtg = 0xAAU;
        ASSERT_EQ(drv::tim_encode_dead_time(s.ticks, dtg), err::k_ok);
        EXPECT_EQ(dtg, s.dtg);
        EXPECT_EQ(drv::tim_decode_dead_time(dtg), s.programmed);
    }
    std::uint8_t dtg = 0xAAU;
    EXPECT_EQ(drv::tim_encode_dead_time(1009U, dtg), err::k_invalid);
    EXPECT_EQ(dtg, 0U);
    EXPECT_EQ(drv::tim_encode_dead_time(0xFFFFU, dtg), err::k_invalid);
}

TEST(TimDeadTime, EncodingIsSmallestRepresentableNotBelowRequest)
{
    for (std::uint16_t ticks = 0U; ticks <= drv::k_tim_max_dead_time_ticks; ++ticks)
    {
        std::uint8_t dtg = 0U;
        ASSERT_EQ(drv::tim_encode_dead_time(ticks, dtg), err::k_ok);
        const std::uint16_t got = drv::tim_decode_dead_time(dtg);
        ASSERT_GE(got, ticks);
        for (unsigned candidate = 0U; candidate <= 0xFFU; ++candidate)
        {
            const std::uint16_t v = drv::tim_decode_dead_time(static_cast<std::uint8_t>(candidate));
            ASSERT_FALSE(v >= ticks && v < got) << "ticks " << ticks << " candidate " << candidate;
        }
    }
}

TEST(TimKernelClock, FollowsTimpreRule)
{
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 1U, false), 216000000U);
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 2U, false), 216000000U);
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 4U, false), 108000000U);
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 4U, true), 216000000U);
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 8U, true), 108000000U);
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 16U, false), 27000000U);
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 3U, false), 0U);
    EXPECT_EQ(drv::tim_kernel_clock_hz(216000000U, 0U, true), 0U);
}

// ── Time base ───────────────────────────────────────────────

TEST_F(tim_channel_driver_test, InvalidTimerNumbersAndBasicTimersAreRejected)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    for (const std::uint8_t bad : {std::uint8_t{0U}, std::uint8_t{15U}, std::uint8_t{255U}})
    {
        EXPECT_EQ(tim.init_timebase(bad, 0U, 100U, 1000000U), err::k_invalid);
        EXPECT_EQ(tim.start(bad), err::k_invalid);
        EXPECT_EQ(tim.deinit(bad), err::k_invalid);
        EXPECT_FALSE(tim.handle_irq(bad));
        EXPECT_EQ(tim.timer_clock_hz(bad), 0U);
    }
    for (const std::uint8_t basic : {std::uint8_t{6U}, std::uint8_t{7U}})
    {
        EXPECT_EQ(tim.init_timebase(basic, 0U, 100U, 1000000U), err::k_no_sys);
        EXPECT_EQ(tim.start(basic), err::k_no_sys);
        EXPECT_EQ(tim.configure_pwm(basic, 1U, {}), err::k_no_sys);
        EXPECT_EQ(tim.set_input_remap(basic, 0U), err::k_no_sys);
        EXPECT_EQ(tim.deinit(basic), err::k_no_sys);
        EXPECT_FALSE(sim.clocks.is_enabled(drv::clock_token_stm32_tim(basic)));
    }
    EXPECT_TRUE(sim.bus.trace().empty());

    // Missing environment pieces.
    hephaestus::core::environment partial = env;
    partial.irq_guard = nullptr;
    drv::stm32_tim_channel_driver bad_env(desc(), partial);
    EXPECT_EQ(bad_env.init_timebase(3U, 0U, 100U), err::k_invalid);

    // Operations before init_timebase.
    std::uint32_t cnt = 1U;
    EXPECT_EQ(tim.start(3U), err::k_invalid);
    EXPECT_EQ(tim.counter(3U, cnt), err::k_invalid);
    EXPECT_EQ(cnt, 0U);
    EXPECT_EQ(tim.configure_pwm(3U, 1U, {}), err::k_invalid);
    EXPECT_EQ(tim.deinit(3U), err::k_ok);
}

TEST_F(tim_channel_driver_test, InitTimebaseLatchesPscArrAndClearsOnlyUif)
{
    sim.clocks.set_clock_hz(drv::clock_token_stm32_tim(3U), 108000000U);
    const std::uintptr_t b = base_of(3U);
    sim.bus.poke32(b, k_sr, k_uif | ccif(2U) | ccof(4U));

    drv::stm32_tim_channel_driver tim(desc(), env);
    ASSERT_EQ(tim.init_timebase(3U, 107U, 999U), err::k_ok);
    EXPECT_TRUE(tim.is_initialized(3U));
    EXPECT_TRUE(sim.clocks.is_enabled(drv::clock_token_stm32_tim(3U)));
    EXPECT_EQ(sim.bus.peek32(b, k_psc), 107U);
    EXPECT_EQ(sim.bus.peek32(b, k_arr), 999U);
    EXPECT_EQ(sim.bus.peek32(b, k_cr1), (1U << 2U) | (1U << 7U)); // URS | ARPE, CEN = 0
    EXPECT_EQ(sim.bus.peek32(b, k_egr), 1U);                      // UG
    EXPECT_EQ(sim.bus.peek32(b, k_sr), ccif(2U) | ccof(4U));
    EXPECT_EQ(tim.timer_clock_hz(3U), 108000000U);
    EXPECT_EQ(tim.counter_clock_hz(3U), 1000000U);

    // URS must be set before UG is written.
    bool urs_before_ug = false;
    bool seen_urs = false;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.base == b && rec.offset == k_cr1 && (rec.value & 4U) != 0U)
        {
            seen_urs = true;
        }
        if (rec.is_write && rec.base == b && rec.offset == k_egr)
        {
            urs_before_ug = seen_urs;
        }
    }
    EXPECT_TRUE(urs_before_ug);
    EXPECT_EQ(sr_writes(b), std::vector<std::uint32_t>{~k_uif});

    // Explicit clock overrides the clock gate; re-init does not take a second clock reference.
    ASSERT_EQ(tim.init_timebase(3U, 0U, 50U, 54000000U), err::k_ok);
    EXPECT_EQ(tim.timer_clock_hz(3U), 54000000U);
    EXPECT_EQ(sim.clocks.enable_count(drv::clock_token_stm32_tim(3U)), 1U);

    // Advanced timers also reset RCR.
    sim.bus.poke32(base_of(1U), k_rcr, 0x55U);
    ASSERT_EQ(tim.init_timebase(1U, 0U, 10U, 216000000U), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(1U), k_rcr), 0U);
}

TEST_F(tim_channel_driver_test, AutoReloadWidthDependsOnTimer)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    for (const std::uint8_t t16 : {std::uint8_t{1U}, std::uint8_t{3U}, std::uint8_t{4U},
                                   std::uint8_t{8U}, std::uint8_t{9U}, std::uint8_t{14U}})
    {
        SCOPED_TRACE(static_cast<int>(t16));
        EXPECT_EQ(tim.init_timebase(t16, 0U, 0x10000U, 1000000U), err::k_invalid);
        EXPECT_FALSE(sim.clocks.is_enabled(drv::clock_token_stm32_tim(t16)));
        EXPECT_EQ(tim.init_timebase(t16, 0U, 0xFFFFU, 1000000U), err::k_ok);
    }
    for (const std::uint8_t t32 : {std::uint8_t{2U}, std::uint8_t{5U}})
    {
        EXPECT_EQ(tim.init_timebase(t32, 0U, 0xFFFFFFFFU, 1000000U), err::k_ok);
        EXPECT_EQ(sim.bus.peek32(base_of(t32), k_arr), 0xFFFFFFFFU);
    }
    EXPECT_EQ(tim.init_timebase(3U, 0U, 0U, 1000000U), err::k_invalid);
}

TEST_F(tim_channel_driver_test, StartStopAndCounterMasking)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    ASSERT_EQ(tim.init_timebase(3U, 0U, 1000U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(2U, 0U, 1000U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.start(3U), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(3U), k_cr1) & 1U, 1U);
    sim.bus.poke32(base_of(3U), k_cnt, 0x80001234U);
    std::uint32_t cnt = 0U;
    ASSERT_EQ(tim.counter(3U, cnt), err::k_ok);
    EXPECT_EQ(cnt, 0x1234U);
    sim.bus.poke32(base_of(2U), k_cnt, 0x80001234U);
    ASSERT_EQ(tim.counter(2U, cnt), err::k_ok);
    EXPECT_EQ(cnt, 0x80001234U);
    ASSERT_EQ(tim.stop(3U), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(3U), k_cr1) & 1U, 0U);
}

// ── Output compare / PWM ────────────────────────────────────

TEST_F(tim_channel_driver_test, PwmBitPlacementForEveryChannelOfFourChannelTimer)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    const std::uintptr_t b = base_of(3U);
    ASSERT_EQ(tim.init_timebase(3U, 0U, 1000U, 1000000U), err::k_ok);

    std::uint32_t expect_ccmr1 = 0U;
    std::uint32_t expect_ccmr2 = 0U;
    std::uint32_t expect_ccer = 0U;
    for (std::uint8_t ch = 1U; ch <= 4U; ++ch)
    {
        SCOPED_TRACE(static_cast<int>(ch));
        drv::tim_pwm_config cfg{};
        cfg.mode = (ch % 2U == 0U) ? drv::tim_pwm_mode::mode2 : drv::tim_pwm_mode::mode1;
        cfg.polarity = (ch >= 3U) ? drv::tim_polarity::active_low : drv::tim_polarity::active_high;
        cfg.compare = 100U * ch;
        cfg.preload = true;
        ASSERT_EQ(tim.configure_pwm(3U, ch, cfg), err::k_ok);
        EXPECT_EQ(tim.channel_role(3U, ch), drv::tim_channel_role::output);

        const std::uint32_t ocm = (ch % 2U == 0U) ? 7U : 6U;
        const std::uint32_t field = ((ocm << 4U) | (1U << 3U)) << (((ch - 1U) & 1U) * 8U);
        (ch <= 2U ? expect_ccmr1 : expect_ccmr2) |= field;
        expect_ccer |= (1U | (ch >= 3U ? 2U : 0U)) << ((ch - 1U) * 4U);

        EXPECT_EQ(sim.bus.peek32(b, k_ccmr1), expect_ccmr1);
        EXPECT_EQ(sim.bus.peek32(b, k_ccmr2), expect_ccmr2);
        EXPECT_EQ(sim.bus.peek32(b, k_ccer), expect_ccer);
        EXPECT_EQ(sim.bus.peek32(b, ccr(ch)), 100U * ch);
    }

    ASSERT_EQ(tim.set_compare(3U, 2U, 777U), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(b, ccr(2U)), 777U);
    EXPECT_EQ(tim.set_compare(3U, 2U, 0x10000U), err::k_invalid);
    EXPECT_EQ(tim.set_compare(3U, 5U, 1U), err::k_invalid);
}

TEST_F(tim_channel_driver_test, OutputCompareModesKeepOcxm3Clear)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    const std::uintptr_t b = base_of(4U);
    ASSERT_EQ(tim.init_timebase(4U, 0U, 1000U, 1000000U), err::k_ok);
    const std::array<drv::tim_oc_mode, 6> modes{drv::tim_oc_mode::frozen,
                                                drv::tim_oc_mode::active_on_match,
                                                drv::tim_oc_mode::inactive_on_match,
                                                drv::tim_oc_mode::toggle,
                                                drv::tim_oc_mode::force_inactive,
                                                drv::tim_oc_mode::force_active};
    for (const auto mode : modes)
    {
        for (const std::uint8_t ch : {std::uint8_t{1U}, std::uint8_t{4U}})
        {
            // Pre-set OCxM[3] (bit 16 for CH1/CH3, bit 24 for CH2/CH4) and CCxS = 11.
            const std::uint32_t reg = (ch <= 2U) ? k_ccmr1 : k_ccmr2;
            const std::uint32_t shift = ((ch - 1U) & 1U) * 8U;
            sim.bus.poke32(b, reg, (1U << (16U + shift)) | (3U << shift));
            drv::tim_output_config cfg{};
            cfg.mode = mode;
            cfg.preload = false;
            cfg.compare = 5U;
            ASSERT_EQ(tim.configure_output_compare(4U, ch, cfg), err::k_ok);
            EXPECT_EQ(sim.bus.peek32(b, reg), (static_cast<std::uint32_t>(mode) << 4U) << shift);
        }
    }
    drv::tim_output_config bad{};
    bad.mode = static_cast<drv::tim_oc_mode>(8U);
    EXPECT_EQ(tim.configure_output_compare(4U, 1U, bad), err::k_invalid);
    bad.mode = drv::tim_oc_mode::toggle;
    bad.compare = 0x10000U;
    EXPECT_EQ(tim.configure_output_compare(4U, 1U, bad), err::k_invalid);
    drv::tim_pwm_config bad_pwm{};
    bad_pwm.mode = static_cast<drv::tim_pwm_mode>(2U);
    EXPECT_EQ(tim.configure_pwm(4U, 1U, bad_pwm), err::k_invalid);
}

TEST_F(tim_channel_driver_test, ChannelLimitsOfOneAndTwoChannelTimers)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    for (const std::uint8_t t : {std::uint8_t{9U}, std::uint8_t{12U}})
    {
        ASSERT_EQ(tim.init_timebase(t, 0U, 100U, 1000000U), err::k_ok);
        EXPECT_EQ(tim.configure_pwm(t, 0U, {}), err::k_invalid);
        EXPECT_EQ(tim.configure_pwm(t, 1U, {}), err::k_ok);
        EXPECT_EQ(tim.configure_pwm(t, 2U, {}), err::k_ok);
        EXPECT_EQ(tim.configure_pwm(t, 3U, {}), err::k_invalid);
        EXPECT_EQ(tim.configure_capture(t, 3U, {}), err::k_invalid);
    }
    for (const std::uint8_t t :
         {std::uint8_t{10U}, std::uint8_t{11U}, std::uint8_t{13U}, std::uint8_t{14U}})
    {
        ASSERT_EQ(tim.init_timebase(t, 0U, 100U, 1000000U), err::k_ok);
        EXPECT_EQ(tim.configure_pwm(t, 1U, {}), err::k_ok);
        EXPECT_EQ(tim.configure_pwm(t, 2U, {}), err::k_invalid);
        EXPECT_EQ(tim.channel_role(t, 2U), drv::tim_channel_role::unused);
        EXPECT_EQ(tim.overcapture_count(t, 2U), 0U);
    }
    ASSERT_EQ(tim.init_timebase(1U, 0U, 100U, 1000000U), err::k_ok);
    EXPECT_EQ(tim.configure_pwm(1U, 5U, {}), err::k_invalid);
}

TEST_F(tim_channel_driver_test, ComplementaryOutputsOnAdvancedTimersOnly)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    ASSERT_EQ(tim.init_timebase(1U, 0U, 1000U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(3U, 0U, 1000U, 1000000U), err::k_ok);
    drv::tim_pwm_config cfg{};
    cfg.complementary_enable = true;
    cfg.complementary_polarity = drv::tim_polarity::active_low;
    for (std::uint8_t ch = 1U; ch <= 3U; ++ch)
    {
        ASSERT_EQ(tim.configure_pwm(1U, ch, cfg), err::k_ok);
        EXPECT_EQ((sim.bus.peek32(base_of(1U), k_ccer) >> ((ch - 1U) * 4U)) & 0xFU,
                  0x1U | 0x4U | 0x8U); // CCxE | CCxNE | CCxNP
    }
    EXPECT_EQ(tim.configure_pwm(1U, 4U, cfg), err::k_no_sys);
    EXPECT_EQ(tim.configure_pwm(3U, 1U, cfg), err::k_no_sys);
    EXPECT_EQ(tim.channel_role(1U, 4U), drv::tim_channel_role::unused);
    // Polarity of an unused complementary output is ignored on general-purpose timers.
    cfg.complementary_enable = false;
    ASSERT_EQ(tim.configure_pwm(3U, 1U, cfg), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(3U), k_ccer) & 0xFU, 0x1U);
}

TEST_F(tim_channel_driver_test, BreakDeadTimeAndMainOutput)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    ASSERT_EQ(tim.init_timebase(8U, 0U, 1000U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(3U, 0U, 1000U, 1000000U), err::k_ok);

    drv::tim_break_dead_time_config cfg{};
    cfg.dead_time_ticks = 300U; // -> 0xC6 (38 * 8 = 304)
    cfg.break_enable = true;
    cfg.break_polarity = drv::tim_break_polarity::active_high;
    cfg.automatic_output = true;
    cfg.main_output_enable = true;
    ASSERT_EQ(tim.configure_break_dead_time(8U, cfg), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(8U), k_bdtr),
              0xC6U | (1U << 12U) | (1U << 13U) | (1U << 14U) | (1U << 15U));
    ASSERT_EQ(tim.set_main_output(8U, false), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(8U), k_bdtr) & (1U << 15U), 0U);
    EXPECT_EQ(sim.bus.peek32(base_of(8U), k_bdtr) & 0xFFU, 0xC6U);
    ASSERT_EQ(tim.set_main_output(8U, true), err::k_ok);
    EXPECT_NE(sim.bus.peek32(base_of(8U), k_bdtr) & (1U << 15U), 0U);

    cfg = {};
    cfg.dead_time_ticks = 10U;
    cfg.main_output_enable = false;
    ASSERT_EQ(tim.configure_break_dead_time(8U, cfg), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(8U), k_bdtr), 10U); // LOCK = 00, BKP = 0 (active low)

    cfg.dead_time_ticks = 1009U;
    EXPECT_EQ(tim.configure_break_dead_time(8U, cfg), err::k_invalid);
    cfg.dead_time_ticks = 0U;
    cfg.break_polarity = static_cast<drv::tim_break_polarity>(2U);
    EXPECT_EQ(tim.configure_break_dead_time(8U, cfg), err::k_invalid);
    EXPECT_EQ(tim.configure_break_dead_time(3U, {}), err::k_no_sys);
    EXPECT_EQ(tim.set_main_output(3U, true), err::k_no_sys);
    EXPECT_EQ(tim.configure_break_dead_time(1U, {}), err::k_invalid); // not initialised
}

// ── Input capture ───────────────────────────────────────────

TEST_F(tim_channel_driver_test, CaptureBitPlacementForEveryChannel)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    const std::uintptr_t b = base_of(5U);
    ASSERT_EQ(tim.init_timebase(5U, 0U, 0xFFFFFFFFU, 1000000U), err::k_ok);
    const std::array<drv::tim_capture_edge, 4> edges{
        drv::tim_capture_edge::rising, drv::tim_capture_edge::falling, drv::tim_capture_edge::both,
        drv::tim_capture_edge::rising};
    const std::array<std::uint32_t, 4> edge_bits{0x1U, 0x3U, 0xBU, 0x1U};
    const std::array<drv::tim_capture_input, 4> inputs{
        drv::tim_capture_input::direct, drv::tim_capture_input::indirect,
        drv::tim_capture_input::trc, drv::tim_capture_input::direct};
    for (std::uint8_t ch = 1U; ch <= 4U; ++ch)
    {
        SCOPED_TRACE(static_cast<int>(ch));
        sim.bus.poke32(b, k_sr, ccif(ch) | ccof(ch) | k_uif);
        drv::tim_capture_config cfg{};
        cfg.edge = edges[ch - 1U];
        cfg.input = inputs[ch - 1U];
        cfg.prescaler = static_cast<drv::tim_capture_prescaler>(ch - 1U);
        cfg.filter = static_cast<std::uint8_t>(ch * 3U);
        ASSERT_EQ(tim.configure_capture(5U, ch, cfg), err::k_ok);
        EXPECT_EQ(tim.channel_role(5U, ch), drv::tim_channel_role::capture);

        const std::uint32_t reg = (ch <= 2U) ? k_ccmr1 : k_ccmr2;
        const std::uint32_t shift = ((ch - 1U) & 1U) * 8U;
        const std::uint32_t field =
            (static_cast<std::uint32_t>(inputs[ch - 1U]) | ((ch - 1U) << 2U) | ((ch * 3U) << 4U));
        EXPECT_EQ((sim.bus.peek32(b, reg) >> shift) & 0xFFU, field);
        EXPECT_EQ((sim.bus.peek32(b, k_ccer) >> ((ch - 1U) * 4U)) & 0xFU, edge_bits[ch - 1U]);
        // Stale capture flags of this channel dropped, UIF kept.
        EXPECT_EQ(sim.bus.peek32(b, k_sr), k_uif);
    }

    drv::tim_capture_config bad{};
    bad.filter = 16U;
    EXPECT_EQ(tim.configure_capture(5U, 1U, bad), err::k_invalid);
    bad.filter = 0U;
    bad.edge = static_cast<drv::tim_capture_edge>(3U);
    EXPECT_EQ(tim.configure_capture(5U, 1U, bad), err::k_invalid);
    bad.edge = drv::tim_capture_edge::rising;
    bad.input = static_cast<drv::tim_capture_input>(0U);
    EXPECT_EQ(tim.configure_capture(5U, 1U, bad), err::k_invalid);
    bad.input = drv::tim_capture_input::direct;
    bad.prescaler = static_cast<drv::tim_capture_prescaler>(4U);
    EXPECT_EQ(tim.configure_capture(5U, 1U, bad), err::k_invalid);
}

TEST_F(tim_channel_driver_test, CaptureInputSelectionLimitedByTimerFeatures)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    ASSERT_EQ(tim.init_timebase(10U, 0U, 100U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(9U, 0U, 100U, 1000000U), err::k_ok);
    drv::tim_capture_config cfg{};
    cfg.input = drv::tim_capture_input::indirect;
    EXPECT_EQ(tim.configure_capture(10U, 1U, cfg), err::k_no_sys);
    cfg.input = drv::tim_capture_input::trc;
    EXPECT_EQ(tim.configure_capture(10U, 1U, cfg), err::k_no_sys);
    EXPECT_EQ(tim.configure_capture(9U, 1U, cfg), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(9U), k_ccmr1) & 3U, 3U);
    cfg.input = drv::tim_capture_input::indirect;
    EXPECT_EQ(tim.configure_capture(9U, 2U, cfg), err::k_ok);
    EXPECT_EQ((sim.bus.peek32(base_of(9U), k_ccmr1) >> 8U) & 3U, 2U);
    cfg.input = drv::tim_capture_input::direct;
    EXPECT_EQ(tim.configure_capture(10U, 1U, cfg), err::k_ok);
}

TEST_F(tim_channel_driver_test, ReadCaptureNoDataValueAndOvercapture)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    const std::uintptr_t b = base_of(3U);
    ASSERT_EQ(tim.init_timebase(3U, 0U, 0xFFFFU, 1000000U), err::k_ok);
    ASSERT_EQ(tim.configure_capture(3U, 2U, {}), err::k_ok);
    ASSERT_EQ(tim.configure_pwm(3U, 1U, {}), err::k_ok);

    std::uint32_t value = 9U;
    EXPECT_EQ(tim.read_capture(3U, 2U, value), err::k_no_data);
    EXPECT_EQ(value, 0U);
    EXPECT_EQ(tim.read_capture(3U, 1U, value), err::k_invalid); // output channel
    EXPECT_EQ(tim.read_capture(3U, 3U, value), err::k_invalid); // unconfigured

    sim.bus.poke32(b, ccr(2U), 0x1234U);
    sim.bus.poke32(b, k_sr, ccif(2U) | k_uif | ccif(1U));
    sim.bus.clear_trace();
    ASSERT_EQ(tim.read_capture(3U, 2U, value), err::k_ok);
    EXPECT_EQ(value, 0x1234U);
    EXPECT_EQ(sim.bus.peek32(b, k_sr), k_uif | ccif(1U)); // CCR read cleared CC2IF only
    EXPECT_TRUE(sr_writes(b).empty());                    // no SR write on the normal path

    sim.bus.poke32(b, ccr(2U), 0x4321U);
    sim.bus.poke32(b, k_sr, ccif(2U) | ccof(2U) | ccof(3U) | k_uif);
    sim.bus.clear_trace();
    EXPECT_EQ(tim.read_capture(3U, 2U, value), err::k_io);
    EXPECT_EQ(value, 0x4321U);
    EXPECT_EQ(tim.overcapture_count(3U, 2U), 1U);
    EXPECT_EQ(sim.bus.peek32(b, k_sr), ccof(3U) | k_uif);
    EXPECT_EQ(sr_writes(b), std::vector<std::uint32_t>{~ccof(2U)});
    EXPECT_EQ(tim.read_capture(3U, 2U, value), err::k_no_data);
    EXPECT_EQ(tim.diagnostics().captures, 1U);
}

// ── rc_w0 flag clearing ─────────────────────────────────────

TEST_F(tim_channel_driver_test, UpdateHandlerClearsOnlyUifAndKeepsFlagsArrivingAfterRead)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    const std::uintptr_t b = base_of(1U);
    ASSERT_EQ(tim.init_timebase(1U, 0U, 1000U, 1000000U), err::k_ok);
    int updates = 0;
    ASSERT_EQ(tim.enable_update_interrupt(1U, on_update, &updates), err::k_ok);
    EXPECT_NE(sim.bus.peek32(b, k_dier) & 1U, 0U);
    EXPECT_TRUE(sim.irqs.is_enabled(25U));

    // CC3IF rises after the handler has read SR: a read-modify-write would clear it.
    sim.bus.poke32(b, k_sr, k_uif | ccof(1U) | (1U << 7U));
    bool injected = false;
    sim.bus.set_read_hook(b,
                          [&](std::uint32_t offset, std::uint32_t stored)
                          {
                              if (offset == k_sr && !injected)
                              {
                                  injected = true;
                                  sim.bus.poke32(b, k_sr, stored | ccif(3U));
                              }
                              return stored;
                          });
    sim.bus.clear_trace();
    ASSERT_TRUE(tim.handle_update_irq(1U));
    EXPECT_EQ(updates, 1);
    EXPECT_EQ(sim.bus.peek32(b, k_sr), ccof(1U) | (1U << 7U) | ccif(3U));
    EXPECT_EQ(sr_writes(b), std::vector<std::uint32_t>{~k_uif});
    EXPECT_FALSE(tim.handle_update_irq(1U)); // UIF now clear
    EXPECT_EQ(tim.diagnostics().updates, 1U);
}

TEST_F(tim_channel_driver_test, CaptureHandlerClearsOnlyObservedOvercaptureFlags)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    const std::uintptr_t b = base_of(4U);
    ASSERT_EQ(tim.init_timebase(4U, 0U, 0xFFFFU, 1000000U), err::k_ok);
    capture_log log2{};
    capture_log log4{};
    ASSERT_EQ(tim.configure_capture(4U, 2U, {}), err::k_ok);
    ASSERT_EQ(tim.configure_capture(4U, 4U, {}), err::k_ok);
    ASSERT_EQ(tim.configure_capture(4U, 3U, {}), err::k_ok); // polled, no interrupt
    ASSERT_EQ(tim.enable_capture_interrupt(4U, 2U, on_capture, &log2), err::k_ok);
    ASSERT_EQ(tim.enable_capture_interrupt(4U, 4U, on_capture, &log4), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(b, k_dier), ccif(2U) | ccif(4U));
    EXPECT_TRUE(sim.irqs.is_enabled(30U));

    sim.bus.poke32(b, ccr(2U), 0xAAAAU);
    sim.bus.poke32(b, ccr(4U), 0xBBBBU);
    sim.bus.poke32(b, k_sr, ccif(2U) | ccof(2U) | ccif(4U) | ccif(3U) | ccof(3U) | k_uif);
    sim.bus.clear_trace();
    ASSERT_TRUE(tim.handle_cc_irq(4U));
    EXPECT_EQ(log2.calls, 1);
    EXPECT_EQ(log2.tim, 4U);
    EXPECT_EQ(log2.channel, 2U);
    EXPECT_EQ(log2.value, 0xAAAAU);
    EXPECT_EQ(log4.calls, 1);
    EXPECT_EQ(log4.channel, 4U);
    EXPECT_EQ(log4.value, 0xBBBBU);
    EXPECT_EQ(tim.overcapture_count(4U, 2U), 1U);
    EXPECT_EQ(tim.overcapture_count(4U, 4U), 0U);
    // Polled channel 3 and UIF untouched.
    EXPECT_EQ(sim.bus.peek32(b, k_sr), ccif(3U) | ccof(3U) | k_uif);
    EXPECT_EQ(sr_writes(b), std::vector<std::uint32_t>{~ccof(2U)});
    for (const std::uint32_t w : sr_writes(b))
    {
        EXPECT_EQ(~w & (ccif(2U) | ccif(3U) | ccif(4U) | k_uif), 0U) << "wrote 0 to a kept flag";
    }

    EXPECT_FALSE(tim.handle_cc_irq(4U));     // nothing armed is pending
    EXPECT_FALSE(tim.handle_update_irq(4U)); // UIF set but UIE not armed by the driver
    EXPECT_EQ(tim.diagnostics().captures, 2U);

    // Callbacks are disarmed by disable and by reconfiguring the channel as output.
    ASSERT_EQ(tim.disable_capture_interrupt(4U, 4U), err::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(30U));
    ASSERT_EQ(tim.configure_pwm(4U, 2U, {}), err::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(30U));
    EXPECT_EQ(sim.bus.peek32(b, k_dier), 0U);
    EXPECT_EQ(tim.enable_capture_interrupt(4U, 2U, on_capture, &log2), err::k_invalid);
    EXPECT_EQ(tim.enable_capture_interrupt(4U, 3U, nullptr, nullptr), err::k_invalid);
}

TEST_F(tim_channel_driver_test, SingleVectorDispatchAndSharedLines)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    ASSERT_EQ(tim.init_timebase(1U, 0U, 100U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(10U, 0U, 100U, 1000000U), err::k_ok);
    int updates = 0;
    capture_log log{};
    ASSERT_EQ(tim.enable_update_interrupt(1U, on_update, &updates, 0x40U), err::k_ok);
    ASSERT_EQ(tim.configure_capture(10U, 1U, {}), err::k_ok);
    ASSERT_EQ(tim.enable_capture_interrupt(10U, 1U, on_capture, &log), err::k_ok);
    ASSERT_EQ(tim.enable_update_interrupt(10U, on_update, &updates), err::k_ok);
    EXPECT_EQ(sim.irqs.record(25U).priority, 0xA0U);

    sim.bus.poke32(base_of(10U), ccr(1U), 77U);
    sim.bus.poke32(base_of(10U), k_sr, k_uif | ccif(1U));
    ASSERT_TRUE(tim.handle_irq(10U));
    EXPECT_EQ(updates, 10);
    EXPECT_EQ(log.calls, 1);
    EXPECT_EQ(log.value, 77U);
    EXPECT_EQ(sim.bus.peek32(base_of(10U), k_sr), 0U);

    // IRQ 25 is TIM1_UP_TIM10: stays enabled until neither timer needs it.
    ASSERT_EQ(tim.disable_update_interrupt(1U), err::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(25U));
    ASSERT_EQ(tim.disable_update_interrupt(10U), err::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(25U)); // TIM10 capture still armed
    ASSERT_EQ(tim.disable_capture_interrupt(10U, 1U), err::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(25U));
    EXPECT_EQ(tim.enable_update_interrupt(1U, nullptr, nullptr), err::k_invalid);
}

// ── Input remap ─────────────────────────────────────────────

TEST_F(tim_channel_driver_test, InputRemapWritesOptionRegister)
{
    drv::stm32_tim_channel_driver tim(desc(), env);
    EXPECT_EQ(tim.set_input_remap(5U, drv::k_tim5_or_ti4_lsi), err::k_invalid); // not initialised
    ASSERT_EQ(tim.init_timebase(5U, 0U, 0xFFFFFFFFU, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(11U, 0U, 0xFFFFU, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(2U, 0U, 0xFFFFU, 1000000U), err::k_ok);
    ASSERT_EQ(tim.init_timebase(3U, 0U, 0xFFFFU, 1000000U), err::k_ok);

    ASSERT_EQ(tim.set_input_remap(5U, drv::k_tim5_or_ti4_lsi), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(5U), k_or), 0x40U);
    ASSERT_EQ(tim.set_input_remap(5U, drv::k_tim5_or_ti4_rtc_wakeup), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(5U), k_or), 0xC0U);
    ASSERT_EQ(tim.set_input_remap(11U, drv::k_tim11_or_ti1_hse_rtc), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(11U), k_or), 0x2U);
    ASSERT_EQ(tim.set_input_remap(2U, drv::k_tim2_or_itr1_eth_ptp), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(2U), k_or), 0x400U);

    EXPECT_EQ(tim.set_input_remap(5U, 0x01U), err::k_invalid);
    EXPECT_EQ(tim.set_input_remap(11U, drv::k_tim5_or_ti4_lsi), err::k_invalid);
    EXPECT_EQ(tim.set_input_remap(3U, 0U), err::k_no_sys);

    // LSI calibration flow: TIM5 CH4 capture fed from LSI.
    ASSERT_EQ(tim.set_input_remap(5U, drv::k_tim5_or_ti4_lsi), err::k_ok);
    ASSERT_EQ(tim.configure_capture(5U, 4U, {}), err::k_ok);
    sim.bus.poke32(base_of(5U), ccr(4U), 0x00012345U);
    sim.bus.poke32(base_of(5U), k_sr, ccif(4U));
    std::uint32_t v = 0U;
    ASSERT_EQ(tim.read_capture(5U, 4U, v), err::k_ok);
    EXPECT_EQ(v, 0x00012345U);

    ASSERT_EQ(tim.deinit(5U), err::k_ok);
    EXPECT_EQ(sim.bus.peek32(base_of(5U), k_or), 0U);
}

// ── Ownership ───────────────────────────────────────────────

TEST_F(tim_channel_driver_test, OwnershipConflictsPerTimerAndChannel)
{
    hephaestus::core::ownership_table<drv::k_stm32_tim_lease_slot_count> table(sim.irq_guard);
    drv::stm32_tim_channel_driver a(desc(), env, &table, 0U, 10U);
    drv::stm32_tim_channel_driver b(desc(), env, &table, 0U, 20U);

    ASSERT_EQ(a.init_timebase(3U, 0U, 100U, 1000000U), err::k_ok);
    EXPECT_EQ(table.owner_of(drv::stm32_tim_timebase_lease_slot(3U)), 10U);
    EXPECT_EQ(b.init_timebase(3U, 0U, 100U, 1000000U), err::k_busy);
    EXPECT_EQ(sim.clocks.enable_count(drv::clock_token_stm32_tim(3U)), 1U);
    ASSERT_EQ(b.init_timebase(4U, 0U, 100U, 1000000U), err::k_ok);

    // Another subsystem holds TIM3 CH2.
    ASSERT_EQ(table.acquire(drv::stm32_tim_channel_lease_slot(3U, 2U), 30U,
                            hephaestus::core::execution_domain::bare_metal),
              err::k_ok);
    EXPECT_EQ(a.configure_pwm(3U, 2U, {}), err::k_busy);
    EXPECT_EQ(a.configure_capture(3U, 2U, {}), err::k_busy);
    EXPECT_EQ(a.channel_role(3U, 2U), drv::tim_channel_role::unused);
    EXPECT_EQ(sim.bus.peek32(base_of(3U), k_ccer), 0U);
    ASSERT_EQ(a.configure_pwm(3U, 1U, {}), err::k_ok);
    EXPECT_EQ(table.owner_of(drv::stm32_tim_channel_lease_slot(3U, 1U)), 10U);
    ASSERT_EQ(table.release(drv::stm32_tim_channel_lease_slot(3U, 2U), 30U), err::k_ok);
    ASSERT_EQ(a.configure_capture(3U, 2U, {}), err::k_ok);

    // Reconfiguring an owned channel keeps a single lease.
    ASSERT_EQ(a.configure_pwm(3U, 2U, {}), err::k_ok);
    EXPECT_EQ(table.active_count(), 4U);

    ASSERT_EQ(a.release_channel(3U, 1U), err::k_ok);
    EXPECT_EQ(table.owner_of(drv::stm32_tim_channel_lease_slot(3U, 1U)),
              hephaestus::core::k_unowned);
    ASSERT_EQ(a.deinit(3U), err::k_ok);
    ASSERT_EQ(b.deinit(4U), err::k_ok);
    EXPECT_EQ(table.active_count(), 0U);
    ASSERT_EQ(b.init_timebase(3U, 0U, 100U, 1000000U), err::k_ok);
    ASSERT_EQ(b.deinit(3U), err::k_ok);

    // Lease base offsets every slot.
    hephaestus::core::ownership_table<drv::k_stm32_tim_lease_slot_count + 8U> wide(sim.irq_guard);
    drv::stm32_tim_channel_driver c(desc(), env, &wide, 8U, 40U);
    ASSERT_EQ(c.init_timebase(9U, 0U, 100U, 1000000U), err::k_ok);
    ASSERT_EQ(c.configure_pwm(9U, 2U, {}), err::k_ok);
    EXPECT_EQ(wide.owner_of(8U + drv::stm32_tim_timebase_lease_slot(9U)), 40U);
    EXPECT_EQ(wide.owner_of(8U + drv::stm32_tim_channel_lease_slot(9U, 2U)), 40U);
    ASSERT_EQ(c.deinit(9U), err::k_ok);
    EXPECT_EQ(wide.active_count(), 0U);
}

// ── Deinit and faults ───────────────────────────────────────

TEST_F(tim_channel_driver_test, DeinitReleasesChannelsThenStopsCounterAndClock)
{
    hephaestus::core::ownership_table<drv::k_stm32_tim_lease_slot_count> table(sim.irq_guard);
    drv::stm32_tim_channel_driver tim(desc(), env, &table);
    const std::uintptr_t b = base_of(8U);
    const std::uint32_t token = drv::clock_token_stm32_tim(8U);
    ASSERT_EQ(tim.init_timebase(8U, 0U, 100U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.configure_pwm(8U, 1U, {}), err::k_ok);
    ASSERT_EQ(tim.configure_capture(8U, 3U, {}), err::k_ok);
    capture_log log{};
    int updates = 0;
    ASSERT_EQ(tim.enable_capture_interrupt(8U, 3U, on_capture, &log), err::k_ok);
    ASSERT_EQ(tim.enable_update_interrupt(8U, on_update, &updates), err::k_ok);
    ASSERT_EQ(tim.configure_break_dead_time(8U, {}), err::k_ok);
    ASSERT_EQ(tim.start(8U), err::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(44U));
    EXPECT_TRUE(sim.irqs.is_enabled(46U));

    // A bus fault while releasing a channel keeps the counter, clock and leases.
    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(tim.deinit(8U), err::k_io);
    sim.bus.set_force_bus_fault(false);
    EXPECT_TRUE(tim.is_initialized(8U));
    EXPECT_TRUE(sim.clocks.is_enabled(token));
    EXPECT_EQ(sim.bus.peek32(b, k_cr1) & 1U, 1U);
    EXPECT_GE(table.active_count(), 2U);

    ASSERT_EQ(tim.deinit(8U), err::k_ok);
    EXPECT_FALSE(tim.is_initialized(8U));
    EXPECT_EQ(sim.bus.peek32(b, k_cr1), 0U);
    EXPECT_EQ(sim.bus.peek32(b, k_ccer), 0U);
    EXPECT_EQ(sim.bus.peek32(b, k_ccmr1), 0U);
    EXPECT_EQ(sim.bus.peek32(b, k_ccmr2), 0U);
    EXPECT_EQ(sim.bus.peek32(b, k_dier), 0U);
    EXPECT_EQ(sim.bus.peek32(b, k_bdtr), 0U);
    EXPECT_FALSE(sim.clocks.is_enabled(token));
    EXPECT_FALSE(sim.irqs.is_enabled(44U));
    EXPECT_FALSE(sim.irqs.is_enabled(46U));
    EXPECT_EQ(table.active_count(), 0U);
    EXPECT_EQ(tim.channel_role(8U, 1U), drv::tim_channel_role::unused);
    EXPECT_EQ(tim.deinit(8U), err::k_ok); // idempotent

    // Recovery: the timer can be initialised again.
    ASSERT_EQ(tim.init_timebase(8U, 0U, 100U, 1000000U), err::k_ok);
    ASSERT_EQ(tim.deinit(8U), err::k_ok);
}

TEST_F(tim_channel_driver_test, BusFaultsUnwindAndPropagate)
{
    hephaestus::core::ownership_table<drv::k_stm32_tim_lease_slot_count> table(sim.irq_guard);
    drv::stm32_tim_channel_driver tim(desc(), env, &table);
    const std::uint32_t token = drv::clock_token_stm32_tim(3U);

    sim.bus.inject_bus_fault_after(2U);
    EXPECT_EQ(tim.init_timebase(3U, 0U, 100U, 1000000U), err::k_io);
    EXPECT_FALSE(tim.is_initialized(3U));
    EXPECT_FALSE(sim.clocks.is_enabled(token));
    EXPECT_EQ(table.active_count(), 0U);

    ASSERT_EQ(tim.init_timebase(3U, 0U, 100U, 1000000U), err::k_ok);
    sim.bus.inject_bus_fault_after(1U);
    EXPECT_EQ(tim.configure_pwm(3U, 1U, {}), err::k_io);
    EXPECT_EQ(tim.channel_role(3U, 1U), drv::tim_channel_role::unused);
    EXPECT_EQ(table.owner_of(drv::stm32_tim_channel_lease_slot(3U, 1U)),
              hephaestus::core::k_unowned);

    ASSERT_EQ(tim.configure_capture(3U, 1U, {}), err::k_ok);
    std::uint32_t v = 5U;
    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(tim.read_capture(3U, 1U, v), err::k_io);
    EXPECT_EQ(v, 0U);
    EXPECT_EQ(tim.start(3U), err::k_io);
    EXPECT_EQ(tim.stop(3U), err::k_io);
    EXPECT_EQ(tim.counter(3U, v), err::k_io);
    EXPECT_EQ(tim.set_input_remap(5U, 0U), err::k_invalid);
    EXPECT_EQ(tim.enable_capture_interrupt(3U, 1U, on_capture, nullptr), err::k_io);
    EXPECT_FALSE(sim.irqs.is_enabled(29U));
    EXPECT_FALSE(tim.handle_cc_irq(3U));
    EXPECT_FALSE(tim.handle_update_irq(3U));
    EXPECT_EQ(tim.diagnostics().irq_bus_faults, 2U);
    sim.bus.set_force_bus_fault(false);

    // A fault on reconfiguration of an owned channel keeps its lease.
    sim.bus.inject_bus_fault_after(0U);
    EXPECT_EQ(tim.configure_pwm(3U, 1U, {}), err::k_io);
    EXPECT_EQ(table.owner_of(drv::stm32_tim_channel_lease_slot(3U, 1U)),
              hephaestus::core::k_kernel_owner);
    ASSERT_EQ(tim.deinit(3U), err::k_ok);
    EXPECT_EQ(table.active_count(), 0U);
}

TEST_F(tim_channel_driver_test, ClockEnableFailureReleasesLease)
{
    hephaestus::core::ownership_table<drv::k_stm32_tim_lease_slot_count> table(sim.irq_guard);
    drv::stm32_tim_channel_driver tim(desc(), env, &table);
    sim.clocks.inject_enable_error(drv::clock_token_stm32_tim(12U), err::k_io);
    EXPECT_EQ(tim.init_timebase(12U, 0U, 100U, 1000000U), err::k_io);
    EXPECT_EQ(table.active_count(), 0U);
    EXPECT_FALSE(tim.is_initialized(12U));
    EXPECT_EQ(tim.diagnostics().rollback_failures, 0U);
}

} // namespace
