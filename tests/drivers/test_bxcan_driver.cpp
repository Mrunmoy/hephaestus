// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/can_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <deque>
#include <vector>

namespace
{

namespace error = hephaestus::hal::error;
namespace drv = hephaestus::drivers;
using drv::can_config;
using drv::can_fifo;
using drv::can_frame;
using drv::can_mode;
using drv::stm32_bxcan;

constexpr std::uint32_t k_mcr = 0x000U;
constexpr std::uint32_t k_msr = 0x004U;
constexpr std::uint32_t k_tsr = 0x008U;
constexpr std::uint32_t k_rf0r = 0x00CU;
constexpr std::uint32_t k_rf1r = 0x010U;
constexpr std::uint32_t k_ier = 0x014U;
constexpr std::uint32_t k_esr = 0x018U;
constexpr std::uint32_t k_btr = 0x01CU;
constexpr std::uint32_t k_ti0r = 0x180U;
constexpr std::uint32_t k_ri0r = 0x1B0U;
constexpr std::uint32_t k_fmr = 0x200U;
constexpr std::uint32_t k_fm1r = 0x204U;
constexpr std::uint32_t k_fs1r = 0x20CU;
constexpr std::uint32_t k_ffa1r = 0x214U;
constexpr std::uint32_t k_fa1r = 0x21CU;
constexpr std::uint32_t k_f0r1 = 0x240U;

constexpr std::uint32_t k_mcr_inrq = 1U << 0U;
constexpr std::uint32_t k_mcr_sleep = 1U << 1U;
constexpr std::uint32_t k_msr_inak = 1U << 0U;
constexpr std::uint32_t k_msr_slak = 1U << 1U;
constexpr std::uint32_t k_msr_erri = 1U << 2U;
constexpr std::uint32_t k_msr_w1c = 0x1CU; // ERRI | WKUI | SLAKI
constexpr std::uint32_t k_btr_lbkm = 1U << 30U;
constexpr std::uint32_t k_btr_silm = 1U << 31U;
constexpr std::uint32_t k_fmr_finit = 1U << 0U;

// ── bxCAN register model ─────────────────────────────────────
// Models the handshakes and queues the driver depends on (RM0385 §36.4, §36.7):
// INRQ -> INAK, SLEEP -> SLAK, leaving init needs bus idle unless LBKM, three TX mailboxes with
// TME/RQCP/TXOK, and two 3-deep RX FIFOs with FMP/FULL/FOVR/RFOM.
class bxcan_model
{
public:
    struct rx_entry
    {
        std::uint32_t rir{0U};
        std::uint32_t rdtr{0U};
        std::uint32_t rdlr{0U};
        std::uint32_t rdhr{0U};
    };

    bxcan_model(hephaestus::sim::sim_mmio_bus& bus, std::uintptr_t base)
        : m_bus(bus)
        , m_base(base)
    {
        bus.add_window(base, 0x400U, "bxCAN");
        bus.poke32(base, k_mcr, 0x00010002U);
        bus.poke32(base, k_btr, 0x01230000U);
        bus.poke32(base, k_fmr, 0x2A1C0E01U);
        // CAN_ESR: only LEC[6:4] is writable.
        bus.set_register_rule(base, k_esr, hephaestus::sim::register_rule{0U, ~0x70U, 0U, 0U});
        bus.set_write_hook(base, [this](std::uint32_t off, std::uint32_t value, std::uint32_t& w)
                           { on_write(off, value, w); });
        bus.set_read_hook(base, [this](std::uint32_t off, std::uint32_t stored)
                          { return on_read(off, stored); });
    }

    // ── knobs ──
    bool inak_stuck_low{false};
    bool slak_stuck_low{false};
    bool bus_idle{true};
    bool auto_complete{true};

    // ── state ──
    std::uint32_t msr{k_msr_slak};
    std::array<bool, 3> pending{};
    std::array<std::uint32_t, 3> status{}; // RQCP|TXOK|ALST|TERR, unshifted
    std::array<std::deque<rx_entry>, 2> fifo{};
    std::array<bool, 2> full{};
    std::array<bool, 2> ovr{};
    std::vector<rx_entry> sent;

    void push_rx(std::size_t f, const rx_entry& e)
    {
        if (fifo[f].size() == 3U)
        {
            ovr[f] = true;
            return;
        }
        fifo[f].push_back(e);
        full[f] = fifo[f].size() == 3U;
    }

    void complete(std::size_t mb, std::uint32_t flags)
    {
        pending[mb] = false;
        status[mb] = flags;
    }

private:
    [[nodiscard]] std::uint32_t word(std::uint32_t off) const
    {
        return m_bus.peek32(m_base, off);
    }

    void on_write(std::uint32_t off, std::uint32_t value, std::uint32_t& reg)
    {
        if (off == k_mcr)
        {
            const bool inrq = (value & k_mcr_inrq) != 0U;
            const bool sleep = (value & k_mcr_sleep) != 0U;
            if (inrq)
            {
                if (!inak_stuck_low)
                {
                    msr |= k_msr_inak;
                }
                msr &= ~k_msr_slak;
            }
            else if (sleep)
            {
                msr &= ~k_msr_inak;
                if (!slak_stuck_low)
                {
                    msr |= k_msr_slak;
                }
            }
            else if (bus_idle || (word(k_btr) & k_btr_lbkm) != 0U)
            {
                msr &= ~(k_msr_inak | k_msr_slak);
            }
        }
        else if (off == k_msr)
        {
            msr &= ~(value & k_msr_w1c);
        }
        else if (off == k_tsr)
        {
            for (std::size_t mb = 0U; mb < 3U; ++mb)
            {
                const std::uint32_t field = value >> (8U * mb);
                if ((field & 0x1U) != 0U)
                {
                    status[mb] = 0U;
                }
                if ((field & 0x80U) != 0U && pending[mb])
                {
                    complete(mb, 0x1U);
                }
            }
        }
        else if (off == k_rf0r || off == k_rf1r)
        {
            const std::size_t f = off == k_rf0r ? 0U : 1U;
            if ((value & (1U << 3U)) != 0U)
            {
                full[f] = false;
            }
            if ((value & (1U << 4U)) != 0U)
            {
                ovr[f] = false;
            }
            if ((value & (1U << 5U)) != 0U && !fifo[f].empty())
            {
                fifo[f].pop_front();
                full[f] = false;
            }
        }
        else if (off >= k_ti0r && off < k_ti0r + 0x30U && (off % 0x10U) == 0U && (value & 1U) != 0U)
        {
            const std::size_t mb = (off - k_ti0r) / 0x10U;
            const rx_entry e{value & ~1U, word(off + 4U) & 0xFU, word(off + 8U), word(off + 12U)};
            sent.push_back(e);
            if (auto_complete)
            {
                complete(mb, 0x3U); // RQCP | TXOK
                reg &= ~1U;
                if ((word(k_btr) & k_btr_lbkm) != 0U)
                {
                    push_rx(0U, e);
                }
            }
            else
            {
                pending[mb] = true;
                status[mb] = 0U;
            }
        }
    }

    [[nodiscard]] std::uint32_t on_read(std::uint32_t off, std::uint32_t stored) const
    {
        if (off == k_msr)
        {
            return msr;
        }
        if (off == k_tsr)
        {
            std::uint32_t v = 0U;
            for (std::size_t mb = 0U; mb < 3U; ++mb)
            {
                v |= status[mb] << (8U * mb);
                if (!pending[mb])
                {
                    v |= 1U << (26U + mb);
                }
            }
            return v;
        }
        if (off == k_rf0r || off == k_rf1r)
        {
            const std::size_t f = off == k_rf0r ? 0U : 1U;
            return static_cast<std::uint32_t>(fifo[f].size()) | (full[f] ? (1U << 3U) : 0U) |
                   (ovr[f] ? (1U << 4U) : 0U);
        }
        if (off >= k_ri0r && off < k_ri0r + 0x20U)
        {
            const std::size_t f = (off - k_ri0r) / 0x10U;
            if (fifo[f].empty())
            {
                return 0U;
            }
            const rx_entry& e = fifo[f].front();
            switch ((off - k_ri0r) % 0x10U)
            {
                case 0x0U: return e.rir;
                case 0x4U: return e.rdtr;
                case 0x8U: return e.rdlr;
                default: return e.rdhr;
            }
        }
        return stored;
    }

    hephaestus::sim::sim_mmio_bus& m_bus;
    std::uintptr_t m_base;
};

// ── fixture ──────────────────────────────────────────────────

class BxcanDriverTest : public ::testing::Test
{
protected:
    BxcanDriverTest()
    {
        desc.timeout_us = 200U;
        desc.max_polls = 400U;
    }

    [[nodiscard]] static can_config loopback_config()
    {
        can_config cfg{};
        cfg.mode = can_mode::loopback;
        cfg.timing = drv::can_bit_timing{6U, 15U, 2U, 1U};
        return cfg;
    }

    drv::stm32_bxcan_descriptor desc = drv::k_stm32f746_can_desc;
    hephaestus::sim::sim_environment sim;
    bxcan_model can1{sim.bus, drv::k_stm32f746_can_desc.instances[0].base};
    bxcan_model can2{sim.bus, drv::k_stm32f746_can_desc.instances[1].base};
    hephaestus::core::environment env = sim.as_env();
};

// ── descriptor and timing ────────────────────────────────────

TEST(BxcanDescriptorTest, F746ValuesMatchRm0385)
{
    const auto& d = drv::k_stm32f746_can_desc;
    EXPECT_EQ(d.instance_count, 2U);
    EXPECT_EQ(d.instances[0].base, 0x40006400U);
    EXPECT_EQ(d.instances[1].base, 0x40006800U);
    EXPECT_EQ(d.instances[0].tx_irq, 19U);
    EXPECT_EQ(d.instances[0].rx0_irq, 20U);
    EXPECT_EQ(d.instances[0].rx1_irq, 21U);
    EXPECT_EQ(d.instances[0].sce_irq, 22U);
    EXPECT_EQ(d.instances[1].tx_irq, 63U);
    EXPECT_EQ(d.instances[1].rx0_irq, 64U);
    EXPECT_EQ(d.instances[1].rx1_irq, 65U);
    EXPECT_EQ(d.instances[1].sce_irq, 66U);
    EXPECT_EQ(d.instances[0].clock_token, drv::make_clock_token(drv::clock_domain_id::can, 0U));
    EXPECT_EQ(d.instances[1].clock_token, drv::make_clock_token(drv::clock_domain_id::can, 1U));
    EXPECT_EQ(d.filter_base, 0x40006400U);
    EXPECT_EQ(d.filter_clock_token, d.instances[0].clock_token);
    EXPECT_EQ(d.filter_bank_count, 28U);
}

TEST(BxcanTimingTest, SolvesExactRatesWithSamplePoint)
{
    drv::can_timing_result r{};
    // 54 MHz APB1 (F746 at 216 MHz), 500 kbit/s, 87.5 %.
    ASSERT_EQ(stm32_bxcan::solve_timing(54000000U, 500000U, 875U, 50U, 0U, 1U, r), error::k_ok);
    EXPECT_EQ(r.timing.prescaler, 6U);
    EXPECT_EQ(r.timing.bs1_tq, 15U);
    EXPECT_EQ(r.timing.bs2_tq, 2U);
    EXPECT_EQ(r.timing.sjw_tq, 1U);
    EXPECT_EQ(r.bitrate, 500000U);
    EXPECT_EQ(r.bitrate_error_ppm, 0U);
    EXPECT_EQ(r.sample_point_permille, 888U);

    // 42 MHz (F4 APB1), 1 Mbit/s.
    ASSERT_EQ(stm32_bxcan::solve_timing(42000000U, 1000000U, 875U, 50U, 0U, 1U, r), error::k_ok);
    EXPECT_EQ(r.timing.prescaler, 3U);
    EXPECT_EQ(r.timing.bs1_tq, 11U);
    EXPECT_EQ(r.timing.bs2_tq, 2U);
    EXPECT_EQ(r.bitrate, 1000000U);

    // 54 MHz, 125 kbit/s: 432 tq-prescaler products; 16 tq (BS1 13, BS2 2) hits 87.5 % exactly.
    ASSERT_EQ(stm32_bxcan::solve_timing(54000000U, 125000U, 875U, 0U, 0U, 1U, r), error::k_ok);
    EXPECT_EQ(r.sample_point_permille, 875U);
    EXPECT_EQ(static_cast<std::uint32_t>(r.timing.prescaler) *
                  (1U + r.timing.bs1_tq + r.timing.bs2_tq),
              432U);
}

TEST(BxcanTimingTest, RejectsInexactAndInvalid)
{
    drv::can_timing_result r{};
    // 54 MHz / 1 Mbit/s = 54 tq-prescaler products: 18 x 3 is exact (BS1 15, BS2 2 -> 888).
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 1000000U, 875U, 50U, 0U, 1U, r), error::k_ok);
    // 54 MHz / 33333 bit/s is not an integer number of quanta.
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 33333U, 875U, 50U, 0U, 1U, r), error::k_invalid);
    // Same target accepted with a 1000 ppm tolerance.
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 33333U, 875U, 50U, 1000U, 1U, r), error::k_ok);
    EXPECT_LE(r.bitrate_error_ppm, 1000U);
    // Too fast: fewer than 3 quanta per bit.
    EXPECT_EQ(stm32_bxcan::solve_timing(2000000U, 1000000U, 875U, 50U, 0U, 1U, r),
              error::k_invalid);
    // Too slow: prescaler would exceed 1024.
    EXPECT_EQ(stm32_bxcan::solve_timing(216000000U, 5000U, 875U, 50U, 0U, 1U, r), error::k_invalid);
    // Sample point unreachable within 0 permille at 1 Mbit/s from 8 MHz (8 tq: 750/875 only).
    EXPECT_EQ(stm32_bxcan::solve_timing(8000000U, 1000000U, 800U, 0U, 0U, 1U, r), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::solve_timing(0U, 500000U, 875U, 50U, 0U, 1U, r), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 0U, 875U, 50U, 0U, 1U, r), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 500000U, 0U, 50U, 0U, 1U, r), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 500000U, 1000U, 50U, 0U, 1U, r),
              error::k_invalid);
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 500000U, 875U, 50U, 0U, 0U, r),
              error::k_invalid);
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 500000U, 875U, 50U, 0U, 5U, r),
              error::k_invalid);
}

TEST(BxcanTimingTest, ExplicitTimingRanges)
{
    using drv::can_bit_timing;
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 1U, 1U, 1U}), error::k_ok);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1024U, 16U, 8U, 4U}), error::k_ok);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{0U, 1U, 1U, 1U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1025U, 1U, 1U, 1U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 0U, 1U, 1U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 17U, 1U, 1U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 1U, 0U, 1U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 1U, 9U, 1U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 8U, 8U, 0U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 8U, 8U, 5U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 8U, 2U, 3U}), error::k_invalid);
    EXPECT_EQ(stm32_bxcan::validate_timing(can_bit_timing{1U, 2U, 8U, 3U}), error::k_invalid);
}

// ── lifecycle ────────────────────────────────────────────────

TEST_F(BxcanDriverTest, InitLoopbackProgramsBtrMcrAndStarts)
{
    stm32_bxcan can(desc, env);
    can_config cfg = loopback_config();
    cfg.auto_bus_off = true;
    cfg.no_auto_retransmit = true;
    cfg.tx_fifo_priority = true;
    cfg.rx_fifo_locked = true;
    cfg.auto_wakeup = true;
    cfg.debug_freeze = true;
    can1.bus_idle = false; // loopback synchronizes internally

    ASSERT_EQ(can.init(0U, cfg), error::k_ok);
    EXPECT_TRUE(can.is_initialized(0U));
    EXPECT_TRUE(can.is_started(0U));
    EXPECT_TRUE(sim.clocks.is_enabled(desc.instances[0].clock_token));

    const std::uint32_t base = static_cast<std::uint32_t>(desc.instances[0].base);
    // BRP=5, TS1=14, TS2=1, SJW=0, LBKM.
    EXPECT_EQ(sim.bus.peek32(base, k_btr), k_btr_lbkm | (1U << 20U) | (14U << 16U) | 5U);
    // DBF | ABOM | AWUM | NART | RFLM | TXFP, INRQ and SLEEP clear, TTCM clear.
    EXPECT_EQ(sim.bus.peek32(base, k_mcr), (1U << 16U) | 0x7CU);
    EXPECT_EQ(can1.msr & (k_msr_inak | k_msr_slak), 0U);

    drv::can_timing_result t{};
    ASSERT_EQ(can.timing(0U, t), error::k_ok);
    EXPECT_EQ(t.timing.prescaler, 6U);
    EXPECT_EQ(t.sample_point_permille, 888U);
    EXPECT_EQ(t.bitrate, 100000000U / (6U * 18U));
}

TEST_F(BxcanDriverTest, ModeBitsForEachMode)
{
    const std::array<std::pair<can_mode, std::uint32_t>, 4> cases{{
        {can_mode::normal, 0U},
        {can_mode::loopback, k_btr_lbkm},
        {can_mode::silent, k_btr_silm},
        {can_mode::silent_loopback, k_btr_lbkm | k_btr_silm},
    }};
    const std::uint32_t base = static_cast<std::uint32_t>(desc.instances[0].base);
    for (const auto& [mode, bits] : cases)
    {
        stm32_bxcan can(desc, env);
        can_config cfg = loopback_config();
        cfg.mode = mode;
        ASSERT_EQ(can.init(0U, cfg), error::k_ok);
        EXPECT_EQ(sim.bus.peek32(base, k_btr) & (k_btr_lbkm | k_btr_silm), bits);
        ASSERT_EQ(can.deinit(0U), error::k_ok);
    }
}

TEST_F(BxcanDriverTest, SolvedBitrateUsesClockGateFrequency)
{
    sim.clocks.set_clock_hz(desc.instances[0].clock_token, 54000000U);
    stm32_bxcan can(desc, env);
    can_config cfg{};
    cfg.mode = can_mode::loopback;
    cfg.bitrate = 500000U;
    ASSERT_EQ(can.init(0U, cfg), error::k_ok);
    const std::uint32_t base = static_cast<std::uint32_t>(desc.instances[0].base);
    EXPECT_EQ(sim.bus.peek32(base, k_btr) & 0x3FFFFFFU, (1U << 20U) | (14U << 16U) | 5U);
    drv::can_timing_result t{};
    ASSERT_EQ(can.timing(0U, t), error::k_ok);
    EXPECT_EQ(t.kernel_hz, 54000000U);
    EXPECT_EQ(t.bitrate, 500000U);
}

TEST_F(BxcanDriverTest, ValidationErrorsTouchNothing)
{
    stm32_bxcan can(desc, env);
    can_config cfg = loopback_config();
    cfg.time_triggered = true;
    EXPECT_EQ(can.init(0U, cfg), error::k_no_sys);

    cfg = loopback_config();
    cfg.timing.bs1_tq = 17U;
    EXPECT_EQ(can.init(0U, cfg), error::k_invalid);

    cfg = loopback_config();
    cfg.mode = static_cast<can_mode>(4U);
    EXPECT_EQ(can.init(0U, cfg), error::k_invalid);

    cfg = loopback_config();
    cfg.bitrate = 33333U;
    cfg.kernel_hz = 54000000U;
    EXPECT_EQ(can.init(0U, cfg), error::k_invalid);

    EXPECT_EQ(can.init(2U, loopback_config()), error::k_invalid);
    EXPECT_EQ(sim.bus.access_count(), 0U);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));

    hephaestus::core::environment empty{};
    stm32_bxcan bare(desc, empty);
    EXPECT_EQ(bare.init(0U, loopback_config()), error::k_invalid);

    // Every API rejects an uninitialized instance.
    can_frame f{};
    drv::can_tx_status ts{};
    drv::can_error_status es{};
    std::uint8_t n = 0U;
    EXPECT_EQ(can.transmit(0U, f), error::k_invalid);
    EXPECT_EQ(can.receive(0U, can_fifo::fifo0, f), error::k_invalid);
    EXPECT_EQ(can.abort(0U, 0U), error::k_invalid);
    EXPECT_EQ(can.tx_status(0U, 0U, ts), error::k_invalid);
    EXPECT_EQ(can.wait_tx(0U, 0U, 10U), error::k_invalid);
    EXPECT_EQ(can.pending(0U, can_fifo::fifo0, n), error::k_invalid);
    EXPECT_EQ(can.error_status(0U, es), error::k_invalid);
    EXPECT_EQ(can.clear_last_error(0U), error::k_invalid);
    EXPECT_EQ(can.enable_interrupts(0U, drv::can_irq::k_fifo0_pending, 5U), error::k_invalid);
    EXPECT_EQ(can.start(0U), error::k_invalid);
    EXPECT_EQ(can.stop(0U), error::k_invalid);
    EXPECT_EQ(can.recover_bus_off(0U), error::k_invalid);
    EXPECT_EQ(can.configure_filter(0U, drv::can_filter_config{}), error::k_invalid);
    EXPECT_EQ(can.set_filter_active(0U, 0U, true), error::k_invalid);
    EXPECT_EQ(can.set_filter_split(10U), error::k_invalid);
    EXPECT_EQ(can.filter_split(n), error::k_invalid);
    drv::can_timing_result t{};
    EXPECT_EQ(can.timing(0U, t), error::k_invalid);
    EXPECT_FALSE(can.tx_complete(0U, 0U));
    EXPECT_EQ(can.deinit(0U), error::k_ok);
    EXPECT_EQ(can.deinit(5U), error::k_invalid);
}

TEST_F(BxcanDriverTest, InitTimesOutWhenInakNeverSetsAndRollsBack)
{
    hephaestus::core::ownership_table<2U> owners(sim.irq_guard);
    stm32_bxcan can(desc, env, &owners, 7U);
    can1.inak_stuck_low = true;
    EXPECT_EQ(can.init(0U, loopback_config()), error::k_timed_out);
    EXPECT_FALSE(can.is_initialized(0U));
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
    EXPECT_EQ(owners.owner_of(0U), hephaestus::core::k_unowned);
    EXPECT_EQ(can.diagnostics(0U).timeouts, 1U);
    const std::uint32_t base = static_cast<std::uint32_t>(desc.instances[0].base);
    EXPECT_EQ(sim.bus.peek32(base, k_mcr), k_mcr_sleep);
}

TEST_F(BxcanDriverTest, NormalModeOnSilentBusTimesOutHeldInInit)
{
    stm32_bxcan can(desc, env);
    can_config cfg = loopback_config();
    cfg.mode = can_mode::normal;
    can1.bus_idle = false; // no 11 recessive bits seen on CANRX
    EXPECT_EQ(can.init(0U, cfg), error::k_timed_out);
    EXPECT_TRUE(can.is_initialized(0U));
    EXPECT_FALSE(can.is_started(0U));
    const std::uint32_t base = static_cast<std::uint32_t>(desc.instances[0].base);
    EXPECT_NE(sim.bus.peek32(base, k_mcr) & k_mcr_inrq, 0U);
    EXPECT_NE(can1.msr & k_msr_inak, 0U);
    EXPECT_TRUE(sim.clocks.is_enabled(desc.instances[0].clock_token));

    // Bus comes up: start() retries and succeeds.
    can1.bus_idle = true;
    EXPECT_EQ(can.start(0U), error::k_ok);
    EXPECT_TRUE(can.is_started(0U));
    EXPECT_EQ(can.deinit(0U), error::k_ok);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
}

// Regression: with a non-zero bitrate tolerance the solver ranked an exact-rate candidate whose
// sample point is out of tolerance first, then rejected it, although a candidate inside both
// tolerances exists. At 54 MHz / 1 Mbit/s no exact divider gives 80.0 % +/- 1.0 %.
TEST(BxcanTimingTest, SamplePointToleranceFiltersBeforeRanking)
{
    drv::can_timing_result r{};
    ASSERT_EQ(stm32_bxcan::solve_timing(54000000U, 1000000U, 800U, 10U, 20000U, 1U, r),
              error::k_ok);
    EXPECT_LE(r.bitrate_error_ppm, 20000U);
    EXPECT_GE(r.sample_point_permille, 790U);
    EXPECT_LE(r.sample_point_permille, 810U);
    // With an exact rate required there is still no solution.
    EXPECT_EQ(stm32_bxcan::solve_timing(54000000U, 1000000U, 800U, 10U, 0U, 1U, r),
              error::k_invalid);
}

// Regression: handle_tx_irq() acknowledges RQCP, which also clears TXOK/ALST/TERR. wait_tx and
// tx_complete must still report the result once the TX interrupt has run.
TEST_F(BxcanDriverTest, WaitTxSeesTheResultAfterTheTxIrqAcknowledgedIt)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    can1.auto_complete = false;
    can_frame f{};
    ASSERT_EQ(can.transmit(0U, f), 0);
    ASSERT_EQ(can.transmit(0U, f), 1);
    can1.complete(0U, 0x3U);        // RQCP | TXOK
    can1.complete(1U, 0x1U | 0x8U); // RQCP | TERR
    can.handle_tx_irq(0U);
    ASSERT_EQ(can1.status[0], 0U); // Hardware flags are gone.
    EXPECT_TRUE(can.tx_complete(0U, 0U));
    EXPECT_EQ(can.wait_tx(0U, 0U, 1000U), error::k_ok);
    EXPECT_TRUE(can.tx_complete(0U, 1U));
    EXPECT_EQ(can.wait_tx(0U, 1U, 1000U), error::k_io);
    drv::can_tx_status st{};
    ASSERT_EQ(can.tx_status(0U, 1U, st), error::k_ok);
    EXPECT_TRUE(st.transmit_error);

    // Reusing the mailbox drops the old result.
    ASSERT_EQ(can.transmit(0U, f), 0);
    ASSERT_EQ(can.tx_status(0U, 0U, st), error::k_ok);
    EXPECT_FALSE(st.request_complete);
    EXPECT_FALSE(can.tx_complete(0U, 0U));
}

TEST_F(BxcanDriverTest, BusFaultWhileStartingInsideInitRollsBack)
{
    hephaestus::core::ownership_table<2U> owners(sim.irq_guard);
    stm32_bxcan can(desc, env, &owners, 7U);
    // Find the access that leaves initialization mode (MCR write with INRQ clear) in a good init.
    sim.bus.clear_trace();
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    const auto trace = sim.bus.trace();
    std::size_t leave_init = trace.size();
    for (std::size_t i = 0U; i < trace.size(); ++i)
    {
        if (trace[i].is_write && trace[i].offset == k_mcr && (trace[i].value & 0x1U) == 0U)
        {
            leave_init = i;
        }
    }
    ASSERT_LT(leave_init, trace.size());
    ASSERT_EQ(can.deinit(0U), error::k_ok);

    sim.bus.inject_bus_fault_after(leave_init);
    EXPECT_EQ(can.init(0U, loopback_config()), error::k_io);
    EXPECT_FALSE(can.is_initialized(0U));
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
    EXPECT_EQ(owners.owner_of(0U), hephaestus::core::k_unowned);
    EXPECT_NE(sim.bus.peek32(desc.instances[0].base, k_mcr) & k_mcr_inrq, 0U); // INRQ requested
}

TEST_F(BxcanDriverTest, DescriptorWithMoreThan32FilterBanksIsRejected)
{
    drv::stm32_bxcan_descriptor wide = desc;
    wide.filter_bank_count = 33U;
    stm32_bxcan can(wide, env);
    EXPECT_EQ(can.init(0U, loopback_config()), error::k_invalid);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
}

TEST_F(BxcanDriverTest, BusFaultDuringInitReleasesClockAndLease)
{
    hephaestus::core::ownership_table<2U> owners(sim.irq_guard);
    stm32_bxcan can(desc, env, &owners, 7U);
    sim.bus.inject_bus_fault_after(0U);
    EXPECT_EQ(can.init(0U, loopback_config()), error::k_io);
    EXPECT_FALSE(can.is_initialized(0U));
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
    EXPECT_EQ(owners.owner_of(0U), hephaestus::core::k_unowned);

    // A fault later in the configuration writes also rolls back.
    sim.bus.inject_bus_fault_after(6U);
    EXPECT_EQ(can.init(0U, loopback_config()), error::k_io);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
    EXPECT_EQ(owners.owner_of(0U), hephaestus::core::k_unowned);
}

TEST_F(BxcanDriverTest, ClockEnableFailurePropagates)
{
    hephaestus::core::ownership_table<2U> owners(sim.irq_guard);
    stm32_bxcan can(desc, env, &owners, 7U);
    sim.clocks.inject_enable_error(desc.instances[0].clock_token, error::k_io);
    EXPECT_EQ(can.init(0U, loopback_config()), error::k_io);
    EXPECT_EQ(owners.owner_of(0U), hephaestus::core::k_unowned);

    // CAN2: CAN1 (filter) clock fails first.
    EXPECT_EQ(can.init(1U, loopback_config()), error::k_io);
    EXPECT_EQ(owners.owner_of(1U), hephaestus::core::k_unowned);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[1].clock_token));
}

TEST_F(BxcanDriverTest, OwnershipConflictAndDoubleInit)
{
    hephaestus::core::ownership_table<2U> owners(sim.irq_guard);
    stm32_bxcan a(desc, env, &owners, 7U);
    stm32_bxcan b(desc, env, &owners, 8U);
    ASSERT_EQ(a.init(0U, loopback_config()), error::k_ok);
    EXPECT_EQ(a.init(0U, loopback_config()), error::k_busy);
    EXPECT_EQ(b.init(0U, loopback_config()), error::k_busy);
    EXPECT_EQ(owners.owner_of(0U), 7U);
    // b owns CAN2; a may not move the shared filter split.
    ASSERT_EQ(b.init(1U, loopback_config()), error::k_ok);
    EXPECT_EQ(a.set_filter_split(10U), error::k_busy);
    EXPECT_EQ(b.deinit(1U), error::k_ok);
    EXPECT_EQ(a.set_filter_split(10U), error::k_ok);
    EXPECT_EQ(a.deinit(0U), error::k_ok);
    EXPECT_EQ(owners.owner_of(0U), hephaestus::core::k_unowned);
    EXPECT_EQ(b.init(0U, loopback_config()), error::k_ok);
    EXPECT_EQ(b.deinit(0U), error::k_ok);
}

TEST_F(BxcanDriverTest, Can2HoldsCan1ClockAndCan1StaysAwakeForCan2)
{
    stm32_bxcan can(desc, env);
    const std::uint32_t can1_clk = desc.instances[0].clock_token;
    const std::uint32_t can2_clk = desc.instances[1].clock_token;
    ASSERT_EQ(can.init(1U, loopback_config()), error::k_ok);
    EXPECT_TRUE(sim.clocks.is_enabled(can1_clk));
    EXPECT_TRUE(sim.clocks.is_enabled(can2_clk));

    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    // CAN1 deinit while CAN2 runs: CAN1 parks in init mode, its clock stays held by CAN2.
    ASSERT_EQ(can.deinit(0U), error::k_ok);
    EXPECT_NE(can1.msr & k_msr_inak, 0U);
    EXPECT_EQ(can1.msr & k_msr_slak, 0U);
    EXPECT_TRUE(sim.clocks.is_enabled(can1_clk));

    ASSERT_EQ(can.deinit(1U), error::k_ok);
    EXPECT_NE(can2.msr & k_msr_slak, 0U);
    EXPECT_FALSE(sim.clocks.is_enabled(can1_clk));
    EXPECT_FALSE(sim.clocks.is_enabled(can2_clk));

    // CAN1 alone goes to Sleep on deinit.
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    ASSERT_EQ(can.deinit(0U), error::k_ok);
    EXPECT_NE(can1.msr & k_msr_slak, 0U);
    EXPECT_EQ(can1.msr & k_msr_inak, 0U);
}

TEST_F(BxcanDriverTest, DeinitReportsSleepTimeout)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    can1.slak_stuck_low = true;
    // INAK was confirmed (off the bus, CANTX recessive), so a missing SLAK still releases.
    EXPECT_EQ(can.deinit(0U), error::k_timed_out);
    EXPECT_NE(can1.msr & k_msr_inak, 0U);
    EXPECT_FALSE(can.is_initialized(0U));
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
}

TEST_F(BxcanDriverTest, DeinitKeepsResourcesWhenInitializationModeIsNotConfirmed)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    can1.inak_stuck_low = true;
    EXPECT_EQ(can.deinit(0U), error::k_timed_out);
    EXPECT_TRUE(can.is_initialized(0U));
    EXPECT_TRUE(sim.clocks.is_enabled(desc.instances[0].clock_token));
    can1.inak_stuck_low = false;
    EXPECT_EQ(can.deinit(0U), error::k_ok);
    EXPECT_FALSE(can.is_initialized(0U));
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
}

TEST_F(BxcanDriverTest, StopStartAndManualBusOffRecovery)
{
    stm32_bxcan can(desc, env);
    can_config cfg = loopback_config();
    cfg.mode = can_mode::normal;
    ASSERT_EQ(can.init(0U, cfg), error::k_ok);
    sim.bus.poke32(desc.instances[0].base, k_esr, (255U << 16U) | 0x4U | 0x2U | 0x1U);
    drv::can_error_status es{};
    ASSERT_EQ(can.error_status(0U, es), error::k_ok);
    EXPECT_TRUE(es.bus_off);

    sim.bus.clear_trace();
    EXPECT_EQ(can.recover_bus_off(0U), error::k_ok);
    // INRQ set then cleared.
    std::vector<std::uint32_t> mcr_writes;
    for (const auto& rec : sim.bus.trace())
    {
        if (rec.is_write && rec.base == desc.instances[0].base && rec.offset == k_mcr)
        {
            mcr_writes.push_back(rec.value & k_mcr_inrq);
        }
    }
    ASSERT_EQ(mcr_writes.size(), 2U);
    EXPECT_EQ(mcr_writes[0], k_mcr_inrq);
    EXPECT_EQ(mcr_writes[1], 0U);
    EXPECT_TRUE(can.is_started(0U));

    EXPECT_EQ(can.stop(0U), error::k_ok);
    EXPECT_FALSE(can.is_started(0U));
    can1.bus_idle = false;
    EXPECT_EQ(can.start(0U), error::k_timed_out);
    can1.bus_idle = true;
    EXPECT_EQ(can.start(0U), error::k_ok);
    ASSERT_EQ(can.deinit(0U), error::k_ok);

    // With ABOM the hardware recovers by itself.
    cfg.auto_bus_off = true;
    ASSERT_EQ(can.init(0U, cfg), error::k_ok);
    EXPECT_EQ(can.recover_bus_off(0U), error::k_invalid);
    can1.inak_stuck_low = true;
    EXPECT_EQ(can.stop(0U), error::k_timed_out);
    // Not confirmed in initialization mode: still started, clock held, deinit refuses too.
    EXPECT_TRUE(can.is_started(0U));
    EXPECT_TRUE(can.is_initialized(0U));
    EXPECT_TRUE(sim.clocks.is_enabled(desc.instances[0].clock_token));
    EXPECT_EQ(can.deinit(0U), error::k_timed_out);
    EXPECT_TRUE(can.is_initialized(0U));
    can1.inak_stuck_low = false;
    EXPECT_EQ(can.stop(0U), error::k_ok);
    EXPECT_FALSE(can.is_started(0U));
    EXPECT_EQ(can.deinit(0U), error::k_ok);
    EXPECT_FALSE(sim.clocks.is_enabled(desc.instances[0].clock_token));
}

// ── transmit ─────────────────────────────────────────────────

TEST_F(BxcanDriverTest, TransmitStandardAndExtendedRegisterValues)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    can1.auto_complete = false;

    can_frame std_frame{};
    std_frame.id = 0x123U;
    std_frame.dlc = 8U;
    std_frame.data = {1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U};
    EXPECT_EQ(can.transmit(0U, std_frame), 0);

    can_frame ext_frame{};
    ext_frame.id = 0x1ABCDEF0U;
    ext_frame.extended = true;
    ext_frame.rtr = true;
    ext_frame.dlc = 0U;
    EXPECT_EQ(can.transmit(0U, ext_frame), 1);

    ASSERT_EQ(can1.sent.size(), 2U);
    EXPECT_EQ(can1.sent[0].rir, 0x123U << 21U);
    EXPECT_EQ(can1.sent[0].rdtr, 8U);
    EXPECT_EQ(can1.sent[0].rdlr, 0x04030201U);
    EXPECT_EQ(can1.sent[0].rdhr, 0x08070605U);
    EXPECT_EQ(can1.sent[1].rir, (0x1ABCDEF0U << 3U) | 0x4U | 0x2U);
    EXPECT_EQ(can1.sent[1].rdtr, 0U);
    const std::uint32_t base = static_cast<std::uint32_t>(desc.instances[0].base);
    EXPECT_EQ(sim.bus.peek32(base, k_ti0r) & 1U, 1U); // TXRQ pending

    EXPECT_EQ(can.transmit(0U, std_frame), 2);
    EXPECT_EQ(can.transmit(0U, std_frame), error::k_busy);
    EXPECT_EQ(can.diagnostics(0U).tx_requests, 3U);

    drv::can_tx_status st{};
    ASSERT_EQ(can.tx_status(0U, 1U, st), error::k_ok);
    EXPECT_FALSE(st.empty);
    EXPECT_FALSE(can.tx_complete(0U, 1U));

    // Mailbox 1 frees: next transmit takes it.
    can1.complete(1U, 0x3U);
    EXPECT_TRUE(can.tx_complete(0U, 1U));
    EXPECT_EQ(can.transmit(0U, std_frame), 1);
}

TEST_F(BxcanDriverTest, TransmitValidation)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    can_frame f{};
    f.id = 0x800U;
    EXPECT_EQ(can.transmit(0U, f), error::k_invalid);
    f.id = 0x7FFU;
    EXPECT_EQ(can.transmit(0U, f), 0);
    f.extended = true;
    f.id = 0x20000000U;
    EXPECT_EQ(can.transmit(0U, f), error::k_invalid);
    f.id = 0x1FFFFFFFU;
    f.dlc = 9U;
    EXPECT_EQ(can.transmit(0U, f), error::k_invalid);
    f.dlc = 8U;
    EXPECT_GE(can.transmit(0U, f), 0);
    EXPECT_EQ(can.abort(0U, 3U), error::k_invalid);
    drv::can_tx_status st{};
    EXPECT_EQ(can.tx_status(0U, 3U, st), error::k_invalid);
    EXPECT_EQ(can.wait_tx(0U, 3U, 10U), error::k_invalid);
    ASSERT_EQ(can.deinit(0U), error::k_ok);

    can_config silent = loopback_config();
    silent.mode = can_mode::silent;
    ASSERT_EQ(can.init(0U, silent), error::k_ok);
    f.dlc = 1U;
    EXPECT_EQ(can.transmit(0U, f), error::k_perm);
}

TEST_F(BxcanDriverTest, WaitTxOkFailureTimeoutAndAbort)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    can_frame f{};
    f.id = 0x10U;
    f.dlc = 1U;
    const std::int32_t mb = can.transmit(0U, f);
    ASSERT_EQ(mb, 0);
    EXPECT_EQ(can.wait_tx(0U, 0U, 100U), error::k_ok);

    can1.auto_complete = false;
    ASSERT_EQ(can.transmit(0U, f), 0);
    EXPECT_EQ(can.wait_tx(0U, 0U, 50U), error::k_timed_out);
    EXPECT_EQ(can.diagnostics(0U).timeouts, 1U);

    ASSERT_EQ(can.abort(0U, 0U), error::k_ok);
    drv::can_tx_status st{};
    ASSERT_EQ(can.tx_status(0U, 0U, st), error::k_ok);
    EXPECT_TRUE(st.empty);
    EXPECT_TRUE(st.request_complete);
    EXPECT_FALSE(st.ok);
    EXPECT_EQ(can.wait_tx(0U, 0U, 50U), error::k_io);

    // NART-style failure: arbitration lost and transmission error reported.
    ASSERT_EQ(can.transmit(0U, f), 0);
    can1.complete(0U, 0x1U | 0x4U | 0x8U);
    ASSERT_EQ(can.tx_status(0U, 0U, st), error::k_ok);
    EXPECT_TRUE(st.arbitration_lost);
    EXPECT_TRUE(st.transmit_error);
    EXPECT_EQ(can.wait_tx(0U, 0U, 50U), error::k_io);

    // ABRQ written alone: no rc_w1 status bit is written as 1.
    sim.bus.clear_trace();
    ASSERT_EQ(can.abort(0U, 2U), error::k_ok);
    const auto trace = sim.bus.trace();
    ASSERT_EQ(trace.size(), 1U);
    EXPECT_EQ(trace[0].value, 1U << 23U);

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(can.transmit(0U, f), error::k_io);
    EXPECT_EQ(can.abort(0U, 0U), error::k_io);
    EXPECT_EQ(can.tx_status(0U, 0U, st), error::k_io);
    EXPECT_EQ(can.wait_tx(0U, 0U, 10U), error::k_io);
}

// ── receive ──────────────────────────────────────────────────

TEST_F(BxcanDriverTest, LoopbackRoundTripAndFifoAccounting)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);

    can_frame rx{};
    EXPECT_EQ(can.receive(0U, can_fifo::fifo0, rx), error::k_no_data);

    can_frame tx{};
    tx.id = 0x1234567U;
    tx.extended = true;
    tx.dlc = 3U;
    tx.data = {0xAAU, 0xBBU, 0xCCU};
    ASSERT_EQ(can.transmit(0U, tx), 0);
    std::uint8_t n = 0U;
    ASSERT_EQ(can.pending(0U, can_fifo::fifo0, n), error::k_ok);
    EXPECT_EQ(n, 1U);

    ASSERT_EQ(can.receive(0U, can_fifo::fifo0, rx), error::k_ok);
    EXPECT_EQ(rx.id, 0x1234567U);
    EXPECT_TRUE(rx.extended);
    EXPECT_FALSE(rx.rtr);
    EXPECT_EQ(rx.dlc, 3U);
    EXPECT_EQ(rx.data[0], 0xAAU);
    EXPECT_EQ(rx.data[2], 0xCCU);
    EXPECT_EQ(rx.data[3], 0U);
    EXPECT_EQ(can.diagnostics(0U).rx_frames, 1U);
    EXPECT_EQ(can.receive(0U, can_fifo::fifo0, rx), error::k_no_data);

    // Four frames into a 3-deep FIFO: FULL then FOVR.
    tx.extended = false;
    tx.id = 0x55U;
    for (int i = 0; i < 4; ++i)
    {
        ASSERT_GE(can.transmit(0U, tx), 0);
    }
    ASSERT_EQ(can.pending(0U, can_fifo::fifo0, n), error::k_ok);
    EXPECT_EQ(n, 3U);
    for (int i = 0; i < 3; ++i)
    {
        ASSERT_EQ(can.receive(0U, can_fifo::fifo0, rx), error::k_ok);
        EXPECT_EQ(rx.id, 0x55U);
    }
    EXPECT_EQ(can.receive(0U, can_fifo::fifo0, rx), error::k_no_data);
    EXPECT_EQ(can.diagnostics(0U).fifo_overruns[0], 1U);
    EXPECT_EQ(can.diagnostics(0U).fifo_full[0], 1U);
    EXPECT_FALSE(can1.ovr[0]);
    EXPECT_FALSE(can1.full[0]);
}

TEST_F(BxcanDriverTest, ReceiveFifo1FilterIndexRtrAndLongDlc)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    // STID 0x7FF, RTR, DLC 15 (still 8 bytes), FMI 9.
    can1.push_rx(1U, bxcan_model::rx_entry{(0x7FFU << 21U) | 0x2U, 0xFU | (9U << 8U) | 0xBEEF0000U,
                                           0x44332211U, 0x88776655U});
    can_frame rx{};
    ASSERT_EQ(can.receive(0U, can_fifo::fifo1, rx), error::k_ok);
    EXPECT_EQ(rx.id, 0x7FFU);
    EXPECT_FALSE(rx.extended);
    EXPECT_TRUE(rx.rtr);
    EXPECT_EQ(rx.dlc, 8U);
    EXPECT_EQ(rx.filter_index, 9U);
    EXPECT_EQ(rx.data[0], 0x11U);
    EXPECT_EQ(rx.data[7], 0x88U);
    EXPECT_TRUE(can1.fifo[1].empty());

    EXPECT_EQ(can.receive(0U, static_cast<can_fifo>(2U), rx), error::k_invalid);
    std::uint8_t n = 0U;
    EXPECT_EQ(can.pending(0U, static_cast<can_fifo>(2U), n), error::k_invalid);

    can1.push_rx(1U, bxcan_model::rx_entry{});
    sim.bus.inject_bus_fault_after(1U);
    EXPECT_EQ(can.receive(0U, can_fifo::fifo1, rx), error::k_io);
    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(can.receive(0U, can_fifo::fifo1, rx), error::k_io);
    EXPECT_EQ(can.pending(0U, can_fifo::fifo1, n), error::k_io);
}

// ── filters ──────────────────────────────────────────────────

TEST_F(BxcanDriverTest, FilterRegisterValuesForEachScaleAndMode)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    const std::uint32_t fbase = static_cast<std::uint32_t>(desc.filter_base);

    // 32-bit mask, extended id with IDE+RTR must-match, FIFO1, bank 2.
    drv::can_filter_config f{};
    f.bank = 2U;
    f.scale = drv::can_filter_scale::single_32bit;
    f.mode = drv::can_filter_mode::id_mask;
    f.fifo = can_fifo::fifo1;
    f.ids[0] = drv::can_filter_id{0x18FF0000U, true, false};
    f.masks[0] = drv::can_filter_mask{0x1FFF0000U, true, true};
    ASSERT_EQ(can.configure_filter(0U, f), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 16U), (0x18FF0000U << 3U) | 0x4U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 20U), (0x1FFF0000U << 3U) | 0x4U | 0x2U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fs1r) & (1U << 2U), 1U << 2U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fm1r) & (1U << 2U), 0U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_ffa1r) & (1U << 2U), 1U << 2U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fa1r) & (1U << 2U), 1U << 2U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fmr) & k_fmr_finit, 0U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fmr), 0x2A1C0E00U); // CAN2SB and reserved bits kept

    // 32-bit list, two standard ids, one RTR, FIFO0, bank 3.
    f = drv::can_filter_config{};
    f.bank = 3U;
    f.mode = drv::can_filter_mode::id_list;
    f.ids[0] = drv::can_filter_id{0x100U, false, false};
    f.ids[1] = drv::can_filter_id{0x101U, false, true};
    ASSERT_EQ(can.configure_filter(0U, f), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 24U), 0x100U << 21U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 28U), (0x101U << 21U) | 0x2U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fm1r) & (1U << 3U), 1U << 3U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_ffa1r) & (1U << 3U), 0U);

    // 16-bit mask: std id A with mask, ext id B (EXID[17:15]) with mask, bank 4, inactive.
    f = drv::can_filter_config{};
    f.bank = 4U;
    f.scale = drv::can_filter_scale::dual_16bit;
    f.mode = drv::can_filter_mode::id_mask;
    f.activate = false;
    f.ids[0] = drv::can_filter_id{0x321U, false, false};
    f.masks[0] = drv::can_filter_mask{0x7F0U, true, false};
    f.ids[1] = drv::can_filter_id{(0x155U << 18U) | (0x5U << 15U), true, false};
    f.masks[1] = drv::can_filter_mask{(0x7FFU << 18U) | (0x7U << 15U), true, true};
    ASSERT_EQ(can.configure_filter(0U, f), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 32U),
              (0x321U << 5U) | (((0x7F0U << 5U) | 0x8U) << 16U));
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 36U),
              ((0x155U << 5U) | 0x8U | 0x5U) | (((0x7FFU << 5U) | 0x10U | 0x8U | 0x7U) << 16U));
    EXPECT_EQ(sim.bus.peek32(fbase, k_fs1r) & (1U << 4U), 0U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fa1r) & (1U << 4U), 0U);

    // 16-bit list: four standard ids, bank 5.
    f = drv::can_filter_config{};
    f.bank = 5U;
    f.scale = drv::can_filter_scale::dual_16bit;
    f.mode = drv::can_filter_mode::id_list;
    f.ids = {drv::can_filter_id{1U, false, false}, drv::can_filter_id{2U, false, true},
             drv::can_filter_id{3U, false, false}, drv::can_filter_id{4U, false, false}};
    ASSERT_EQ(can.configure_filter(0U, f), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 40U), (1U << 5U) | (((2U << 5U) | 0x10U) << 16U));
    EXPECT_EQ(sim.bus.peek32(fbase, k_f0r1 + 44U), (3U << 5U) | ((4U << 5U) << 16U));
    EXPECT_EQ(sim.bus.peek32(fbase, k_fm1r) & (1U << 5U), 1U << 5U);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fs1r) & (1U << 5U), 0U);

    // FINIT bracketed the scale/mode writes.
    sim.bus.clear_trace();
    ASSERT_EQ(can.configure_filter(0U, f), error::k_ok);
    const auto trace = sim.bus.trace();
    std::vector<std::uint32_t> fmr_writes;
    for (const auto& rec : trace)
    {
        if (rec.is_write && rec.offset == k_fmr)
        {
            fmr_writes.push_back(rec.value & k_fmr_finit);
        }
    }
    ASSERT_EQ(fmr_writes.size(), 2U);
    EXPECT_EQ(fmr_writes[0], k_fmr_finit);
    EXPECT_EQ(fmr_writes[1], 0U);

    ASSERT_EQ(can.set_filter_active(0U, 4U, true), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fa1r) & (1U << 4U), 1U << 4U);
    ASSERT_EQ(can.set_filter_active(0U, 4U, false), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(fbase, k_fa1r) & (1U << 4U), 0U);
}

TEST_F(BxcanDriverTest, FilterValidationAndBankRanges)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    ASSERT_EQ(can.init(1U, loopback_config()), error::k_ok);
    std::uint8_t split = 0U;
    ASSERT_EQ(can.filter_split(split), error::k_ok);
    EXPECT_EQ(split, 14U); // reset value of CAN2SB

    drv::can_filter_config f{};
    f.bank = 13U;
    EXPECT_EQ(can.configure_filter(0U, f), error::k_ok);
    f.bank = 14U;
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    EXPECT_EQ(can.configure_filter(1U, f), error::k_ok);
    f.bank = 13U;
    EXPECT_EQ(can.configure_filter(1U, f), error::k_invalid);
    f.bank = 27U;
    EXPECT_EQ(can.configure_filter(1U, f), error::k_ok);
    f.bank = 28U;
    EXPECT_EQ(can.configure_filter(1U, f), error::k_invalid);
    EXPECT_EQ(can.set_filter_active(1U, 28U, true), error::k_invalid);
    EXPECT_EQ(can.set_filter_active(0U, 20U, true), error::k_invalid);

    // Move the split: CAN1 gets banks 0..19.
    EXPECT_EQ(can.set_filter_split(0U), error::k_invalid);
    EXPECT_EQ(can.set_filter_split(28U), error::k_invalid);
    ASSERT_EQ(can.set_filter_split(20U), error::k_ok);
    ASSERT_EQ(can.filter_split(split), error::k_ok);
    EXPECT_EQ(split, 20U);
    EXPECT_EQ(sim.bus.peek32(desc.filter_base, k_fmr), 0x2A1C1400U);
    f.bank = 19U;
    EXPECT_EQ(can.configure_filter(0U, f), error::k_ok);
    EXPECT_EQ(can.configure_filter(1U, f), error::k_invalid);

    // Entry validation.
    f = drv::can_filter_config{};
    f.ids[0] = drv::can_filter_id{0x800U, false, false};
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    f.ids[0] = drv::can_filter_id{0x7FFU, false, false};
    f.masks[0].id_mask = 0x800U;
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    f.masks[0].id_mask = 0x7FFU;
    EXPECT_EQ(can.configure_filter(0U, f), error::k_ok);
    f.ids[0] = drv::can_filter_id{0x20000000U, true, false};
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    // 16-bit scale cannot hold EXID[14:0].
    f = drv::can_filter_config{};
    f.scale = drv::can_filter_scale::dual_16bit;
    f.mode = drv::can_filter_mode::id_list;
    f.ids[2] = drv::can_filter_id{0x1U, true, false};
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    f.ids[2] = drv::can_filter_id{0x8000U, true, false};
    EXPECT_EQ(can.configure_filter(0U, f), error::k_ok);
    f.mode = drv::can_filter_mode::id_mask;
    f.ids[1] = drv::can_filter_id{0x8000U, true, false};
    f.masks[1].id_mask = 0x4000U;
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    // Ids beyond the used count are ignored (32-bit mask uses ids[0] only).
    f = drv::can_filter_config{};
    f.ids[3] = drv::can_filter_id{0xFFFFFFFFU, false, false};
    EXPECT_EQ(can.configure_filter(0U, f), error::k_ok);
    f.scale = static_cast<drv::can_filter_scale>(2U);
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    f.scale = drv::can_filter_scale::single_32bit;
    f.mode = static_cast<drv::can_filter_mode>(2U);
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);
    f.mode = drv::can_filter_mode::id_mask;
    f.fifo = static_cast<can_fifo>(2U);
    EXPECT_EQ(can.configure_filter(0U, f), error::k_invalid);

    sim.bus.set_force_bus_fault(true);
    f.fifo = can_fifo::fifo0;
    EXPECT_EQ(can.configure_filter(0U, f), error::k_io);
    EXPECT_EQ(can.set_filter_active(0U, 0U, true), error::k_io);
    EXPECT_EQ(can.set_filter_split(12U), error::k_io);
    EXPECT_EQ(can.filter_split(split), error::k_io);
}

TEST(BxcanEncodeTest, FilterEncoders)
{
    EXPECT_EQ(stm32_bxcan::encode_filter32(0x7FFU, false, false, false), 0xFFE00000U);
    EXPECT_EQ(stm32_bxcan::encode_filter32(0x1FFFFFFFU, true, true, true), 0xFFFFFFFEU);
    EXPECT_EQ(stm32_bxcan::encode_filter16(0x7FFU, false, false, true), 0xFFF0U);
    EXPECT_EQ(stm32_bxcan::encode_filter16(0x1FFF8000U, true, true, false), 0xFFEFU);
}

// ── errors ───────────────────────────────────────────────────

TEST_F(BxcanDriverTest, ErrorStatusAndLecClear)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    const std::uintptr_t base = desc.instances[0].base;
    sim.bus.poke32(base, k_esr, (0x81U << 24U) | (0x60U << 16U) | (3U << 4U) | 0x3U);
    drv::can_error_status es{};
    ASSERT_EQ(can.error_status(0U, es), error::k_ok);
    EXPECT_EQ(es.rec, 0x81U);
    EXPECT_EQ(es.tec, 0x60U);
    EXPECT_EQ(es.last_error, drv::can_last_error::acknowledgment);
    EXPECT_FALSE(es.bus_off);
    EXPECT_TRUE(es.error_passive);
    EXPECT_TRUE(es.error_warning);

    ASSERT_EQ(can.clear_last_error(0U), error::k_ok);
    ASSERT_EQ(can.error_status(0U, es), error::k_ok);
    EXPECT_EQ(es.last_error, drv::can_last_error::none);
    EXPECT_EQ(es.tec, 0x60U); // counters are read-only

    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(can.error_status(0U, es), error::k_io);
    EXPECT_EQ(can.clear_last_error(0U), error::k_io);
}

// ── interrupts ───────────────────────────────────────────────

struct callback_log
{
    std::vector<std::pair<std::uint8_t, std::uint8_t>> tx;
    std::vector<bool> tx_ok;
    std::vector<std::pair<std::uint8_t, can_fifo>> rx;
    std::vector<drv::can_error_status> err;
    std::vector<std::uint8_t> err_instance;
    stm32_bxcan* drain{nullptr};
};

void on_tx(void* arg, std::uint8_t instance, std::uint8_t mailbox, const drv::can_tx_status& s)
{
    auto* log = static_cast<callback_log*>(arg);
    log->tx.emplace_back(instance, mailbox);
    log->tx_ok.push_back(s.ok);
}

void on_rx(void* arg, std::uint8_t instance, can_fifo fifo)
{
    auto* log = static_cast<callback_log*>(arg);
    log->rx.emplace_back(instance, fifo);
    if (log->drain != nullptr)
    {
        can_frame f{};
        while (log->drain->receive(instance, fifo, f) == error::k_ok)
        {
        }
    }
}

void on_err(void* arg, std::uint8_t instance, const drv::can_error_status& s)
{
    auto* log = static_cast<callback_log*>(arg);
    log->err.push_back(s);
    log->err_instance.push_back(instance);
}

TEST_F(BxcanDriverTest, EnableInterruptsArmsLinesAndIer)
{
    stm32_bxcan can(desc, env);
    ASSERT_EQ(can.init(1U, loopback_config()), error::k_ok);
    const std::uintptr_t base = desc.instances[1].base;
    EXPECT_EQ(can.enable_interrupts(1U, 1U << 7U, 5U), error::k_invalid);
    EXPECT_EQ(can.enable_interrupts(1U, 1U << 16U, 5U), error::k_invalid);

    ASSERT_EQ(can.enable_interrupts(1U,
                                    drv::can_irq::k_tx_mailbox_empty |
                                        drv::can_irq::k_fifo1_pending | drv::can_irq::k_bus_off,
                                    0x50U),
              error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base, k_ier), 0x1U | 0x10U | (1U << 10U) | (1U << 15U));
    EXPECT_TRUE(sim.irqs.is_enabled(63U));
    EXPECT_FALSE(sim.irqs.is_enabled(64U));
    EXPECT_TRUE(sim.irqs.is_enabled(65U));
    EXPECT_TRUE(sim.irqs.is_enabled(66U));
    EXPECT_EQ(sim.irqs.record(63U).priority, 0x50U);

    ASSERT_EQ(can.enable_interrupts(1U, drv::can_irq::k_fifo0_overrun, 0x50U), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base, k_ier), 0x8U);
    EXPECT_FALSE(sim.irqs.is_enabled(63U));
    EXPECT_TRUE(sim.irqs.is_enabled(64U));
    EXPECT_FALSE(sim.irqs.is_enabled(66U));

    ASSERT_EQ(can.disable_interrupts(1U), error::k_ok);
    EXPECT_EQ(sim.bus.peek32(base, k_ier), 0U);
    for (std::uint32_t irq = 63U; irq <= 66U; ++irq)
    {
        EXPECT_FALSE(sim.irqs.is_enabled(irq));
    }

    ASSERT_EQ(can.enable_interrupts(1U, drv::can_irq::k_fifo0_pending, 1U), error::k_ok);
    ASSERT_EQ(can.deinit(1U), error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(64U));
    EXPECT_EQ(sim.bus.peek32(base, k_ier), 0U);

    ASSERT_EQ(can.init(1U, loopback_config()), error::k_ok);
    sim.bus.set_force_bus_fault(true);
    EXPECT_EQ(can.enable_interrupts(1U, drv::can_irq::k_fifo0_pending, 1U), error::k_io);
    EXPECT_EQ(can.disable_interrupts(1U), error::k_io);
}

TEST_F(BxcanDriverTest, TxIrqClearsRqcpAndReportsEachMailbox)
{
    stm32_bxcan can(desc, env);
    callback_log log;
    ASSERT_EQ(can.set_callbacks(0U, drv::can_callbacks{on_tx, nullptr, nullptr, &log}),
              error::k_ok);
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    can1.auto_complete = false;
    can_frame f{};
    ASSERT_EQ(can.transmit(0U, f), 0);
    ASSERT_EQ(can.transmit(0U, f), 1);
    ASSERT_EQ(can.transmit(0U, f), 2);
    can1.complete(0U, 0x3U);
    can1.complete(2U, 0x1U | 0x8U);

    can.handle_tx_irq(0U);
    ASSERT_EQ(log.tx.size(), 2U);
    EXPECT_EQ(log.tx[0], std::make_pair(std::uint8_t{0U}, std::uint8_t{0U}));
    EXPECT_EQ(log.tx[1], std::make_pair(std::uint8_t{0U}, std::uint8_t{2U}));
    EXPECT_TRUE(log.tx_ok[0]);
    EXPECT_FALSE(log.tx_ok[1]);
    EXPECT_EQ(can1.status[0], 0U);
    EXPECT_EQ(can1.status[2], 0U);

    can.handle_tx_irq(0U); // nothing left
    EXPECT_EQ(log.tx.size(), 2U);
    can.handle_tx_irq(1U); // uninitialized instance ignored
    EXPECT_EQ(log.tx.size(), 2U);
}

TEST_F(BxcanDriverTest, RxIrqDispatchCountsFlagsAndMasksWithoutCallback)
{
    stm32_bxcan can(desc, env);
    callback_log log;
    log.drain = &can;
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    ASSERT_EQ(can.set_callbacks(0U, drv::can_callbacks{nullptr, on_rx, nullptr, &log}),
              error::k_ok);
    ASSERT_EQ(can.enable_interrupts(0U,
                                    drv::can_irq::k_fifo0_pending | drv::can_irq::k_fifo1_pending |
                                        drv::can_irq::k_fifo1_overrun,
                                    1U),
              error::k_ok);

    for (int i = 0; i < 4; ++i)
    {
        can1.push_rx(1U, bxcan_model::rx_entry{0x10U << 21U, 0U, 0U, 0U});
    }
    can.handle_rx1_irq(0U);
    ASSERT_EQ(log.rx.size(), 1U);
    EXPECT_EQ(log.rx[0].second, can_fifo::fifo1);
    EXPECT_TRUE(can1.fifo[1].empty());
    EXPECT_FALSE(can1.ovr[1]);
    EXPECT_EQ(can.diagnostics(0U).fifo_overruns[1], 1U);
    EXPECT_EQ(can.diagnostics(0U).fifo_full[1], 1U);
    EXPECT_EQ(can.diagnostics(0U).rx_frames, 3U);

    // Empty FIFO: no callback.
    can.handle_rx0_irq(0U);
    EXPECT_EQ(log.rx.size(), 1U);

    // No callback registered: frame stays, FMPIE0 is masked to stop a level-IRQ storm.
    ASSERT_EQ(can.set_callbacks(0U, drv::can_callbacks{}), error::k_ok);
    can1.push_rx(0U, bxcan_model::rx_entry{});
    can.handle_rx0_irq(0U);
    EXPECT_EQ(can1.fifo[0].size(), 1U);
    const std::uintptr_t base = desc.instances[0].base;
    EXPECT_EQ(sim.bus.peek32(base, k_ier), 0x10U | 0x40U);
}

TEST_F(BxcanDriverTest, SceIrqReportsErrorStatusAndClearsFlags)
{
    stm32_bxcan can(desc, env);
    callback_log log;
    ASSERT_EQ(can.init(1U, loopback_config()), error::k_ok);
    ASSERT_EQ(can.set_callbacks(1U, drv::can_callbacks{nullptr, nullptr, on_err, &log}),
              error::k_ok);
    const std::uintptr_t base = desc.instances[1].base;

    can2.msr |= k_msr_erri | (1U << 3U);
    sim.bus.poke32(base, k_esr, (0xF8U << 16U) | (6U << 4U) | 0x7U);
    can.handle_sce_irq(1U);
    ASSERT_EQ(log.err.size(), 1U);
    EXPECT_EQ(log.err_instance[0], 1U);
    EXPECT_TRUE(log.err[0].bus_off);
    EXPECT_TRUE(log.err[0].error_passive);
    EXPECT_TRUE(log.err[0].error_warning);
    EXPECT_EQ(log.err[0].tec, 0xF8U);
    EXPECT_EQ(log.err[0].last_error, drv::can_last_error::crc);
    EXPECT_EQ(can2.msr & k_msr_w1c, 0U);
    EXPECT_EQ(can.diagnostics(1U).error_irqs, 1U);

    // WKUI alone: cleared, no error callback.
    can2.msr |= 1U << 3U;
    can.handle_sce_irq(1U);
    EXPECT_EQ(log.err.size(), 1U);
    EXPECT_EQ(can2.msr & k_msr_w1c, 0U);

    // Bus fault in the handler: nothing reported.
    can2.msr |= k_msr_erri;
    sim.bus.set_force_bus_fault(true);
    can.handle_sce_irq(1U);
    can.handle_rx0_irq(1U);
    can.handle_tx_irq(1U);
    EXPECT_EQ(log.err.size(), 1U);
    sim.bus.set_force_bus_fault(false);

    EXPECT_EQ(can.set_callbacks(2U, drv::can_callbacks{}), error::k_invalid);
}

TEST_F(BxcanDriverTest, LoopbackEndToEndThroughIrqs)
{
    stm32_bxcan can(desc, env);
    callback_log log;
    log.drain = &can;
    ASSERT_EQ(can.init(0U, loopback_config()), error::k_ok);
    drv::can_filter_config f{};
    f.bank = 0U; // accept-all mask filter
    ASSERT_EQ(can.configure_filter(0U, f), error::k_ok);
    ASSERT_EQ(can.set_callbacks(0U, drv::can_callbacks{on_tx, on_rx, on_err, &log}), error::k_ok);
    ASSERT_EQ(can.enable_interrupts(
                  0U, drv::can_irq::k_tx_mailbox_empty | drv::can_irq::k_fifo0_pending, 2U),
              error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(19U));
    EXPECT_TRUE(sim.irqs.is_enabled(20U));

    can_frame tx{};
    tx.id = 0x42U;
    tx.dlc = 2U;
    tx.data = {0xDEU, 0xADU};
    ASSERT_EQ(can.transmit(0U, tx), 0);
    can.handle_tx_irq(0U);
    can.handle_rx0_irq(0U);
    ASSERT_EQ(log.tx.size(), 1U);
    EXPECT_TRUE(log.tx_ok[0]);
    ASSERT_EQ(log.rx.size(), 1U);
    EXPECT_EQ(can.diagnostics(0U).rx_frames, 1U);
    ASSERT_EQ(can.deinit(0U), error::k_ok);
    EXPECT_FALSE(sim.irqs.is_enabled(19U));
    EXPECT_FALSE(sim.irqs.is_enabled(20U));
}

} // namespace
