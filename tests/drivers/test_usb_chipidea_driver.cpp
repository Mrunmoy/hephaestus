// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/usb_chipidea.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>

namespace
{

using namespace hephaestus::drivers;
using namespace hephaestus::hal;
using namespace hephaestus::sim;

constexpr std::uint32_t k_cmd = 0x140U;
constexpr std::uint32_t k_sts = 0x144U;
constexpr std::uint32_t k_ulpi_view = 0x170U;
constexpr std::uint32_t k_port_sc = 0x184U;
constexpr std::uint32_t k_otg_sc = 0x1A4U;
constexpr std::uint32_t k_endpt_setup_stat = 0x1ACU;
constexpr std::uint32_t k_endpt_prime = 0x1B0U;
constexpr std::uint32_t k_endpt_complete = 0x1BCU;
constexpr std::uint32_t k_endpt_ctrl1 = 0x1C4U;

struct fake_chipidea_hooks final : public chipidea_board_hooks
{
    std::uint32_t last_clk_bit = 0xFFFFFFFFU;
    std::uint32_t last_rst_mask = 0xFFFFFFFFU;
    std::uint32_t clk_calls = 0U;
    std::uint32_t rst_calls = 0U;
    std::uint32_t phy_rst_calls = 0U;

    void enable_controller_clock(hephaestus::core::mmio_bus&,
                                 const chipidea_controller_cfg& cfg) noexcept override
    {
        ++clk_calls;
        last_clk_bit = cfg.clk_bit;
        last_rst_mask = cfg.rst_mask;
    }

    void pulse_usb_reset(hephaestus::core::mmio_bus&, const chipidea_controller_cfg& cfg,
                         const hephaestus::core::monotonic_clock&) noexcept override
    {
        ++rst_calls;
        last_rst_mask = cfg.rst_mask;
    }

    void reset_board_phy(hephaestus::core::mmio_bus&, const chipidea_controller_cfg&,
                         const hephaestus::core::monotonic_clock&) noexcept override
    {
        ++phy_rst_calls;
    }
};

struct chipidea_dev_storage
{
    alignas(2048) chipidea_dqh qh_table[chipidea_device_arena::k_qh_count] = {};
    alignas(32) chipidea_dtd dtds[chipidea_device_arena::k_qh_count] = {};
    alignas(64) std::uint8_t
        bufs[chipidea_device_arena::k_qh_count][chipidea_device_arena::k_max_packet] = {};

    chipidea_device_arena as_arena() noexcept
    {
        return chipidea_device_arena{
            .qh_table = qh_table,
            .dtds = dtds,
            .ep_bufs = bufs,
        };
    }
};

struct chipidea_host_storage
{
    alignas(32) chipidea_ehci_qh qh = {};
    alignas(32) chipidea_ehci_qtd qtds[chipidea_host_arena::k_qtd_count] = {};
    alignas(32) std::uint8_t setup_buf[8] = {};
    alignas(32) std::uint8_t ctrl_buf[chipidea_host_arena::k_ctrl_buf_size] = {};
    alignas(32) std::uint8_t bulk_bounce[chipidea_host_arena::k_bulk_bounce_size] = {};

    chipidea_host_arena as_arena() noexcept
    {
        return chipidea_host_arena{
            .qh = &qh,
            .qtds = qtds,
            .setup_buf = setup_buf,
            .ctrl_buf = ctrl_buf,
            .bulk_bounce = bulk_bounce,
        };
    }
};

std::size_t count_cache_ops(const sim_dma_cache_ops& cache, sim_dma_cache_ops::cache_op::kind k)
{
    std::size_t count = 0U;
    for (const auto& op : cache.ops())
    {
        if (op.type == k)
        {
            ++count;
        }
    }
    return count;
}

TEST(ChipideaConfigRegression, Usb0UsesAperClkBit2NotBit3)
{
    EXPECT_EQ(k_zynq7000_usb0_cfg.usb_base, 0xE0002000U);
    EXPECT_EQ(k_zynq7000_usb0_cfg.clk_bit, 2U);
    EXPECT_EQ(k_zynq7000_usb0_cfg.rst_mask, 1U);
    EXPECT_EQ(k_zynq7000_usb0_cfg.gic_irq, 53U);

    EXPECT_EQ(k_zynq7000_usb1_cfg.usb_base, 0xE0003000U);
    EXPECT_EQ(k_zynq7000_usb1_cfg.clk_bit, 3U);
    EXPECT_EQ(k_zynq7000_usb1_cfg.rst_mask, 2U);
    EXPECT_EQ(k_zynq7000_usb1_cfg.gic_irq, 76U);
}

class chipidea_driver_test : public ::testing::Test
{
protected:
    void setup_usb_window(std::uintptr_t base)
    {
        sim.bus.add_window(base, 0x1000U, "chipidea");
        sim.bus.set_register_rule(base, k_sts, register_rule{.w1c_mask = 0xFFFFFFFFU});
        sim.bus.set_register_rule(base, k_endpt_complete, register_rule{.w1c_mask = 0xFFFFFFFFU});
        sim.bus.set_register_rule(base, k_endpt_setup_stat, register_rule{.w1c_mask = 0xFFFFFFFFU});
        sim.bus.set_write_hook(
            base,
            [this, base](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
            {
                if (off == k_cmd)
                {
                    reg_word &= ~(1U << 1U);
                    if ((val & (1U << 0U)) == 0U)
                    {
                        sim.bus.poke32(base, k_sts, sim.bus.peek32(base, k_sts) | (1U << 12U));
                    }
                    else
                    {
                        sim.bus.poke32(base, k_sts, sim.bus.peek32(base, k_sts) & ~(1U << 12U));
                    }
                }
                else if (off == k_ulpi_view)
                {
                    const std::uint8_t uaddr = static_cast<std::uint8_t>((val >> 16U) & 0x3FU);
                    const bool is_write = (val & (1U << 29U)) != 0U;
                    const bool is_run = (val & (1U << 30U)) != 0U;
                    if (is_run)
                    {
                        if (is_write)
                        {
                            if (uaddr == 0x05U)
                            {
                                ulpi_regs[0x04U] |= static_cast<std::uint8_t>(val & 0xFFU);
                            }
                            else if (uaddr == 0x06U)
                            {
                                ulpi_regs[0x04U] &= static_cast<std::uint8_t>(~(val & 0xFFU));
                            }
                            else if (uaddr == 0x0BU)
                            {
                                ulpi_regs[0x0AU] |= static_cast<std::uint8_t>(val & 0xFFU);
                            }
                            else if (uaddr == 0x0CU)
                            {
                                ulpi_regs[0x0AU] &= static_cast<std::uint8_t>(~(val & 0xFFU));
                            }
                            else
                            {
                                ulpi_regs[uaddr] = static_cast<std::uint8_t>(val & 0xFFU);
                            }
                        }
                        else
                        {
                            reg_word = (val & ~(0xFFU << 8U)) |
                                       (static_cast<std::uint32_t>(ulpi_regs[uaddr]) << 8U);
                        }
                    }
                    reg_word &= ~((1U << 30U) | (1U << 31U));
                }
                else if (off == k_port_sc)
                {
                    if ((val & (1U << 8U)) == 0U && (val & 1U) != 0U)
                    {
                        reg_word |= (1U << 2U);
                    }
                }
                else if (off == k_endpt_prime)
                {
                    reg_word = 0U;
                }
            });

        ulpi_regs[0x00U] = 0x51U;
        ulpi_regs[0x01U] = 0x04U;
        ulpi_regs[0x02U] = 0x09U;
        ulpi_regs[0x03U] = 0x15U;
    }

    sim_environment sim;
    fake_chipidea_hooks hooks;
    std::uint8_t ulpi_regs[64] = {};
};

TEST_F(chipidea_driver_test, HostUsesUsb0ClkBit2AndCompletesMscAndHandlesErrors)
{
    const std::uintptr_t base = k_zynq7000_usb0_cfg.usb_base;
    setup_usb_window(base);
    chipidea_host_storage storage;

    bool inject_error = false;
    bool inject_stall = false;
    sim.bus.set_read_hook(
        base,
        [&](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
        {
            if (off == k_sts && !inject_stall)
            {
                for (std::uint32_t i = 0; i < chipidea_host_arena::k_qtd_count; ++i)
                {
                    if ((storage.qtds[i].token & (1U << 7U)) != 0U)
                    {
                        storage.qtds[i].token &= ~(1U << 7U);
                        storage.qtds[i].token &= ~(0x7FFFU << 16U);
                        if (inject_error)
                        {
                            storage.qtds[i].token |= (1U << 6U);
                        }
                        if (((storage.qtds[i].token >> 8U) & 0x3U) == 1U &&
                            storage.qtds[i].buffer[0] != 0U)
                        {
                            if (storage.setup_buf[1] == 6U && storage.setup_buf[3] == 1U)
                            {
                                storage.ctrl_buf[0] = 18U;
                                storage.ctrl_buf[1] = 1U;
                                storage.ctrl_buf[7] = 64U;
                            }
                            else if (storage.setup_buf[1] == 6U && storage.setup_buf[3] == 2U)
                            {
                                const std::uint8_t msc_cfg[32] = {
                                    9U,  2U, 32U, 0U, 1U, 1U,    0U, 0x80U, 50U, 9U,    4U,
                                    0U,  0U, 2U,  8U, 6U, 0x50U, 0U, 7U,    5U,  0x81U, 2U,
                                    64U, 0U, 0U,  7U, 5U, 0x02U, 2U, 64U,   0U,  0U,
                                };
                                std::memcpy(storage.ctrl_buf, msc_cfg, sizeof(msc_cfg));
                            }
                        }
                    }
                }
            }
            return stored;
        });

    chipidea_host host(k_zynq7000_usb0_cfg, sim.as_env(), hooks, storage.as_arena());
    ASSERT_EQ(host.init(), error::k_ok);
    EXPECT_EQ(storage.qh.horiz_link & 0x6U, 0x2U);
    EXPECT_EQ(hooks.last_clk_bit, 2U);
    EXPECT_EQ(hooks.phy_rst_calls, 1U);
    EXPECT_EQ(host.debug_hcint(0U) >> 24U, 0x51U);

    EXPECT_EQ(host.wait_device(1U), error::k_timed_out);

    sim.bus.poke32(base, k_port_sc, 1U | (2U << 26U));
    ASSERT_EQ(host.wait_device(5U), error::k_ok);
    EXPECT_TRUE(host.device_present());

    usb_host_msc_info msc{};
    ASSERT_EQ(host.enumerate_msc(&msc), error::k_ok);
    EXPECT_EQ(msc.address, 1U);
    EXPECT_EQ(msc.bulk_in_ep, 1U);
    EXPECT_EQ(msc.bulk_out_ep, 2U);

    struct unaligned_wrap
    {
        std::uint8_t guard0 = 0xAAU;
        std::uint8_t data[17] = {'U', 'S', 'B', 'C', 1U, 2U, 3U};
        std::uint8_t guard1 = 0x55U;
    } stack_buf;

    const std::size_t cleans = count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::clean);
    const std::size_t invs =
        count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::invalidate);
    EXPECT_EQ(host.bulk_out(msc.bulk_out_ep, stack_buf.data, sizeof(stack_buf.data)), 17);
    EXPECT_EQ(host.bulk_in(msc.bulk_in_ep, stack_buf.data, sizeof(stack_buf.data)), 17);
    EXPECT_EQ(stack_buf.guard0, 0xAAU);
    EXPECT_EQ(stack_buf.guard1, 0x55U);
    EXPECT_GT(count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::clean), cleans);
    EXPECT_GT(count_cache_ops(sim.cache, sim_dma_cache_ops::cache_op::kind::invalidate), invs);

    inject_error = true;
    EXPECT_EQ(host.bulk_out(msc.bulk_out_ep, stack_buf.data, 4U), error::k_io);

    inject_error = false;
    inject_stall = true;
    EXPECT_EQ(host.control(usb_setup_packet{0x80U, 6U, 0x0100U, 0U, 8U}, stack_buf.data, 8U),
              error::k_timed_out);

    host.stop();
    EXPECT_FALSE(host.device_present());
}

TEST_F(chipidea_driver_test, DeviceSelectControllerTripwireEnumerateBulkAndIrq)
{
    setup_usb_window(k_zynq7000_usb0_cfg.usb_base);
    setup_usb_window(k_zynq7000_usb1_cfg.usb_base);
    chipidea_dev_storage storage;

    chipidea_device dev(k_zynq7000_usb1_cfg, sim.as_env(), hooks, storage.as_arena());
    EXPECT_EQ(dev.active_cfg().clk_bit, 3U);

    dev.select_controller(0U);
    EXPECT_EQ(dev.active_cfg().clk_bit, 2U);
    EXPECT_EQ(dev.active_cfg().gic_irq, 53U);

    ASSERT_EQ(dev.init(usb_device_config{}), error::k_ok);
    EXPECT_EQ(hooks.last_clk_bit, 2U);

    sim.bus.poke32(k_zynq7000_usb0_cfg.usb_base, k_otg_sc, 0U);
    EXPECT_EQ(dev.start(), error::k_again);

    sim.bus.poke32(k_zynq7000_usb0_cfg.usb_base, k_otg_sc, (1U << 8U) | (1U << 11U));
    ASSERT_EQ(dev.start(), error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(53U));

    sim.bus.poke32(k_zynq7000_usb0_cfg.usb_base, k_sts, 1U << 6U);
    EXPECT_TRUE(dev.handle_irq(53U));
    EXPECT_FALSE(dev.handle_irq(76U));

    usb_device_event ev = usb_device_event::none;
    ASSERT_EQ(dev.poll_event(&ev), error::k_ok);
    EXPECT_EQ(ev, usb_device_event::reset);
    ASSERT_EQ(dev.poll_event(&ev), error::k_ok);
    EXPECT_EQ(ev, usb_device_event::enumerated);
    EXPECT_TRUE(dev.enumerated());

    const std::uint8_t set_cfg[8] = {0x00U, 0x09U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};
    std::memcpy(storage.qh_table[0].setup, set_cfg, 8U);
    sim.bus.poke32(k_zynq7000_usb0_cfg.usb_base, k_endpt_setup_stat, 1U);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);
    EXPECT_EQ(dev.ep0_get_configuration(), 1U);
    EXPECT_NE(sim.bus.peek32(k_zynq7000_usb0_cfg.usb_base, k_endpt_ctrl1) & (1U << 7U), 0U);

    std::uint8_t last_raw[8] = {};
    EXPECT_EQ(dev.last_setup(last_raw), 1U);
    EXPECT_EQ(last_raw[1], 0x09U);

    const std::uint8_t tx_msg[4] = {0xCA, 0xFE, 0xBA, 0xBE};
    ASSERT_EQ(dev.bulk_transmit_ep1(tx_msg, 4U), 4);
    EXPECT_EQ(dev.bulk_transmit_ep1(tx_msg, 4U), error::k_busy);
    storage.dtds[3].token &= ~(1U << 7U);
    EXPECT_TRUE(dev.bulk_tx_ready(1U));

    const std::uint8_t rx_msg[4] = {0x11, 0x22, 0x33, 0x44};
    std::memcpy(storage.bufs[2], rx_msg, 4U);
    storage.dtds[2].token = (0U << 16U);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);
    std::uint8_t out_rx[64] = {};
    ASSERT_EQ(dev.bulk_receive_ep1(out_rx, sizeof(out_rx)), 64);
    EXPECT_EQ(out_rx[0], 0x11U);
    EXPECT_EQ(out_rx[3], 0x44U);

    dev.stop();
    EXPECT_FALSE(sim.irqs.is_enabled(53U));

    // Verify ULPI PHY ID read preserves High-Speed capable PORTSC1 (does not force PFSC bit 24).
    sim.bus.poke32(k_zynq7000_usb0_cfg.usb_base, k_port_sc, 0U);
    EXPECT_EQ(dev.phy_id(), 0x51040915U);
    const std::uint32_t portsc = sim.bus.peek32(k_zynq7000_usb0_cfg.usb_base, k_port_sc);
    EXPECT_NE(portsc & (1U << 31U), 0U);
    EXPECT_EQ(portsc & (1U << 24U), 0U);
}

} // namespace
