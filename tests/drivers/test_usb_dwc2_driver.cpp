// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/usb_dwc2.hpp"
#include "hephaestus/drivers/usb_msc_legacy.hpp"
#include "sim_env.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

namespace
{

using namespace hephaestus::drivers;
using namespace hephaestus::hal;
using namespace hephaestus::sim;

constexpr std::uint32_t k_gusbcfg = 0x00CU;
constexpr std::uint32_t k_grstctl = 0x010U;
constexpr std::uint32_t k_gintsts = 0x014U;
constexpr std::uint32_t k_grxstsp = 0x020U;
constexpr std::uint32_t k_gccfg = 0x038U;
constexpr std::uint32_t k_dcfg = 0x800U;
constexpr std::uint32_t k_dctl = 0x804U;
constexpr std::uint32_t k_diepint0 = 0x908U;
constexpr std::uint32_t k_diepctl1 = 0x920U;
constexpr std::uint32_t k_doepint0 = 0xB08U;
constexpr std::uint32_t k_doepctl1 = 0xB20U;

struct fake_dwc2_hooks final : public dwc2_board_hooks
{
    std::uint32_t core_hz = 168000000U;
    std::uint32_t prep_calls = 0U;
    std::uint32_t disable_calls = 0U;

    void prepare_device(hephaestus::core::mmio_bus&,
                        hephaestus::core::clock_gate*) noexcept override
    {
        ++prep_calls;
    }

    void disable_clocks(hephaestus::core::clock_gate*) noexcept override
    {
        ++disable_calls;
    }

    std::uint32_t read_core_clock_hz() const noexcept override
    {
        return core_hz;
    }
};

struct fake_dwc2_host_hooks final : public dwc2_host_board_hooks
{
    std::int32_t enable_status = error::k_ok;
    std::uint32_t enable_calls = 0U;
    std::uint32_t disable_calls = 0U;

    std::int32_t enable_clocks_and_pins(hephaestus::core::mmio_bus&,
                                        hephaestus::core::clock_gate*) noexcept override
    {
        ++enable_calls;
        return enable_status;
    }

    void disable_clocks(hephaestus::core::clock_gate*) noexcept override
    {
        ++disable_calls;
    }
};

class dwc2_device_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        setup_controller(k_stm32f407_usb_fs_device_desc);
    }

    void setup_controller(const dwc2_device_desc& desc)
    {
        base = desc.otg_base;
        sim.bus.add_window(base, 0x4000U, "dwc2_otg");
        sim.bus.poke32(base, k_grstctl, 1U << 31U);
        sim.bus.set_register_rule(base, k_gintsts, register_rule{.w1c_mask = 0xFFFFFFFFU});
        sim.bus.set_register_rule(base, k_diepint0, register_rule{.w1c_mask = 0xFFFFFFFFU});
        sim.bus.set_register_rule(base, k_doepint0, register_rule{.w1c_mask = 0xFFFFFFFFU});
        sim.bus.set_register_rule(base, 0x928U, register_rule{.w1c_mask = 0xFFFFFFFFU});

        sim.bus.set_write_hook(
            base,
            [this](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
            {
                if (off == k_grstctl)
                {
                    if (clear_csrst_on_write)
                    {
                        reg_word &= ~((1U << 0U) | (1U << 4U) | (1U << 5U));
                    }
                    reg_word |= (1U << 31U);
                }
                else if (off == k_gusbcfg && clear_cmod_on_fdmod && (val & (1U << 30U)) != 0U)
                {
                    sim.bus.poke32(base, k_gintsts, sim.bus.peek32(base, k_gintsts) & ~1U);
                }
                else if (off == k_diepint0 && (val & 1U) != 0U)
                {
                    sim.bus.poke32(base, 0x900U, sim.bus.peek32(base, 0x900U) & ~(1U << 31U));
                }
                else if (off == 0x1000U)
                {
                    ep0_tx_words.push_back(val);
                }
                else if (off == 0x2000U)
                {
                    ep1_tx_words.push_back(val);
                }
            });

        sim.bus.set_read_hook(
            base,
            [this](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
            {
                if (off == k_gintsts)
                {
                    return rx_fifo_words.empty() ? (stored & ~(1U << 4U)) : (stored | (1U << 4U));
                }
                if ((off == k_grxstsp || off == 0x1000U) && !rx_fifo_words.empty())
                {
                    const std::uint32_t w = rx_fifo_words.front();
                    rx_fifo_words.pop_front();
                    return w;
                }
                if (off == 0x918U || off == 0x938U)
                {
                    return 64U;
                }
                return stored;
            });
    }

    void push_setup_packet(const std::uint8_t raw[8])
    {
        const std::uint32_t status = (6U << 17U) | (8U << 4U) | 0U;
        rx_fifo_words.push_back(status);
        std::uint32_t w0 = 0U;
        std::uint32_t w1 = 0U;
        std::memcpy(&w0, raw, 4U);
        std::memcpy(&w1, raw + 4U, 4U);
        rx_fifo_words.push_back(w0);
        rx_fifo_words.push_back(w1);
        sim.bus.poke32(base, k_gintsts, sim.bus.peek32(base, k_gintsts) | (1U << 4U));
        sim.bus.poke32(base, k_doepint0, sim.bus.peek32(base, k_doepint0) | (1U << 3U));
    }

    std::uintptr_t base = 0U;
    sim_environment sim;
    fake_dwc2_hooks hooks;
    bool clear_csrst_on_write = true;
    bool clear_cmod_on_fdmod = true;
    std::deque<std::uint32_t> rx_fifo_words;
    std::vector<std::uint32_t> ep0_tx_words;
    std::vector<std::uint32_t> ep1_tx_words;
};

TEST_F(dwc2_device_test, ValidatesFifoBudgetAndResetTimeouts)
{
    dwc2_device dev(k_stm32f407_usb_fs_device_desc, sim.as_env(), hooks);
    usb_device_config cfg{};
    cfg.rx_fifo_words = 0U;
    EXPECT_EQ(dev.init(cfg), error::k_invalid);

    cfg.rx_fifo_words = 300U;
    cfg.ep0_tx_fifo_words = 64U;
    EXPECT_EQ(dev.init(cfg), error::k_invalid);

    dwc2_device_desc fast = k_stm32f407_usb_fs_device_desc;
    fast.reset_timeout_loops = 4U;
    dwc2_device fast_dev(fast, sim.as_env(), hooks);
    clear_csrst_on_write = false;
    cfg = {};
    EXPECT_EQ(fast_dev.init(cfg), error::k_timed_out);
    EXPECT_EQ(hooks.disable_calls, 1U);
}

TEST_F(dwc2_device_test, SupportsF2F4AndH7VbusModelsAndStartStop)
{
    {
        dwc2_device f2(k_stm32f207_usb_fs_device_desc, sim.as_env(), hooks);
        usb_device_config cfg{};
        cfg.vbus_sensing = false;
        ASSERT_EQ(f2.init(cfg), error::k_ok);
        EXPECT_NE(sim.bus.peek32(base, k_gccfg) & (1U << 21U), 0U);
        ASSERT_EQ(f2.start(), error::k_ok);
        EXPECT_EQ(sim.bus.peek32(base, k_dctl) & (1U << 1U), 0U);
        EXPECT_TRUE(sim.irqs.is_enabled(67U));
        f2.stop();
        EXPECT_FALSE(sim.irqs.is_enabled(67U));
        EXPECT_NE(sim.bus.peek32(base, k_dctl) & (1U << 1U), 0U);
    }

    setup_controller(k_stm32h743_usb2_fs_device_desc);
    hooks.core_hz = 200000000U;
    dwc2_device h7(k_stm32h743_usb2_fs_device_desc, sim.as_env(), hooks);
    usb_device_config cfg{};
    ASSERT_EQ(h7.init(cfg), error::k_ok);
    EXPECT_NE(sim.bus.peek32(base, 0U) & ((1U << 6U) | (1U << 7U)), 0U);
    ASSERT_EQ(h7.start(), error::k_ok);
    EXPECT_TRUE(sim.irqs.is_enabled(101U));
    h7.stop();
    EXPECT_FALSE(sim.irqs.is_enabled(101U));
}

TEST_F(dwc2_device_test, EnumeratesStandardChapter9AndBulkEcho)
{
    dwc2_device dev(k_stm32f207_usb_fs_device_desc, sim.as_env(), hooks);
    usb_device_config cfg{};
    ASSERT_EQ(dev.init(cfg), error::k_ok);
    ASSERT_EQ(dev.start(), error::k_ok);

    sim.bus.poke32(base, k_gintsts, (1U << 12U) | (1U << 13U));
    usb_device_event ev = usb_device_event::none;
    ASSERT_EQ(dev.poll_event(&ev), error::k_ok);
    EXPECT_EQ(ev, usb_device_event::reset);
    ASSERT_EQ(dev.poll_event(&ev), error::k_ok);
    EXPECT_EQ(ev, usb_device_event::enumerated);
    EXPECT_TRUE(dev.enumerated());

    const std::uint8_t set_addr[8] = {0x00U, 0x05U, 0x07U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};
    push_setup_packet(set_addr);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);
    EXPECT_EQ(dev.ep0_get_deferred_address(), 7U);
    EXPECT_EQ((sim.bus.peek32(base, k_dcfg) >> 4U) & 0x7FU, 0U);

    sim.bus.poke32(base, k_diepint0, 1U << 0U);
    dev.ep0_handle_in_interrupt();
    EXPECT_EQ((sim.bus.peek32(base, k_dcfg) >> 4U) & 0x7FU, 7U);

    const std::uint8_t get_dev[8] = {0x80U, 0x06U, 0x00U, 0x01U, 0x00U, 0x00U, 0x12U, 0x00U};
    ep0_tx_words.clear();
    push_setup_packet(get_dev);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);
    sim.bus.poke32(base, k_diepint0, 1U << 7U);
    dev.ep0_handle_in_interrupt();
    ASSERT_FALSE(ep0_tx_words.empty());
    EXPECT_EQ(ep0_tx_words[0] & 0xFFFFU, 0x0112U);
    sim.bus.poke32(base, k_diepint0, 1U << 0U);
    dev.ep0_handle_in_interrupt();

    const std::uint8_t set_cfg[8] = {0x00U, 0x09U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U};
    push_setup_packet(set_cfg);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);
    EXPECT_EQ(dev.ep0_get_configuration(), 1U);
    EXPECT_NE(sim.bus.peek32(base, k_diepctl1) & (1U << 15U), 0U);
    EXPECT_NE(sim.bus.peek32(base, k_doepctl1) & (1U << 15U), 0U);

    const std::uint8_t payload[5] = {'H', 'E', 'P', 'H', '!'};
    ep1_tx_words.clear();
    ASSERT_EQ(dev.bulk_transmit_ep1(payload, sizeof(payload)), 5);
    EXPECT_EQ(dev.bulk_transmit_ep1(payload, sizeof(payload)), error::k_busy);
    sim.bus.poke32(base, 0x928U, 1U << 7U);
    dev.bulk_handle_in_interrupt();
    ASSERT_FALSE(ep1_tx_words.empty());
    EXPECT_EQ(ep1_tx_words[0] & 0xFFU, 'H');

    rx_fifo_words.push_back((2U << 17U) | (5U << 4U) | 1U);
    rx_fifo_words.push_back(0x34333231U);
    rx_fifo_words.push_back(0x00000035U);
    sim.bus.poke32(base, k_gintsts, 1U << 4U);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);

    std::uint8_t rx_buf[16] = {};
    ASSERT_EQ(dev.bulk_receive_ep1(rx_buf, sizeof(rx_buf)), 5);
    EXPECT_EQ(rx_buf[0], '1');
    EXPECT_EQ(rx_buf[4], '5');
}

TEST_F(dwc2_device_test, IrisExternalProtocolBridgeWorksAcrossTargets)
{
    dwc2_device dev(k_stm32h743_usb2_fs_device_desc, sim.as_env(), hooks);
    setup_controller(k_stm32h743_usb2_fs_device_desc);
    ASSERT_EQ(dev.init(usb_device_config{}), error::k_ok);
    ASSERT_EQ(dev.start(), error::k_ok);

    dev.ep0_set_external_protocol(true);
    EXPECT_TRUE(dev.ep0_external_protocol());

    sim.bus.poke32(base, k_gintsts, 1U << 13U);
    usb_device_event ev = usb_device_event::none;
    ASSERT_EQ(dev.poll_event(&ev), error::k_ok);

    const std::uint8_t req[8] = {0x40U, 0xA0U, 0x01U, 0x00U, 0x00U, 0x00U, 0x04U, 0x00U};
    push_setup_packet(req);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);

    setup_packet popped{};
    EXPECT_TRUE(dev.take_pending_setup(&popped));
    EXPECT_EQ(popped.b_request, 0xA0U);
    EXPECT_EQ(popped.w_length, 4U);

    std::uint8_t out_data[8] = {};
    ASSERT_EQ(dev.ep0_arm_out_data(out_data, 4U), error::k_ok);
    rx_fifo_words.push_back((2U << 17U) | (4U << 4U) | 0U);
    rx_fifo_words.push_back(0xDEADBEEFU);
    sim.bus.poke32(base, k_gintsts, 1U << 4U);
    ASSERT_EQ(dev.process_rx_fifo(), error::k_ok);

    usb_ep0_xfer_completion comp{};
    EXPECT_TRUE(dev.ep0_take_xfer_completion(&comp));
    EXPECT_EQ(comp.kind, usb_ep0_xfer_kind::out_complete);
    EXPECT_EQ(comp.actual_length, 4U);
    EXPECT_FALSE(comp.cancelled);
    EXPECT_EQ(out_data[0], 0xEFU);
    EXPECT_EQ(out_data[3], 0xDEU);
}

class dwc2_host_test : public ::testing::Test
{
protected:
    void SetUp() override
    {
        base = k_stm32h743_usb2_fs_host_desc.otg_base;
        sim.bus.add_window(base, 0x4000U, "dwc2_host");
        sim.bus.poke32(base, k_grstctl, 1U << 31U);

        sim.bus.set_write_hook(
            base,
            [this](std::uint32_t off, std::uint32_t val, std::uint32_t& reg_word)
            {
                reg_word = val;
                if (off == k_grstctl)
                {
                    reg_word = (val & ~((1U << 0U) | (1U << 4U) | (1U << 5U))) | (1U << 31U);
                }
                else if (off == k_gusbcfg && (val & (1U << 29U)) != 0U)
                {
                    sim.bus.poke32(base, k_gintsts, sim.bus.peek32(base, k_gintsts) | 1U);
                }
                else if (off == 0x440U)
                {
                    if ((val & (1U << 8U)) == 0U && sim_device_attached)
                    {
                        reg_word |= (1U << 0U) | (1U << 2U);
                    }
                }
                else if (off >= 0x500U && off < 0x600U && (off & 0x1FU) == 0x00U)
                {
                    if ((val & (1U << 31U)) != 0U && (val & (1U << 30U)) == 0U)
                    {
                        const std::uint8_t ch = static_cast<std::uint8_t>((off - 0x500U) / 0x20U);
                        const bool in = (val & (1U << 15U)) != 0U;
                        std::uint32_t hc = injected_hcint;
                        if ((hc & (1U << 4U)) != 0U && nak_reenables++ > 0U)
                        {
                            hc = (1U << 0U) | (1U << 1U);
                            injected_hcint = hc;
                        }
                        sim.bus.poke32(base, 0x508U + (ch * 0x20U), hc);
                        if (in && !next_in_words.empty())
                        {
                            const std::uint32_t byte_len =
                                sim.bus.peek32(base, 0x510U + (ch * 0x20U)) & 0x7FFFFU;
                            sim.bus.poke32(base, k_grxstsp, (2U << 17U) | (byte_len << 4U) | ch);
                            sim.bus.poke32(base, k_gintsts,
                                           sim.bus.peek32(base, k_gintsts) | (1U << 4U));
                        }
                    }
                }
            });

        sim.bus.set_read_hook(base,
                              [this](std::uint32_t off, std::uint32_t stored) -> std::uint32_t
                              {
                                  if (off == 0x408U)
                                  {
                                      return (++hfnum & 0xFFFFU);
                                  }
                                  if ((off == k_grxstsp || off == 0x1000U) &&
                                      !next_in_words.empty())
                                  {
                                      const std::uint32_t w = next_in_words.front();
                                      next_in_words.pop_front();
                                      return w;
                                  }
                                  if (off == 0x02CU)
                                  {
                                      return 0x00080040U;
                                  }
                                  return stored;
                              });
    }

    std::uintptr_t base = 0U;
    sim_environment sim;
    fake_dwc2_host_hooks hooks;
    bool sim_device_attached = true;
    std::uint32_t injected_hcint = (1U << 0U) | (1U << 1U);
    std::uint32_t nak_reenables = 0U;
    std::uint32_t hfnum = 100U;
    std::deque<std::uint32_t> next_in_words;
};

TEST_F(dwc2_host_test, InitWaitDeviceAndBulkErrorPaths)
{
    hooks.enable_status = error::k_perm;
    dwc2_host failed_host(k_stm32h743_usb2_fs_host_desc, sim.as_env(), hooks);
    EXPECT_EQ(failed_host.init(), error::k_perm);

    hooks.enable_status = error::k_ok;
    dwc2_host host(k_stm32h743_usb2_fs_host_desc, sim.as_env(), hooks);
    ASSERT_EQ(host.init(), error::k_ok);
    EXPECT_FALSE(host.device_present());

    sim_device_attached = false;
    sim.bus.poke32(base, 0x440U, 0U);
    EXPECT_EQ(host.wait_device(1U), error::k_timed_out);

    sim_device_attached = true;
    sim.bus.poke32(base, 0x440U, 1U << 0U);
    ASSERT_EQ(host.wait_device(5U), error::k_ok);
    EXPECT_TRUE(host.device_present());

    injected_hcint = (1U << 3U) | (1U << 1U);
    std::uint8_t out_buf[8] = {1U, 2U, 3U, 4U};
    EXPECT_EQ(host.bulk_out(2U, out_buf, sizeof(out_buf)), error::k_perm);

    injected_hcint = (1U << 8U) | (1U << 1U);
    EXPECT_EQ(host.bulk_out(2U, out_buf, sizeof(out_buf)), error::k_io);

    injected_hcint = (1U << 0U) | (1U << 1U);
    EXPECT_EQ(host.bulk_out(2U, out_buf, sizeof(out_buf)), 8);

    injected_hcint = (1U << 4U) | (1U << 1U);
    EXPECT_EQ(host.bulk_out(2U, out_buf, sizeof(out_buf)), 8);
    std::uint8_t sector[512] = {};
    injected_hcint = (1U << 0U) | (1U << 1U);
    EXPECT_EQ(host.bulk_out(2U, sector, sizeof(sector)), 512);
    EXPECT_EQ(host.debug_hcint(0U), injected_hcint);

    host.stop();
    EXPECT_FALSE(host.device_present());
    EXPECT_EQ(hooks.disable_calls, 1U);
}

TEST(UsbDwc2DriverTest, F2F4HostDescriptorIsTheFsController)
{
    const auto& f207 = hephaestus::drivers::k_stm32f207_usb_fs_host_desc;
    const auto& f407 = hephaestus::drivers::k_stm32f407_usb_fs_host_desc;
    EXPECT_EQ(f407.otg_base, f207.otg_base);
    EXPECT_EQ(f207.otg_base, 0x50000000U);
    EXPECT_EQ(f207.trdt, 9U);
    EXPECT_EQ(f207.hfir, 48000U);
    EXPECT_EQ(f207.vbus_model, hephaestus::drivers::dwc2_vbus_model::f2_f4_vbusasen);
    EXPECT_EQ(hephaestus::drivers::k_stm32h743_usb2_fs_host_desc.otg_base, 0x40080000U);
}

TEST(UsbDwc2DriverTest, MscParseIsLegacyAndRejectsANonMscInterface)
{
    const std::uint8_t cdc[] = {9, 2, 18, 0, 1, 1, 0, 0, 0, 9, 4, 0, 0, 0, 2, 2, 1, 0};
    hephaestus::hal::usb_host_msc_info info{};
    EXPECT_FALSE(hephaestus::drivers::parse_msc_descriptors(cdc, sizeof(cdc), &info));

    const std::uint8_t msc[] = {9,    2, 32, 0, 1,    1, 0,  0, 0, 9, 4, 0,    0, 2,  8, 6,
                                0x50, 0, 7,  5, 0x01, 2, 64, 0, 0, 7, 5, 0x81, 2, 64, 0, 0};
    ASSERT_TRUE(hephaestus::drivers::parse_msc_descriptors(msc, sizeof(msc), &info));
    EXPECT_EQ(info.bulk_out_ep, 1U);
    EXPECT_EQ(info.bulk_in_ep, 1U);
}

TEST_F(dwc2_host_test, BulkPipeIsConfiguredWithoutMscState)
{
    hephaestus::drivers::dwc2_host host(hephaestus::drivers::k_stm32h743_usb2_fs_host_desc,
                                        sim.as_env(), hooks);
    EXPECT_EQ(host.configure_bulk_pipe(false, 0U), hephaestus::hal::error::k_invalid);
    EXPECT_EQ(host.configure_bulk_pipe(true, 512U), hephaestus::hal::error::k_ok);
    EXPECT_EQ(host.configure_bulk_pipe(false, 32U), hephaestus::hal::error::k_ok);
}

} // namespace
