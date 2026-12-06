// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS USB0/USB1 device SoC adapter delegating to drivers::chipidea_device.

#include "hephaestus/hal/usb.hpp"

#include "hephaestus/hal/periph_irq.hpp"
#include "soc_env.hpp"

#include <cstdint>
#include <type_traits>

namespace
{

constexpr std::uintptr_t k_slcr_base = 0xF8000000U;
constexpr std::uint32_t k_slcr_lock = 0x004U;
constexpr std::uint32_t k_slcr_unlock = 0x008U;
constexpr std::uint32_t k_slcr_lock_key = 0x0000767BU;
constexpr std::uint32_t k_slcr_unlock_key = 0x0000DF0DU;
constexpr std::uint32_t k_aper_clk_ctrl = 0x12CU;
constexpr std::uint32_t k_usb0_clk_ctrl = 0x130U;
constexpr std::uint32_t k_slcr_usb_rst_ctrl = 0x210U;

constexpr std::uintptr_t k_gpio_base = 0xE000A000U;
constexpr std::uint32_t k_gpio_mask_data1_lsw = 0x008U;
constexpr std::uint32_t k_gpio_dir1 = 0x244U;
constexpr std::uint32_t k_gpio_oen1 = 0x248U;
constexpr std::uint32_t k_usb0_reset_bit = 1U << 14U; // MIO46 (bank 1 bit 14)

class zynq_usb_hooks final : public hephaestus::drivers::chipidea_board_hooks
{
public:
    void enable_controller_clock(
        hephaestus::core::mmio_bus& bus,
        const hephaestus::drivers::chipidea_controller_cfg& cfg) noexcept override
    {
        bus.write32(k_slcr_base, k_slcr_unlock, k_slcr_unlock_key);
        if (cfg.is_usb0)
        {
            // UG585 App. B.28 USB0_CLK_CTRL (0xF8000130):
            // Bits [25:20] (0x1), [13:8] (0x19), and [0] (0x1) are "Do not modify";
            // SRCSEL[6:4] = 0b100 selects MIO ULPI 60 MHz input clock.
            // Never overwrite valid settings; only recover if prior code cleared SRCSEL[6].
            const std::uint32_t clk = bus.read32(k_slcr_base, k_usb0_clk_ctrl);
            if ((clk & (0x4U << 4U)) == 0U)
            {
                const std::uint32_t restored =
                    (clk & ~((0x3FU << 8U) | (0x7U << 4U))) | (0x19U << 8U) | (0x4U << 4U) | 1U;
                bus.write32(k_slcr_base, k_slcr_usb_rst_ctrl,
                            bus.read32(k_slcr_base, k_slcr_usb_rst_ctrl) | cfg.rst_mask);
                bus.write32(k_slcr_base, k_usb0_clk_ctrl, restored);
            }
        }
        bus.write32(k_slcr_base, k_aper_clk_ctrl,
                    bus.read32(k_slcr_base, k_aper_clk_ctrl) | (1U << cfg.clk_bit));
        bus.write32(k_slcr_base, k_slcr_usb_rst_ctrl,
                    bus.read32(k_slcr_base, k_slcr_usb_rst_ctrl) & ~cfg.rst_mask);
        bus.write32(k_slcr_base, k_slcr_lock, k_slcr_lock_key);
    }

    void pulse_usb_reset(hephaestus::core::mmio_bus& bus,
                         const hephaestus::drivers::chipidea_controller_cfg& cfg,
                         const hephaestus::core::monotonic_clock& clock) noexcept override
    {
        auto& mut_clock = const_cast<hephaestus::core::monotonic_clock&>(clock);
        bus.write32(k_slcr_base, k_slcr_unlock, k_slcr_unlock_key);
        bus.write32(k_slcr_base, k_slcr_usb_rst_ctrl,
                    bus.read32(k_slcr_base, k_slcr_usb_rst_ctrl) | cfg.rst_mask);
        mut_clock.delay_us(100U);
        bus.write32(k_slcr_base, k_slcr_usb_rst_ctrl,
                    bus.read32(k_slcr_base, k_slcr_usb_rst_ctrl) & ~cfg.rst_mask);
        bus.write32(k_slcr_base, k_slcr_lock, k_slcr_lock_key);
        mut_clock.delay_us(100U);
    }

    void reset_board_phy(hephaestus::core::mmio_bus& bus,
                         const hephaestus::drivers::chipidea_controller_cfg& cfg,
                         const hephaestus::core::monotonic_clock& clock) noexcept override
    {
        if (!cfg.is_usb0)
        {
            return;
        }
        auto& mut_clock = const_cast<hephaestus::core::monotonic_clock&>(clock);
        bus.write32(k_gpio_base, k_gpio_dir1,
                    bus.read32(k_gpio_base, k_gpio_dir1) | k_usb0_reset_bit);
        bus.write32(k_gpio_base, k_gpio_oen1,
                    bus.read32(k_gpio_base, k_gpio_oen1) | k_usb0_reset_bit);
        bus.write32(k_gpio_base, k_gpio_mask_data1_lsw, 0xBFFF0000U);
        mut_clock.delay_us(2000U);
        bus.write32(k_gpio_base, k_gpio_mask_data1_lsw, 0xBFFF4000U);
        mut_clock.delay_us(20000U);
    }
};

alignas(2048) hephaestus::drivers::chipidea_dqh
    s_qh_table[hephaestus::drivers::chipidea_device_arena::k_qh_count]{};
alignas(32) hephaestus::drivers::chipidea_dtd
    s_dtds[hephaestus::drivers::chipidea_device_arena::k_qh_count]{};
alignas(64) std::uint8_t s_ep_bufs[hephaestus::drivers::chipidea_device_arena::k_qh_count]
                                  [hephaestus::drivers::chipidea_device_arena::k_max_packet]{};

zynq_usb_hooks s_usb_hooks{};
hephaestus::drivers::chipidea_device s_usb_device{
    hephaestus::drivers::k_zynq7000_usb1_cfg,
    hephaestus::soc::env(),
    s_usb_hooks,
    hephaestus::drivers::chipidea_device_arena{
        .qh_table = s_qh_table,
        .dtds = s_dtds,
        .ep_bufs = s_ep_bufs,
    },
};

static_assert(std::is_trivially_destructible_v<zynq_usb_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::chipidea_device>);

} // namespace

namespace hephaestus::soc
{

drivers::chipidea_board_hooks& usb_board_hooks() noexcept
{
    return s_usb_hooks;
}

drivers::chipidea_device& usb_device_driver() noexcept
{
    return s_usb_device;
}

} // namespace hephaestus::soc

namespace hephaestus
{
namespace hal
{

void usb_device_select_controller(std::uint32_t index)
{
    s_usb_device.select_controller(index);
}

std::uint32_t usb_device_phy_id()
{
    return s_usb_device.phy_id();
}

std::uint32_t usb_device_otg_status()
{
    return s_usb_device.otg_status();
}

void usb_device_arm_id_pullup()
{
    s_usb_device.arm_id_pullup();
}

std::uint8_t usb_device_phy_reg(std::uint8_t addr)
{
    return s_usb_device.phy_reg(addr);
}

std::uint32_t usb_device_last_setup(std::uint8_t out[8])
{
    return s_usb_device.last_setup(out);
}

std::int32_t usb_device_init(const usb_device_config& config)
{
    return s_usb_device.init(config);
}

std::int32_t usb_device_start()
{
    return s_usb_device.start();
}

void usb_device_stop()
{
    s_usb_device.stop();
}

std::int32_t usb_device_poll_event(usb_device_event* out_event)
{
    return s_usb_device.poll_event(out_event);
}

std::int32_t usb_device_process_rx_fifo()
{
    return s_usb_device.process_rx_fifo();
}

bool usb_device_enumerated()
{
    return s_usb_device.enumerated();
}

std::int32_t usb_device_bulk_receive(std::uint8_t* buf, std::uint16_t max_len)
{
    return s_usb_device.bulk_receive_ep1(buf, max_len);
}

std::int32_t usb_device_bulk_transmit(const std::uint8_t* buf, std::uint16_t len)
{
    return s_usb_device.bulk_transmit_ep1(buf, len);
}

bool usb_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    return s_usb_device.handle_irq(gic_id);
}

} // namespace hal
} // namespace hephaestus
