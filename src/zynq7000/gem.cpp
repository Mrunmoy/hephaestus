// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 GEM0 SoC adapter delegating MAC/MDIO/DMA logic to drivers::zynq_gem.

#include "hephaestus/hal/gem.hpp"

#include "hephaestus/drivers/gem_driver.hpp"
#include "hephaestus/hal/gem_mac.hpp"
#include "hephaestus/hal/gem_phy.hpp"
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
constexpr std::uint32_t k_gem0_clk_ctrl = 0x140U;

// IO PLL ~1000 MHz: DIVISOR0=8, DIVISOR1={1,5,10} -> 125/25/2.5 MHz + CLKACT.
constexpr std::uint32_t k_gem_clk1g = (1U << 20U) | (8U << 8U) | 1U;
constexpr std::uint32_t k_gem_clk100 = (5U << 20U) | (8U << 8U) | 1U;
constexpr std::uint32_t k_gem_clk10 = (10U << 20U) | (40U << 8U) | 1U;
constexpr std::uint32_t k_gem_clk_mask = 0x03F03F71U;

// BDs live in Strongly-ordered .dma_nc memory (UG585 Ch. 16 / Xilinx xemacps 0xC02);
// packet buffers live in Normal cacheable DDR and are maintained via dma_cache_ops.
alignas(32) [[gnu::section(".dma_nc")]] hephaestus::drivers::gem_bd
    s_tx_desc[hephaestus::drivers::gem_dma_arena::k_default_ring_size]{};
alignas(32) [[gnu::section(".dma_nc")]] hephaestus::drivers::gem_bd
    s_rx_desc[hephaestus::drivers::gem_dma_arena::k_default_ring_size]{};
alignas(32) std::uint8_t s_tx_buf[hephaestus::drivers::gem_dma_arena::k_default_ring_size]
                                 [hephaestus::drivers::gem_dma_arena::k_buf_size]{};
alignas(32) std::uint8_t s_rx_buf[hephaestus::drivers::gem_dma_arena::k_default_ring_size]
                                 [hephaestus::drivers::gem_dma_arena::k_buf_size]{};

class zynq_gem_hooks final : public hephaestus::drivers::zynq_gem_board_hooks
{
public:
    void read_mac_words(std::uint32_t& out_bot, std::uint32_t& out_top) noexcept override
    {
        out_bot = hephaestus::hal::gem_mac_bot();
        out_top = hephaestus::hal::gem_mac_top();
    }

    void phy_prefer_speed(std::uint8_t phy_addr) noexcept override
    {
        hephaestus::hal::gem_phy_prefer100(phy_addr);
    }

    [[nodiscard]] bool phy_read_speed_duplex(std::uint8_t phy_addr, std::uint16_t& speed_code,
                                             bool& full_duplex) noexcept override
    {
        return hephaestus::hal::gem_phy_read_speed_duplex(phy_addr, &speed_code, &full_duplex);
    }

    void set_tx_ref_clk(hephaestus::core::mmio_bus& bus, std::uint16_t speed_code) noexcept override
    {
        std::uint32_t clk = k_gem_clk100;
        if (speed_code == 2U)
        {
            clk = k_gem_clk1g;
        }
        else if (speed_code == 0U)
        {
            clk = k_gem_clk10;
        }

        bus.write32(k_slcr_base, k_slcr_unlock, k_slcr_unlock_key);
        const std::uint32_t cur = bus.read32(k_slcr_base, k_gem0_clk_ctrl);
        bus.write32(k_slcr_base, k_gem0_clk_ctrl, (cur & ~k_gem_clk_mask) | (clk & k_gem_clk_mask));
        if (hephaestus::soc::env().cache != nullptr)
        {
            hephaestus::soc::env().cache->data_sync_barrier();
        }
        bus.write32(k_slcr_base, k_slcr_lock, k_slcr_lock_key);
    }

    [[nodiscard]] std::uint32_t read_gem_clk_ctrl(hephaestus::core::mmio_bus& bus) noexcept override
    {
        return bus.read32(k_slcr_base, k_gem0_clk_ctrl);
    }
};

zynq_gem_hooks s_hooks{};
hephaestus::drivers::zynq_gem s_gem{
    hephaestus::drivers::k_zynq7000_gem0_desc,
    hephaestus::soc::env(),
    s_hooks,
    hephaestus::drivers::gem_dma_arena{
        .tx_descs = s_tx_desc,
        .rx_descs = s_rx_desc,
        .tx_bufs = s_tx_buf,
        .rx_bufs = s_rx_buf,
        .ring_size = hephaestus::drivers::gem_dma_arena::k_default_ring_size,
    },
};

static_assert(std::is_trivially_destructible_v<zynq_gem_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::zynq_gem>);

} // namespace

namespace hephaestus
{
namespace hal
{

std::int32_t gem_init(std::uint8_t instance)
{
    return s_gem.init(instance);
}

std::uint8_t gem_phy_addr()
{
    return s_gem.phy_addr();
}

std::int32_t gem_phy_read(std::uint8_t phy_addr, std::uint8_t reg, std::uint16_t* val)
{
    return s_gem.phy_read(phy_addr, reg, val);
}

std::int32_t gem_phy_write(std::uint8_t phy_addr, std::uint8_t reg, std::uint16_t val)
{
    return s_gem.phy_write(phy_addr, reg, val);
}

bool gem_link_up(std::uint8_t instance)
{
    return s_gem.link_up(instance);
}

void gem_get_mac(std::uint8_t out[6])
{
    s_gem.get_mac(out);
}

void gem_link_interrupt_enable(gem_link_change_fn on_link_change, void* arg)
{
    s_gem.link_interrupt_enable(on_link_change, arg);
}

void gem_link_interrupt_disable()
{
    s_gem.link_interrupt_disable();
}

void gem_link_poll()
{
    s_gem.link_poll();
}

std::uint32_t gem_link_watch_ticks()
{
    return s_gem.link_watch_ticks();
}

bool gem_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    return s_gem.handle_irq(gic_id);
}

std::int32_t gem_send_raw(std::uint8_t instance, const void* frame, std::uint32_t len)
{
    return s_gem.send_raw(instance, frame, len);
}

std::int32_t gem_recv_raw(std::uint8_t instance, void* frame, std::uint32_t max_len,
                          std::uint32_t* out_len)
{
    return s_gem.recv_raw(instance, frame, max_len, out_len);
}

void read_gem_rx_probe(gem_rx_probe* out)
{
    if (out != nullptr)
    {
        s_gem.read_rx_probe(*out);
    }
}

} // namespace hal
} // namespace hephaestus
