// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file gem_driver.hpp
/// @brief Portable Cadence/Zynq Gigabit Ethernet MAC (GEM) driver with injected MMIO, cache, IRQ,
/// and board PHY/SLCR hooks (UG585 Chapter 16).

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/gem.hpp"

#include <cstdint>
#include <type_traits>

namespace hephaestus
{
namespace drivers
{

/// @brief Hardware buffer descriptor (8 bytes, tightly packed in uncached memory).
struct gem_bd
{
    volatile std::uint32_t addr;
    volatile std::uint32_t status;
};

static_assert(sizeof(gem_bd) == 8U, "GEM hardware descriptor must be 8 bytes");

/// @brief Descriptor ring and packet buffer arena supplied by the SoC/board layer.
/// On Zynq-7000, tx_descs and rx_descs MUST live in non-cacheable `.dma_nc` memory;
/// tx_bufs and rx_bufs reside in cacheable DDR and are maintained via core::dma_cache_ops.
struct gem_dma_arena
{
    static constexpr std::uint32_t k_default_ring_size = 32U;
    static constexpr std::uint32_t k_buf_size = 1536U;

    gem_bd* tx_descs = nullptr;
    gem_bd* rx_descs = nullptr;
    std::uint8_t (*tx_bufs)[k_buf_size] = nullptr;
    std::uint8_t (*rx_bufs)[k_buf_size] = nullptr;
    std::uint32_t ring_size = k_default_ring_size;
};

/// @brief Hardware descriptor for a GEM controller instance.
struct zynq_gem_desc
{
    std::uintptr_t gem_base = 0U;
    std::uint32_t gic_irq = 54U;
    std::uint32_t phy_poll_timeout = 100000U;
    std::uint32_t tx_spin_timeout = 10000U;
};

inline constexpr zynq_gem_desc k_zynq7000_gem0_desc{
    .gem_base = 0xE000B000U,
    .gic_irq = 54U,
    .phy_poll_timeout = 100000U,
    .tx_spin_timeout = 10000U,
};

/// @brief Board-level MAC address, PHY policy, and SLCR TX reference clock hooks.
class zynq_gem_board_hooks
{
public:
    virtual void read_mac_words(std::uint32_t& out_bot, std::uint32_t& out_top) noexcept = 0;
    virtual void phy_prefer_speed(std::uint8_t phy_addr) noexcept = 0;
    [[nodiscard]] virtual bool phy_read_speed_duplex(std::uint8_t phy_addr,
                                                     std::uint16_t& speed_code,
                                                     bool& full_duplex) noexcept = 0;
    virtual void set_tx_ref_clk(core::mmio_bus& bus, std::uint16_t speed_code) noexcept = 0;
    [[nodiscard]] virtual std::uint32_t read_gem_clk_ctrl(core::mmio_bus& bus) noexcept = 0;

protected:
    ~zynq_gem_board_hooks() noexcept = default;
};

/// @brief Portable Cadence GEM driver (UG585 Ch. 16).
class zynq_gem
{
public:
    explicit zynq_gem(const zynq_gem_desc& desc, core::environment env, zynq_gem_board_hooks& hooks,
                      gem_dma_arena arena) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_hooks(hooks)
        , m_arena(arena)
    {
    }

    [[nodiscard]] std::int32_t init(std::uint8_t instance) noexcept;
    void deinit() noexcept;

    [[nodiscard]] bool ready() const noexcept
    {
        return m_ready;
    }

    [[nodiscard]] std::uint8_t phy_addr() const noexcept
    {
        return m_phy_addr;
    }

    [[nodiscard]] std::int32_t phy_read(std::uint8_t phy_addr, std::uint8_t reg_num,
                                        std::uint16_t* val) noexcept;
    [[nodiscard]] std::int32_t phy_write(std::uint8_t phy_addr, std::uint8_t reg_num,
                                         std::uint16_t val) noexcept;

    [[nodiscard]] bool link_up(std::uint8_t instance) noexcept;
    void get_mac(std::uint8_t out[6]) noexcept;

    void link_interrupt_enable(hal::gem_link_change_fn on_link_change, void* arg) noexcept;
    void link_interrupt_disable() noexcept;
    void link_poll() noexcept;

    [[nodiscard]] std::uint32_t link_watch_ticks() const noexcept
    {
        return m_watch_ticks;
    }

    [[nodiscard]] bool handle_irq(std::uint32_t gic_id) noexcept;

    [[nodiscard]] std::int32_t send_raw(std::uint8_t instance, const void* frame,
                                        std::uint32_t len) noexcept;
    [[nodiscard]] std::int32_t recv_raw(std::uint8_t instance, void* frame, std::uint32_t max_len,
                                        std::uint32_t* out_len) noexcept;

    void read_rx_probe(hal::gem_rx_probe& out) noexcept;

private:
    static constexpr std::uint8_t k_phy_addr_unset = 0xFFU;
    static constexpr std::uint8_t k_debounce_ticks = 2U;

    [[nodiscard]] std::uint32_t read_gem(std::uint32_t off) const noexcept;
    void write_gem(std::uint32_t off, std::uint32_t val) const noexcept;
    [[nodiscard]] bool wait_phy_idle() const noexcept;
    [[nodiscard]] std::int32_t phy_read_raw(std::uint8_t phy_addr, std::uint8_t reg_num,
                                            std::uint16_t* val) const noexcept;
    [[nodiscard]] std::int32_t phy_write_raw(std::uint8_t phy_addr, std::uint8_t reg_num,
                                             std::uint16_t val) const noexcept;
    [[nodiscard]] bool probe_phy_addr(std::uint8_t addr) noexcept;
    void apply_mac_speed_from_phy() noexcept;
    void init_dma_rings() noexcept;
    [[nodiscard]] bool tx_descriptors_idle() const noexcept;
    void enable_mac_dma() noexcept;
    void note_rx_status(std::uint32_t rs) noexcept;
    void publish_link(bool up) noexcept;
    void observe_link_sample(bool up) noexcept;

    zynq_gem_desc m_desc;
    core::environment m_env;
    zynq_gem_board_hooks& m_hooks;
    gem_dma_arena m_arena;

    bool m_ready = false;
    bool m_dma_ready = false;
    bool m_tx_held = false;
    bool m_link_watch = false;
    std::uint8_t m_phy_addr = k_phy_addr_unset;
    int m_last_link = -1;
    int m_stable_candidate = -1;
    std::uint8_t m_stable_count = 0U;
    std::uint32_t m_watch_ticks = 0U;
    hal::gem_link_change_fn m_on_link_change = nullptr;
    void* m_link_arg = nullptr;

    std::uint32_t m_tx_head = 0U;
    std::uint32_t m_rx_head = 0U;
    std::uint32_t m_recv_ok = 0U;
    std::uint32_t m_recv_again = 0U;
    std::uint32_t m_rx_status_seen = 0U;
    std::uint32_t m_rx_buf_na_hits = 0U;
    std::uint32_t m_rx_overrun_hits = 0U;
};

static_assert(std::is_trivially_destructible_v<zynq_gem>,
              "zynq_gem must be trivially destructible");

} // namespace drivers
} // namespace hephaestus
