// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file eth_driver.hpp
/// @brief Portable STM32 Ethernet MAC/DMA driver (Synopsys MAC 10/100 as used on STM32F4x7 and
///        STM32F7x6; RM0385 §38, ES0290 §2.14).
///
/// The driver copies frames between caller buffers and a fixed descriptor/buffer arena that the
/// board supplies, so no memory is allocated and the caller never shares buffers with the DMA.
/// Descriptors are 32 bytes apart (DMABMR.DSL = 4 words), one D-cache line each, so the driver
/// can clean or invalidate a single descriptor without touching its neighbour. That makes the
/// driver correct whether the arena is in DTCM (never cached) or in cacheable SRAM.
///
/// PHY management goes through the @ref mdio_port interface; PHY address, identity checks, and
/// vendor registers are board policy.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/eth_phy.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace hephaestus::drivers
{

/// @brief One DMA descriptor (RM0385 §38.6.7 TDES0..3 / §38.6.8 RDES0..3) padded to a cache line.
struct alignas(32) stm32_eth_dma_desc
{
    volatile std::uint32_t des0;
    volatile std::uint32_t des1;
    volatile std::uint32_t des2;
    volatile std::uint32_t des3;
    std::uint32_t reserved[4];
};

static_assert(sizeof(stm32_eth_dma_desc) == 32U, "descriptor stride must equal DSL = 4 words");

inline constexpr std::size_t k_stm32_eth_buffer_bytes = 1536U;
static_assert(k_stm32_eth_buffer_bytes % 32U == 0U,
              "TX/RX buffers must be whole Cortex-M7 cache lines");
inline constexpr std::size_t k_stm32_eth_max_frame_bytes = 1514U; ///< Without FCS, no VLAN tag.
inline constexpr std::size_t k_stm32_eth_min_frame_bytes = 14U;
inline constexpr std::uint32_t k_stm32_eth_max_ring = 64U;

/// @brief Descriptor rings and frame buffers supplied by the board. Every pointer must be 32-byte
///        aligned and reachable by the Ethernet DMA master.
struct stm32_eth_arena
{
    stm32_eth_dma_desc* tx_descs{nullptr};
    stm32_eth_dma_desc* rx_descs{nullptr};
    std::uint8_t (*tx_bufs)[k_stm32_eth_buffer_bytes]{nullptr};
    std::uint8_t (*rx_bufs)[k_stm32_eth_buffer_bytes]{nullptr};
    std::uint32_t tx_count{0U};
    std::uint32_t rx_count{0U};
};

/// @brief Optional predicate that rejects arena memory the Ethernet DMA cannot reach.
using stm32_eth_reachable_fn = bool (*)(std::uintptr_t addr, std::size_t size) noexcept;

/// @brief SoC description of one Ethernet controller.
struct stm32_eth_descriptor
{
    std::uintptr_t base{0U};
    std::uintptr_t syscfg_base{0U};
    std::uint32_t irq{0U};
    std::uint8_t irq_priority{0x80U};
    std::uint32_t mac_clock_token{0U};
    std::uint32_t tx_clock_token{0U};
    std::uint32_t rx_clock_token{0U};
    std::uint32_t syscfg_clock_token{0U};
    /// DMABMR.SR stays set until the PHY supplies REF_CLK/TX_CLK and RX_CLK.
    std::uint64_t reset_timeout_us{100000U};
    std::uint64_t mdio_timeout_us{10000U};
    std::uint64_t stop_timeout_us{20000U};
    std::uint32_t max_polls{1000000U};
    /// ES0290 §2.14.5: four TX_CLK/RX_CLK cycles between writes to one register. At 10 Mbit/s
    /// the clock is 2.5 MHz, so four cycles are 1.6 us.
    std::uint32_t settle_us{2U};
    stm32_eth_reachable_fn dma_reachable{nullptr};
};

extern const stm32_eth_descriptor k_stm32f746_eth_desc;

/// @brief MAC-to-PHY interface.
enum class stm32_eth_interface : std::uint8_t
{
    mii = 0U,
    rmii = 1U
};

/// @brief Controller configuration applied by @ref stm32_eth::init.
struct stm32_eth_config
{
    std::array<std::uint8_t, 6U> mac{};
    stm32_eth_interface interface{stm32_eth_interface::rmii};
    bool promiscuous{false};
    bool pass_all_multicast{true};
    /// MACCR.IPCO receive checksum offload. Not supported: it needs the enhanced descriptor
    /// format (RM0385 §38.8.4 DMABMR.EDFE), so init returns k_no_sys when this is set.
    bool rx_checksum_offload{false};
    /// TDES0.CIC = 3: insert IPv4 header and TCP/UDP/ICMP checksums on transmit.
    bool tx_checksum_insertion{false};
};

/// @brief Link mode programmed into MACCR.FES/DM.
struct stm32_eth_link
{
    bool speed_100{true};
    bool full_duplex{true};
};

/// @brief Counters kept by the driver. They saturate rather than wrap.
struct stm32_eth_stats
{
    std::uint32_t tx_frames{0U};
    std::uint32_t tx_errors{0U};
    std::uint32_t tx_ring_full{0U};
    std::uint32_t rx_frames{0U};
    std::uint32_t rx_errors{0U};
    std::uint32_t rx_dropped_too_large{0U};
    std::uint32_t rx_fragmented{0U};
    std::uint32_t rx_buffer_unavailable{0U};
    std::uint32_t rx_overflow{0U};
    std::uint32_t tx_underflow{0U};
    std::uint32_t fatal_bus_errors{0U};
    std::uint32_t clock_release_failures{0U};
    std::uint32_t irqs{0U};
};

/// @brief Called from @ref stm32_eth::handle_irq when at least one frame was received.
using stm32_eth_rx_callback = void (*)(void* arg) noexcept;

/// @brief Portable STM32 Ethernet MAC/DMA driver.
/// @note Threading: send/recv/handle_irq may run in different contexts; descriptor ownership
///       is the only shared state and is handed over with OWN plus barriers. Call init, start,
///       stop, deinit, and set_link from one context.
class stm32_eth final : public mdio_port
{
public:
    /// @param env Board environment; held by reference and must outlive the driver.
    stm32_eth(const stm32_eth_descriptor& desc, core::environment& env, stm32_eth_arena arena,
              core::ownership_registry* ownership = nullptr, std::size_t lease_slot = 0U,
              std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    stm32_eth(const stm32_eth&) = delete;
    stm32_eth& operator=(const stm32_eth&) = delete;
    stm32_eth(stm32_eth&&) = delete;
    stm32_eth& operator=(stm32_eth&&) = delete;

    // ── Lifecycle ──────────────────────────────────────────────
    /// @brief Enable clocks, select MII/RMII, reset MAC+DMA, program MAC and rings. Does not start
    ///        the DMA. Clocks are released again on failure.
    /// @return k_ok, k_invalid (arena or config), k_no_sys (rx_checksum_offload requested),
    ///         k_busy (lease), k_perm (user space), k_timed_out (DMA reset never completed:
    ///         usually no PHY reference clock), or k_io.
    [[nodiscard]] std::int32_t init(const stm32_eth_config& config) noexcept;
    /// @brief Start MAC TX/RX and both DMA engines (RM0385 §38.6.8 initialization).
    /// @return k_ok, k_invalid (not initialized), k_io (faulted, or a bus fault: the engines are
    ///         stopped again), or k_device_owned (bus fault and the engines did not stop).
    [[nodiscard]] std::int32_t start() noexcept;
    /// @brief Stop both DMA engines and the MAC, waiting for the engines to report Stopped.
    /// @return k_ok, k_invalid (not initialized), or k_device_owned when an engine did not stop:
    ///         the arena is still in use and ETH interrupts are masked.
    [[nodiscard]] std::int32_t stop() noexcept;
    /// @brief Stop if started, mask the IRQ, release clocks and the lease.
    /// @return k_ok, k_device_owned (nothing released) when stop failed, or the first clock or
    ///         lease release error (the driver is deinitialized; every other clock is gated).
    [[nodiscard]] std::int32_t deinit() noexcept;

    [[nodiscard]] bool is_initialized() const noexcept;
    [[nodiscard]] bool is_started() const noexcept;
    /// @brief True after a DMA fatal bus error; the DMA has stopped and needs deinit + init.
    [[nodiscard]] bool is_faulted() const noexcept;

    // ── Link ───────────────────────────────────────────────────
    [[nodiscard]] std::int32_t set_link(const stm32_eth_link& link) noexcept;
    [[nodiscard]] stm32_eth_link link() const noexcept;
    [[nodiscard]] const std::array<std::uint8_t, 6U>& mac_address() const noexcept;

    // ── MDIO (clause 22) ───────────────────────────────────────
    [[nodiscard]] std::int32_t mdio_read(std::uint8_t phy_addr, std::uint8_t reg,
                                         std::uint16_t& out) noexcept override;
    [[nodiscard]] std::int32_t mdio_write(std::uint8_t phy_addr, std::uint8_t reg,
                                          std::uint16_t value) noexcept override;

    // ── Data path ──────────────────────────────────────────────
    /// @brief Queue one frame (destination MAC through payload, no FCS). The MAC pads short
    ///        frames and appends the FCS.
    /// @return k_ok, k_again (all TX descriptors in flight), k_invalid (bad frame or not
    ///         started), or k_io (bus fault, or faulted: deinit and init again).
    [[nodiscard]] std::int32_t send(const std::uint8_t* frame, std::size_t length) noexcept;
    /// @brief Copy out the next good received frame (FCS stripped). Errored and fragmented frames
    ///        are dropped and counted; at most one ring's worth of descriptors is examined.
    /// @return k_ok, k_again (nothing received), k_no_mem (frame larger than @p capacity: frame
    ///         dropped), k_invalid (null buffer or not started), or k_io (bus fault or faulted).
    [[nodiscard]] std::int32_t recv(std::uint8_t* out, std::size_t capacity,
                                    std::size_t& out_length) noexcept;

    // ── Interrupts ─────────────────────────────────────────────
    void set_rx_callback(stm32_eth_rx_callback callback, void* arg) noexcept;
    /// @brief Acknowledge DMA status. Returns true when any status bit was handled.
    [[nodiscard]] bool handle_irq() noexcept;

    [[nodiscard]] const stm32_eth_stats& stats() const noexcept;

private:
    [[nodiscard]] bool env_ok() const noexcept;
    [[nodiscard]] std::int32_t validate_arena() const noexcept;
    void write_settled(std::uint32_t offset, std::uint32_t value) noexcept;
    [[nodiscard]] std::uint32_t mdio_clock_range() const noexcept;
    [[nodiscard]] std::int32_t wait_mdio_idle() noexcept;
    void setup_rings() noexcept;
    void give_rx_to_dma(std::uint32_t index) noexcept;
    void resume_rx_if_suspended(std::uint32_t recycled) noexcept;
    void reclaim_tx() noexcept;
    [[nodiscard]] std::int32_t release_clocks() noexcept;
    [[nodiscard]] std::size_t whole_lines(std::size_t length) const noexcept;
    [[nodiscard]] std::uint32_t maccr_link_bits() const noexcept;
    void clean(const volatile void* addr, std::size_t size) noexcept;
    void invalidate(const volatile void* addr, std::size_t size) noexcept;
    void dmb() noexcept;
    void dsb() noexcept;

    const stm32_eth_descriptor* m_desc;
    core::environment& m_env;
    stm32_eth_arena m_arena;
    core::ownership_registry* m_ownership;
    std::size_t m_lease_slot;
    std::uint32_t m_owner_id;

    stm32_eth_config m_config{};
    stm32_eth_link m_link{};
    stm32_eth_stats m_stats{};
    stm32_eth_rx_callback m_rx_callback{nullptr};
    void* m_rx_arg{nullptr};

    std::uint32_t m_tx_head{0U};
    std::uint32_t m_tx_tail{0U};
    std::uint32_t m_rx_head{0U};
    std::array<bool, k_stm32_eth_max_ring> m_tx_in_flight{};
    bool m_initialized{false};
    bool m_started{false};
    bool m_faulted{false};
    bool m_device_owned{false};
    bool m_leased{false};
    // Set by handle_irq() when it acknowledges DMASR.RBUS, so recv() still knows RX DMA is
    // suspended after the IRQ cleared the flag.
    std::atomic<bool> m_rx_suspended{false};
    // Descriptors recv() has handed back since RX DMA suspended; it resumes the DMA at half the
    // ring so the DMA does not restart one descriptor ahead of the CPU. Touched only by recv().
    std::uint32_t m_rx_returned_while_suspended{0U};
};

static_assert(std::is_trivially_destructible_v<stm32_eth>,
              "stm32_eth must be trivially destructible");

} // namespace hephaestus::drivers
