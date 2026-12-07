// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_chipidea.hpp
/// @brief Portable ChipIdea CI13xxx / EHCI-compatible USB device & host drivers for Zynq-7000
/// (UG585 Ch. 15, Table B-1, EHCI 1.0).

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb.hpp"
#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "hephaestus/hal/usb_ep0.hpp"
#include "hephaestus/hal/usb_host.hpp"

#include <cstdint>
#include <type_traits>

namespace hephaestus
{
namespace drivers
{

/// @brief Hardware controller configuration for Zynq PS USB0 / USB1.
/// UG585 Table B-1: APER_CLK_CTRL bit 2 = USB0_CPU_1XCLKACT, bit 3 = USB1_CPU_1XCLKACT.
/// USB_RST_CTRL: bit 0 = USB0_CPU1X_RST, bit 1 = USB1_CPU1X_RST.
struct chipidea_controller_cfg
{
    std::uintptr_t usb_base = 0xE0003000U;
    std::uint32_t clk_bit = 3U;
    std::uint32_t rst_mask = 1U << 1U;
    std::uint32_t gic_irq = 76U;
    bool is_usb0 = false;
};

inline constexpr chipidea_controller_cfg k_zynq7000_usb0_cfg{
    .usb_base = 0xE0002000U,
    .clk_bit = 2U, // UG585 Table B-1: USB0_CPU_1XCLKACT (fixes DRV-09)
    .rst_mask = 1U << 0U,
    .gic_irq = 53U,
    .is_usb0 = true,
};

inline constexpr chipidea_controller_cfg k_zynq7000_usb1_cfg{
    .usb_base = 0xE0003000U,
    .clk_bit = 3U, // UG585 Table B-1: USB1_CPU_1XCLKACT
    .rst_mask = 1U << 1U,
    .gic_irq = 76U,
    .is_usb0 = false,
};

/// @brief Board/SoC hooks for SLCR clocks, USB reset pulse, and MIO PHY reset.
class chipidea_board_hooks
{
public:
    virtual void enable_controller_clock(core::mmio_bus& bus,
                                         const chipidea_controller_cfg& cfg) noexcept = 0;
    virtual void pulse_usb_reset(core::mmio_bus& bus, const chipidea_controller_cfg& cfg,
                                 const core::monotonic_clock& clock) noexcept = 0;
    virtual void reset_board_phy(core::mmio_bus& bus, const chipidea_controller_cfg& cfg,
                                 const core::monotonic_clock& clock) noexcept = 0;

protected:
    ~chipidea_board_hooks() noexcept = default;
};

/// @brief 64-byte ChipIdea device queue head (dQH).
struct alignas(64) chipidea_dqh
{
    std::uint32_t cap;
    std::uint32_t cur_dtd;
    std::uint32_t next_dtd;
    std::uint32_t token;
    std::uint32_t buffer[5];
    std::uint32_t reserved;
    std::uint32_t setup[2];
    std::uint32_t pad[4];
};

static_assert(sizeof(chipidea_dqh) == 64U, "chipidea_dqh must be 64 bytes");

/// @brief 32-byte ChipIdea device transfer descriptor (dTD).
struct alignas(32) chipidea_dtd
{
    std::uint32_t next;
    std::uint32_t token;
    std::uint32_t buffer[5];
    std::uint32_t pad;
};

static_assert(sizeof(chipidea_dtd) == 32U, "chipidea_dtd must be 32 bytes");

/// @brief Cacheline/page-aligned device DMA storage supplied by the SoC or test harness.
struct chipidea_device_arena
{
    static constexpr std::uint32_t k_ep_count = 2U;
    static constexpr std::uint32_t k_qh_count = k_ep_count * 2U;
    static constexpr std::uint16_t k_max_packet = 64U;

    chipidea_dqh* qh_table = nullptr;                ///< 2 KB-aligned array of 4 dQH entries.
    chipidea_dtd* dtds = nullptr;                    ///< 32 B-aligned array of 4 dTD entries.
    std::uint8_t (*ep_bufs)[k_max_packet] = nullptr; ///< 64 B-aligned [4][64] packet buffers.
};

/// @brief 32-byte EHCI queue transfer descriptor (qTD).
struct alignas(32) chipidea_ehci_qtd
{
    std::uint32_t next;
    std::uint32_t alt_next;
    std::uint32_t token;
    std::uint32_t buffer[5];
};

static_assert(sizeof(chipidea_ehci_qtd) == 32U, "chipidea_ehci_qtd must be 32 bytes");

/// @brief EHCI queue head (QH).
struct alignas(32) chipidea_ehci_qh
{
    std::uint32_t horiz_link;
    std::uint32_t ep_chars;
    std::uint32_t ep_caps;
    std::uint32_t current_qtd;
    std::uint32_t next_qtd;
    std::uint32_t alt_next;
    std::uint32_t token;
    std::uint32_t buffer[5];
};

/// @brief Cacheline-aligned host DMA storage supplied by the SoC or test harness.
struct chipidea_host_arena
{
    static constexpr std::uint32_t k_qtd_count = 8U;
    static constexpr std::uint32_t k_ctrl_buf_size = 256U;
    static constexpr std::uint32_t k_bulk_bounce_size = 512U;

    chipidea_ehci_qh* qh = nullptr;
    chipidea_ehci_qtd* qtds = nullptr;   ///< Array of k_qtd_count qTDs.
    std::uint8_t* setup_buf = nullptr;   ///< 32 B-aligned 8-byte buffer.
    std::uint8_t* ctrl_buf = nullptr;    ///< 32 B-aligned 256-byte buffer.
    std::uint8_t* bulk_bounce = nullptr; ///< 32 B-aligned 512-byte bounce buffer.
};

/// @brief Portable ChipIdea CI13xxx USB Device driver (EP0 + EP1 Bulk + ULPI).
class chipidea_device
{
public:
    explicit chipidea_device(chipidea_controller_cfg default_cfg, core::environment env,
                             chipidea_board_hooks& hooks, chipidea_device_arena arena) noexcept
        : m_cfg(default_cfg)
        , m_env(env)
        , m_hooks(hooks)
        , m_arena(arena)
    {
    }

    // ── Controller probe & lifecycle ────────────────────────────────────
    void select_controller(std::uint32_t index) noexcept;
    [[nodiscard]] const chipidea_controller_cfg& active_cfg() const noexcept
    {
        return m_cfg;
    }
    [[nodiscard]] std::uint32_t phy_id() noexcept;
    [[nodiscard]] std::uint32_t otg_status() const noexcept;
    void arm_id_pullup() noexcept;
    [[nodiscard]] std::uint8_t phy_reg(std::uint8_t addr) noexcept;
    [[nodiscard]] std::uint32_t last_setup(std::uint8_t out[8]) const noexcept;

    [[nodiscard]] std::int32_t init(const hal::usb_device_config& config) noexcept;
    [[nodiscard]] std::int32_t start() noexcept;
    void stop() noexcept;
    [[nodiscard]] std::int32_t poll_event(hal::usb_device_event* out_event) noexcept;
    [[nodiscard]] std::int32_t process_rx_fifo() noexcept;
    [[nodiscard]] bool enumerated() const noexcept
    {
        return m_enumerated;
    }
    [[nodiscard]] bool handle_irq(std::uint32_t gic_id) noexcept;

    [[nodiscard]] std::int32_t bulk_receive_ep1(std::uint8_t* buf, std::uint16_t max_len) noexcept;
    [[nodiscard]] std::int32_t bulk_transmit_ep1(const std::uint8_t* buf,
                                                 std::uint16_t len) noexcept;

    // ── EP0 engine ──────────────────────────────────────────────────────
    [[nodiscard]] std::int32_t ep0_init() noexcept;
    void ep0_set_bootloader_mode(bool enabled) noexcept
    {
        m_ep0_bootloader_mode = enabled;
    }
    [[nodiscard]] bool ep0_bootloader_mode() const noexcept
    {
        return m_ep0_bootloader_mode;
    }
    [[nodiscard]] std::int32_t ep0_handle_setup(const hal::setup_packet& setup) noexcept;
    [[nodiscard]] std::int32_t ep0_send_data(const std::uint8_t* data, std::uint16_t len) noexcept;
    [[nodiscard]] std::int32_t ep0_send_zlp() noexcept;
    [[nodiscard]] std::int32_t ep0_poll_in_complete() noexcept;
    void ep0_handle_in_interrupt() noexcept;
    [[nodiscard]] std::int32_t ep0_handle_status_out() noexcept;
    void ep0_stall() noexcept;
    [[nodiscard]] bool ep0_is_stalled() const noexcept
    {
        return m_ep0_stalled;
    }
    void ep0_reset() noexcept;
    [[nodiscard]] std::uint8_t ep0_get_configuration() const noexcept
    {
        return m_ep0_config_value;
    }
    [[nodiscard]] std::uint8_t ep0_get_deferred_address() const noexcept
    {
        return m_ep0_deferred_address;
    }

    // ── Bulk engine ─────────────────────────────────────────────────────
    [[nodiscard]] std::int32_t bulk_init(std::uint8_t ep_num) noexcept;
    [[nodiscard]] std::int32_t bulk_deinit(std::uint8_t ep_num) noexcept;
    void bulk_reset_fifo_map() noexcept {}
    [[nodiscard]] std::int32_t bulk_send(std::uint8_t ep_num, const std::uint8_t* data,
                                         std::uint16_t len) noexcept;
    [[nodiscard]] std::int32_t bulk_receive(std::uint8_t ep_num, std::uint8_t* buf,
                                            std::uint16_t max_len, std::uint16_t* out_len) noexcept;
    [[nodiscard]] std::int32_t bulk_queue_received_packet(std::uint8_t ep_num,
                                                          const std::uint8_t* data,
                                                          std::uint16_t len) noexcept;
    [[nodiscard]] std::int32_t bulk_rearm_out(std::uint8_t ep_num) noexcept;
    void bulk_set_halt(std::uint8_t ep_num, bool in_endpoint, bool halted) noexcept;
    [[nodiscard]] bool bulk_is_halted(std::uint8_t ep_num, bool in_endpoint) const noexcept;
    [[nodiscard]] std::int32_t bulk_clear_halt(std::uint8_t ep_num, bool in_endpoint) noexcept;
    [[nodiscard]] bool bulk_tx_ready(std::uint8_t ep_num) noexcept;
    void bulk_handle_in_interrupt() noexcept;

private:
    enum class xfer_state : std::uint8_t
    {
        idle = 0,
        active,
        done,
        error,
    };

    enum class ep0_state : std::uint8_t
    {
        idle = 0,
        data_in,
        status_in,
        status_out,
        stalled,
    };

    static constexpr std::uint32_t k_qh_count = chipidea_device_arena::k_qh_count;
    static constexpr std::uint8_t k_max_bulk_ep = 1U;
    static constexpr std::uint8_t k_rx_queue_depth = 4U;

    struct rx_packet
    {
        std::uint8_t ep_num = 0U;
        std::uint16_t len = 0U;
        std::uint8_t data[hal::usb::k_bulk_max_packet] = {};
    };

    [[nodiscard]] std::uint32_t read_usb(std::uint32_t off) const noexcept;
    void write_usb(std::uint32_t off, std::uint32_t val) const noexcept;
    [[nodiscard]] bool wait_usb_clear(std::uint32_t off, std::uint32_t mask,
                                      std::uint32_t timeout_ms) const noexcept;
    void release_phy_clock() const noexcept;
    [[nodiscard]] bool ulpi_idle() noexcept;
    [[nodiscard]] bool ulpi_read(std::uint8_t addr, std::uint8_t* value) noexcept;
    [[nodiscard]] bool ulpi_write(std::uint8_t addr, std::uint8_t value) noexcept;
    void configure_phy_for_device() noexcept;
    [[nodiscard]] std::int32_t controller_reset() const noexcept;

    void core_reset_queues() noexcept;
    void core_flush_all() noexcept;
    [[nodiscard]] std::int32_t xfer_start(std::uint8_t ep, bool in, const std::uint8_t* data,
                                          std::uint16_t len) noexcept;
    [[nodiscard]] xfer_state xfer_poll(std::uint8_t ep, bool in, std::uint16_t* actual) noexcept;
    [[nodiscard]] bool xfer_pending(std::uint8_t ep, bool in) const noexcept;
    void xfer_cancel(std::uint8_t ep, bool in) noexcept;
    [[nodiscard]] bool read_setup_packet(std::uint8_t out[8]) noexcept;

    void handle_bus_reset() noexcept;
    void latch_hardware_events() noexcept;
    [[nodiscard]] std::uint32_t take_pending_event() noexcept;
    void arm_usb_irq() noexcept;

    [[nodiscard]] std::int32_t ep0_arm_status_out() noexcept;
    [[nodiscard]] std::int32_t ep0_handle_get_descriptor(const hal::setup_packet& setup) noexcept;
    [[nodiscard]] std::int32_t ep0_handle_feature(const hal::setup_packet& setup,
                                                  bool set_feature) noexcept;
    void bulk_service_out(std::uint8_t ep_num) noexcept;
    void bulk_service_in(std::uint8_t ep_num) noexcept;

    chipidea_controller_cfg m_cfg;
    core::environment m_env;
    chipidea_board_hooks& m_hooks;
    chipidea_device_arena m_arena;

    bool m_initialized = false;
    bool m_started = false;
    bool m_enumerated = false;
    bool m_resetting = false;
    bool m_suspended = false;
    bool m_sof_enabled = false;
    bool m_irq_armed = false;
    std::uint32_t m_pending_events = 0U;

    bool m_pending[k_qh_count] = {};
    std::uint16_t m_req_len[k_qh_count] = {};
    std::uint8_t m_last_setup[8] = {};
    std::uint32_t m_setup_count = 0U;

    ep0_state m_ep0_state = ep0_state::idle;
    bool m_ep0_stalled = false;
    bool m_ep0_bootloader_mode = false;
    std::uint8_t m_ep0_config_value = 0U;
    std::uint8_t m_ep0_deferred_address = 0U;

    bool m_bulk_initialized[k_max_bulk_ep] = {};
    bool m_bulk_in_halted[k_max_bulk_ep] = {};
    bool m_bulk_out_halted[k_max_bulk_ep] = {};
    rx_packet m_rx_queue[k_rx_queue_depth] = {};
    std::uint8_t m_rx_head = 0U;
    std::uint8_t m_rx_tail = 0U;
    std::uint8_t m_rx_count = 0U;
};

static_assert(std::is_trivially_destructible_v<chipidea_device>,
              "chipidea_device must be trivially destructible");

/// @brief Portable ChipIdea EHCI USB Host driver for Zynq-7000 USB0/USB1 (UG585 Ch. 15).
class chipidea_host
{
public:
    explicit chipidea_host(const chipidea_controller_cfg& cfg, core::environment env,
                           chipidea_board_hooks& hooks, chipidea_host_arena arena) noexcept
        : m_cfg(cfg)
        , m_env(env)
        , m_hooks(hooks)
        , m_arena(arena)
    {
    }

    [[nodiscard]] std::int32_t init() noexcept;
    void stop() noexcept;
    [[nodiscard]] std::int32_t wait_device(std::uint32_t timeout_ms) noexcept;
    [[nodiscard]] bool device_present() const noexcept
    {
        return m_present;
    }

    /// Class-agnostic address and SET_CONFIGURATION. Does not parse interface class codes.
    [[nodiscard]] std::int32_t enumerate_device(hal::usb_host_device_info* info) noexcept;
    /// Legacy MSC BOT/SCSI helper. Not required to use control() or bulk().
    [[nodiscard]] std::int32_t enumerate_msc(hal::usb_host_msc_info* info) noexcept;
    /// Pipe primitive for a class stack. Bulk uses this size, not a stored class record.
    [[nodiscard]] std::int32_t configure_bulk_pipe(bool in, std::uint16_t max_packet) noexcept;
    [[nodiscard]] std::int32_t control(const hal::usb_setup_packet& setup, void* data,
                                       std::uint16_t len) noexcept;
    [[nodiscard]] std::int32_t bulk_out(std::uint8_t ep, const void* data,
                                        std::uint32_t len) noexcept;
    [[nodiscard]] std::int32_t bulk_in(std::uint8_t ep, void* data, std::uint32_t len) noexcept;

    [[nodiscard]] std::uint32_t debug_hprt() const noexcept;
    [[nodiscard]] std::uint32_t debug_hcint(std::uint8_t ch) const noexcept;
    [[nodiscard]] std::uint32_t debug_hfnum() const noexcept;

private:
    [[nodiscard]] std::uint32_t read_usb(std::uint32_t off) const noexcept;
    void write_usb(std::uint32_t off, std::uint32_t val) const noexcept;
    [[nodiscard]] bool wait_usb(std::uint32_t off, std::uint32_t mask, bool set,
                                std::uint32_t timeout_ms) const noexcept;
    void delay_us(std::uint32_t us) const noexcept;
    [[nodiscard]] bool ulpi_read(std::uint8_t addr, std::uint8_t* value) const noexcept;
    [[nodiscard]] bool ulpi_write(std::uint8_t addr, std::uint8_t value) const noexcept;
    void probe_ulpi_id() noexcept;
    void force_ulpi_vbus() noexcept;
    [[nodiscard]] std::int32_t controller_reset() const noexcept;
    void write_port_sc(std::uint32_t set_bits, std::uint32_t clear_bits) noexcept;
    void clear_port_change() noexcept;
    void qtd_init(chipidea_ehci_qtd* td, std::uint32_t pid, std::uint8_t* data, std::uint32_t len,
                  bool dt) const noexcept;
    void qh_prepare(std::uint8_t addr, std::uint8_t ep, std::uint16_t mps,
                    bool eps_control) noexcept;
    [[nodiscard]] std::int32_t run_qtds(chipidea_ehci_qtd* first, std::uint32_t count,
                                        std::uint32_t timeout_ms) noexcept;
    [[nodiscard]] std::int32_t control_xfer(const hal::usb_setup_packet& setup, void* data,
                                            std::uint16_t len) noexcept;
    [[nodiscard]] std::int32_t bulk_xfer(std::uint8_t ep, bool in, std::uint8_t* data,
                                         std::uint32_t len, std::uint8_t* toggle,
                                         std::uint16_t mps) noexcept;

    chipidea_controller_cfg m_cfg;
    core::environment m_env;
    chipidea_board_hooks& m_hooks;
    chipidea_host_arena m_arena;

    bool m_ready = false;
    bool m_present = false;
    std::uint8_t m_addr = 0U;
    std::uint16_t m_ep0_mps = 64U;
    std::uint8_t m_bulk_out_toggle = 0U;
    std::uint8_t m_bulk_in_toggle = 0U;
    std::uint16_t m_bulk_out_mps = 64U;
    std::uint16_t m_bulk_in_mps = 64U;
    std::uint32_t m_last_port_sc = 0U;
    std::uint32_t m_last_token = 0U;
    bool m_async_held = false;
    std::uint32_t m_ulpi_id = 0U;
    hal::usb_host_msc_info m_msc{};
};

static_assert(std::is_trivially_destructible_v<chipidea_host>,
              "chipidea_host must be trivially destructible");

} // namespace drivers
} // namespace hephaestus
