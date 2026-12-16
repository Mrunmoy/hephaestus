// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file usb_dwc2.hpp
/// @brief Portable Synopsys DWC2 USB OTG_FS device and host drivers for STM32F2/F4/H7
/// (RM0033 Ch. 29, RM0090 Ch. 34, RM0433 Ch. 57).

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"
#include "hephaestus/hal/usb.hpp"
#include "hephaestus/hal/usb_bulk.hpp"
#include "hephaestus/hal/usb_descriptor.hpp"
#include "hephaestus/hal/usb_ep0.hpp"
#include "hephaestus/hal/usb_fifo_layout.hpp"
#include "hephaestus/hal/usb_host.hpp"
#include "hephaestus/hal/usb_protocol_bridge.hpp"

#include <cstdint>
#include <type_traits>

namespace hephaestus
{
namespace drivers
{

/// @brief Silicon GCCFG/VBUS sensing variant between STM32F2/F4 and STM32H7.
enum class dwc2_vbus_model : std::uint8_t
{
    f2_f4_vbusasen = 0,
    h7_vbden = 1,
};

/// @brief Hardware descriptor for a DWC2 OTG_FS device controller.
struct dwc2_device_desc
{
    std::uintptr_t otg_base = 0x50000000U;
    std::uint32_t irq_num = 67U;
    std::uint8_t irq_priority = 0x50U;
    std::uint16_t total_fifo_words = hal::usb::k_otg_fs_fifo_words;
    std::uint16_t bulk_tx_fifo_words = hal::usb::k_bulk_tx_fifo_words;
    std::uint16_t bulk_ep1_tx_fifo_words = hal::usb::k_bulk_ep1_tx_fifo_words;
    dwc2_vbus_model vbus_model = dwc2_vbus_model::f2_f4_vbusasen;
    std::uint32_t reset_timeout_loops = 500000U;
    std::uint32_t ep_disable_timeout = 10000U;
};

inline constexpr dwc2_device_desc k_stm32f207_usb_fs_device_desc{
    .otg_base = 0x50000000U,
    .irq_num = 67U,
    .irq_priority = 0x50U,
    .total_fifo_words = hal::usb::k_otg_fs_fifo_words,
    .bulk_tx_fifo_words = hal::usb::k_bulk_tx_fifo_words,
    .bulk_ep1_tx_fifo_words = hal::usb::k_bulk_ep1_tx_fifo_words,
    .vbus_model = dwc2_vbus_model::f2_f4_vbusasen,
    .reset_timeout_loops = 500000U,
    .ep_disable_timeout = 10000U,
};

inline constexpr dwc2_device_desc k_stm32f407_usb_fs_device_desc = k_stm32f207_usb_fs_device_desc;

/// RM0385 §42: OTG_FS at 0x50000000, IRQ 67, 1.25 KB FIFO, GCCFG.VBDEN VBUS sensing (the F7
/// core is the newer DWC2 revision with the H7-style GCCFG, not F4 VBUSASEN).
inline constexpr dwc2_device_desc k_stm32f746_usb_fs_device_desc{
    .otg_base = 0x50000000U,
    .irq_num = 67U,
    .irq_priority = 0x50U,
    .total_fifo_words = hal::usb::k_otg_fs_fifo_words,
    .bulk_tx_fifo_words = hal::usb::k_bulk_tx_fifo_words,
    .bulk_ep1_tx_fifo_words = hal::usb::k_bulk_ep1_tx_fifo_words,
    .vbus_model = dwc2_vbus_model::h7_vbden,
    .reset_timeout_loops = 500000U,
    .ep_disable_timeout = 10000U,
};

inline constexpr dwc2_device_desc k_stm32h743_usb2_fs_device_desc{
    .otg_base = 0x40080000U,
    .irq_num = 101U,
    .irq_priority = 0x50U,
    .total_fifo_words = hal::usb::k_otg_fs_fifo_words,
    .bulk_tx_fifo_words = hal::usb::k_bulk_tx_fifo_words,
    .bulk_ep1_tx_fifo_words = hal::usb::k_bulk_ep1_tx_fifo_words,
    .vbus_model = dwc2_vbus_model::h7_vbden,
    .reset_timeout_loops = 500000U,
    .ep_disable_timeout = 10000U,
};

/// @brief SoC/board hooks for DWC2 clocks, GPIO AF10 pins, and PWR USB33DEN.
class dwc2_board_hooks
{
public:
    virtual void prepare_device(core::mmio_bus& bus, core::clock_gate* clocks) noexcept = 0;
    virtual void disable_clocks(core::clock_gate* clocks) noexcept = 0;
    [[nodiscard]] virtual std::uint32_t read_core_clock_hz() const noexcept = 0;

protected:
    ~dwc2_board_hooks() noexcept = default;
};

/// @brief Unified Synopsys DWC2 USB device driver (core + EP0 + EP1 Bulk + Iris protocol bridge).
class dwc2_device
{
public:
    explicit dwc2_device(const dwc2_device_desc& desc, core::environment env,
                         dwc2_board_hooks& hooks) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_hooks(hooks)
    {
    }

    // ── device lifecycle & IRQ ──────────────────────────────────────────
    [[nodiscard]] std::int32_t init(const hal::usb_device_config& config) noexcept;
    [[nodiscard]] std::int32_t start() noexcept;
    void stop() noexcept;
    [[nodiscard]] std::int32_t poll_event(hal::usb_device_event* out_event) noexcept;
    [[nodiscard]] std::int32_t process_rx_fifo() noexcept;
    [[nodiscard]] bool enumerated() const noexcept
    {
        return m_enumerated;
    }
    [[nodiscard]] bool ready() const noexcept
    {
        return m_initialized;
    }
    void handle_irq() noexcept;

    [[nodiscard]] std::int32_t bulk_receive_ep1(std::uint8_t* buf, std::uint16_t max_len) noexcept;
    [[nodiscard]] std::int32_t bulk_transmit_ep1(const std::uint8_t* buf,
                                                 std::uint16_t len) noexcept;

    // ── EP0 control & protocol bridge ───────────────────────────────────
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

    void ep0_set_external_protocol(bool enabled) noexcept;
    [[nodiscard]] bool ep0_external_protocol() const noexcept
    {
        return m_ep0_external_protocol;
    }
    void ep0_defer_address(std::uint8_t address) noexcept
    {
        m_ep0_deferred_address = address;
        m_ep0_address_pending = true;
    }
    [[nodiscard]] std::int32_t ep0_arm_status_out() noexcept;
    [[nodiscard]] std::int32_t ep0_arm_out_data(std::uint8_t* buffer,
                                                std::uint16_t max_len) noexcept;
    void ep0_arm_for_setup() noexcept;
    void ep0_cancel_pending_transfers() noexcept;
    [[nodiscard]] bool ep0_take_xfer_completion(hal::usb_ep0_xfer_completion* out) noexcept;
    [[nodiscard]] bool take_pending_setup(hal::setup_packet* out) noexcept;
    [[nodiscard]] std::int32_t ep0_push_out_data(const std::uint8_t* data,
                                                 std::uint16_t len) noexcept;

    // ── Bulk endpoints ──────────────────────────────────────────────────
    [[nodiscard]] std::int32_t bulk_init(std::uint8_t ep_num) noexcept;
    [[nodiscard]] std::int32_t bulk_deinit(std::uint8_t ep_num) noexcept;
    void bulk_reset_fifo_map() noexcept;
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
    [[nodiscard]] bool bulk_tx_ready(std::uint8_t ep_num) const noexcept;
    void bulk_handle_in_interrupt() noexcept;

private:
    enum class ep0_state : std::uint8_t
    {
        idle = 0,
        data_in,
        data_out,
        status_out,
        status_in,
        stalled,
    };

    static constexpr std::uint8_t k_max_bulk_ep = 1U;
    static constexpr std::uint8_t k_rx_queue_depth = 4U;
    static constexpr std::uint8_t k_xfer_queue_depth = 8U;

    struct rx_packet
    {
        std::uint8_t ep_num = 0U;
        std::uint16_t len = 0U;
        std::uint8_t data[hal::usb::k_bulk_max_packet] = {};
    };

    [[nodiscard]] std::uint32_t read_reg(std::uint32_t off) const noexcept;
    void write_reg(std::uint32_t off, std::uint32_t val) const noexcept;
    [[nodiscard]] static constexpr std::uint32_t core_reg(std::uint32_t off) noexcept
    {
        return off;
    }
    [[nodiscard]] static constexpr std::uint32_t dev_reg(std::uint32_t off) noexcept
    {
        return 0x800U + off;
    }
    [[nodiscard]] static constexpr std::uint32_t pcgcctl_reg() noexcept
    {
        return 0xE00U;
    }
    [[nodiscard]] static constexpr std::uint32_t fifo_reg(std::uint8_t ep_num) noexcept
    {
        return 0x1000U + (static_cast<std::uint32_t>(ep_num) * 0x1000U);
    }

    [[nodiscard]] bool wait_bit_set(std::uint32_t off, std::uint32_t mask) const noexcept;
    [[nodiscard]] bool wait_bit_clear(std::uint32_t off, std::uint32_t mask) const noexcept;
    [[nodiscard]] std::uint32_t compute_trdt() const noexcept;
    [[nodiscard]] std::int32_t core_soft_reset() const noexcept;
    [[nodiscard]] std::int32_t flush_rx_fifo() const noexcept;
    [[nodiscard]] std::int32_t flush_all_tx_fifos() const noexcept;
    void flush_tx_fifo(std::uint8_t fifo_num) const noexcept;
    void read_rx_fifo(std::uint8_t* dst, std::uint16_t byte_count) const noexcept;
    void drain_rx_fifo(std::uint16_t byte_count) const noexcept;
    [[nodiscard]] std::int32_t dispatch_pending_setup() noexcept;
    [[nodiscard]] std::int32_t dispatch_setup_if_complete() noexcept;
    [[nodiscard]] std::int32_t handle_out_data_status(std::uint8_t ep_num,
                                                      std::uint16_t byte_count) noexcept;
    void apply_endpoint_masks() const noexcept;
    void apply_fifo_map() const noexcept;
    [[nodiscard]] std::uint32_t take_pending_event() noexcept;

    void ep0_abort_in() noexcept;
    void ep0_arm_status_out_internal() noexcept;
    void ep0_arm_setup_out() noexcept;
    void ep0_fill_tx_fifo() noexcept;
    void ep0_push_xfer_completion(hal::usb_ep0_xfer_kind kind, std::uint16_t len,
                                  bool cancelled) noexcept;
    [[nodiscard]] std::int32_t ep0_handle_get_descriptor(const hal::setup_packet& setup) noexcept;
    [[nodiscard]] std::int32_t
    ep0_handle_set_configuration(const hal::setup_packet& setup) noexcept;
    [[nodiscard]] std::int32_t ep0_handle_get_status(const hal::setup_packet& setup) noexcept;
    [[nodiscard]] std::int32_t ep0_handle_feature(const hal::setup_packet& setup,
                                                  bool set_feature) noexcept;

    void bulk_disable_endpoint(std::uint32_t ctl_off) const noexcept;
    void bulk_fill_tx_fifo(std::uint8_t ep_num) noexcept;
    void bulk_reset_queue_for_endpoint(std::uint8_t ep_num) noexcept;

    dwc2_device_desc m_desc;
    core::environment m_env;
    dwc2_board_hooks& m_hooks;

    bool m_initialized = false;
    bool m_started = false;
    bool m_enumerated = false;
    bool m_in_isr = false;
    std::uint32_t m_pending_events = 0U;
    hal::setup_packet m_pending_setup{};
    bool m_has_pending_setup = false;
    std::uint16_t m_rx_fifo_words = 0U;
    std::uint16_t m_ep0_tx_fifo_words = 0U;

    // EP0 state
    bool m_ep0_stalled = false;
    std::uint8_t m_ep0_config_value = 0U;
    std::uint8_t m_ep0_deferred_address = 0U;
    bool m_ep0_address_pending = false;
    ep0_state m_ep0_state = ep0_state::idle;
    bool m_ep0_bootloader_mode = false;
    bool m_ep0_external_protocol = false;
    bool m_ep0_ext_in_pending = false;
    std::uint16_t m_ep0_ext_in_len = 0U;
    bool m_ep0_ext_out_pending = false;
    std::uint8_t* m_ep0_ext_out_buffer = nullptr;
    std::uint16_t m_ep0_ext_out_capacity = 0U;
    std::uint16_t m_ep0_ext_out_received = 0U;
    hal::usb_ep0_xfer_completion m_ep0_xfer_queue[k_xfer_queue_depth] = {};
    std::uint8_t m_ep0_xfer_head = 0U;
    std::uint8_t m_ep0_xfer_tail = 0U;
    std::uint8_t m_ep0_tx_buffer[hal::usb::k_ep0_max_packet] = {};
    std::uint16_t m_ep0_tx_length = 0U;
    std::uint16_t m_ep0_tx_offset = 0U;

    // Bulk state
    bool m_bulk_initialized[k_max_bulk_ep] = {};
    bool m_bulk_in_halted[k_max_bulk_ep] = {};
    bool m_bulk_out_halted[k_max_bulk_ep] = {};
    rx_packet m_rx_queue[k_rx_queue_depth] = {};
    std::uint8_t m_rx_head = 0U;
    std::uint8_t m_rx_tail = 0U;
    std::uint8_t m_rx_count = 0U;
    std::uint8_t m_bulk_tx_buffer[hal::usb::k_bulk_max_packet] = {};
    std::uint16_t m_bulk_tx_length = 0U;
    std::uint16_t m_bulk_tx_offset = 0U;
};

static_assert(std::is_trivially_destructible_v<dwc2_device>,
              "dwc2_device must be trivially destructible");

/// @brief Hardware descriptor for a DWC2 USB host controller (e.g. STM32H7 USB2 OTG FS).
struct dwc2_host_desc
{
    std::uintptr_t otg_base = 0x40080000U;
    std::uint16_t rx_fifo_words = 128U;
    std::uint16_t nptx_fifo_words = 96U;
    std::uint16_t ptx_fifo_words = 96U;
    std::uint32_t trdt = 9U;
    std::uint32_t hfir = 48000U;
    dwc2_vbus_model vbus_model = dwc2_vbus_model::h7_vbden;
    std::uint32_t reset_timeout_loops = 200000U;
};

inline constexpr dwc2_host_desc k_stm32f207_usb_fs_host_desc{
    .otg_base = 0x50000000U,
    .rx_fifo_words = 128U,
    .nptx_fifo_words = 96U,
    .ptx_fifo_words = 96U,
    .trdt = 9U,
    .hfir = 48000U,
    .vbus_model = dwc2_vbus_model::f2_f4_vbusasen,
    .reset_timeout_loops = 200000U,
};

inline constexpr dwc2_host_desc k_stm32f407_usb_fs_host_desc = k_stm32f207_usb_fs_host_desc;

/// RM0385 §42: OTG_FS host on F7 uses GCCFG.VBDEN like H7.
inline constexpr dwc2_host_desc k_stm32f746_usb_fs_host_desc{
    .otg_base = 0x50000000U,
    .rx_fifo_words = 128U,
    .nptx_fifo_words = 96U,
    .ptx_fifo_words = 96U,
    .trdt = 9U,
    .hfir = 48000U,
    .vbus_model = dwc2_vbus_model::h7_vbden,
    .reset_timeout_loops = 200000U,
};

inline constexpr dwc2_host_desc k_stm32h743_usb2_fs_host_desc{
    .otg_base = 0x40080000U,
    .rx_fifo_words = 128U,
    .nptx_fifo_words = 96U,
    .ptx_fifo_words = 96U,
    .trdt = 9U,
    .hfir = 48000U,
    .vbus_model = dwc2_vbus_model::h7_vbden,
    .reset_timeout_loops = 200000U,
};

/// @brief SoC/board hooks for DWC2 Host clocks, USB33DEN, and AF10 pins.
class dwc2_host_board_hooks
{
public:
    [[nodiscard]] virtual std::int32_t
    enable_clocks_and_pins(core::mmio_bus& bus, core::clock_gate* clocks) noexcept = 0;
    virtual void disable_clocks(core::clock_gate* clocks) noexcept = 0;

protected:
    ~dwc2_host_board_hooks() noexcept = default;
};

/// @brief Portable Synopsys DWC2 polled USB Host driver for MSC/BOT enumeration & bulk I/O.
class dwc2_host
{
public:
    explicit dwc2_host(const dwc2_host_desc& desc, core::environment env,
                       dwc2_host_board_hooks& hooks) noexcept
        : m_desc(desc)
        , m_env(env)
        , m_hooks(hooks)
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
    [[nodiscard]] std::uint32_t read_otg(std::uint32_t off) const noexcept;
    void write_otg(std::uint32_t off, std::uint32_t val) const noexcept;
    [[nodiscard]] std::uint32_t read_host(std::uint32_t off) const noexcept;
    void write_host(std::uint32_t off, std::uint32_t val) const noexcept;
    [[nodiscard]] std::uint32_t read_ch(std::uint8_t ch, std::uint32_t off) const noexcept;
    void write_ch(std::uint8_t ch, std::uint32_t off, std::uint32_t val) const noexcept;
    [[nodiscard]] std::uint32_t read_fifo(std::uint8_t ch) const noexcept;
    void write_fifo(std::uint8_t ch, std::uint32_t val) const noexcept;

    void delay_us(std::uint32_t us) const noexcept;
    [[nodiscard]] bool wait_reg_mask(std::uint32_t off, std::uint32_t mask,
                                     bool set) const noexcept;
    [[nodiscard]] std::int32_t core_reset() const noexcept;
    void flush_fifos() const noexcept;
    void write_hprt(std::uint32_t set_bits, std::uint32_t clear_bits) const noexcept;
    void halt_channel(std::uint8_t ch) const noexcept;
    [[nodiscard]] std::int32_t channel_xfer_once(std::uint8_t ch, std::uint8_t ep, bool in,
                                                 std::uint8_t ep_type, std::uint16_t mps,
                                                 std::uint32_t pid, std::uint8_t* data,
                                                 std::uint32_t len,
                                                 std::uint32_t timeout_ms) noexcept;
    [[nodiscard]] std::int32_t channel_xfer(std::uint8_t ch, std::uint8_t ep, bool in,
                                            std::uint8_t ep_type, std::uint16_t mps,
                                            std::uint32_t pid, std::uint8_t* data,
                                            std::uint32_t len, std::uint32_t timeout_ms) noexcept;
    [[nodiscard]] std::int32_t control_xfer(const hal::usb_setup_packet& setup, void* data,
                                            std::uint16_t len) noexcept;

    dwc2_host_desc m_desc;
    core::environment m_env;
    dwc2_host_board_hooks& m_hooks;

    bool m_ready = false;
    bool m_present = false;
    std::uint8_t m_addr = 0U;
    std::uint16_t m_ep0_mps = 64U;
    std::uint8_t m_bulk_out_toggle = 0U;
    std::uint8_t m_bulk_in_toggle = 0U;
    std::uint16_t m_bulk_out_mps = 64U;
    std::uint16_t m_bulk_in_mps = 64U;
    hal::usb_host_msc_info m_msc{};

    std::uint32_t m_last_hcint = 0U;
    std::uint32_t m_last_hcchar = 0U;
    std::uint32_t m_last_hctsiz = 0U;
    std::uint32_t m_last_hnptx = 0U;
    std::uint32_t m_txerr_count = 0U;
};

static_assert(std::is_trivially_destructible_v<dwc2_host>,
              "dwc2_host must be trivially destructible");

} // namespace drivers
} // namespace hephaestus
