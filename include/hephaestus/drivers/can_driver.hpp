// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file can_driver.hpp
/// @brief Portable STM32 bxCAN controller driver (RM0385 §36, dual CAN1/CAN2 configuration).
/// @note Controller mechanism only: bit timing, modes, filters, mailboxes, FIFOs, error state and
///       interrupts. CANopen, ISO-TP and other higher-layer protocols stay with consumers.

#include "hephaestus/core/ownership.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace hephaestus::drivers
{

// ── descriptors ──────────────────────────────────────────────

/// @brief One bxCAN cell: register base, clock token, and its four NVIC lines (RM0385 §36.8).
struct stm32_bxcan_instance_desc
{
    std::uintptr_t base{0U};
    std::uint32_t clock_token{0U};
    std::uint32_t tx_irq{0U};
    std::uint32_t rx0_irq{0U};
    std::uint32_t rx1_irq{0U};
    std::uint32_t sce_irq{0U};
};

/// @brief Dual bxCAN SoC description. Instance 0 is CAN1 (master), instance 1 is CAN2 (slave).
/// @note CAN2 has no direct access to the shared 512-byte SRAM and filter block; both live in
///       CAN1 (RM0385 §36.2, Figure 439). Initializing CAN2 therefore also enables
///       @ref filter_clock_token (the CAN1 clock) and holds it until CAN2 is deinitialized.
struct stm32_bxcan_descriptor
{
    std::array<stm32_bxcan_instance_desc, 2U> instances{};
    std::uint8_t instance_count{2U};
    std::uintptr_t filter_base{0U};
    std::uint32_t filter_clock_token{0U};
    std::uint8_t filter_bank_count{28U};
    std::uint64_t timeout_us{50000U};
    std::uint32_t max_polls{1000000U};
};

/// @brief STM32F74x/F75x CAN1 0x40006400 (IRQ 19..22) and CAN2 0x40006800 (IRQ 63..66).
extern const stm32_bxcan_descriptor k_stm32f746_can_desc;

// ── configuration types ──────────────────────────────────────

/// @brief Test/operating mode selected through CAN_BTR.LBKM/SILM (RM0385 §36.5).
/// @note Measured on STM32F746 (NUCLEO-F746ZG): leaving initialization mode in @ref start
///       waits for 11 recessive bits on the CAN_RX pad in every mode, loopback ones included.
///       A floating or analog CAN_RX makes start() return k_timed_out. Route CAN_RX as its
///       alternate function with a pull-up (or a transceiver) before start().
enum class can_mode : std::uint8_t
{
    normal = 0U,
    loopback = 1U,
    silent = 2U,
    silent_loopback = 3U
};

/// @brief Register-level bit timing. Values are in time quanta, not register encodings.
struct can_bit_timing
{
    std::uint16_t prescaler{0U}; ///< 1..1024 (CAN_BTR.BRP + 1).
    std::uint8_t bs1_tq{0U};     ///< 1..16 (CAN_BTR.TS1 + 1).
    std::uint8_t bs2_tq{0U};     ///< 1..8 (CAN_BTR.TS2 + 1).
    std::uint8_t sjw_tq{1U};     ///< 1..4 (CAN_BTR.SJW + 1), and not above BS1 or BS2.
};

/// @brief Result of a bit-timing calculation, with the achieved bitrate and sample point.
struct can_timing_result
{
    can_bit_timing timing{};
    std::uint32_t kernel_hz{0U};
    std::uint32_t bitrate{0U};               ///< Achieved bitrate, rounded down to 1 bit/s.
    std::uint32_t bitrate_error_ppm{0U};     ///< |achieved - target| / target.
    std::uint16_t sample_point_permille{0U}; ///< (1 + BS1) / (1 + BS1 + BS2).
};

/// @brief Controller configuration for @ref stm32_bxcan::init.
/// @note When @ref bitrate is non-zero the timing is solved from @ref kernel_hz (APB1; 0 queries
///       the clock gate) and @ref timing is ignored except for @ref can_bit_timing::sjw_tq.
///       When @ref bitrate is zero, @ref timing is used exactly as given.
struct can_config
{
    can_mode mode{can_mode::normal};
    std::uint32_t bitrate{0U};
    std::uint32_t kernel_hz{0U};
    std::uint16_t sample_point_permille{875U};
    std::uint16_t sample_point_tolerance_permille{50U};
    std::uint32_t bitrate_tolerance_ppm{0U};
    can_bit_timing timing{};
    bool auto_bus_off{false};       ///< CAN_MCR.ABOM.
    bool no_auto_retransmit{false}; ///< CAN_MCR.NART.
    bool tx_fifo_priority{false};   ///< CAN_MCR.TXFP: request order instead of identifier order.
    bool rx_fifo_locked{false};     ///< CAN_MCR.RFLM: keep oldest frames on overrun.
    bool auto_wakeup{false};        ///< CAN_MCR.AWUM.
    bool debug_freeze{false};       ///< CAN_MCR.DBF.
    bool time_triggered{false};     ///< CAN_MCR.TTCM: rejected with k_no_sys (ES0290 §2.13.1).
};

/// @brief One CAN frame. @ref filter_index is filled on reception only (CAN_RDTxR.FMI).
struct can_frame
{
    std::uint32_t id{0U};
    bool extended{false};
    bool rtr{false};
    std::uint8_t dlc{0U};
    std::array<std::uint8_t, 8U> data{};
    std::uint8_t filter_index{0U};
};

enum class can_fifo : std::uint8_t
{
    fifo0 = 0U,
    fifo1 = 1U
};

enum class can_filter_scale : std::uint8_t
{
    dual_16bit = 0U,
    single_32bit = 1U
};

enum class can_filter_mode : std::uint8_t
{
    id_mask = 0U,
    id_list = 1U
};

/// @brief Identifier entry of a filter bank.
struct can_filter_id
{
    std::uint32_t id{0U};
    bool extended{false};
    bool rtr{false};
};

/// @brief Mask entry paired with an identifier entry. A set bit means "must match". The mask is
///        aligned like its paired identifier (standard or extended).
struct can_filter_mask
{
    std::uint32_t id_mask{0U};
    bool match_ide{true};
    bool match_rtr{false};
};

/// @brief Filter bank configuration (RM0385 §36.7.4, Figure 446).
/// @note Entries used per scale and mode:
///       - 32-bit mask: ids[0] with masks[0].
///       - 32-bit list: ids[0], ids[1].
///       - 16-bit mask: ids[0] with masks[0], ids[1] with masks[1].
///       - 16-bit list: ids[0..3].
///       In 16-bit scale an extended identifier keeps only STID and EXID[17:15], so its bits
///       [14:0] (and those of its mask) must be zero.
struct can_filter_config
{
    std::uint8_t bank{0U};
    can_filter_scale scale{can_filter_scale::single_32bit};
    can_filter_mode mode{can_filter_mode::id_mask};
    can_fifo fifo{can_fifo::fifo0};
    bool activate{true};
    std::array<can_filter_id, 4U> ids{};
    std::array<can_filter_mask, 2U> masks{};
};

/// @brief Per-mailbox transmit status from CAN_TSR (RM0385 §36.9.2).
struct can_tx_status
{
    bool empty{false};            ///< TMEx.
    bool request_complete{false}; ///< RQCPx.
    bool ok{false};               ///< TXOKx.
    bool arbitration_lost{false}; ///< ALSTx.
    bool transmit_error{false};   ///< TERRx.
};

/// @brief CAN_ESR.LEC values (RM0385 §36.9.2).
enum class can_last_error : std::uint8_t
{
    none = 0U,
    stuff = 1U,
    form = 2U,
    acknowledgment = 3U,
    bit_recessive = 4U,
    bit_dominant = 5U,
    crc = 6U,
    set_by_software = 7U
};

/// @brief Snapshot of CAN_ESR.
struct can_error_status
{
    std::uint8_t tec{0U};
    std::uint8_t rec{0U};
    can_last_error last_error{can_last_error::none};
    bool bus_off{false};
    bool error_passive{false};
    bool error_warning{false};
};

/// @brief Event counters for one instance.
struct can_diagnostics
{
    std::uint32_t tx_requests{0U};
    std::uint32_t rx_frames{0U};
    std::array<std::uint32_t, 2U> fifo_overruns{};
    std::array<std::uint32_t, 2U> fifo_full{};
    std::uint32_t error_irqs{0U};
    std::uint32_t timeouts{0U};
};

/// @brief Interrupt source bits; values equal the CAN_IER bit positions (RM0385 §36.9.2).
namespace can_irq
{
inline constexpr std::uint32_t k_tx_mailbox_empty = 1U << 0U;
inline constexpr std::uint32_t k_fifo0_pending = 1U << 1U;
inline constexpr std::uint32_t k_fifo0_full = 1U << 2U;
inline constexpr std::uint32_t k_fifo0_overrun = 1U << 3U;
inline constexpr std::uint32_t k_fifo1_pending = 1U << 4U;
inline constexpr std::uint32_t k_fifo1_full = 1U << 5U;
inline constexpr std::uint32_t k_fifo1_overrun = 1U << 6U;
inline constexpr std::uint32_t k_error_warning = 1U << 8U;
inline constexpr std::uint32_t k_error_passive = 1U << 9U;
inline constexpr std::uint32_t k_bus_off = 1U << 10U;
inline constexpr std::uint32_t k_last_error_code = 1U << 11U;
inline constexpr std::uint32_t k_error = 1U << 15U;
} // namespace can_irq

using can_tx_complete_fn = void (*)(void* arg, std::uint8_t instance, std::uint8_t mailbox,
                                    const can_tx_status& status);
using can_rx_pending_fn = void (*)(void* arg, std::uint8_t instance, can_fifo fifo);
using can_error_fn = void (*)(void* arg, std::uint8_t instance, const can_error_status& status);

/// @brief Interrupt callbacks for one instance. All run in IRQ context.
struct can_callbacks
{
    can_tx_complete_fn on_tx_complete{nullptr};
    can_rx_pending_fn on_rx_pending{nullptr};
    can_error_fn on_error{nullptr};
    void* arg{nullptr};
};

// ── driver ───────────────────────────────────────────────────

/// @brief Portable STM32 bxCAN driver for CAN1 and CAN2 (RM0385 §36).
/// @note Ownership slot N of the registry guards instance N. The shared filter block lives in
///       CAN1; each instance may only program banks in its own range ([0, CAN2SB) for CAN1,
///       [CAN2SB, filter_bank_count) for CAN2).
class stm32_bxcan
{
public:
    static constexpr std::uint8_t k_mailbox_count = 3U;
    static constexpr std::uint8_t k_fifo_depth = 3U;
    static constexpr std::uint16_t k_max_prescaler = 1024U;
    static constexpr std::uint8_t k_max_bs1_tq = 16U;
    static constexpr std::uint8_t k_max_bs2_tq = 8U;
    static constexpr std::uint8_t k_max_sjw_tq = 4U;
    static constexpr std::uint32_t k_max_std_id = 0x7FFU;
    static constexpr std::uint32_t k_max_ext_id = 0x1FFFFFFFU;
    static constexpr std::uint32_t k_supported_irqs =
        can_irq::k_tx_mailbox_empty | can_irq::k_fifo0_pending | can_irq::k_fifo0_full |
        can_irq::k_fifo0_overrun | can_irq::k_fifo1_pending | can_irq::k_fifo1_full |
        can_irq::k_fifo1_overrun | can_irq::k_error_warning | can_irq::k_error_passive |
        can_irq::k_bus_off | can_irq::k_last_error_code | can_irq::k_error;

    stm32_bxcan(const stm32_bxcan_descriptor& desc, core::environment& env,
                core::ownership_registry* ownership = nullptr,
                std::uint32_t owner_id = core::k_kernel_owner) noexcept;

    // ── bit timing ───────────────────────────────────────────

    /// @brief Validate explicit timing ranges (prescaler, BS1, BS2, SJW <= min(BS1, BS2)).
    /// @return k_ok or k_invalid.
    [[nodiscard]] static std::int32_t validate_timing(const can_bit_timing& timing) noexcept;

    /// @brief Solve prescaler/BS1/BS2 for @p bitrate from @p kernel_hz.
    /// @param kernel_hz  CAN kernel (APB1) clock in Hz.
    /// @param bitrate  Target bitrate in bit/s.
    /// @param sample_point_permille  Target sample point, e.g. 875 for 87.5 %.
    /// @param sample_point_tolerance_permille  Largest accepted sample-point deviation.
    /// @param bitrate_tolerance_ppm  Largest accepted bitrate deviation (0 = exact).
    /// @param sjw_tq  Resynchronization jump width, 1..4.
    /// @param out  Solved timing on success.
    /// @return k_ok, or k_invalid for bad arguments or when no solution fits the tolerances.
    [[nodiscard]] static std::int32_t solve_timing(std::uint32_t kernel_hz, std::uint32_t bitrate,
                                                   std::uint16_t sample_point_permille,
                                                   std::uint16_t sample_point_tolerance_permille,
                                                   std::uint32_t bitrate_tolerance_ppm,
                                                   std::uint8_t sjw_tq,
                                                   can_timing_result& out) noexcept;

    // ── lifecycle ────────────────────────────────────────────

    /// @brief Wake, configure, and start one instance.
    /// @return k_ok; k_invalid / k_no_sys for bad or unsupported configuration (nothing touched);
    ///         k_busy when another owner holds the instance or it is already initialized;
    ///         k_io on bus fault (including while starting) or k_timed_out when INAK never
    ///         sets (both roll back clock and lease); k_timed_out when the controller did not
    ///         synchronize on the bus (11
    ///         recessive bits). In that last case the instance stays initialized and held in
    ///         initialization mode with CANTX recessive: call @ref start to retry or
    ///         @ref deinit to release it.
    [[nodiscard]] std::int32_t init(std::uint8_t instance, const can_config& config) noexcept;

    /// @brief Disable interrupts, enter initialization then Sleep mode, release clock and lease.
    /// @return k_ok; k_timed_out or k_io when initialization mode (INAK) is not confirmed: the
    ///         controller may still be on the bus, so nothing is released and the instance stays
    ///         initialized (retry deinit); k_timed_out when only the Sleep acknowledge (SLAK)
    ///         is missing: the controller is put back into initialization mode (CANTX
    ///         recessive, off the bus), then the clock and lease are released and the instance
    ///         is deinitialized.
    /// @note CAN1 is left in initialization mode instead of Sleep while CAN2 is still active,
    ///       because CAN2 depends on the CAN1 filter block.
    [[nodiscard]] std::int32_t deinit(std::uint8_t instance) noexcept;

    /// @brief Leave initialization mode and wait for bus synchronization (INAK clear).
    /// @return k_ok, k_timed_out (controller put back into initialization mode), or k_io.
    [[nodiscard]] std::int32_t start(std::uint8_t instance) noexcept;

    /// @brief Request initialization mode (INRQ) and wait for INAK.
    /// @return k_ok, k_io, or k_timed_out with INAK not set: the instance stays started (the
    ///         controller may still be on the bus) with its clock and lease held.
    [[nodiscard]] std::int32_t stop(std::uint8_t instance) noexcept;

    /// @brief Manual bus-off recovery when ABOM is clear (RM0385 §36.7.6): enter and leave
    ///        initialization mode. BOFF clears after 128 x 11 recessive bits in normal mode.
    /// @return k_invalid if automatic bus-off management is enabled, else as @ref start.
    [[nodiscard]] std::int32_t recover_bus_off(std::uint8_t instance) noexcept;

    [[nodiscard]] bool is_initialized(std::uint8_t instance) const noexcept;
    [[nodiscard]] bool is_started(std::uint8_t instance) const noexcept;

    /// @brief Timing programmed by the last successful @ref init.
    [[nodiscard]] std::int32_t timing(std::uint8_t instance, can_timing_result& out) const noexcept;

    // ── filters ──────────────────────────────────────────────

    /// @brief Program CAN_FMR.CAN2SB (first bank owned by CAN2), 1..filter_bank_count-1.
    /// @return k_busy if an instance is held by another owner, k_invalid if neither instance is
    ///         initialized by this driver or @p can2_start_bank is out of range.
    [[nodiscard]] std::int32_t set_filter_split(std::uint8_t can2_start_bank) noexcept;

    /// @brief Read CAN_FMR.CAN2SB.
    [[nodiscard]] std::int32_t filter_split(std::uint8_t& out_can2_start_bank) noexcept;

    /// @brief Configure one bank under FINIT (pauses reception on both CANs briefly).
    [[nodiscard]] std::int32_t configure_filter(std::uint8_t instance,
                                                const can_filter_config& config) noexcept;

    /// @brief Set or clear CAN_FA1R.FACTx for a bank in the instance's range.
    [[nodiscard]] std::int32_t set_filter_active(std::uint8_t instance, std::uint8_t bank,
                                                 bool active) noexcept;

    /// @brief Encode an identifier/mask entry for a 32-bit filter register (Figure 446).
    [[nodiscard]] static std::uint32_t encode_filter32(std::uint32_t id, bool extended, bool ide,
                                                       bool rtr) noexcept;

    /// @brief Encode an identifier/mask entry for a 16-bit filter half-word (Figure 446).
    [[nodiscard]] static std::uint16_t encode_filter16(std::uint32_t id, bool extended, bool ide,
                                                       bool rtr) noexcept;

    // ── transmit ─────────────────────────────────────────────

    /// @brief Queue @p frame in the lowest-numbered empty mailbox.
    /// @return Mailbox index 0..2; k_busy when all three are pending; k_invalid for a bad frame
    ///         or uninitialized instance; k_perm in silent mode (cannot transmit, §36.5.1);
    ///         k_io on bus fault.
    [[nodiscard]] std::int32_t transmit(std::uint8_t instance, const can_frame& frame) noexcept;

    /// @brief Request abort of a pending mailbox (CAN_TSR.ABRQx).
    [[nodiscard]] std::int32_t abort(std::uint8_t instance, std::uint8_t mailbox) noexcept;

    /// @brief Read CAN_TSR for one mailbox without clearing anything. When the TX interrupt has
    ///        already acknowledged the request, the result it recorded is returned instead.
    [[nodiscard]] std::int32_t tx_status(std::uint8_t instance, std::uint8_t mailbox,
                                         can_tx_status& out) noexcept;

    /// @brief True once the mailbox is empty again (sent, failed with NART, or aborted).
    [[nodiscard]] bool tx_complete(std::uint8_t instance, std::uint8_t mailbox) noexcept;

    /// @brief Wait up to @p timeout_us for the mailbox to empty.
    /// @return k_ok when TXOK is set; k_io when the request ended without TXOK (ALST, TERR, or
    ///         abort); k_timed_out with the mailbox still pending (call @ref abort to drop it).
    [[nodiscard]] std::int32_t wait_tx(std::uint8_t instance, std::uint8_t mailbox,
                                       std::uint64_t timeout_us) noexcept;

    // ── receive ──────────────────────────────────────────────

    /// @brief Pop one frame from @p fifo without blocking.
    /// @return k_ok, k_no_data when FMP is zero, k_invalid, or k_io. Overrun and full flags are
    ///         counted in @ref diagnostics and cleared.
    [[nodiscard]] std::int32_t receive(std::uint8_t instance, can_fifo fifo,
                                       can_frame& out) noexcept;

    /// @brief Number of frames pending in @p fifo (CAN_RFxR.FMP).
    [[nodiscard]] std::int32_t pending(std::uint8_t instance, can_fifo fifo,
                                       std::uint8_t& out_count) noexcept;

    // ── errors ───────────────────────────────────────────────

    [[nodiscard]] std::int32_t error_status(std::uint8_t instance, can_error_status& out) noexcept;

    /// @brief Reset CAN_ESR.LEC to "no error".
    [[nodiscard]] std::int32_t clear_last_error(std::uint8_t instance) noexcept;

    // ── interrupts ───────────────────────────────────────────

    /// @brief Replace the callbacks of an instance (taken under the IRQ guard).
    [[nodiscard]] std::int32_t set_callbacks(std::uint8_t instance,
                                             const can_callbacks& callbacks) noexcept;

    /// @brief Program CAN_IER to @p sources and enable the NVIC lines that serve them.
    /// @note Selecting any of EWG/EPV/BOF/LEC also sets ERRIE, which gates them (§36.8).
    [[nodiscard]] std::int32_t enable_interrupts(std::uint8_t instance, std::uint32_t sources,
                                                 std::uint8_t priority) noexcept;

    /// @brief Clear CAN_IER and disable the four NVIC lines.
    [[nodiscard]] std::int32_t disable_interrupts(std::uint8_t instance) noexcept;

    /// @brief TX vector: clear RQCPx of finished mailboxes and report each one.
    void handle_tx_irq(std::uint8_t instance) noexcept;
    /// @brief FIFO0 vector: count/clear FULL and FOVR, report pending frames.
    void handle_rx0_irq(std::uint8_t instance) noexcept;
    /// @brief FIFO1 vector: count/clear FULL and FOVR, report pending frames.
    void handle_rx1_irq(std::uint8_t instance) noexcept;
    /// @brief Status-change/error vector: clear ERRI, WKUI, SLAKI and report CAN_ESR.
    void handle_sce_irq(std::uint8_t instance) noexcept;

    [[nodiscard]] const can_diagnostics& diagnostics(std::uint8_t instance) const noexcept;

private:
    /// Result handle_tx_irq() took from CAN_TSR before clearing RQCP, kept until the mailbox
    /// is reused, so tx_status()/wait_tx() still see it.
    struct tx_latch
    {
        bool valid{false};
        bool ok{false};
        bool arbitration_lost{false};
        bool transmit_error{false};
    };

    struct instance_state
    {
        std::array<tx_latch, k_mailbox_count> tx_latched{};
        can_timing_result timing{};
        can_callbacks callbacks{};
        can_diagnostics stats{};
        can_mode mode{can_mode::normal};
        bool auto_bus_off{false};
        bool owns_lease{false};
        bool initialized{false};
        bool started{false};
        bool holds_filter_clock{false};
    };

    [[nodiscard]] bool valid_instance(std::uint8_t instance) const noexcept;
    [[nodiscard]] bool ready(std::uint8_t instance) const noexcept;
    [[nodiscard]] static std::int32_t validate_config(const can_config& config) noexcept;
    [[nodiscard]] static std::int32_t
    validate_filter_entries(const can_filter_config& config) noexcept;
    [[nodiscard]] std::int32_t wait_msr(std::uint8_t instance, std::uint32_t mask,
                                        std::uint32_t expected) noexcept;
    [[nodiscard]] std::int32_t enter_init_mode(std::uint8_t instance) noexcept;
    [[nodiscard]] std::int32_t enter_sleep_mode(std::uint8_t instance) noexcept;
    [[nodiscard]] std::int32_t release_resources(std::uint8_t instance) noexcept;
    [[nodiscard]] std::int32_t release_lease(std::uint8_t instance) noexcept;
    [[nodiscard]] std::int32_t bank_in_range(std::uint8_t instance, std::uint8_t bank) noexcept;
    [[nodiscard]] bool other_owner_holds(std::uint8_t instance) const noexcept;
    void handle_rx_irq(std::uint8_t instance, can_fifo fifo) noexcept;

    const stm32_bxcan_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
    core::ownership_registry* m_ownership{nullptr};
    std::uint32_t m_owner_id{core::k_kernel_owner};
    std::array<instance_state, 2U> m_state{};
};

static_assert(std::is_trivially_destructible_v<stm32_bxcan>,
              "stm32_bxcan must stay trivially destructible for static storage");

} // namespace hephaestus::drivers
