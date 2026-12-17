// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/can_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"

namespace hephaestus::drivers
{
namespace
{
// ── register map (RM0385 §36.9) ──────────────────────────────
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
constexpr std::uint32_t k_mailbox_stride = 0x10U;
constexpr std::uint32_t k_tdt_offset = 0x4U;
constexpr std::uint32_t k_tdl_offset = 0x8U;
constexpr std::uint32_t k_tdh_offset = 0xCU;
constexpr std::uint32_t k_fmr = 0x200U;
constexpr std::uint32_t k_fm1r = 0x204U;
constexpr std::uint32_t k_fs1r = 0x20CU;
constexpr std::uint32_t k_ffa1r = 0x214U;
constexpr std::uint32_t k_fa1r = 0x21CU;
constexpr std::uint32_t k_f0r1 = 0x240U;
constexpr std::uint32_t k_filter_stride = 0x8U;

// CAN_MCR
constexpr std::uint32_t k_mcr_inrq = 1U << 0U;
constexpr std::uint32_t k_mcr_sleep = 1U << 1U;
constexpr std::uint32_t k_mcr_txfp = 1U << 2U;
constexpr std::uint32_t k_mcr_rflm = 1U << 3U;
constexpr std::uint32_t k_mcr_nart = 1U << 4U;
constexpr std::uint32_t k_mcr_awum = 1U << 5U;
constexpr std::uint32_t k_mcr_abom = 1U << 6U;
constexpr std::uint32_t k_mcr_dbf = 1U << 16U;

// CAN_MSR
constexpr std::uint32_t k_msr_inak = 1U << 0U;
constexpr std::uint32_t k_msr_slak = 1U << 1U;
constexpr std::uint32_t k_msr_erri = 1U << 2U;
constexpr std::uint32_t k_msr_wkui = 1U << 3U;
constexpr std::uint32_t k_msr_slaki = 1U << 4U;

// CAN_TSR, per-mailbox fields are 8 bits apart; TME is a separate 3-bit field.
constexpr std::uint32_t k_tsr_rqcp = 1U << 0U;
constexpr std::uint32_t k_tsr_txok = 1U << 1U;
constexpr std::uint32_t k_tsr_alst = 1U << 2U;
constexpr std::uint32_t k_tsr_terr = 1U << 3U;
constexpr std::uint32_t k_tsr_abrq = 1U << 7U;
constexpr std::uint32_t k_tsr_tme_shift = 26U;

// CAN_RFxR
constexpr std::uint32_t k_rfr_fmp_mask = 0x3U;
constexpr std::uint32_t k_rfr_full = 1U << 3U;
constexpr std::uint32_t k_rfr_fovr = 1U << 4U;
constexpr std::uint32_t k_rfr_rfom = 1U << 5U;

// CAN_IER groups per vector (RM0385 §36.8, Figure 452).
constexpr std::uint32_t k_ier_tx_sources = can_irq::k_tx_mailbox_empty;
constexpr std::uint32_t k_ier_rx0_sources =
    can_irq::k_fifo0_pending | can_irq::k_fifo0_full | can_irq::k_fifo0_overrun;
constexpr std::uint32_t k_ier_rx1_sources =
    can_irq::k_fifo1_pending | can_irq::k_fifo1_full | can_irq::k_fifo1_overrun;
constexpr std::uint32_t k_ier_error_detail = can_irq::k_error_warning | can_irq::k_error_passive |
                                             can_irq::k_bus_off | can_irq::k_last_error_code;
constexpr std::uint32_t k_ier_sce_sources = k_ier_error_detail | can_irq::k_error;

// CAN_ESR
constexpr std::uint32_t k_esr_ewgf = 1U << 0U;
constexpr std::uint32_t k_esr_epvf = 1U << 1U;
constexpr std::uint32_t k_esr_boff = 1U << 2U;
constexpr std::uint32_t k_esr_lec_shift = 4U;
constexpr std::uint32_t k_esr_lec_mask = 0x7U;
constexpr std::uint32_t k_esr_tec_shift = 16U;
constexpr std::uint32_t k_esr_rec_shift = 24U;

// CAN_BTR
constexpr std::uint32_t k_btr_ts1_shift = 16U;
constexpr std::uint32_t k_btr_ts2_shift = 20U;
constexpr std::uint32_t k_btr_sjw_shift = 24U;
constexpr std::uint32_t k_btr_lbkm = 1U << 30U;
constexpr std::uint32_t k_btr_silm = 1U << 31U;

// CAN_TIxR / CAN_RIxR
constexpr std::uint32_t k_ir_txrq = 1U << 0U;
constexpr std::uint32_t k_ir_rtr = 1U << 1U;
constexpr std::uint32_t k_ir_ide = 1U << 2U;
constexpr std::uint32_t k_ir_exid_shift = 3U;
constexpr std::uint32_t k_ir_stid_shift = 21U;

// CAN_RDTxR
constexpr std::uint32_t k_rdt_dlc_mask = 0xFU;
constexpr std::uint32_t k_rdt_fmi_shift = 8U;

// CAN_FMR
constexpr std::uint32_t k_fmr_finit = 1U << 0U;
constexpr std::uint32_t k_fmr_can2sb_shift = 8U;
constexpr std::uint32_t k_fmr_can2sb_mask = 0x3FU << k_fmr_can2sb_shift;

constexpr std::uint8_t k_max_dlc = 8U;
constexpr std::uint32_t k_min_total_tq = 3U;
constexpr std::uint32_t k_max_total_tq = 1U + stm32_bxcan::k_max_bs1_tq + stm32_bxcan::k_max_bs2_tq;
constexpr std::uint64_t k_ppm = 1000000U;
constexpr std::uint64_t k_permille_to_ppm = 1000U;
// 16-bit filter scale drops EXID[14:0] (RM0385 Figure 446).
constexpr std::uint32_t k_filter16_ext_dropped = 0x7FFFU;

[[nodiscard]] constexpr std::uint32_t mailbox_bit(std::uint32_t flag, std::uint8_t mailbox)
{
    return flag << (8U * static_cast<std::uint32_t>(mailbox));
}

[[nodiscard]] constexpr std::uint32_t rfr_offset(can_fifo fifo)
{
    return fifo == can_fifo::fifo0 ? k_rf0r : k_rf1r;
}

[[nodiscard]] constexpr std::uint32_t abs_diff(std::uint64_t a, std::uint64_t b,
                                               std::uint64_t scale, std::uint64_t denom)
{
    const std::uint64_t diff = a > b ? a - b : b - a;
    return static_cast<std::uint32_t>((diff * scale) / denom);
}

[[nodiscard]] bool id_in_range(std::uint32_t id, bool extended)
{
    return id <= (extended ? stm32_bxcan::k_max_ext_id : stm32_bxcan::k_max_std_id);
}
} // namespace

const stm32_bxcan_descriptor k_stm32f746_can_desc{
    {{
        {0x40006400U, make_clock_token(clock_domain_id::can, 0U), 19U, 20U, 21U, 22U},
        {0x40006800U, make_clock_token(clock_domain_id::can, 1U), 63U, 64U, 65U, 66U},
    }},
    2U,
    0x40006400U,
    make_clock_token(clock_domain_id::can, 0U),
    28U,
    50000U,
    1000000U,
};

stm32_bxcan::stm32_bxcan(const stm32_bxcan_descriptor& desc, core::environment& env,
                         core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

// ── bit timing ───────────────────────────────────────────────

std::int32_t stm32_bxcan::validate_timing(const can_bit_timing& timing) noexcept
{
    if (timing.prescaler == 0U || timing.prescaler > k_max_prescaler || timing.bs1_tq == 0U ||
        timing.bs1_tq > k_max_bs1_tq || timing.bs2_tq == 0U || timing.bs2_tq > k_max_bs2_tq ||
        timing.sjw_tq == 0U || timing.sjw_tq > k_max_sjw_tq)
    {
        return hal::error::k_invalid;
    }
    // ISO 11898-1 bit timing: SJW may not exceed either phase segment.
    if (timing.sjw_tq > timing.bs1_tq || timing.sjw_tq > timing.bs2_tq)
    {
        return hal::error::k_invalid;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::solve_timing(std::uint32_t kernel_hz, std::uint32_t bitrate,
                                       std::uint16_t sample_point_permille,
                                       std::uint16_t sample_point_tolerance_permille,
                                       std::uint32_t bitrate_tolerance_ppm, std::uint8_t sjw_tq,
                                       can_timing_result& out) noexcept
{
    if (kernel_hz == 0U || bitrate == 0U || sample_point_permille == 0U ||
        sample_point_permille >= 1000U || sjw_tq == 0U || sjw_tq > k_max_sjw_tq)
    {
        return hal::error::k_invalid;
    }

    bool found = false;
    can_timing_result best{};
    std::uint32_t best_sp_err = 0U;
    const std::uint64_t target_sp_ppm =
        static_cast<std::uint64_t>(sample_point_permille) * k_permille_to_ppm;

    // Exhaustive over total quanta (25 max) and BS2 (8 max): at most 23 x 2 x 8 candidates.
    for (std::uint32_t total = k_max_total_tq; total >= k_min_total_tq; --total)
    {
        const std::uint64_t per_prescaler = static_cast<std::uint64_t>(bitrate) * total;
        const std::uint64_t floor_presc = kernel_hz / per_prescaler;
        for (std::uint64_t presc = floor_presc; presc <= floor_presc + 1U; ++presc)
        {
            if (presc == 0U || presc > k_max_prescaler)
            {
                continue;
            }
            const std::uint64_t achieved_denominator = presc * total;
            const std::uint32_t rate_err =
                abs_diff(kernel_hz, per_prescaler * presc, k_ppm, per_prescaler * presc);
            if (rate_err > bitrate_tolerance_ppm)
            {
                continue;
            }
            for (std::uint32_t bs2 = 1U; bs2 <= k_max_bs2_tq; ++bs2)
            {
                if (bs2 + 2U > total)
                {
                    break;
                }
                const std::uint32_t bs1 = total - 1U - bs2;
                if (bs1 > k_max_bs1_tq || sjw_tq > bs2 || sjw_tq > bs1)
                {
                    continue;
                }
                const std::uint64_t sp_ppm = ((1U + bs1) * k_ppm) / total;
                const std::uint32_t sp_err = static_cast<std::uint32_t>(
                    sp_ppm > target_sp_ppm ? sp_ppm - target_sp_ppm : target_sp_ppm - sp_ppm);
                // Both tolerances are hard limits: drop a candidate outside either one before
                // ranking, so it cannot displace a candidate that satisfies both.
                if (sp_err > static_cast<std::uint32_t>(sample_point_tolerance_permille) * 1000U)
                {
                    continue;
                }
                // Prefer smaller bitrate error, then closer sample point; ties keep the larger
                // quanta count found first, which gives finer resynchronization.
                const bool better = !found || rate_err < best.bitrate_error_ppm ||
                                    (rate_err == best.bitrate_error_ppm && sp_err < best_sp_err);
                if (better)
                {
                    found = true;
                    best_sp_err = sp_err;
                    best.timing.prescaler = static_cast<std::uint16_t>(presc);
                    best.timing.bs1_tq = static_cast<std::uint8_t>(bs1);
                    best.timing.bs2_tq = static_cast<std::uint8_t>(bs2);
                    best.timing.sjw_tq = sjw_tq;
                    best.kernel_hz = kernel_hz;
                    best.bitrate = static_cast<std::uint32_t>(kernel_hz / achieved_denominator);
                    best.bitrate_error_ppm = rate_err;
                    best.sample_point_permille =
                        static_cast<std::uint16_t>(((1U + bs1) * 1000U) / total);
                }
            }
        }
    }

    if (!found)
    {
        return hal::error::k_invalid;
    }
    out = best;
    return hal::error::k_ok;
}

// ── helpers ──────────────────────────────────────────────────

bool stm32_bxcan::valid_instance(std::uint8_t instance) const noexcept
{
    // Filter bank masks are 32-bit registers (CAN_FM1R, FS1R, FFA1R, FA1R): more banks would
    // shift past bit 31.
    return m_desc != nullptr && instance < m_desc->instance_count &&
           instance < m_desc->instances.size() && m_desc->filter_bank_count <= 32U;
}

bool stm32_bxcan::ready(std::uint8_t instance) const noexcept
{
    return valid_instance(instance) && m_env != nullptr && m_env->bus != nullptr &&
           m_env->clock != nullptr && m_env->irq_guard != nullptr && m_state[instance].initialized;
}

std::int32_t stm32_bxcan::validate_config(const can_config& config) noexcept
{
    if (config.time_triggered)
    {
        // ES0290 §2.13.1: time-triggered communication is not supported on this silicon.
        return hal::error::k_no_sys;
    }
    if (static_cast<std::uint8_t>(config.mode) >
        static_cast<std::uint8_t>(can_mode::silent_loopback))
    {
        return hal::error::k_invalid;
    }
    if (config.bitrate == 0U)
    {
        return validate_timing(config.timing);
    }
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::validate_filter_entries(const can_filter_config& config) noexcept
{
    if (static_cast<std::uint8_t>(config.scale) >
            static_cast<std::uint8_t>(can_filter_scale::single_32bit) ||
        static_cast<std::uint8_t>(config.mode) >
            static_cast<std::uint8_t>(can_filter_mode::id_list) ||
        static_cast<std::uint8_t>(config.fifo) > static_cast<std::uint8_t>(can_fifo::fifo1))
    {
        return hal::error::k_invalid;
    }

    const bool wide = config.scale == can_filter_scale::single_32bit;
    const bool list = config.mode == can_filter_mode::id_list;
    std::size_t id_count = 0U;
    std::size_t mask_count = 0U;
    if (wide)
    {
        id_count = list ? 2U : 1U;
        mask_count = list ? 0U : 1U;
    }
    else
    {
        id_count = list ? 4U : 2U;
        mask_count = list ? 0U : 2U;
    }

    for (std::size_t i = 0U; i < id_count; ++i)
    {
        const can_filter_id& entry = config.ids[i];
        if (!id_in_range(entry.id, entry.extended))
        {
            return hal::error::k_invalid;
        }
        if (!wide && entry.extended && (entry.id & k_filter16_ext_dropped) != 0U)
        {
            return hal::error::k_invalid;
        }
    }
    for (std::size_t i = 0U; i < mask_count; ++i)
    {
        const bool extended = config.ids[i].extended;
        const std::uint32_t mask = config.masks[i].id_mask;
        if (!id_in_range(mask, extended))
        {
            return hal::error::k_invalid;
        }
        if (!wide && extended && (mask & k_filter16_ext_dropped) != 0U)
        {
            return hal::error::k_invalid;
        }
    }
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::wait_msr(std::uint8_t instance, std::uint32_t mask,
                                   std::uint32_t expected) noexcept
{
    const std::int32_t rc =
        core::wait_register_bits(*m_env->bus, m_desc->instances[instance].base, k_msr, mask,
                                 expected, *m_env->clock, m_desc->timeout_us, m_desc->max_polls);
    if (rc == hal::error::k_timed_out)
    {
        ++m_state[instance].stats.timeouts;
    }
    return rc;
}

std::int32_t stm32_bxcan::enter_init_mode(std::uint8_t instance) noexcept
{
    const std::uintptr_t base = m_desc->instances[instance].base;
    // RM0385 §36.4.3: an INRQ request issued from Sleep must also clear SLEEP; the controller
    // then moves Sleep -> Initialization without bus synchronization (Figure 440).
    m_env->bus->modify32(base, k_mcr, k_mcr_sleep, k_mcr_inrq);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    return wait_msr(instance, k_msr_inak | k_msr_slak, k_msr_inak);
}

std::int32_t stm32_bxcan::enter_sleep_mode(std::uint8_t instance) noexcept
{
    const std::uintptr_t base = m_desc->instances[instance].base;
    // Figure 440: Initialization -> Sleep on SLEEP=1 with INRQ=0, acknowledged by SLAK.
    m_env->bus->modify32(base, k_mcr, k_mcr_inrq, k_mcr_sleep);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    return wait_msr(instance, k_msr_inak | k_msr_slak, k_msr_slak);
}

std::int32_t stm32_bxcan::release_resources(std::uint8_t instance) noexcept
{
    instance_state& st = m_state[instance];
    std::int32_t rc = hal::error::k_ok;
    if (m_env->clocks != nullptr)
    {
        const std::int32_t own_rc =
            m_env->clocks->disable_peripheral(m_desc->instances[instance].clock_token);
        if (rc == hal::error::k_ok)
        {
            rc = own_rc;
        }
        if (st.holds_filter_clock)
        {
            const std::int32_t filter_rc =
                m_env->clocks->disable_peripheral(m_desc->filter_clock_token);
            if (rc == hal::error::k_ok)
            {
                rc = filter_rc;
            }
        }
    }
    st.holds_filter_clock = false;
    const std::int32_t rel = release_lease(instance);
    return rc == hal::error::k_ok ? rel : rc;
}

std::int32_t stm32_bxcan::release_lease(std::uint8_t instance) noexcept
{
    instance_state& st = m_state[instance];
    if (m_ownership == nullptr || !st.owns_lease)
    {
        return hal::error::k_ok;
    }
    st.owns_lease = false;
    return m_ownership->release(instance, m_owner_id);
}

bool stm32_bxcan::other_owner_holds(std::uint8_t instance) const noexcept
{
    if (m_ownership == nullptr)
    {
        return false;
    }
    const std::uint32_t owner = m_ownership->owner_of(instance);
    return owner != core::k_unowned && owner != m_owner_id;
}

std::int32_t stm32_bxcan::bank_in_range(std::uint8_t instance, std::uint8_t bank) noexcept
{
    if (bank >= m_desc->filter_bank_count)
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t fmr = m_env->bus->read32(m_desc->filter_base, k_fmr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    const std::uint32_t split = (fmr & k_fmr_can2sb_mask) >> k_fmr_can2sb_shift;
    const bool in_range = instance == 0U ? bank < split : bank >= split;
    return in_range ? hal::error::k_ok : hal::error::k_invalid;
}

// ── lifecycle ────────────────────────────────────────────────

std::int32_t stm32_bxcan::init(std::uint8_t instance, const can_config& config) noexcept
{
    if (!valid_instance(instance) || m_env == nullptr || m_env->bus == nullptr ||
        m_env->clock == nullptr || m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t cfg_rc = validate_config(config);
    if (cfg_rc != hal::error::k_ok)
    {
        return cfg_rc;
    }
    instance_state& st = m_state[instance];
    if (st.initialized)
    {
        return hal::error::k_busy;
    }

    const stm32_bxcan_instance_desc& inst = m_desc->instances[instance];
    std::uint32_t kernel_hz = config.kernel_hz;
    if (kernel_hz == 0U && m_env->clocks != nullptr)
    {
        kernel_hz = m_env->clocks->peripheral_clock_hz(inst.clock_token);
    }

    can_timing_result timing{};
    if (config.bitrate != 0U)
    {
        const std::int32_t solve_rc =
            solve_timing(kernel_hz, config.bitrate, config.sample_point_permille,
                         config.sample_point_tolerance_permille, config.bitrate_tolerance_ppm,
                         config.timing.sjw_tq, timing);
        if (solve_rc != hal::error::k_ok)
        {
            return solve_rc;
        }
    }
    else
    {
        timing.timing = config.timing;
        timing.kernel_hz = kernel_hz;
        const std::uint32_t total = 1U + config.timing.bs1_tq + config.timing.bs2_tq;
        timing.sample_point_permille =
            static_cast<std::uint16_t>(((1U + config.timing.bs1_tq) * 1000U) / total);
        timing.bitrate = kernel_hz / (static_cast<std::uint32_t>(config.timing.prescaler) * total);
    }

    if (m_ownership != nullptr && !st.owns_lease)
    {
        const std::int32_t lease_rc = m_ownership->acquire(instance, m_owner_id, m_env->domain);
        if (lease_rc != hal::error::k_ok)
        {
            return lease_rc;
        }
        st.owns_lease = true;
    }

    if (m_env->clocks != nullptr)
    {
        // CAN2 reaches the shared SRAM and filters only through CAN1 (RM0385 §36.2), so the
        // CAN1 clock must run while CAN2 is used.
        if (m_desc->filter_clock_token != inst.clock_token)
        {
            const std::int32_t fclk_rc =
                m_env->clocks->enable_peripheral(m_desc->filter_clock_token);
            if (fclk_rc != hal::error::k_ok)
            {
                const std::int32_t rel_rc = release_lease(instance);
                return rel_rc != hal::error::k_ok ? rel_rc : fclk_rc;
            }
            st.holds_filter_clock = true;
        }
        const std::int32_t clk_rc = m_env->clocks->enable_peripheral(inst.clock_token);
        if (clk_rc != hal::error::k_ok)
        {
            if (st.holds_filter_clock)
            {
                const std::int32_t fdis_rc =
                    m_env->clocks->disable_peripheral(m_desc->filter_clock_token);
                st.holds_filter_clock = false;
                if (fdis_rc != hal::error::k_ok)
                {
                    return fdis_rc;
                }
            }
            const std::int32_t rel_rc = release_lease(instance);
            return rel_rc != hal::error::k_ok ? rel_rc : clk_rc;
        }
    }

    m_env->bus->clear_bus_fault();
    const std::int32_t init_rc = enter_init_mode(instance);
    if (init_rc != hal::error::k_ok)
    {
        if (init_rc == hal::error::k_timed_out)
        {
            // Withdraw the request so the cell returns toward its reset (Sleep) request.
            m_env->bus->write32(inst.base, k_mcr, k_mcr_sleep);
        }
        const std::int32_t rel_rc = release_resources(instance);
        return rel_rc != hal::error::k_ok ? rel_rc : init_rc;
    }

    // RM0385 §36.4.1: options and bit timing are written while INAK=1. TTCM stays clear
    // (ES0290 §2.13.1).
    std::uint32_t mcr = k_mcr_inrq;
    mcr |= config.tx_fifo_priority ? k_mcr_txfp : 0U;
    mcr |= config.rx_fifo_locked ? k_mcr_rflm : 0U;
    mcr |= config.no_auto_retransmit ? k_mcr_nart : 0U;
    mcr |= config.auto_wakeup ? k_mcr_awum : 0U;
    mcr |= config.auto_bus_off ? k_mcr_abom : 0U;
    mcr |= config.debug_freeze ? k_mcr_dbf : 0U;
    m_env->bus->write32(inst.base, k_mcr, mcr);

    std::uint32_t btr = static_cast<std::uint32_t>(timing.timing.prescaler - 1U);
    btr |= static_cast<std::uint32_t>(timing.timing.bs1_tq - 1U) << k_btr_ts1_shift;
    btr |= static_cast<std::uint32_t>(timing.timing.bs2_tq - 1U) << k_btr_ts2_shift;
    btr |= static_cast<std::uint32_t>(timing.timing.sjw_tq - 1U) << k_btr_sjw_shift;
    if (config.mode == can_mode::loopback || config.mode == can_mode::silent_loopback)
    {
        btr |= k_btr_lbkm;
    }
    if (config.mode == can_mode::silent || config.mode == can_mode::silent_loopback)
    {
        btr |= k_btr_silm;
    }
    m_env->bus->write32(inst.base, k_btr, btr);

    m_env->bus->write32(inst.base, k_ier, 0U);
    // Stale rc_w1 status from a previous user.
    m_env->bus->write32(inst.base, k_tsr,
                        mailbox_bit(k_tsr_rqcp, 0U) | mailbox_bit(k_tsr_rqcp, 1U) |
                            mailbox_bit(k_tsr_rqcp, 2U));
    m_env->bus->write32(inst.base, k_rf0r, k_rfr_full | k_rfr_fovr);
    m_env->bus->write32(inst.base, k_rf1r, k_rfr_full | k_rfr_fovr);
    m_env->bus->write32(inst.base, k_msr, k_msr_erri | k_msr_wkui | k_msr_slaki);
    if (m_env->bus->had_bus_fault())
    {
        const std::int32_t rel_rc = release_resources(instance);
        return rel_rc != hal::error::k_ok ? rel_rc : hal::error::k_io;
    }

    st.timing = timing;
    st.mode = config.mode;
    st.auto_bus_off = config.auto_bus_off;
    st.stats = can_diagnostics{};
    st.initialized = true;
    st.started = false;
    st.tx_latched = {};
    const std::int32_t start_rc = start(instance);
    if (start_rc == hal::error::k_io)
    {
        // A bus fault leaves the controller state unknown: request initialization mode (CANTX
        // recessive) and release, as the header promises for k_io.
        m_env->bus->clear_bus_fault();
        m_env->bus->set_bits32(inst.base, k_mcr, k_mcr_inrq);
        st.initialized = false;
        const std::int32_t rel_rc = release_resources(instance);
        return rel_rc != hal::error::k_ok ? rel_rc : start_rc;
    }
    return start_rc;
}

std::int32_t stm32_bxcan::start(std::uint8_t instance) noexcept
{
    if (!ready(instance))
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->instances[instance].base;
    m_env->bus->clear_bus_fault();
    // RM0385 §36.4.2: INAK clears only after 11 consecutive recessive bits on CANRX. Loopback
    // modes feed CANTX back internally and complete without a bus.
    m_env->bus->clear_bits32(base, k_mcr, k_mcr_inrq);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    const std::int32_t rc = wait_msr(instance, k_msr_inak, 0U);
    if (rc == hal::error::k_timed_out)
    {
        // Return to a known state: initialization mode, CANTX recessive.
        m_env->bus->set_bits32(base, k_mcr, k_mcr_inrq);
        const std::int32_t back_rc = wait_msr(instance, k_msr_inak, k_msr_inak);
        m_state[instance].started = false;
        return back_rc == hal::error::k_io ? hal::error::k_io : hal::error::k_timed_out;
    }
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    m_state[instance].started = true;
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::stop(std::uint8_t instance) noexcept
{
    if (!ready(instance))
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(m_desc->instances[instance].base, k_mcr, k_mcr_inrq);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    const std::int32_t rc = wait_msr(instance, k_msr_inak, k_msr_inak);
    if (rc == hal::error::k_ok)
    {
        m_state[instance].started = false;
    }
    return rc;
}

std::int32_t stm32_bxcan::recover_bus_off(std::uint8_t instance) noexcept
{
    if (!ready(instance) || m_state[instance].auto_bus_off)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t stop_rc = stop(instance);
    if (stop_rc != hal::error::k_ok)
    {
        return stop_rc;
    }
    return start(instance);
}

std::int32_t stm32_bxcan::deinit(std::uint8_t instance) noexcept
{
    if (!valid_instance(instance) || m_env == nullptr || m_env->bus == nullptr ||
        m_env->clock == nullptr || m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    instance_state& st = m_state[instance];
    if (!st.initialized)
    {
        return release_lease(instance);
    }

    std::int32_t rc = disable_interrupts(instance);
    m_env->bus->clear_bus_fault();
    const std::int32_t init_rc = enter_init_mode(instance);
    if (init_rc != hal::error::k_ok)
    {
        // Initialization mode was never confirmed, so the controller may still be on the bus
        // or holding a mailbox. Keep the clock, lease and state so deinit can be retried.
        return init_rc;
    }

    const std::uint8_t other = instance == 0U ? 1U : 0U;
    const bool other_active =
        valid_instance(other) &&
        (m_state[other].initialized ||
         (m_ownership != nullptr && m_ownership->owner_of(other) != core::k_unowned));
    if (!(instance == 0U && other_active))
    {
        const std::int32_t sleep_rc = enter_sleep_mode(instance);
        if (sleep_rc != hal::error::k_ok)
        {
            // No SLAK: the controller has left the confirmed initialization state. Go back to
            // it before releasing, and keep everything if even that cannot be confirmed.
            const std::int32_t back_rc = enter_init_mode(instance);
            if (back_rc != hal::error::k_ok)
            {
                return back_rc;
            }
        }
        if (rc == hal::error::k_ok)
        {
            rc = sleep_rc;
        }
    }

    st.initialized = false;
    st.started = false;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        st.callbacks = can_callbacks{};
    }
    const std::int32_t rel_rc = release_resources(instance);
    return rc == hal::error::k_ok ? rel_rc : rc;
}

bool stm32_bxcan::is_initialized(std::uint8_t instance) const noexcept
{
    return valid_instance(instance) && m_state[instance].initialized;
}

bool stm32_bxcan::is_started(std::uint8_t instance) const noexcept
{
    return valid_instance(instance) && m_state[instance].started;
}

std::int32_t stm32_bxcan::timing(std::uint8_t instance, can_timing_result& out) const noexcept
{
    if (!valid_instance(instance) || !m_state[instance].initialized)
    {
        return hal::error::k_invalid;
    }
    out = m_state[instance].timing;
    return hal::error::k_ok;
}

// ── filters ──────────────────────────────────────────────────

std::uint32_t stm32_bxcan::encode_filter32(std::uint32_t id, bool extended, bool ide,
                                           bool rtr) noexcept
{
    std::uint32_t word = extended ? ((id & k_max_ext_id) << k_ir_exid_shift)
                                  : ((id & k_max_std_id) << k_ir_stid_shift);
    word |= ide ? k_ir_ide : 0U;
    word |= rtr ? k_ir_rtr : 0U;
    return word;
}

std::uint16_t stm32_bxcan::encode_filter16(std::uint32_t id, bool extended, bool ide,
                                           bool rtr) noexcept
{
    // Figure 446 16-bit layout: STID[10:0] RTR IDE EXID[17:15].
    const std::uint32_t stid = extended ? ((id >> 18U) & k_max_std_id) : (id & k_max_std_id);
    std::uint32_t half = stid << 5U;
    half |= rtr ? (1U << 4U) : 0U;
    half |= ide ? (1U << 3U) : 0U;
    half |= extended ? ((id >> 15U) & 0x7U) : 0U;
    return static_cast<std::uint16_t>(half);
}

std::int32_t stm32_bxcan::set_filter_split(std::uint8_t can2_start_bank) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (other_owner_holds(0U) || other_owner_holds(1U))
    {
        return hal::error::k_busy;
    }
    if (!m_state[0].initialized && !m_state[1].initialized)
    {
        return hal::error::k_invalid;
    }
    // RM0385 §36.9.4 CAN_FMR: documented encodings assign 1..27 banks to CAN1.
    if (can2_start_bank == 0U || can2_start_bank >= m_desc->filter_bank_count)
    {
        return hal::error::k_invalid;
    }
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(m_desc->filter_base, k_fmr, k_fmr_finit);
    m_env->bus->modify32(m_desc->filter_base, k_fmr, k_fmr_can2sb_mask,
                         static_cast<std::uint32_t>(can2_start_bank) << k_fmr_can2sb_shift);
    m_env->bus->clear_bits32(m_desc->filter_base, k_fmr, k_fmr_finit);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_bxcan::filter_split(std::uint8_t& out_can2_start_bank) noexcept
{
    out_can2_start_bank = 0U;
    if (!ready(0U) && !ready(1U))
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t fmr = m_env->bus->read32(m_desc->filter_base, k_fmr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_can2_start_bank =
        static_cast<std::uint8_t>((fmr & k_fmr_can2sb_mask) >> k_fmr_can2sb_shift);
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::configure_filter(std::uint8_t instance,
                                           const can_filter_config& config) noexcept
{
    if (!ready(instance))
    {
        return hal::error::k_invalid;
    }
    const std::int32_t entry_rc = validate_filter_entries(config);
    if (entry_rc != hal::error::k_ok)
    {
        return entry_rc;
    }

    std::uint32_t fr1 = 0U;
    std::uint32_t fr2 = 0U;
    const auto& ids = config.ids;
    const auto& masks = config.masks;
    if (config.scale == can_filter_scale::single_32bit)
    {
        fr1 = encode_filter32(ids[0].id, ids[0].extended, ids[0].extended, ids[0].rtr);
        if (config.mode == can_filter_mode::id_mask)
        {
            fr2 = encode_filter32(masks[0].id_mask, ids[0].extended, masks[0].match_ide,
                                  masks[0].match_rtr);
        }
        else
        {
            fr2 = encode_filter32(ids[1].id, ids[1].extended, ids[1].extended, ids[1].rtr);
        }
    }
    else
    {
        std::array<std::uint16_t, 4U> half{};
        if (config.mode == can_filter_mode::id_mask)
        {
            // Figure 446: FxR1 = {mask A, id A}, FxR2 = {mask B, id B}.
            for (std::size_t i = 0U; i < 2U; ++i)
            {
                half[2U * i] =
                    encode_filter16(ids[i].id, ids[i].extended, ids[i].extended, ids[i].rtr);
                half[(2U * i) + 1U] = encode_filter16(masks[i].id_mask, ids[i].extended,
                                                      masks[i].match_ide, masks[i].match_rtr);
            }
        }
        else
        {
            for (std::size_t i = 0U; i < 4U; ++i)
            {
                half[i] = encode_filter16(ids[i].id, ids[i].extended, ids[i].extended, ids[i].rtr);
            }
        }
        fr1 = static_cast<std::uint32_t>(half[0]) | (static_cast<std::uint32_t>(half[1]) << 16U);
        fr2 = static_cast<std::uint32_t>(half[2]) | (static_cast<std::uint32_t>(half[3]) << 16U);
    }

    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bus_fault();
    const std::int32_t range_rc = bank_in_range(instance, config.bank);
    if (range_rc != hal::error::k_ok)
    {
        return range_rc;
    }

    const std::uintptr_t fbase = m_desc->filter_base;
    const std::uint32_t bit = 1U << config.bank;
    const std::uint32_t bank_off = k_f0r1 + (k_filter_stride * config.bank);
    // RM0385 §36.9.1: scale, mode and FIFO assignment change only with FINIT=1; bank values
    // change with the bank inactive.
    m_env->bus->set_bits32(fbase, k_fmr, k_fmr_finit);
    m_env->bus->clear_bits32(fbase, k_fa1r, bit);
    const bool wide = config.scale == can_filter_scale::single_32bit;
    m_env->bus->modify32(fbase, k_fs1r, bit, wide ? bit : 0U);
    const bool list = config.mode == can_filter_mode::id_list;
    m_env->bus->modify32(fbase, k_fm1r, bit, list ? bit : 0U);
    const bool fifo1 = config.fifo == can_fifo::fifo1;
    m_env->bus->modify32(fbase, k_ffa1r, bit, fifo1 ? bit : 0U);
    m_env->bus->write32(fbase, bank_off, fr1);
    m_env->bus->write32(fbase, bank_off + 4U, fr2);
    if (config.activate)
    {
        m_env->bus->set_bits32(fbase, k_fa1r, bit);
    }
    m_env->bus->clear_bits32(fbase, k_fmr, k_fmr_finit);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_bxcan::set_filter_active(std::uint8_t instance, std::uint8_t bank,
                                            bool active) noexcept
{
    if (!ready(instance))
    {
        return hal::error::k_invalid;
    }
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bus_fault();
    const std::int32_t range_rc = bank_in_range(instance, bank);
    if (range_rc != hal::error::k_ok)
    {
        return range_rc;
    }
    const std::uint32_t bit = 1U << bank;
    m_env->bus->modify32(m_desc->filter_base, k_fa1r, bit, active ? bit : 0U);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

// ── transmit ─────────────────────────────────────────────────

std::int32_t stm32_bxcan::transmit(std::uint8_t instance, const can_frame& frame) noexcept
{
    if (!ready(instance) || frame.dlc > k_max_dlc || !id_in_range(frame.id, frame.extended))
    {
        return hal::error::k_invalid;
    }
    if (m_state[instance].mode == can_mode::silent)
    {
        // RM0385 §36.5.1: Silent mode cannot start a transmission.
        return hal::error::k_perm;
    }

    const std::uintptr_t base = m_desc->instances[instance].base;
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bus_fault();
    const std::uint32_t tsr = m_env->bus->read32(base, k_tsr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    std::uint8_t mailbox = k_mailbox_count;
    for (std::uint8_t mb = 0U; mb < k_mailbox_count; ++mb)
    {
        if ((tsr & (1U << (k_tsr_tme_shift + mb))) != 0U)
        {
            mailbox = mb;
            break;
        }
    }
    if (mailbox == k_mailbox_count)
    {
        return hal::error::k_busy;
    }

    std::uint32_t tir = encode_filter32(frame.id, frame.extended, frame.extended, frame.rtr);
    std::uint32_t low = 0U;
    std::uint32_t high = 0U;
    for (std::uint32_t i = 0U; i < 4U; ++i)
    {
        low |= static_cast<std::uint32_t>(frame.data[i]) << (8U * i);
        high |= static_cast<std::uint32_t>(frame.data[i + 4U]) << (8U * i);
    }

    // RM0385 §36.7.1: identifier, DLC and data are set up before TXRQ.
    const std::uint32_t mb_off = k_ti0r + (k_mailbox_stride * mailbox);
    m_env->bus->write32(base, mb_off, tir);
    m_env->bus->write32(base, mb_off + k_tdt_offset, frame.dlc);
    m_env->bus->write32(base, mb_off + k_tdl_offset, low);
    m_env->bus->write32(base, mb_off + k_tdh_offset, high);
    tir |= k_ir_txrq;
    // A result latched by handle_tx_irq() belongs to the previous frame in this mailbox.
    m_state[instance].tx_latched[mailbox] = tx_latch{};
    m_env->bus->write32(base, mb_off, tir);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    ++m_state[instance].stats.tx_requests;
    return static_cast<std::int32_t>(mailbox);
}

std::int32_t stm32_bxcan::abort(std::uint8_t instance, std::uint8_t mailbox) noexcept
{
    if (!ready(instance) || mailbox >= k_mailbox_count)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    // Only ABRQx is written as 1; the rc_w1 status bits written as 0 stay untouched.
    m_env->bus->write32(m_desc->instances[instance].base, k_tsr, mailbox_bit(k_tsr_abrq, mailbox));
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_bxcan::tx_status(std::uint8_t instance, std::uint8_t mailbox,
                                    can_tx_status& out) noexcept
{
    out = can_tx_status{};
    if (!ready(instance) || mailbox >= k_mailbox_count)
    {
        return hal::error::k_invalid;
    }
    // Read TSR and the latch under one guard: handle_tx_irq() moves the result from one to the
    // other, so reading them apart could miss it.
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bus_fault();
    const std::uint32_t tsr = m_env->bus->read32(m_desc->instances[instance].base, k_tsr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out.empty = (tsr & (1U << (k_tsr_tme_shift + mailbox))) != 0U;
    out.request_complete = (tsr & mailbox_bit(k_tsr_rqcp, mailbox)) != 0U;
    out.ok = (tsr & mailbox_bit(k_tsr_txok, mailbox)) != 0U;
    out.arbitration_lost = (tsr & mailbox_bit(k_tsr_alst, mailbox)) != 0U;
    out.transmit_error = (tsr & mailbox_bit(k_tsr_terr, mailbox)) != 0U;
    const tx_latch& latched = m_state[instance].tx_latched[mailbox];
    if (!out.request_complete && latched.valid)
    {
        // The TX interrupt already acknowledged RQCP (which clears TXOK/ALST/TERR too).
        out.request_complete = true;
        out.ok = latched.ok;
        out.arbitration_lost = latched.arbitration_lost;
        out.transmit_error = latched.transmit_error;
    }
    return hal::error::k_ok;
}

bool stm32_bxcan::tx_complete(std::uint8_t instance, std::uint8_t mailbox) noexcept
{
    can_tx_status status{};
    if (tx_status(instance, mailbox, status) != hal::error::k_ok)
    {
        return false;
    }
    return status.empty && status.request_complete;
}

std::int32_t stm32_bxcan::wait_tx(std::uint8_t instance, std::uint8_t mailbox,
                                  std::uint64_t timeout_us) noexcept
{
    if (!ready(instance) || mailbox >= k_mailbox_count)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->instances[instance].base;
    const std::uint32_t tme = 1U << (k_tsr_tme_shift + mailbox);
    m_env->bus->clear_bus_fault();
    const std::int32_t rc = core::wait_register_bits(*m_env->bus, base, k_tsr, tme, tme,
                                                     *m_env->clock, timeout_us, m_desc->max_polls);
    if (rc == hal::error::k_timed_out)
    {
        ++m_state[instance].stats.timeouts;
        return rc;
    }
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    can_tx_status status{};
    const std::int32_t status_rc = tx_status(instance, mailbox, status);
    if (status_rc != hal::error::k_ok)
    {
        return status_rc;
    }
    return status.ok ? hal::error::k_ok : hal::error::k_io;
}

// ── receive ──────────────────────────────────────────────────

std::int32_t stm32_bxcan::receive(std::uint8_t instance, can_fifo fifo, can_frame& out) noexcept
{
    out = can_frame{};
    if (!ready(instance) || static_cast<std::uint8_t>(fifo) > 1U)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->instances[instance].base;
    const std::uint32_t rfr_off = rfr_offset(fifo);
    const std::size_t fidx = static_cast<std::size_t>(fifo);
    instance_state& st = m_state[instance];

    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_env->bus->clear_bus_fault();
    const std::uint32_t rfr = m_env->bus->read32(base, rfr_off);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    std::uint32_t clear = 0U;
    if ((rfr & k_rfr_fovr) != 0U)
    {
        ++st.stats.fifo_overruns[fidx];
        clear |= k_rfr_fovr;
    }
    if ((rfr & k_rfr_full) != 0U)
    {
        ++st.stats.fifo_full[fidx];
        clear |= k_rfr_full;
    }
    if ((rfr & k_rfr_fmp_mask) == 0U)
    {
        if (clear != 0U)
        {
            m_env->bus->write32(base, rfr_off, clear);
        }
        return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_no_data;
    }

    const std::uint32_t mb_off = k_ri0r + (k_mailbox_stride * static_cast<std::uint32_t>(fidx));
    const std::uint32_t rir = m_env->bus->read32(base, mb_off);
    const std::uint32_t rdtr = m_env->bus->read32(base, mb_off + k_tdt_offset);
    const std::uint32_t rdlr = m_env->bus->read32(base, mb_off + k_tdl_offset);
    const std::uint32_t rdhr = m_env->bus->read32(base, mb_off + k_tdh_offset);
    // RM0385 §36.7.3: release the output mailbox only after reading it.
    m_env->bus->write32(base, rfr_off, k_rfr_rfom | clear);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    out.extended = (rir & k_ir_ide) != 0U;
    out.rtr = (rir & k_ir_rtr) != 0U;
    out.id = out.extended ? ((rir >> k_ir_exid_shift) & k_max_ext_id)
                          : ((rir >> k_ir_stid_shift) & k_max_std_id);
    const std::uint8_t dlc = static_cast<std::uint8_t>(rdtr & k_rdt_dlc_mask);
    // CAN 2.0 DLC 9..15 still carries 8 data bytes.
    out.dlc = dlc > k_max_dlc ? k_max_dlc : dlc;
    out.filter_index = static_cast<std::uint8_t>((rdtr >> k_rdt_fmi_shift) & 0xFFU);
    for (std::uint32_t i = 0U; i < 4U; ++i)
    {
        out.data[i] = static_cast<std::uint8_t>((rdlr >> (8U * i)) & 0xFFU);
        out.data[i + 4U] = static_cast<std::uint8_t>((rdhr >> (8U * i)) & 0xFFU);
    }
    ++st.stats.rx_frames;
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::pending(std::uint8_t instance, can_fifo fifo,
                                  std::uint8_t& out_count) noexcept
{
    out_count = 0U;
    if (!ready(instance) || static_cast<std::uint8_t>(fifo) > 1U)
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t rfr =
        m_env->bus->read32(m_desc->instances[instance].base, rfr_offset(fifo));
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_count = static_cast<std::uint8_t>(rfr & k_rfr_fmp_mask);
    return hal::error::k_ok;
}

// ── errors ───────────────────────────────────────────────────

std::int32_t stm32_bxcan::error_status(std::uint8_t instance, can_error_status& out) noexcept
{
    out = can_error_status{};
    if (!ready(instance))
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t esr = m_env->bus->read32(m_desc->instances[instance].base, k_esr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out.tec = static_cast<std::uint8_t>((esr >> k_esr_tec_shift) & 0xFFU);
    out.rec = static_cast<std::uint8_t>((esr >> k_esr_rec_shift) & 0xFFU);
    out.last_error = static_cast<can_last_error>((esr >> k_esr_lec_shift) & k_esr_lec_mask);
    out.bus_off = (esr & k_esr_boff) != 0U;
    out.error_passive = (esr & k_esr_epvf) != 0U;
    out.error_warning = (esr & k_esr_ewgf) != 0U;
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::clear_last_error(std::uint8_t instance) noexcept
{
    if (!ready(instance))
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    // Only LEC is writable in CAN_ESR.
    m_env->bus->write32(m_desc->instances[instance].base, k_esr, 0U);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

// ── interrupts ───────────────────────────────────────────────

std::int32_t stm32_bxcan::set_callbacks(std::uint8_t instance,
                                        const can_callbacks& callbacks) noexcept
{
    if (!valid_instance(instance) || m_env == nullptr || m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }
    const core::irq_lock_guard lock(*m_env->irq_guard);
    m_state[instance].callbacks = callbacks;
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::enable_interrupts(std::uint8_t instance, std::uint32_t sources,
                                            std::uint8_t priority) noexcept
{
    if (!ready(instance) || (sources & ~k_supported_irqs) != 0U)
    {
        return hal::error::k_invalid;
    }
    std::uint32_t ier = sources;
    if ((ier & k_ier_error_detail) != 0U)
    {
        ier |= can_irq::k_error;
    }
    const stm32_bxcan_instance_desc& inst = m_desc->instances[instance];
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, k_ier, ier);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    if (m_env->irqs != nullptr)
    {
        const std::array<std::uint32_t, 4U> lines{inst.tx_irq, inst.rx0_irq, inst.rx1_irq,
                                                  inst.sce_irq};
        const std::array<std::uint32_t, 4U> groups{k_ier_tx_sources, k_ier_rx0_sources,
                                                   k_ier_rx1_sources, k_ier_sce_sources};
        for (std::size_t i = 0U; i < lines.size(); ++i)
        {
            if ((ier & groups[i]) != 0U)
            {
                m_env->irqs->enable_line(lines[i], priority);
            }
            else
            {
                m_env->irqs->disable_line(lines[i]);
            }
        }
    }
    return hal::error::k_ok;
}

std::int32_t stm32_bxcan::disable_interrupts(std::uint8_t instance) noexcept
{
    if (!ready(instance))
    {
        return hal::error::k_invalid;
    }
    const stm32_bxcan_instance_desc& inst = m_desc->instances[instance];
    if (m_env->irqs != nullptr)
    {
        m_env->irqs->disable_line(inst.tx_irq);
        m_env->irqs->disable_line(inst.rx0_irq);
        m_env->irqs->disable_line(inst.rx1_irq);
        m_env->irqs->disable_line(inst.sce_irq);
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(inst.base, k_ier, 0U);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

void stm32_bxcan::handle_tx_irq(std::uint8_t instance) noexcept
{
    if (!ready(instance))
    {
        return;
    }
    const std::uintptr_t base = m_desc->instances[instance].base;
    can_callbacks cbs{};
    std::array<can_tx_status, k_mailbox_count> status{};
    std::uint32_t clear = 0U;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        cbs = m_state[instance].callbacks;
        m_env->bus->clear_bus_fault();
        const std::uint32_t tsr = m_env->bus->read32(base, k_tsr);
        if (m_env->bus->had_bus_fault())
        {
            return;
        }
        for (std::uint8_t mb = 0U; mb < k_mailbox_count; ++mb)
        {
            if ((tsr & mailbox_bit(k_tsr_rqcp, mb)) == 0U)
            {
                continue;
            }
            status[mb].empty = (tsr & (1U << (k_tsr_tme_shift + mb))) != 0U;
            status[mb].request_complete = true;
            status[mb].ok = (tsr & mailbox_bit(k_tsr_txok, mb)) != 0U;
            status[mb].arbitration_lost = (tsr & mailbox_bit(k_tsr_alst, mb)) != 0U;
            status[mb].transmit_error = (tsr & mailbox_bit(k_tsr_terr, mb)) != 0U;
            m_state[instance].tx_latched[mb] =
                tx_latch{true, status[mb].ok, status[mb].arbitration_lost,
                         status[mb].transmit_error};
            clear |= mailbox_bit(k_tsr_rqcp, mb);
        }
        // Writing RQCPx clears TXOKx/ALSTx/TERRx too and drops the TX interrupt request.
        if (clear != 0U)
        {
            m_env->bus->write32(base, k_tsr, clear);
        }
    }
    // Callbacks run outside the guard so they may call transmit() again.
    if (cbs.on_tx_complete == nullptr)
    {
        return;
    }
    for (std::uint8_t mb = 0U; mb < k_mailbox_count; ++mb)
    {
        if ((clear & mailbox_bit(k_tsr_rqcp, mb)) != 0U)
        {
            cbs.on_tx_complete(cbs.arg, instance, mb, status[mb]);
        }
    }
}

void stm32_bxcan::handle_rx_irq(std::uint8_t instance, can_fifo fifo) noexcept
{
    if (!ready(instance))
    {
        return;
    }
    const std::uintptr_t base = m_desc->instances[instance].base;
    const std::uint32_t rfr_off = rfr_offset(fifo);
    const std::size_t fidx = static_cast<std::size_t>(fifo);
    instance_state& st = m_state[instance];
    can_callbacks cbs{};
    bool frames_pending = false;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        cbs = st.callbacks;
        m_env->bus->clear_bus_fault();
        const std::uint32_t rfr = m_env->bus->read32(base, rfr_off);
        if (m_env->bus->had_bus_fault())
        {
            return;
        }
        std::uint32_t clear = 0U;
        if ((rfr & k_rfr_fovr) != 0U)
        {
            ++st.stats.fifo_overruns[fidx];
            clear |= k_rfr_fovr;
        }
        if ((rfr & k_rfr_full) != 0U)
        {
            ++st.stats.fifo_full[fidx];
            clear |= k_rfr_full;
        }
        if (clear != 0U)
        {
            m_env->bus->write32(base, rfr_off, clear);
        }
        frames_pending = (rfr & k_rfr_fmp_mask) != 0U;
        if (frames_pending && cbs.on_rx_pending == nullptr)
        {
            // FMP is level-triggered: with nobody to drain the FIFO, mask FMPIE instead of
            // re-entering forever. Frames stay in the FIFO for receive().
            const std::uint32_t fmpie =
                fifo == can_fifo::fifo0 ? can_irq::k_fifo0_pending : can_irq::k_fifo1_pending;
            m_env->bus->clear_bits32(base, k_ier, fmpie);
        }
    }
    if (frames_pending && cbs.on_rx_pending != nullptr)
    {
        cbs.on_rx_pending(cbs.arg, instance, fifo);
    }
}

void stm32_bxcan::handle_rx0_irq(std::uint8_t instance) noexcept
{
    handle_rx_irq(instance, can_fifo::fifo0);
}

void stm32_bxcan::handle_rx1_irq(std::uint8_t instance) noexcept
{
    handle_rx_irq(instance, can_fifo::fifo1);
}

void stm32_bxcan::handle_sce_irq(std::uint8_t instance) noexcept
{
    if (!ready(instance))
    {
        return;
    }
    const std::uintptr_t base = m_desc->instances[instance].base;
    can_callbacks cbs{};
    can_error_status status{};
    bool error_event = false;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        cbs = m_state[instance].callbacks;
        m_env->bus->clear_bus_fault();
        const std::uint32_t msr = m_env->bus->read32(base, k_msr);
        const std::uint32_t esr = m_env->bus->read32(base, k_esr);
        if (m_env->bus->had_bus_fault())
        {
            return;
        }
        const std::uint32_t clear = msr & (k_msr_erri | k_msr_wkui | k_msr_slaki);
        if (clear != 0U)
        {
            m_env->bus->write32(base, k_msr, clear);
        }
        error_event = (msr & k_msr_erri) != 0U;
        if (error_event)
        {
            ++m_state[instance].stats.error_irqs;
        }
        status.tec = static_cast<std::uint8_t>((esr >> k_esr_tec_shift) & 0xFFU);
        status.rec = static_cast<std::uint8_t>((esr >> k_esr_rec_shift) & 0xFFU);
        status.last_error = static_cast<can_last_error>((esr >> k_esr_lec_shift) & k_esr_lec_mask);
        status.bus_off = (esr & k_esr_boff) != 0U;
        status.error_passive = (esr & k_esr_epvf) != 0U;
        status.error_warning = (esr & k_esr_ewgf) != 0U;
    }
    if (error_event && cbs.on_error != nullptr)
    {
        cbs.on_error(cbs.arg, instance, status);
    }
}

const can_diagnostics& stm32_bxcan::diagnostics(std::uint8_t instance) const noexcept
{
    return m_state[valid_instance(instance) ? instance : 0U].stats;
}

} // namespace hephaestus::drivers
