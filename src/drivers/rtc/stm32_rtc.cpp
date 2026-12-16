// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/rtc_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RTC registers (RM0033 §22.6, RM0090 §26.6, RM0433 §46.6 — identical offsets).
constexpr std::uint32_t k_rtc_tr = 0x00U;
constexpr std::uint32_t k_rtc_dr = 0x04U;
constexpr std::uint32_t k_rtc_cr = 0x08U;
constexpr std::uint32_t k_rtc_isr = 0x0CU;
constexpr std::uint32_t k_rtc_prer = 0x10U;
constexpr std::uint32_t k_rtc_alrmar = 0x1CU;
constexpr std::uint32_t k_rtc_wpr = 0x24U;

constexpr std::uint32_t k_cr_fmt = 1U << 6U;
constexpr std::uint32_t k_cr_alrae = 1U << 8U;
constexpr std::uint32_t k_cr_alraie = 1U << 12U;

constexpr std::uint32_t k_isr_alrawf = 1U << 0U;
constexpr std::uint32_t k_isr_rsf = 1U << 5U;
constexpr std::uint32_t k_isr_initf = 1U << 6U;
constexpr std::uint32_t k_isr_init = 1U << 7U;
constexpr std::uint32_t k_isr_alraf = 1U << 8U;
// All rc_w0 flags in RTC_ISR: writing 1 leaves unchanged, writing 0 clears.
// Note bit 7 (INIT) is rw and MUST NOT be blindly written as 1.
constexpr std::uint32_t k_isr_rcw0_keep_all = 0x00007F20U;

constexpr std::uint32_t k_pwr_cr_offset = 0x00U;
constexpr std::uint32_t k_pwr_cr_dbp = 1U << 8U;

constexpr std::uint32_t k_rcc_bdcr_offset = 0x70U;
constexpr std::uint32_t k_rcc_csr_offset = 0x74U;

constexpr std::uint32_t k_bdcr_lseon = 1U << 0U;
constexpr std::uint32_t k_bdcr_lserdy = 1U << 1U;
constexpr std::uint32_t k_bdcr_rtcsel_mask = 0x3U << 8U;
constexpr std::uint32_t k_bdcr_rtcsel_lse = 0x1U << 8U;
constexpr std::uint32_t k_bdcr_rtcsel_lsi = 0x2U << 8U;
constexpr std::uint32_t k_bdcr_rtcen = 1U << 15U;
constexpr std::uint32_t k_bdcr_bdrst = 1U << 16U;

constexpr std::uint32_t k_csr_lsion = 1U << 0U;
constexpr std::uint32_t k_csr_lsirdy = 1U << 1U;

constexpr std::uint32_t k_exti_rtc_alarm_line = 1U << 17U;

[[nodiscard]] std::uint32_t to_bcd(std::uint8_t val) noexcept
{
    return (static_cast<std::uint32_t>(val / 10U) << 4U) | static_cast<std::uint32_t>(val % 10U);
}

[[nodiscard]] std::uint8_t from_bcd(std::uint32_t bcd) noexcept
{
    return static_cast<std::uint8_t>((((bcd >> 4U) & 0xFU) * 10U) + (bcd & 0xFU));
}

[[nodiscard]] bool is_valid_time(const hal::rtc_time& t) noexcept
{
    return t.hours < 24U && t.minutes < 60U && t.seconds < 60U;
}

[[nodiscard]] bool is_valid_date(const hal::rtc_date& d) noexcept
{
    return d.year <= 99U && d.month >= 1U && d.month <= 12U && d.day >= 1U && d.day <= 31U &&
           d.weekday >= 1U && d.weekday <= 7U;
}
} // namespace

const stm32_rtc_descriptor k_stm32f207_rtc_desc{
    0x40002800U, 0x40007000U, 0x40023800U, 0x40013C00U, 0x40U, 28U,      0U,     0U,
    false,       0x00U,       0x08U,       0x14U,       41U,   1000000U, 50000U, 1000000U};

const stm32_rtc_descriptor k_stm32f407_rtc_desc{
    0x40002800U, 0x40007000U, 0x40023800U, 0x40013C00U, 0x40U, 28U,      0U,     0U,
    false,       0x00U,       0x08U,       0x14U,       41U,   1000000U, 50000U, 1000000U};

// RM0385 §29 and §4.4.1: RTC 0x40002800, PWR_CR1.DBP bit 8 (PWREN in RCC_APB1ENR bit 28),
// RCC_BDCR 0x70, EXTI line 17 for the alarm, RTC_Alarm IRQ 41. Same layout as F4.
const stm32_rtc_descriptor k_stm32f746_rtc_desc{
    0x40002800U, 0x40007000U, 0x40023800U, 0x40013C00U, 0x40U, 28U,      0U,     0U,
    false,       0x00U,       0x08U,       0x14U,       41U,   1000000U, 50000U, 1000000U};

const stm32_rtc_descriptor k_stm32h743_rtc_desc{
    0x58004000U, 0x58024800U, 0x58024400U, 0x58000000U, 0xF4U, 16U,      0xF4U,  16U,
    true,        0x80U,       0x00U,       0x88U,       41U,   1000000U, 50000U, 1000000U};

stm32_rtc_driver::stm32_rtc_driver(const stm32_rtc_descriptor& desc, core::environment& env,
                                   core::ownership_registry* ownership, std::size_t lease_slot,
                                   std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

void stm32_rtc_driver::unlock_write_protection() noexcept
{
    m_env->bus->write32(m_desc->rtc_base, k_rtc_wpr, 0xCAU);
    m_env->bus->write32(m_desc->rtc_base, k_rtc_wpr, 0x53U);
}

void stm32_rtc_driver::lock_write_protection() noexcept
{
    m_env->bus->write32(m_desc->rtc_base, k_rtc_wpr, 0xFFU);
}

std::int32_t stm32_rtc_driver::enter_init_mode() noexcept
{
    const std::uint32_t isr = m_env->bus->read32(m_desc->rtc_base, k_rtc_isr);
    if ((isr & k_isr_initf) == 0U)
    {
        // Set INIT=1 while leaving rc_w0 flags untouched (write 1 to rc_w0 bits).
        m_env->bus->write32(m_desc->rtc_base, k_rtc_isr, k_isr_rcw0_keep_all | k_isr_init);
        if (m_env->bus->had_bus_fault())
        {
            return hal::error::k_io;
        }
        return core::wait_register_bits(*m_env->bus, m_desc->rtc_base, k_rtc_isr, k_isr_initf,
                                        k_isr_initf, *m_env->clock, m_desc->sync_timeout_us,
                                        m_desc->max_polls);
    }
    return hal::error::k_ok;
}

void stm32_rtc_driver::exit_init_mode() noexcept
{
    m_env->bus->write32(m_desc->rtc_base, k_rtc_isr, k_isr_rcw0_keep_all); // INIT = 0
}

std::int32_t stm32_rtc_driver::wait_for_synchro() noexcept
{
    // Clear RSF (rc_w0: write 0 to bit 5) preserving INIT and other flags, then poll RSF=1.
    const std::uint32_t cur = m_env->bus->read32(m_desc->rtc_base, k_rtc_isr);
    m_env->bus->write32(m_desc->rtc_base, k_rtc_isr,
                        (k_isr_rcw0_keep_all & ~k_isr_rsf) | (cur & k_isr_init));
    return core::wait_register_bits(*m_env->bus, m_desc->rtc_base, k_rtc_isr, k_isr_rsf, k_isr_rsf,
                                    *m_env->clock, m_desc->sync_timeout_us, m_desc->max_polls);
}

std::int32_t stm32_rtc_driver::init(hal::rtc_clock_source source) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr || m_env->clock == nullptr)
    {
        return hal::error::k_invalid;
    }

    if (m_ownership != nullptr && !m_owns_lease)
    {
        const std::int32_t lease_rc = m_ownership->acquire(m_lease_slot, m_owner_id, m_env->domain);
        if (lease_rc != hal::error::k_ok)
        {
            return lease_rc;
        }
        m_owns_lease = true;
    }

    m_env->bus->clear_bus_fault();
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_env->bus->set_bits32(m_desc->rcc_base, m_desc->pwr_enr_offset, 1U << m_desc->pwr_enr_bit);
        m_env->bus->read_discard32(m_desc->rcc_base, m_desc->pwr_enr_offset);
        if (m_desc->has_rtc_apb_enr)
        {
            m_env->bus->set_bits32(m_desc->rcc_base, m_desc->rtc_apb_enr_offset,
                                   1U << m_desc->rtc_apb_enr_bit);
            m_env->bus->read_discard32(m_desc->rcc_base, m_desc->rtc_apb_enr_offset);
        }
        m_env->bus->set_bits32(m_desc->pwr_base, k_pwr_cr_offset, k_pwr_cr_dbp);
    }

    if (source == hal::rtc_clock_source::lsi)
    {
        m_env->bus->set_bits32(m_desc->rcc_base, k_rcc_csr_offset, k_csr_lsion);
        const std::int32_t rc = core::wait_register_bits(
            *m_env->bus, m_desc->rcc_base, k_rcc_csr_offset, k_csr_lsirdy, k_csr_lsirdy,
            *m_env->clock, m_desc->osc_timeout_us, m_desc->max_polls);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }
    else
    {
        m_env->bus->set_bits32(m_desc->rcc_base, k_rcc_bdcr_offset, k_bdcr_lseon);
        const std::int32_t rc = core::wait_register_bits(
            *m_env->bus, m_desc->rcc_base, k_rcc_bdcr_offset, k_bdcr_lserdy, k_bdcr_lserdy,
            *m_env->clock, m_desc->osc_timeout_us, m_desc->max_polls);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }

    const std::uint32_t desired_sel =
        (source == hal::rtc_clock_source::lse) ? k_bdcr_rtcsel_lse : k_bdcr_rtcsel_lsi;
    std::uint32_t bdcr = m_env->bus->read32(m_desc->rcc_base, k_rcc_bdcr_offset);
    if ((bdcr & k_bdcr_rtcsel_mask) != 0U && (bdcr & k_bdcr_rtcsel_mask) != desired_sel)
    {
        // RM0090 §7.3.18 / RM0433 §8.7.26: RTCSEL is write-once until BDRST.
        m_env->bus->set_bits32(m_desc->rcc_base, k_rcc_bdcr_offset, k_bdcr_bdrst);
        m_env->bus->clear_bits32(m_desc->rcc_base, k_rcc_bdcr_offset, k_bdcr_bdrst);
        if (source == hal::rtc_clock_source::lse)
        {
            m_env->bus->set_bits32(m_desc->rcc_base, k_rcc_bdcr_offset, k_bdcr_lseon);
            const std::int32_t rc = core::wait_register_bits(
                *m_env->bus, m_desc->rcc_base, k_rcc_bdcr_offset, k_bdcr_lserdy, k_bdcr_lserdy,
                *m_env->clock, m_desc->osc_timeout_us, m_desc->max_polls);
            if (rc != hal::error::k_ok)
            {
                return rc;
            }
        }
        bdcr = m_env->bus->read32(m_desc->rcc_base, k_rcc_bdcr_offset);
    }

    bdcr = (bdcr & ~k_bdcr_rtcsel_mask) | desired_sel | k_bdcr_rtcen;
    m_env->bus->write32(m_desc->rcc_base, k_rcc_bdcr_offset, bdcr);

    unlock_write_protection();
    const std::int32_t init_rc = enter_init_mode();
    if (init_rc != hal::error::k_ok)
    {
        lock_write_protection();
        return init_rc;
    }

    m_env->bus->clear_bits32(m_desc->rtc_base, k_rtc_cr, k_cr_fmt); // 24-hour format
    const std::uint32_t prediv_s = (source == hal::rtc_clock_source::lse) ? 255U : 249U;
    m_env->bus->write32(m_desc->rtc_base, k_rtc_prer, (127U << 16U) | prediv_s);
    exit_init_mode();
    const std::int32_t sync_rc = wait_for_synchro();
    lock_write_protection();

    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    if (sync_rc != hal::error::k_ok)
    {
        return sync_rc;
    }

    m_ready = true;
    return hal::error::k_ok;
}

std::int32_t stm32_rtc_driver::deinit() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }

    std::int32_t rc = cancel_alarm();
    m_ready = false;
    if (m_ownership != nullptr && m_owns_lease)
    {
        const std::int32_t rel = m_ownership->release(m_lease_slot, m_owner_id);
        m_owns_lease = false;
        if (rc == hal::error::k_ok)
        {
            rc = rel;
        }
    }
    return rc;
}

bool stm32_rtc_driver::is_ready() const noexcept
{
    return m_ready;
}

std::int32_t stm32_rtc_driver::set_time(const hal::rtc_time& time) noexcept
{
    if (!m_ready || !is_valid_time(time))
    {
        return hal::error::k_invalid;
    }

    const std::uint32_t tr =
        (to_bcd(time.hours) << 16U) | (to_bcd(time.minutes) << 8U) | to_bcd(time.seconds);

    m_env->bus->clear_bus_fault();
    unlock_write_protection();
    const std::int32_t init_rc = enter_init_mode();
    if (init_rc != hal::error::k_ok)
    {
        lock_write_protection();
        return init_rc;
    }
    m_env->bus->write32(m_desc->rtc_base, k_rtc_tr, tr);
    exit_init_mode();
    const std::int32_t sync_rc = wait_for_synchro();
    lock_write_protection();

    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    return sync_rc;
}

std::int32_t stm32_rtc_driver::get_time(hal::rtc_time& out_time) noexcept
{
    if (!m_ready)
    {
        out_time = hal::rtc_time{};
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    const std::uint32_t tr = m_env->bus->read32(m_desc->rtc_base, k_rtc_tr);
    // ES0182 §2.4.3 / RM0090 §26.3.6: reading RTC_DR after RTC_TR unlocks shadow registers.
    m_env->bus->read_discard32(m_desc->rtc_base, k_rtc_dr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    out_time.hours = from_bcd((tr >> 16U) & 0x3FU);
    out_time.minutes = from_bcd((tr >> 8U) & 0x7FU);
    out_time.seconds = from_bcd(tr & 0x7FU);
    return hal::error::k_ok;
}

std::int32_t stm32_rtc_driver::set_date(const hal::rtc_date& date) noexcept
{
    if (!m_ready || !is_valid_date(date))
    {
        return hal::error::k_invalid;
    }

    const std::uint32_t dr = (to_bcd(date.year) << 16U) |
                             (static_cast<std::uint32_t>(date.weekday & 0x7U) << 13U) |
                             (to_bcd(date.month) << 8U) | to_bcd(date.day);

    m_env->bus->clear_bus_fault();
    unlock_write_protection();
    const std::int32_t init_rc = enter_init_mode();
    if (init_rc != hal::error::k_ok)
    {
        lock_write_protection();
        return init_rc;
    }
    m_env->bus->write32(m_desc->rtc_base, k_rtc_dr, dr);
    exit_init_mode();
    const std::int32_t sync_rc = wait_for_synchro();
    lock_write_protection();

    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    return sync_rc;
}

std::int32_t stm32_rtc_driver::get_date(hal::rtc_date& out_date) noexcept
{
    if (!m_ready)
    {
        out_date = hal::rtc_date{};
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    m_env->bus->read_discard32(m_desc->rtc_base, k_rtc_tr);
    const std::uint32_t dr = m_env->bus->read32(m_desc->rtc_base, k_rtc_dr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    out_date.year = from_bcd((dr >> 16U) & 0xFFU);
    out_date.weekday = static_cast<std::uint8_t>((dr >> 13U) & 0x7U);
    out_date.month = from_bcd((dr >> 8U) & 0x1FU);
    out_date.day = from_bcd(dr & 0x3FU);
    return hal::error::k_ok;
}

std::int32_t stm32_rtc_driver::set_alarm(const hal::rtc_alarm_config& config,
                                         hal::rtc_alarm_callback_fn callback, void* arg) noexcept
{
    if (!m_ready)
    {
        return hal::error::k_invalid;
    }
    if ((!config.mask_hours && config.hours >= 24U) ||
        (!config.mask_minutes && config.minutes >= 60U) ||
        (!config.mask_seconds && config.seconds >= 60U))
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    unlock_write_protection();

    m_env->bus->clear_bits32(m_desc->rtc_base, k_rtc_cr, k_cr_alrae | k_cr_alraie);
    const std::int32_t wf_rc = core::wait_register_bits(*m_env->bus, m_desc->rtc_base, k_rtc_isr,
                                                        k_isr_alrawf, k_isr_alrawf, *m_env->clock,
                                                        m_desc->sync_timeout_us, m_desc->max_polls);
    if (wf_rc != hal::error::k_ok)
    {
        lock_write_protection();
        return wf_rc;
    }

    std::uint32_t alrmar =
        (to_bcd(config.hours) << 16U) | (to_bcd(config.minutes) << 8U) | to_bcd(config.seconds);
    if (config.mask_date)
    {
        alrmar |= (1U << 31U);
    }
    if (config.mask_hours)
    {
        alrmar |= (1U << 23U);
    }
    if (config.mask_minutes)
    {
        alrmar |= (1U << 15U);
    }
    if (config.mask_seconds)
    {
        alrmar |= (1U << 7U);
    }

    m_env->bus->write32(m_desc->rtc_base, k_rtc_alrmar, alrmar);
    // Clear pending ALRAF (rc_w0) while keeping all other flags intact.
    const std::uint32_t cur_isr = m_env->bus->read32(m_desc->rtc_base, k_rtc_isr);
    m_env->bus->write32(m_desc->rtc_base, k_rtc_isr,
                        (k_isr_rcw0_keep_all & ~k_isr_alraf) | (cur_isr & k_isr_init));

    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_alarm_callback = callback;
        m_alarm_arg = arg;
    }

    m_env->bus->set_bits32(m_desc->rtc_base, k_rtc_cr, k_cr_alrae | k_cr_alraie);
    lock_write_protection();

    m_env->bus->set_bits32(m_desc->exti_base, m_desc->exti_imr_offset, k_exti_rtc_alarm_line);
    m_env->bus->set_bits32(m_desc->exti_base, m_desc->exti_rtsr_offset, k_exti_rtc_alarm_line);
    m_env->bus->write32(m_desc->exti_base, m_desc->exti_pr_offset, k_exti_rtc_alarm_line);

    if (m_env->irqs != nullptr)
    {
        m_env->irqs->enable_line(m_desc->alarm_irq_id, 0xA0U);
    }

    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_rtc_driver::cancel_alarm() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    unlock_write_protection();
    m_env->bus->clear_bits32(m_desc->rtc_base, k_rtc_cr, k_cr_alrae | k_cr_alraie);
    lock_write_protection();

    m_env->bus->clear_bits32(m_desc->exti_base, m_desc->exti_imr_offset, k_exti_rtc_alarm_line);
    if (m_env->irqs != nullptr)
    {
        m_env->irqs->disable_line(m_desc->alarm_irq_id);
    }

    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        m_alarm_callback = nullptr;
        m_alarm_arg = nullptr;
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

bool stm32_rtc_driver::handle_alarm_irq() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->irq_guard == nullptr)
    {
        return false;
    }

    const std::uint32_t isr = m_env->bus->read32(m_desc->rtc_base, k_rtc_isr);
    if ((isr & k_isr_alraf) == 0U)
    {
        return false;
    }

    // Clear ONLY ALRAF (rc_w0: write 0 to bit 8, write 1 to all other rc_w0 flags, keep INIT).
    m_env->bus->write32(m_desc->rtc_base, k_rtc_isr,
                        (k_isr_rcw0_keep_all & ~k_isr_alraf) | (isr & k_isr_init));
    m_env->bus->write32(m_desc->exti_base, m_desc->exti_pr_offset, k_exti_rtc_alarm_line);

    hal::rtc_alarm_callback_fn cb = nullptr;
    void* arg = nullptr;
    {
        const core::irq_lock_guard lock(*m_env->irq_guard);
        cb = m_alarm_callback;
        arg = m_alarm_arg;
    }
    if (cb != nullptr)
    {
        cb(arg);
    }
    return true;
}

} // namespace hephaestus::drivers
