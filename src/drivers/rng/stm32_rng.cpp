// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/rng_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0033 §20.4, RM0090 §24.4, RM0433 §34.7.
constexpr std::uint32_t k_rng_cr = 0x00U;
constexpr std::uint32_t k_rng_sr = 0x04U;
constexpr std::uint32_t k_rng_dr = 0x08U;

constexpr std::uint32_t k_cr_rngen = 1U << 2U;

constexpr std::uint32_t k_sr_drdy = 1U << 0U;
constexpr std::uint32_t k_sr_secs = 1U << 2U;
constexpr std::uint32_t k_sr_ceis = 1U << 5U;
constexpr std::uint32_t k_sr_seis = 1U << 6U;
} // namespace

const stm32_rng_descriptor k_stm32f207_rng_desc{0x50060800U, make_clock_token(clock_domain_id::rng),
                                                50000U, 1000000U, 3U};

const stm32_rng_descriptor k_stm32f407_rng_desc{0x50060800U, make_clock_token(clock_domain_id::rng),
                                                50000U, 1000000U, 3U};

// RM0385 §19: RNG on AHB2 at 0x50060800, clocked by PLL48CLK (CK48MSEL = PLLQ by default).
const stm32_rng_descriptor k_stm32f746_rng_desc{0x50060800U, make_clock_token(clock_domain_id::rng),
                                                50000U, 1000000U, 3U};

const stm32_rng_descriptor k_stm32h743_rng_desc{0x48021800U, make_clock_token(clock_domain_id::rng),
                                                50000U, 1000000U, 3U};

stm32_rng_driver::stm32_rng_driver(const stm32_rng_descriptor& desc, core::environment& env,
                                   core::ownership_registry* ownership, std::size_t lease_slot,
                                   std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_lease_slot(lease_slot)
    , m_owner_id(owner_id)
{
}

std::int32_t stm32_rng_driver::init() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr || m_env->clock == nullptr)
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

    if (m_env->clocks != nullptr)
    {
        const std::int32_t clk_rc = m_env->clocks->enable_peripheral(m_desc->clock_token);
        if (clk_rc != hal::error::k_ok)
        {
            if (m_ownership != nullptr && m_owns_lease)
            {
                [[maybe_unused]] const std::int32_t rel =
                    m_ownership->release(m_lease_slot, m_owner_id);
                m_owns_lease = false;
            }
            return clk_rc;
        }
    }

    m_env->bus->clear_bus_fault();
    // Clear any stale sticky error flags (rc_w0) and enable RNGEN.
    m_env->bus->write32(m_desc->base, k_rng_sr, 0U);
    m_env->bus->set_bits32(m_desc->base, k_rng_cr, k_cr_rngen);

    if (m_env->bus->had_bus_fault())
    {
        if (m_ownership != nullptr && m_owns_lease)
        {
            [[maybe_unused]] const std::int32_t rel =
                m_ownership->release(m_lease_slot, m_owner_id);
            m_owns_lease = false;
        }
        return hal::error::k_io;
    }

    m_initialized = true;
    return hal::error::k_ok;
}

std::int32_t stm32_rng_driver::deinit() noexcept
{
    if (m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr)
    {
        return hal::error::k_invalid;
    }

    std::int32_t rc = hal::error::k_ok;
    if (m_initialized)
    {
        m_env->bus->clear_bus_fault();
        m_env->bus->clear_bits32(m_desc->base, k_rng_cr, k_cr_rngen);
        if (m_env->bus->had_bus_fault())
        {
            rc = hal::error::k_io;
        }
        if (m_env->clocks != nullptr)
        {
            const std::int32_t clk_rc = m_env->clocks->disable_peripheral(m_desc->clock_token);
            if (rc == hal::error::k_ok)
            {
                rc = clk_rc;
            }
        }
    }

    m_initialized = false;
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

bool stm32_rng_driver::is_initialized() const noexcept
{
    return m_initialized;
}

std::int32_t stm32_rng_driver::recover_seed_error() noexcept
{
    // RM0090 §24.3.2 & RM0433 §34.3.7: clear SEIS (rc_w0), toggle RNGEN=0 then RNGEN=1,
    // wait for SECS=0.
    ++m_stats.seed_recoveries;
    m_env->bus->write32(m_desc->base, k_rng_sr, k_sr_ceis); // write 0 to SEIS, keep CEIS unchanged
    m_env->bus->clear_bits32(m_desc->base, k_rng_cr, k_cr_rngen);
    m_env->bus->set_bits32(m_desc->base, k_rng_cr, k_cr_rngen);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }

    return core::wait_register_bits(*m_env->bus, m_desc->base, k_rng_sr, k_sr_secs, 0U,
                                    *m_env->clock, m_desc->timeout_us, m_desc->max_polls);
}

std::int32_t stm32_rng_driver::read(std::uint32_t& out_value) noexcept
{
    out_value = 0U;
    if (!m_initialized || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        m_env->clock == nullptr)
    {
        return hal::error::k_invalid;
    }

    m_env->bus->clear_bus_fault();
    std::uint8_t seed_attempts = 0U;
    std::uint8_t zero_attempts = 0U;
    constexpr std::uint8_t k_max_zero_retries = 4U;

    while (true)
    {
        std::uint32_t sr = 0U;
        const std::int32_t wait_rc = core::wait_register_any(
            *m_env->bus, m_desc->base, k_rng_sr, k_sr_drdy, k_sr_ceis | k_sr_seis, *m_env->clock,
            m_desc->timeout_us, sr, m_desc->max_polls);

        if (m_env->bus->had_bus_fault())
        {
            return hal::error::k_io;
        }
        if (wait_rc == hal::error::k_timed_out)
        {
            ++m_stats.timeouts;
            return hal::error::k_timed_out;
        }

        if ((sr & k_sr_ceis) != 0U)
        {
            ++m_stats.clock_errors;
            m_env->bus->write32(m_desc->base, k_rng_sr, k_sr_seis); // clear CEIS
            return hal::error::k_io;
        }

        if ((sr & k_sr_seis) != 0U)
        {
            if (seed_attempts >= m_desc->max_seed_recoveries)
            {
                return hal::error::k_io;
            }
            ++seed_attempts;
            const std::int32_t rec_rc = recover_seed_error();
            if (rec_rc != hal::error::k_ok)
            {
                return rec_rc;
            }
            continue;
        }

        if (wait_rc != hal::error::k_ok)
        {
            return wait_rc;
        }

        const std::uint32_t word = m_env->bus->read32(m_desc->base, k_rng_dr);
        if (m_env->bus->had_bus_fault())
        {
            return hal::error::k_io;
        }

        // RM0433 §34.3.5: verify DR != 0 to guard against unready read.
        if (word == 0U)
        {
            ++m_stats.zero_word_retries;
            if (zero_attempts >= k_max_zero_retries)
            {
                return hal::error::k_io;
            }
            ++zero_attempts;
            continue;
        }

        out_value = word;
        ++m_stats.samples_read;
        return hal::error::k_ok;
    }
}

std::int32_t stm32_rng_driver::read_words(std::uint32_t* out_words, std::size_t count) noexcept
{
    if (count == 0U)
    {
        return hal::error::k_ok;
    }
    if (out_words == nullptr)
    {
        return hal::error::k_invalid;
    }

    for (std::size_t i = 0U; i < count; ++i)
    {
        const std::int32_t rc = read(out_words[i]);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }
    return hal::error::k_ok;
}

const rng_diagnostics& stm32_rng_driver::diagnostics() const noexcept
{
    return m_stats;
}

} // namespace hephaestus::drivers
