// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/system_info.hpp"

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_idcode_dev_id_mask = 0x0FFFU;
constexpr std::uint32_t k_idcode_rev_id_shift = 16U;
constexpr std::uint32_t k_uid_word_stride = 4U;
} // namespace

// RCC base: RM0385 §2.2.2 (0x40023800). RCC_CSR: §5.3.21, offset 0x74, flags in bits 31..24.
// DBGMCU_IDCODE: §40.6.1, 0xE0042000, DEV_ID 0x449, REV_ID 0x1000 = A, 0x1001 = Z (and 1).
// ES0290 Rev 7 Table 2 lists marking "Z and 1" as REV_ID 0x1001; both report 'Z'.
// Unique ID: §41.1, 0x1FF0F420. Flash size: §41.2, 0x1FF0F442, 16 bits, KiB.
const stm32_system_info_descriptor k_stm32f746_system_info_desc{
    0x40023800U, 0x74U,
    1U << 31U, // LPWRRSTF
    1U << 30U, // WWDGRSTF
    1U << 29U, // IWDGRSTF
    1U << 28U, // SFTRSTF
    1U << 27U, // PORRSTF
    1U << 26U, // PINRSTF
    1U << 25U, // BORRSTF
    1U << 24U, // RMVF
    0xE0042000U, 0x1FF0F420U, 0x1FF0F442U, 0x449U, {{{0x1000U, 'A'}, {0x1001U, 'Z'}}}, 2U};

stm32_system_info::stm32_system_info(const stm32_system_info_descriptor& desc,
                                     core::environment& env) noexcept
    : m_desc(&desc)
    , m_env(&env)
{
}

bool stm32_system_info::environment_ready() const noexcept
{
    return m_desc != nullptr && m_env != nullptr && m_env->bus != nullptr &&
           m_desc->revision_count <= k_stm32_max_revisions;
}

std::int32_t stm32_system_info::read_reset_cause(reset_cause& out) noexcept
{
    out = reset_cause{};
    if (!environment_ready())
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint32_t csr = m_env->bus->read32(m_desc->rcc_base, m_desc->csr_offset);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out.raw_csr = csr;
    out.low_power = (csr & m_desc->lpwrrstf_mask) != 0U;
    out.window_watchdog = (csr & m_desc->wwdgrstf_mask) != 0U;
    out.independent_watchdog = (csr & m_desc->iwdgrstf_mask) != 0U;
    out.software = (csr & m_desc->sftrstf_mask) != 0U;
    out.power_on = (csr & m_desc->porrstf_mask) != 0U;
    out.pin = (csr & m_desc->pinrstf_mask) != 0U;
    out.brownout = (csr & m_desc->borrstf_mask) != 0U;
    return hal::error::k_ok;
}

std::int32_t stm32_system_info::clear_reset_flags() noexcept
{
    if (!environment_ready())
    {
        return hal::error::k_invalid;
    }
    if (m_env->domain == core::execution_domain::authorized_userspace)
    {
        return hal::error::k_perm;
    }
    m_env->bus->clear_bus_fault();
    // RM0385 §5.3.21: the flags are read-only and RMVF clears them all. Read-modify-write keeps
    // LSION (bit 0) unchanged.
    m_env->bus->set_bits32(m_desc->rcc_base, m_desc->csr_offset, m_desc->rmvf_mask);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_system_info::read_device_id(device_id& out) noexcept
{
    out = device_id{};
    if (!environment_ready())
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    // RM0385 §40.6.1: 32-bit access only.
    const std::uint32_t raw = m_env->bus->read32(m_desc->idcode_addr, 0U);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out.raw = raw;
    out.dev_id = static_cast<std::uint16_t>(raw & k_idcode_dev_id_mask);
    out.rev_id = static_cast<std::uint16_t>(raw >> k_idcode_rev_id_shift);
    for (std::size_t i = 0U; i < m_desc->revision_count; ++i)
    {
        if (m_desc->revisions[i].rev_id == out.rev_id)
        {
            out.revision = m_desc->revisions[i].letter;
            break;
        }
    }
    return (raw == 0U) ? hal::error::k_no_data : hal::error::k_ok;
}

std::int32_t stm32_system_info::read_unique_id(std::array<std::uint32_t, 3>& out) noexcept
{
    out = {};
    if (!environment_ready())
    {
        return hal::error::k_invalid;
    }
    std::array<std::uint32_t, 3> words{};
    m_env->bus->clear_bus_fault();
    for (std::size_t i = 0U; i < words.size(); ++i)
    {
        words[i] =
            m_env->bus->read32(m_desc->uid_base, static_cast<std::uint32_t>(i) * k_uid_word_stride);
    }
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out = words;
    return hal::error::k_ok;
}

std::int32_t stm32_system_info::read_flash_size_kib(std::uint16_t& out_kib) noexcept
{
    out_kib = 0U;
    if (!environment_ready())
    {
        return hal::error::k_invalid;
    }
    m_env->bus->clear_bus_fault();
    const std::uint16_t kib = m_env->bus->read16(m_desc->flash_size_addr, 0U);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    out_kib = kib;
    return hal::error::k_ok;
}

std::int32_t stm32_system_info::verify_device() noexcept
{
    device_id id{};
    const std::int32_t rc = read_device_id(id);
    if (rc == hal::error::k_no_data)
    {
        return hal::error::k_no_entry;
    }
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    return (id.dev_id == m_desc->expected_dev_id) ? hal::error::k_ok : hal::error::k_no_entry;
}

} // namespace hephaestus::drivers
