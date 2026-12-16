// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file system_info.hpp
/// @brief Portable STM32 reset cause, device ID, unique ID, and flash size reader
///        (RM0385 §5.3.21, §40.6.1, §41).

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace hephaestus::drivers
{

/// @brief One DBGMCU_IDCODE REV_ID to silicon revision letter mapping.
struct stm32_revision_entry
{
    std::uint16_t rev_id{0U};
    char letter{'?'};
};

/// @brief Maximum revision entries a descriptor may carry.
inline constexpr std::size_t k_stm32_max_revisions = 8U;

/// @brief RCC_CSR reset-flag layout and signature addresses of one STM32 family.
struct stm32_system_info_descriptor
{
    std::uintptr_t rcc_base{0U};
    std::uint32_t csr_offset{0U};
    std::uint32_t lpwrrstf_mask{0U};
    std::uint32_t wwdgrstf_mask{0U};
    std::uint32_t iwdgrstf_mask{0U};
    std::uint32_t sftrstf_mask{0U};
    std::uint32_t porrstf_mask{0U};
    std::uint32_t pinrstf_mask{0U};
    std::uint32_t borrstf_mask{0U};
    std::uint32_t rmvf_mask{0U};
    /// DBGMCU_IDCODE address (32-bit access only).
    std::uintptr_t idcode_addr{0U};
    /// Base of the three 32-bit unique-ID words.
    std::uintptr_t uid_base{0U};
    /// 16-bit flash size register (KiB).
    std::uintptr_t flash_size_addr{0U};
    std::uint16_t expected_dev_id{0U};
    std::array<stm32_revision_entry, k_stm32_max_revisions> revisions{};
    std::size_t revision_count{0U};
};

/// @brief STM32F74x/75x (DEV_ID 0x449), RM0385 Rev 9 and ES0290 Rev 7 Table 2.
extern const stm32_system_info_descriptor k_stm32f746_system_info_desc;

/// @brief Decoded RCC_CSR reset flags. Several may be set at once (a POR sets PORRSTF and
///        BORRSTF; flags accumulate until cleared).
struct reset_cause
{
    bool low_power{false};
    bool window_watchdog{false};
    bool independent_watchdog{false};
    bool software{false};
    bool power_on{false};
    bool pin{false};
    bool brownout{false};
    std::uint32_t raw_csr{0U};
};

/// @brief Decoded DBGMCU_IDCODE.
struct device_id
{
    std::uint16_t dev_id{0U};
    std::uint16_t rev_id{0U};
    /// Silicon revision letter from the descriptor table, '?' if REV_ID is not listed.
    char revision{'?'};
    std::uint32_t raw{0U};
};

/// @brief Read-only STM32 identity and reset-cause access; only RMVF writes.
class stm32_system_info
{
public:
    stm32_system_info(const stm32_system_info_descriptor& desc, core::environment& env) noexcept;

    /// @brief Decode RCC_CSR. Does not clear any flag. Allowed in authorized user space.
    /// @return k_ok, k_invalid on an incomplete environment, k_io on a bus fault.
    [[nodiscard]] std::int32_t read_reset_cause(reset_cause& out) noexcept;
    /// @brief Set RCC_CSR.RMVF to clear every reset flag.
    /// @return k_ok, k_perm in authorized user space, k_invalid, k_io on a bus fault.
    [[nodiscard]] std::int32_t clear_reset_flags() noexcept;

    /// @brief Read and decode DBGMCU_IDCODE.
    /// @return k_ok, k_no_data if IDCODE reads 0 (no identification possible), k_io, k_invalid.
    [[nodiscard]] std::int32_t read_device_id(device_id& out) noexcept;
    /// @brief Read the 96-bit unique ID as three words, lowest offset first.
    /// @return k_ok, k_invalid, k_io; @p out is zeroed on error.
    [[nodiscard]] std::int32_t read_unique_id(std::array<std::uint32_t, 3>& out) noexcept;
    /// @brief Read the flash size in KiB.
    /// @return k_ok, k_invalid, k_io; @p out_kib is 0 on error.
    [[nodiscard]] std::int32_t read_flash_size_kib(std::uint16_t& out_kib) noexcept;
    /// @brief Check DEV_ID against the descriptor.
    /// @return k_ok on match, k_no_entry on mismatch or a zero IDCODE, k_io, k_invalid.
    [[nodiscard]] std::int32_t verify_device() noexcept;

private:
    [[nodiscard]] bool environment_ready() const noexcept;

    const stm32_system_info_descriptor* m_desc{nullptr};
    core::environment* m_env{nullptr};
};

static_assert(std::is_trivially_destructible_v<stm32_system_info>,
              "system info must be trivially destructible");

} // namespace hephaestus::drivers
