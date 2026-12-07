// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file cache.hpp
/// @brief Portable DMA cache maintenance policies and range validation helpers.

#include "hephaestus/core/mmio_bus.hpp"
#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/hal/error.hpp"

#include <cstddef>
#include <cstdint>

namespace hephaestus::drivers
{

/// @brief Validate and align `[addr, addr + size)` to @p line_bytes without integer overflow.
/// @return `k_ok` on valid range (including `size == 0`), `k_invalid` on bad line size or wrap.
[[nodiscard]] std::int32_t align_cache_range(std::uintptr_t addr, std::size_t size,
                                             std::size_t line_bytes, std::uintptr_t& out_start,
                                             std::uintptr_t& out_end) noexcept;

/// @brief True when `[addr, addr+size)` contains every cache line it touches.
/// A 4-byte controller alignment does not satisfy a 32-byte line. `line_bytes == 1`
/// accepts any non-wrapping range, including an empty one.
[[nodiscard]] bool range_owns_cache_lines(std::uintptr_t addr, std::size_t size,
                                          std::size_t line_bytes) noexcept;

/// @brief Round `[addr, size)` to cache lines only when that span stays inside an owner
/// region that itself owns its lines. The rounded span is what maintenance may touch.
[[nodiscard]] std::int32_t owned_maintenance_span(std::uintptr_t owner, std::size_t owner_size,
                                                  std::uintptr_t addr, std::size_t size,
                                                  std::size_t line_bytes, std::uintptr_t& out_addr,
                                                  std::size_t& out_size) noexcept;

/// @brief Validate domain privilege and byte range prior to privileged cache maintenance.
[[nodiscard]] std::int32_t validate_privileged_cache_op(core::execution_domain domain,
                                                        std::uintptr_t addr, std::size_t size,
                                                        std::size_t line_bytes,
                                                        std::uintptr_t& out_start,
                                                        std::uintptr_t& out_end) noexcept;

/// @brief Cortex-M3/M4 (no D-cache) DMA ordering policy using memory/sync barriers only.
class cortex_m_barrier_cache_ops final : public core::dma_cache_ops
{
public:
    void clean_for_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void data_memory_barrier() noexcept override;
    void data_sync_barrier() noexcept override;
};

/// @brief Cortex-M7 D-cache maintenance policy via SCB DCCMVAC / DCIMVAC (PM0253 §4.8.4).
class cortex_m7_dcache_ops final : public core::dma_cache_ops
{
public:
    static constexpr std::uintptr_t k_default_scb_base = 0xE000ED00U;
    static constexpr std::uintptr_t k_default_cache_base = 0xE000EF50U;
    static constexpr std::size_t k_line_bytes = 32U;

    cortex_m7_dcache_ops(core::mmio_bus& bus, core::dma_cache_ops& barriers,
                         core::execution_domain domain = core::execution_domain::bare_metal,
                         std::uintptr_t scb_base = k_default_scb_base,
                         std::uintptr_t cache_base = k_default_cache_base) noexcept;

    void clean_for_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void invalidate_from_device(std::uintptr_t addr, std::size_t size) noexcept override;
    void data_memory_barrier() noexcept override;
    void data_sync_barrier() noexcept override;

    [[nodiscard]] bool is_dcache_enabled() const noexcept;
    [[nodiscard]] std::int32_t last_status() const noexcept;
    [[nodiscard]] std::size_t maintenance_line_bytes() const noexcept override;

private:
    void maintain_range(std::uintptr_t addr, std::size_t size, std::uint32_t op_offset) noexcept;

    core::mmio_bus* m_bus{nullptr};
    core::dma_cache_ops* m_barriers{nullptr};
    core::execution_domain m_domain{core::execution_domain::bare_metal};
    std::uintptr_t m_scb_base{k_default_scb_base};
    std::uintptr_t m_cache_base{k_default_cache_base};
    std::int32_t m_last_status{hal::error::k_ok};
};

} // namespace hephaestus::drivers
