// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#pragma once
/// @file sim_mmio_bus.hpp
/// @brief Reusable host register-level MMIO simulator and fault-injection harness.
/// @note Test-only host infrastructure; never linked into embedded targets.

#include "hephaestus/core/mmio_bus.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

namespace hephaestus::sim
{

/// @brief Register behavior policy for one 32-bit word offset inside a simulated peripheral.
struct register_rule
{
    std::uint32_t reset_value{0U};
    std::uint32_t read_only_mask{0U};
    std::uint32_t w1c_mask{0U};
    std::uint32_t w0c_mask{0U};
};

/// @brief Recorded MMIO bus transaction for ordering & protocol assertions.
struct access_record
{
    bool is_write{false};
    std::uint8_t width{32U};
    std::uintptr_t base{0U};
    std::uint32_t offset{0U};
    std::uint32_t value{0U};
};

/// @brief Deterministic register-level MMIO simulator with RO/W1C/W0C semantics,
///        delayed bit transitions, custom hooks, access trace, and fault injection.
class sim_mmio_bus final : public ::hephaestus::core::mmio_bus
{
public:
    using read_hook = std::function<std::uint32_t(std::uint32_t offset, std::uint32_t stored)>;
    using write_hook =
        std::function<void(std::uint32_t offset, std::uint32_t value, std::uint32_t& reg_word)>;

    sim_mmio_bus() = default;

    // ── window & rule configuration ──────────────────────────
    void add_window(std::uintptr_t base, std::uint32_t size_bytes, std::string name = {});
    void set_register_rule(std::uintptr_t base, std::uint32_t word_offset,
                           const register_rule& rule);
    void set_read_hook(std::uintptr_t base, read_hook hook);
    void set_write_hook(std::uintptr_t base, write_hook hook);

    // ── raw register manipulation (test oracle) ──────────────
    void poke32(std::uintptr_t base, std::uint32_t offset, std::uint32_t value);
    [[nodiscard]] std::uint32_t peek32(std::uintptr_t base, std::uint32_t offset) const;

    // ── delayed & fault injection ────────────────────────────
    void schedule_bits_after_reads(std::uintptr_t base, std::uint32_t offset,
                                   std::uint32_t set_mask, std::uint32_t clear_mask,
                                   std::uint32_t after_reads);
    void inject_bus_fault_after(std::size_t access_count);
    void set_force_bus_fault(bool enabled);

    // ── trace & diagnostics ──────────────────────────────────
    [[nodiscard]] std::vector<access_record> trace() const;
    void clear_trace();
    [[nodiscard]] std::size_t access_count() const;

    // ── mmio_bus interface ───────────────────────────────────
    [[nodiscard]] std::uint8_t read8(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept override;

    [[nodiscard]] std::uint16_t read16(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write16(std::uintptr_t base, std::uint32_t offset, std::uint16_t value) noexcept override;

    [[nodiscard]] std::uint32_t read32(std::uintptr_t base, std::uint32_t offset) noexcept override;
    void write32(std::uintptr_t base, std::uint32_t offset, std::uint32_t value) noexcept override;

    [[nodiscard]] bool had_bus_fault() const noexcept override;
    void clear_bus_fault() noexcept override;

private:
    struct scheduled_event
    {
        std::uint32_t offset{0U};
        std::uint32_t set_mask{0U};
        std::uint32_t clear_mask{0U};
        std::uint32_t remaining_reads{0U};
    };

    struct window_state
    {
        std::uintptr_t base{0U};
        std::uint32_t size_bytes{0U};
        std::string name;
        std::vector<std::uint32_t> words;
        std::unordered_map<std::uint32_t, register_rule> rules;
        std::vector<scheduled_event> events;
        read_hook on_read;
        write_hook on_write;
    };

    window_state* find_window_locked(std::uintptr_t base, std::uint32_t offset,
                                     std::uint32_t width);
    const window_state* find_window_locked(std::uintptr_t base, std::uint32_t offset,
                                           std::uint32_t width) const;
    [[nodiscard]] bool check_fault_injection_locked(std::uintptr_t base, std::uint32_t offset,
                                                    std::uint8_t width, bool is_write,
                                                    std::uint32_t value);
    [[nodiscard]] std::uint32_t read_word_locked(window_state& win, std::uint32_t aligned_offset);
    void write_word_locked(window_state& win, std::uint32_t aligned_offset, std::uint32_t raw_val);

    mutable std::recursive_mutex m_mutex;
    std::vector<window_state> m_windows;
    std::vector<access_record> m_trace;
    std::size_t m_accesses{0U};
    std::size_t m_fault_countdown{0U};
    bool m_fault_armed{false};
    bool m_force_fault{false};
    bool m_bus_fault{false};
};

} // namespace hephaestus::sim
