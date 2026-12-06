// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "sim_mmio_bus.hpp"

#include <algorithm>

namespace hephaestus::sim
{

void sim_mmio_bus::add_window(std::uintptr_t base, std::uint32_t size_bytes, std::string name)
{
    const std::scoped_lock lock(m_mutex);
    const std::size_t word_count = (static_cast<std::size_t>(size_bytes) + 3U) / 4U;
    window_state win;
    win.base = base;
    win.size_bytes = size_bytes;
    win.name = std::move(name);
    win.words.assign(word_count, 0U);
    m_windows.push_back(std::move(win));
}

void sim_mmio_bus::set_register_rule(std::uintptr_t base, std::uint32_t word_offset,
                                     const register_rule& rule)
{
    const std::scoped_lock lock(m_mutex);
    window_state* win = find_window_locked(base, word_offset, 4U);
    if (win == nullptr || (word_offset % 4U) != 0U)
    {
        return;
    }
    win->rules[word_offset] = rule;
    win->words[word_offset / 4U] = rule.reset_value;
}

void sim_mmio_bus::set_read_hook(std::uintptr_t base, read_hook hook)
{
    const std::scoped_lock lock(m_mutex);
    for (auto& win : m_windows)
    {
        if (win.base == base)
        {
            win.on_read = std::move(hook);
            return;
        }
    }
}

void sim_mmio_bus::set_write_hook(std::uintptr_t base, write_hook hook)
{
    const std::scoped_lock lock(m_mutex);
    for (auto& win : m_windows)
    {
        if (win.base == base)
        {
            win.on_write = std::move(hook);
            return;
        }
    }
}

void sim_mmio_bus::poke32(std::uintptr_t base, std::uint32_t offset, std::uint32_t value)
{
    const std::scoped_lock lock(m_mutex);
    window_state* win = find_window_locked(base, offset, 4U);
    if (win == nullptr || (offset % 4U) != 0U)
    {
        return;
    }
    win->words[offset / 4U] = value;
}

std::uint32_t sim_mmio_bus::peek32(std::uintptr_t base, std::uint32_t offset) const
{
    const std::scoped_lock lock(m_mutex);
    const window_state* win = find_window_locked(base, offset, 4U);
    if (win == nullptr || (offset % 4U) != 0U)
    {
        return 0U;
    }
    return win->words[offset / 4U];
}

void sim_mmio_bus::schedule_bits_after_reads(std::uintptr_t base, std::uint32_t offset,
                                             std::uint32_t set_mask, std::uint32_t clear_mask,
                                             std::uint32_t after_reads)
{
    const std::scoped_lock lock(m_mutex);
    window_state* win = find_window_locked(base, offset, 4U);
    if (win == nullptr || (offset % 4U) != 0U)
    {
        return;
    }
    if (after_reads == 0U)
    {
        std::uint32_t& word = win->words[offset / 4U];
        word = (word & ~clear_mask) | set_mask;
        return;
    }
    win->events.push_back(scheduled_event{offset, set_mask, clear_mask, after_reads});
}

void sim_mmio_bus::inject_bus_fault_after(std::size_t access_count)
{
    const std::scoped_lock lock(m_mutex);
    m_fault_countdown = access_count;
    m_fault_armed = true;
}

void sim_mmio_bus::set_force_bus_fault(bool enabled)
{
    const std::scoped_lock lock(m_mutex);
    m_force_fault = enabled;
}

std::vector<access_record> sim_mmio_bus::trace() const
{
    const std::scoped_lock lock(m_mutex);
    return m_trace;
}

void sim_mmio_bus::clear_trace()
{
    const std::scoped_lock lock(m_mutex);
    m_trace.clear();
}

std::size_t sim_mmio_bus::access_count() const
{
    const std::scoped_lock lock(m_mutex);
    return m_accesses;
}

sim_mmio_bus::window_state*
sim_mmio_bus::find_window_locked(std::uintptr_t base, std::uint32_t offset, std::uint32_t width)
{
    for (auto& win : m_windows)
    {
        if (base < win.base)
        {
            continue;
        }
        const std::uintptr_t delta_ptr = base - win.base;
        if (delta_ptr >= static_cast<std::uintptr_t>(win.size_bytes))
        {
            continue;
        }
        const std::uint32_t delta = static_cast<std::uint32_t>(delta_ptr);
        if (offset <= win.size_bytes - delta && width <= win.size_bytes - delta - offset)
        {
            return &win;
        }
    }
    return nullptr;
}

const sim_mmio_bus::window_state* sim_mmio_bus::find_window_locked(std::uintptr_t base,
                                                                   std::uint32_t offset,
                                                                   std::uint32_t width) const
{
    for (const auto& win : m_windows)
    {
        if (base < win.base)
        {
            continue;
        }
        const std::uintptr_t delta_ptr = base - win.base;
        if (delta_ptr >= static_cast<std::uintptr_t>(win.size_bytes))
        {
            continue;
        }
        const std::uint32_t delta = static_cast<std::uint32_t>(delta_ptr);
        if (offset <= win.size_bytes - delta && width <= win.size_bytes - delta - offset)
        {
            return &win;
        }
    }
    return nullptr;
}

bool sim_mmio_bus::check_fault_injection_locked(std::uintptr_t base, std::uint32_t offset,
                                                std::uint8_t width, bool is_write,
                                                std::uint32_t value)
{
    ++m_accesses;
    m_trace.push_back(access_record{is_write, width, base, offset, value});

    if (m_force_fault)
    {
        m_bus_fault = true;
        return true;
    }
    if (m_fault_armed)
    {
        if (m_fault_countdown == 0U)
        {
            m_fault_armed = false;
            m_bus_fault = true;
            return true;
        }
        --m_fault_countdown;
    }
    return false;
}

std::uint32_t sim_mmio_bus::read_word_locked(window_state& win, std::uint32_t aligned_offset)
{
    for (auto it = win.events.begin(); it != win.events.end();)
    {
        if (it->offset == aligned_offset)
        {
            if (it->remaining_reads <= 1U)
            {
                std::uint32_t& word = win.words[aligned_offset / 4U];
                word = (word & ~it->clear_mask) | it->set_mask;
                it = win.events.erase(it);
                continue;
            }
            --it->remaining_reads;
        }
        ++it;
    }

    const std::uint32_t stored = win.words[aligned_offset / 4U];
    if (win.on_read)
    {
        return win.on_read(aligned_offset, stored);
    }
    return stored;
}

void sim_mmio_bus::write_word_locked(window_state& win, std::uint32_t aligned_offset,
                                     std::uint32_t raw_val)
{
    std::uint32_t& reg_word = win.words[aligned_offset / 4U];
    const auto rule_it = win.rules.find(aligned_offset);
    if (rule_it != win.rules.end())
    {
        const register_rule& rule = rule_it->second;
        std::uint32_t next = reg_word;

        const std::uint32_t writable_normal =
            ~(rule.read_only_mask | rule.w1c_mask | rule.w0c_mask);
        next = (next & ~writable_normal) | (raw_val & writable_normal);
        next &= ~(raw_val & rule.w1c_mask);
        next &= ~(~raw_val & rule.w0c_mask);
        reg_word = next;
    }
    else
    {
        reg_word = raw_val;
    }

    if (win.on_write)
    {
        win.on_write(aligned_offset, raw_val, reg_word);
    }
}

std::uint8_t sim_mmio_bus::read8(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const std::scoped_lock lock(m_mutex);
    if (check_fault_injection_locked(base, offset, 8U, false, 0U))
    {
        return 0U;
    }
    window_state* win = find_window_locked(base, offset, 1U);
    if (win == nullptr)
    {
        m_bus_fault = true;
        return 0U;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - win->base) + offset;
    const std::uint32_t aligned = rel & ~3U;
    const std::uint32_t shift = (rel & 3U) * 8U;
    const std::uint32_t word = read_word_locked(*win, aligned);
    const std::uint8_t val = static_cast<std::uint8_t>((word >> shift) & 0xFFU);
    m_trace.back().value = val;
    return val;
}

void sim_mmio_bus::write8(std::uintptr_t base, std::uint32_t offset, std::uint8_t value) noexcept
{
    const std::scoped_lock lock(m_mutex);
    if (check_fault_injection_locked(base, offset, 8U, true, value))
    {
        return;
    }
    window_state* win = find_window_locked(base, offset, 1U);
    if (win == nullptr)
    {
        m_bus_fault = true;
        return;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - win->base) + offset;
    const std::uint32_t aligned = rel & ~3U;
    const std::uint32_t shift = (rel & 3U) * 8U;
    const std::uint32_t mask = 0xFFU << shift;
    const std::uint32_t updated =
        (win->words[aligned / 4U] & ~mask) | (static_cast<std::uint32_t>(value) << shift);
    write_word_locked(*win, aligned, updated);
}

std::uint16_t sim_mmio_bus::read16(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const std::scoped_lock lock(m_mutex);
    if (check_fault_injection_locked(base, offset, 16U, false, 0U))
    {
        return 0U;
    }
    window_state* win = find_window_locked(base, offset, 2U);
    if (win == nullptr || (offset % 2U) != 0U)
    {
        m_bus_fault = true;
        return 0U;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - win->base) + offset;
    const std::uint32_t aligned = rel & ~3U;
    const std::uint32_t shift = (rel & 2U) * 8U;
    const std::uint32_t word = read_word_locked(*win, aligned);
    const std::uint16_t val = static_cast<std::uint16_t>((word >> shift) & 0xFFFFU);
    m_trace.back().value = val;
    return val;
}

void sim_mmio_bus::write16(std::uintptr_t base, std::uint32_t offset, std::uint16_t value) noexcept
{
    const std::scoped_lock lock(m_mutex);
    if (check_fault_injection_locked(base, offset, 16U, true, value))
    {
        return;
    }
    window_state* win = find_window_locked(base, offset, 2U);
    if (win == nullptr || (offset % 2U) != 0U)
    {
        m_bus_fault = true;
        return;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - win->base) + offset;
    const std::uint32_t aligned = rel & ~3U;
    const std::uint32_t shift = (rel & 2U) * 8U;
    const std::uint32_t mask = 0xFFFFU << shift;
    const std::uint32_t updated =
        (win->words[aligned / 4U] & ~mask) | (static_cast<std::uint32_t>(value) << shift);
    write_word_locked(*win, aligned, updated);
}

std::uint32_t sim_mmio_bus::read32(std::uintptr_t base, std::uint32_t offset) noexcept
{
    const std::scoped_lock lock(m_mutex);
    if (check_fault_injection_locked(base, offset, 32U, false, 0U))
    {
        return 0U;
    }
    window_state* win = find_window_locked(base, offset, 4U);
    if (win == nullptr || (offset % 4U) != 0U)
    {
        m_bus_fault = true;
        return 0U;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - win->base) + offset;
    const std::uint32_t val = read_word_locked(*win, rel);
    m_trace.back().value = val;
    return val;
}

void sim_mmio_bus::write32(std::uintptr_t base, std::uint32_t offset, std::uint32_t value) noexcept
{
    const std::scoped_lock lock(m_mutex);
    if (check_fault_injection_locked(base, offset, 32U, true, value))
    {
        return;
    }
    window_state* win = find_window_locked(base, offset, 4U);
    if (win == nullptr || (offset % 4U) != 0U)
    {
        m_bus_fault = true;
        return;
    }
    const std::uint32_t rel = static_cast<std::uint32_t>(base - win->base) + offset;
    write_word_locked(*win, rel, value);
}

bool sim_mmio_bus::had_bus_fault() const noexcept
{
    const std::scoped_lock lock(m_mutex);
    return m_bus_fault;
}

void sim_mmio_bus::clear_bus_fault() noexcept
{
    const std::scoped_lock lock(m_mutex);
    m_bus_fault = false;
}

} // namespace hephaestus::sim
