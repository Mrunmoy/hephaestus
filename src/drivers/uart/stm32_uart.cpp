// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/uart_driver.hpp"

#include <cstring>

namespace hephaestus::drivers
{
namespace
{
// ── STM32 USART v1 register map (RM0033 §24 / RM0090 §30) ────
constexpr std::uint32_t k_v1_sr = 0x00U;
constexpr std::uint32_t k_v1_dr = 0x04U;
constexpr std::uint32_t k_v1_brr = 0x08U;
constexpr std::uint32_t k_v1_cr1 = 0x0CU;
constexpr std::uint32_t k_v1_cr2 = 0x10U;
constexpr std::uint32_t k_v1_cr3 = 0x14U;

constexpr std::uint32_t k_v1_cr1_re = 1U << 2U;
constexpr std::uint32_t k_v1_cr1_te = 1U << 3U;
constexpr std::uint32_t k_v1_cr1_rxneie = 1U << 5U;
constexpr std::uint32_t k_v1_cr1_pce = 1U << 10U;
constexpr std::uint32_t k_v1_cr1_m = 1U << 12U;
constexpr std::uint32_t k_v1_cr1_ue = 1U << 13U;

constexpr std::uint32_t k_v1_sr_ore = 1U << 3U;
constexpr std::uint32_t k_v1_sr_rxne = 1U << 5U;
constexpr std::uint32_t k_v1_sr_txe = 1U << 7U;

// ── STM32 USART v2 register map (RM0433 §48) ─────────────────
constexpr std::uint32_t k_v2_cr1 = 0x00U;
constexpr std::uint32_t k_v2_cr2 = 0x04U;
constexpr std::uint32_t k_v2_cr3 = 0x08U;
constexpr std::uint32_t k_v2_brr = 0x0CU;
constexpr std::uint32_t k_v2_isr = 0x1CU;
constexpr std::uint32_t k_v2_icr = 0x20U;
constexpr std::uint32_t k_v2_rdr = 0x24U;
constexpr std::uint32_t k_v2_tdr = 0x28U;

constexpr std::uint32_t k_v2_cr1_ue = 1U << 0U;
constexpr std::uint32_t k_v2_cr1_re = 1U << 2U;
constexpr std::uint32_t k_v2_cr1_te = 1U << 3U;
constexpr std::uint32_t k_v2_cr1_rxneie = 1U << 5U;
constexpr std::uint32_t k_v2_cr1_pce = 1U << 10U;
constexpr std::uint32_t k_v2_cr1_m0 = 1U << 12U;
constexpr std::uint32_t k_v2_cr1_m1 = 1U << 28U;

constexpr std::uint32_t k_v2_isr_ore = 1U << 3U;
constexpr std::uint32_t k_v2_isr_rxne = 1U << 5U;
constexpr std::uint32_t k_v2_isr_txe = 1U << 7U;
constexpr std::uint32_t k_v2_isr_tc = 1U << 6U;

constexpr std::uint8_t k_uart_nvic_priority = 0x80U;

constexpr std::array<stm32_uart_instance_desc, 6U> k_stm32_ports{{
    {0x40011000U, 37U, true},  // USART1 (APB2)
    {0x40004400U, 38U, false}, // USART2 (APB1)
    {0x40004800U, 39U, false}, // USART3 (APB1)
    {0x40004C00U, 52U, false}, // UART4  (APB1)
    {0x40005000U, 53U, false}, // UART5  (APB1)
    {0x40011400U, 71U, true}   // USART6 (APB2)
}};

} // namespace

const stm32_uart_descriptor k_stm32f207_uart_desc{stm32_uart_ip::v1_f2_f4, k_stm32_ports};
const stm32_uart_descriptor k_stm32f407_uart_desc{stm32_uart_ip::v1_f2_f4, k_stm32_ports};
// RM0385 §34: the F7 USART has the ISR/ICR/RDR/TDR register map of the v2 IP without the H7
// FIFO and PRESC registers, which this driver does not program. Bases and IRQs match F4.
const stm32_uart_descriptor k_stm32f746_uart_desc{stm32_uart_ip::v2_h7, k_stm32_ports};
const stm32_uart_descriptor k_stm32h743_uart_desc{stm32_uart_ip::v2_h7, k_stm32_ports};

stm32_uart::stm32_uart(const stm32_uart_descriptor& desc, core::environment& env,
                       core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

std::int32_t stm32_uart::port_index(hal::uart_id id) noexcept
{
    switch (id)
    {
        case hal::uart_id::usart1: return 0;
        case hal::uart_id::usart2: return 1;
        case hal::uart_id::usart3: return 2;
        case hal::uart_id::uart4: return 3;
        case hal::uart_id::uart5: return 4;
        case hal::uart_id::usart6: return 5;
        default: return -1;
    }
}

std::int32_t stm32_uart::init(const hal::uart_config& config, std::uint32_t periph_clk_hz) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }

    const std::int32_t idx_s = port_index(config.id);
    if (idx_s < 0 || config.baud_rate == 0U || (config.stop_bits != 1U && config.stop_bits != 2U))
    {
        return hal::error::k_invalid;
    }

    const bool is_v2 = (m_desc->ip_version == stm32_uart_ip::v2_h7);
    if (is_v2)
    {
        if (config.word_length < 7U || config.word_length > 9U)
        {
            return hal::error::k_invalid;
        }
    }
    else
    {
        if (config.word_length != 8U && config.word_length != 9U)
        {
            return hal::error::k_invalid;
        }
    }

    const auto idx = static_cast<std::uint8_t>(idx_s);
    const auto slot = static_cast<std::size_t>(idx);
    bool acquired_now = false;
    if (m_ownership != nullptr)
    {
        if (m_ownership->verify_owner(slot, m_owner_id) != hal::error::k_ok)
        {
            const std::int32_t acq = m_ownership->acquire(slot, m_owner_id, m_env->domain);
            if (acq != hal::error::k_ok)
            {
                return acq;
            }
            acquired_now = true;
        }
    }

    const std::uint32_t clk_token = clock_token_uart(config.id);
    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clk_token);
    if (clk_rc != hal::error::k_ok && clk_rc != hal::error::k_no_entry)
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(slot, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return clk_rc;
    }

    const std::uint32_t pclk =
        (periph_clk_hz > 0U) ? periph_clk_hz : m_env->clocks->peripheral_clock_hz(clk_token);
    if (pclk == 0U)
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(slot, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->ports[slot].base;
    const std::uint32_t stop_bits_reg = (config.stop_bits == 2U) ? (0x2U << 12U) : 0U;

    m_env->bus->clear_bus_fault();
    if (is_v2)
    {
        const std::uint32_t brr =
            static_cast<std::uint32_t>((static_cast<std::uint64_t>(pclk) +
                                        (static_cast<std::uint64_t>(config.baud_rate) / 2U)) /
                                       static_cast<std::uint64_t>(config.baud_rate));
        if (brr == 0U)
        {
            if (acquired_now && m_ownership != nullptr)
            {
                const std::int32_t rel = m_ownership->release(slot, m_owner_id);
                if (rel != hal::error::k_ok)
                {
                    return rel;
                }
            }
            return hal::error::k_invalid;
        }

        std::uint32_t cr1 = k_v2_cr1_te | k_v2_cr1_re;
        if (config.parity_enable)
        {
            cr1 |= k_v2_cr1_pce;
        }
        if (config.word_length == 9U)
        {
            cr1 |= k_v2_cr1_m0;
        }
        else if (config.word_length == 7U)
        {
            cr1 |= k_v2_cr1_m1;
        }

        m_env->bus->clear_bits32(base, k_v2_cr1, k_v2_cr1_ue);
        m_env->bus->write32(base, k_v2_cr1, cr1);
        m_env->bus->write32(base, k_v2_cr2, stop_bits_reg);
        m_env->bus->write32(base, k_v2_cr3, 0U);
        m_env->bus->write32(base, k_v2_brr, brr);
        m_env->bus->set_bits32(base, k_v2_cr1, k_v2_cr1_ue);
    }
    else
    {
        const std::uint64_t integer_div =
            (25ULL * static_cast<std::uint64_t>(pclk)) / (4ULL * config.baud_rate);
        if (integer_div == 0U)
        {
            if (acquired_now && m_ownership != nullptr)
            {
                const std::int32_t rel = m_ownership->release(slot, m_owner_id);
                if (rel != hal::error::k_ok)
                {
                    return rel;
                }
            }
            return hal::error::k_invalid;
        }
        std::uint32_t mantissa = static_cast<std::uint32_t>(integer_div / 100ULL);
        std::uint32_t fraction = static_cast<std::uint32_t>(
            ((integer_div - (mantissa * 100ULL)) * 16ULL + 50ULL) / 100ULL);
        if (fraction >= 16U)
        {
            ++mantissa;
            fraction = 0U;
        }
        const std::uint32_t brr = (mantissa << 4U) | (fraction & 0xFU);

        std::uint32_t cr1 = k_v1_cr1_te | k_v1_cr1_re;
        if (config.word_length == 9U)
        {
            cr1 |= k_v1_cr1_m;
        }
        if (config.parity_enable)
        {
            cr1 |= k_v1_cr1_pce;
        }

        m_env->bus->clear_bits32(base, k_v1_cr1, k_v1_cr1_ue);
        m_env->bus->write32(base, k_v1_cr1, cr1);
        m_env->bus->write32(base, k_v1_cr2, stop_bits_reg);
        m_env->bus->write32(base, k_v1_cr3, 0U);
        m_env->bus->write32(base, k_v1_brr, brr);
        m_env->bus->set_bits32(base, k_v1_cr1, k_v1_cr1_ue);
    }

    if (m_env->bus->had_bus_fault())
    {
        if (acquired_now && m_ownership != nullptr)
        {
            const std::int32_t rel = m_ownership->release(slot, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return hal::error::k_io;
    }

    m_ports[slot].rx_ring.reset();
    m_ports[slot].overrun_count = 0U;
    m_ports[slot].initialized = true;
    return hal::error::k_ok;
}

namespace
{
constexpr std::uint32_t k_v2_cr1_deat_shift = 21U;
constexpr std::uint32_t k_v2_cr1_dedt_shift = 16U;
constexpr std::uint32_t k_v2_cr1_de_times_mask =
    (0x1FU << k_v2_cr1_deat_shift) | (0x1FU << k_v2_cr1_dedt_shift);
constexpr std::uint32_t k_v2_cr3_dem = 1U << 14U;
constexpr std::uint32_t k_v2_cr3_dep = 1U << 15U;
constexpr std::uint8_t k_v2_de_time_max = 31U;
} // namespace

std::int32_t stm32_uart::wait_tx_complete_v2(std::uintptr_t base, std::uint64_t timeout_us,
                                             std::uint32_t max_polls) noexcept
{
    // RM0385 §34.5.2: disable the USART only after TC = 1, or the frame in the shift register
    // is corrupted. A disabled transmitter has nothing in flight.
    const std::uint32_t cr1 = m_env->bus->read32(base, k_v2_cr1);
    if ((cr1 & (k_v2_cr1_ue | k_v2_cr1_te)) != (k_v2_cr1_ue | k_v2_cr1_te))
    {
        return hal::error::k_ok;
    }
    return core::wait_register_bits(*m_env->bus, base, k_v2_isr, k_v2_isr_tc, k_v2_isr_tc,
                                    *m_env->clock, timeout_us, max_polls);
}

std::int32_t stm32_uart::configure_rs485(hal::uart_id id, const stm32_uart_rs485_config& config,
                                         std::uint64_t timeout_us, std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    if (m_desc->ip_version != stm32_uart_ip::v2_h7)
    {
        return hal::error::k_no_sys;
    }
    const std::int32_t idx = port_index(id);
    if (idx < 0 || !m_ports[static_cast<std::size_t>(idx)].initialized ||
        config.assertion_time > k_v2_de_time_max || config.deassertion_time > k_v2_de_time_max)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->ports[static_cast<std::size_t>(idx)].base;
    m_env->bus->clear_bus_fault();
    const std::int32_t tc_rc = wait_tx_complete_v2(base, timeout_us, max_polls);
    if (tc_rc != hal::error::k_ok)
    {
        return tc_rc;
    }
    // RM0385 §34.8.1 / §34.8.3: DEAT, DEDT, DEM and DEP can be written only while UE = 0.
    const std::uint32_t cr1 = m_env->bus->read32(base, k_v2_cr1);
    const std::uint32_t times =
        (static_cast<std::uint32_t>(config.assertion_time) << k_v2_cr1_deat_shift) |
        (static_cast<std::uint32_t>(config.deassertion_time) << k_v2_cr1_dedt_shift);
    const std::uint32_t cr1_off = (cr1 & ~(k_v2_cr1_ue | k_v2_cr1_de_times_mask)) | times;
    m_env->bus->write32(base, k_v2_cr1, cr1 & ~k_v2_cr1_ue);
    m_env->bus->write32(base, k_v2_cr1, cr1_off);
    const std::uint32_t cr3 = m_env->bus->read32(base, k_v2_cr3) & ~(k_v2_cr3_dem | k_v2_cr3_dep);
    m_env->bus->write32(base, k_v2_cr3,
                        cr3 | k_v2_cr3_dem | (config.active_low ? k_v2_cr3_dep : 0U));
    m_env->bus->write32(base, k_v2_cr1, cr1_off | k_v2_cr1_ue);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_uart::disable_rs485(hal::uart_id id, std::uint64_t timeout_us,
                                       std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    if (m_desc->ip_version != stm32_uart_ip::v2_h7)
    {
        return hal::error::k_no_sys;
    }
    const std::int32_t idx = port_index(id);
    if (idx < 0 || !m_ports[static_cast<std::size_t>(idx)].initialized)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->ports[static_cast<std::size_t>(idx)].base;
    m_env->bus->clear_bus_fault();
    const std::int32_t tc_rc = wait_tx_complete_v2(base, timeout_us, max_polls);
    if (tc_rc != hal::error::k_ok)
    {
        return tc_rc;
    }
    const std::uint32_t cr1 = m_env->bus->read32(base, k_v2_cr1);
    const std::uint32_t cr1_off = cr1 & ~(k_v2_cr1_ue | k_v2_cr1_de_times_mask);
    m_env->bus->write32(base, k_v2_cr1, cr1 & ~k_v2_cr1_ue);
    m_env->bus->write32(base, k_v2_cr1, cr1_off);
    m_env->bus->clear_bits32(base, k_v2_cr3, k_v2_cr3_dem | k_v2_cr3_dep);
    m_env->bus->write32(base, k_v2_cr1, cr1_off | k_v2_cr1_ue);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_uart::deinit(hal::uart_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return hal::error::k_invalid;
    }

    const auto slot = static_cast<std::size_t>(idx_s);
    if (m_ownership != nullptr && m_ownership->verify_owner(slot, m_owner_id) != hal::error::k_ok)
    {
        return hal::error::k_perm;
    }

    [[maybe_unused]] const std::int32_t dis_rc = rx_interrupt_disable(id);
    const std::uintptr_t base = m_desc->ports[slot].base;
    if (m_desc->ip_version == stm32_uart_ip::v2_h7)
    {
        m_env->bus->clear_bits32(base, k_v2_cr1, k_v2_cr1_ue);
    }
    else
    {
        m_env->bus->clear_bits32(base, k_v1_cr1, k_v1_cr1_ue);
    }

    m_ports[slot].initialized = false;
    m_ports[slot].rx_ring.reset();
    if (m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(slot, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_uart::put_char_short_lock(std::uint8_t idx, char c, std::uint64_t timeout_us,
                                             std::uint32_t max_polls) noexcept
{
    const std::uintptr_t base = m_desc->ports[idx].base;
    const bool is_v2 = (m_desc->ip_version == stm32_uart_ip::v2_h7);
    const std::uint32_t status_reg = is_v2 ? k_v2_isr : k_v1_sr;
    const std::uint32_t txe_bit = is_v2 ? k_v2_isr_txe : k_v1_sr_txe;
    const std::uint32_t data_reg = is_v2 ? k_v2_tdr : k_v1_dr;

    // Waiting for TXE takes up to one character time (~87 us at 115200 baud), so it runs with
    // interrupts enabled. Only the recheck and the store are masked: an IRQ that prints between
    // the wait and the lock may take TXE, and the recheck then sends this character round again.
    const std::uint64_t start = m_env->clock->now_us();
    for (std::uint32_t attempt = 0U; attempt < max_polls; ++attempt)
    {
        const std::int32_t rc = core::wait_register_bits(
            *m_env->bus, base, status_reg, txe_bit, txe_bit, *m_env->clock, timeout_us, max_polls);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
        {
            const core::irq_lock_guard lock(*m_env->irq_guard);
            if ((m_env->bus->read32(base, status_reg) & txe_bit) != 0U) [[likely]]
            {
                m_env->bus->write32(base, data_reg, static_cast<std::uint8_t>(c));
                return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
            }
        }
        if (timeout_us > 0U && (m_env->clock->now_us() - start) >= timeout_us)
        {
            break;
        }
    }
    return hal::error::k_timed_out;
}

std::int32_t stm32_uart::put_char(hal::uart_id id, char c, std::uint64_t timeout_us,
                                  std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return hal::error::k_invalid;
    }
    return put_char_short_lock(static_cast<std::uint8_t>(idx_s), c, timeout_us, max_polls);
}

std::int32_t stm32_uart::write(hal::uart_id id, const char* data, std::size_t length,
                               std::uint64_t timeout_us, std::uint32_t max_polls) noexcept
{
    if (length == 0U)
    {
        return hal::error::k_ok;
    }
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || data == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return hal::error::k_invalid;
    }
    const auto idx = static_cast<std::uint8_t>(idx_s);
    for (std::size_t i = 0U; i < length; ++i)
    {
        const std::int32_t rc = put_char_short_lock(idx, data[i], timeout_us, max_polls);
        if (rc != hal::error::k_ok)
        {
            return rc;
        }
    }
    return hal::error::k_ok;
}

std::int32_t stm32_uart::write_string(hal::uart_id id, const char* str, std::uint64_t timeout_us,
                                      std::uint32_t max_polls) noexcept
{
    if (str == nullptr)
    {
        return hal::error::k_invalid;
    }
    return write(id, str, std::strlen(str), timeout_us, max_polls);
}

std::int32_t stm32_uart::get_char(hal::uart_id id, char& out, std::uint64_t timeout_us,
                                  std::uint32_t max_polls) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return hal::error::k_invalid;
    }
    const auto slot = static_cast<std::size_t>(idx_s);
    port_state& st = m_ports[slot];

    if (st.irq_enabled)
    {
        std::uint8_t b = 0U;
        const std::uint64_t start = m_env->clock->now_us();
        for (std::uint32_t i = 0U; i < max_polls; ++i)
        {
            if (st.rx_ring.try_pop(b))
            {
                out = static_cast<char>(b);
                return hal::error::k_ok;
            }
            if (timeout_us > 0U && (m_env->clock->now_us() - start) >= timeout_us)
            {
                return hal::error::k_timed_out;
            }
        }
        return hal::error::k_timed_out;
    }

    const std::uintptr_t base = m_desc->ports[slot].base;
    const bool is_v2 = (m_desc->ip_version == stm32_uart_ip::v2_h7);
    const std::uint32_t status_reg = is_v2 ? k_v2_isr : k_v1_sr;
    const std::uint32_t rxne_bit = is_v2 ? k_v2_isr_rxne : k_v1_sr_rxne;
    const std::uint32_t data_reg = is_v2 ? k_v2_rdr : k_v1_dr;

    const std::int32_t rc = core::wait_register_bits(
        *m_env->bus, base, status_reg, rxne_bit, rxne_bit, *m_env->clock, timeout_us, max_polls);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }

    out = static_cast<char>(m_env->bus->read32(base, data_reg) & 0xFFU);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

bool stm32_uart::try_get_char(hal::uart_id id, char* out) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || out == nullptr)
    {
        return false;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return false;
    }
    const auto slot = static_cast<std::size_t>(idx_s);
    port_state& st = m_ports[slot];

    if (st.irq_enabled)
    {
        std::uint8_t b = 0U;
        if (!st.rx_ring.try_pop(b))
        {
            return false;
        }
        *out = static_cast<char>(b);
        return true;
    }

    const std::uintptr_t base = m_desc->ports[slot].base;
    const bool is_v2 = (m_desc->ip_version == stm32_uart_ip::v2_h7);
    const std::uint32_t status_reg = is_v2 ? k_v2_isr : k_v1_sr;
    const std::uint32_t rxne_bit = is_v2 ? k_v2_isr_rxne : k_v1_sr_rxne;
    const std::uint32_t data_reg = is_v2 ? k_v2_rdr : k_v1_dr;

    if ((m_env->bus->read32(base, status_reg) & rxne_bit) == 0U)
    {
        return false;
    }
    *out = static_cast<char>(m_env->bus->read32(base, data_reg) & 0xFFU);
    return !m_env->bus->had_bus_fault();
}

std::int32_t stm32_uart::rx_interrupt_enable(hal::uart_id id, hal::uart_rx_notify_fn notify_fn,
                                             void* arg) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return hal::error::k_invalid;
    }
    const auto slot = static_cast<std::size_t>(idx_s);

    const core::irq_lock_guard lock(*m_env->irq_guard);
    port_state& st = m_ports[slot];
    st.rx_ring.reset();
    st.notify_fn = notify_fn;
    st.notify_arg = arg;
    st.irq_enabled = true;

    const std::uintptr_t base = m_desc->ports[slot].base;
    const bool is_v2 = (m_desc->ip_version == stm32_uart_ip::v2_h7);
    if (is_v2)
    {
        m_env->bus->set_bits32(base, k_v2_cr1, k_v2_cr1_rxneie);
    }
    else
    {
        m_env->bus->set_bits32(base, k_v1_cr1, k_v1_cr1_rxneie);
    }
    m_env->irqs->enable_line(m_desc->ports[slot].irqn, k_uart_nvic_priority);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_uart::rx_interrupt_disable(hal::uart_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return hal::error::k_invalid;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return hal::error::k_invalid;
    }
    const auto slot = static_cast<std::size_t>(idx_s);

    const core::irq_lock_guard lock(*m_env->irq_guard);
    const std::uintptr_t base = m_desc->ports[slot].base;
    if (m_desc->ip_version == stm32_uart_ip::v2_h7)
    {
        m_env->bus->clear_bits32(base, k_v2_cr1, k_v2_cr1_rxneie);
    }
    else
    {
        m_env->bus->clear_bits32(base, k_v1_cr1, k_v1_cr1_rxneie);
    }
    m_env->irqs->disable_line(m_desc->ports[slot].irqn);
    m_ports[slot].irq_enabled = false;
    m_ports[slot].notify_fn = nullptr;
    m_ports[slot].notify_arg = nullptr;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::uint8_t stm32_uart::rx_buffer_count(hal::uart_id id) const noexcept
{
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return 0U;
    }
    return static_cast<std::uint8_t>(m_ports[static_cast<std::size_t>(idx_s)].rx_ring.size());
}

std::uint32_t stm32_uart::rx_dropped_count(hal::uart_id id) const noexcept
{
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return 0U;
    }
    return m_ports[static_cast<std::size_t>(idx_s)].rx_ring.dropped_count();
}

std::uint32_t stm32_uart::rx_overrun_count(hal::uart_id id) const noexcept
{
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return 0U;
    }
    return m_ports[static_cast<std::size_t>(idx_s)].overrun_count;
}

void stm32_uart::handle_rx_irq(hal::uart_id id) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete())
    {
        return;
    }
    const std::int32_t idx_s = port_index(id);
    if (idx_s < 0)
    {
        return;
    }
    const auto slot = static_cast<std::size_t>(idx_s);
    const std::uintptr_t base = m_desc->ports[slot].base;
    const bool is_v2 = (m_desc->ip_version == stm32_uart_ip::v2_h7);

    const std::uint32_t status = m_env->bus->read32(base, is_v2 ? k_v2_isr : k_v1_sr);
    const std::uint8_t data =
        static_cast<std::uint8_t>(m_env->bus->read32(base, is_v2 ? k_v2_rdr : k_v1_dr) & 0xFFU);

    port_state& st = m_ports[slot];
    const std::uint32_t ore_bit = is_v2 ? k_v2_isr_ore : k_v1_sr_ore;
    if ((status & ore_bit) != 0U)
    {
        ++st.overrun_count;
        if (is_v2)
        {
            m_env->bus->write32(base, k_v2_icr, k_v2_isr_ore);
        }
    }

    const std::uint32_t rxne_bit = is_v2 ? k_v2_isr_rxne : k_v1_sr_rxne;
    if ((status & rxne_bit) == 0U)
    {
        return;
    }

    const bool pushed = st.rx_ring.try_push(data);
    if (pushed && st.notify_fn != nullptr)
    {
        st.notify_fn(st.notify_arg);
    }
}

} // namespace hephaestus::drivers
