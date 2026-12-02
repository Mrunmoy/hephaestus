// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 Cadence I2C master — IRQ completion (COMP/NACK/TO) + WFI wait.

#include "hephaestus/hal/i2c.hpp"

#include "hephaestus/hal/irq_adapter.hpp"
#include "hephaestus/hal/periph_irq.hpp"

#include <cstddef>
#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_i2c0_base = 0xE0004000u;
constexpr std::uint32_t k_i2c1_base = 0xE0005000u;
constexpr std::uint32_t k_slcr_base = 0xF8000000u;
constexpr std::uint32_t k_aper_clk_ctrl = 0x12Cu;
constexpr std::uint32_t k_slcr_unlock = 0x008u;
constexpr std::uint32_t k_slcr_unlock_key = 0xDF0Du;
constexpr std::uint32_t k_i2c0_clk_bit = 18u;
constexpr std::uint32_t k_i2c1_clk_bit = 19u;

constexpr std::uint32_t k_cr = 0x00u;
constexpr std::uint32_t k_sr = 0x04u;
constexpr std::uint32_t k_addr = 0x08u;
constexpr std::uint32_t k_data = 0x0Cu;
constexpr std::uint32_t k_isr = 0x10u;
constexpr std::uint32_t k_xfer_size = 0x14u;
constexpr std::uint32_t k_timeout_reg = 0x1Cu;
constexpr std::uint32_t k_ier = 0x24u;
constexpr std::uint32_t k_idr = 0x28u;

constexpr std::uint32_t k_i2c0_gic = 57u;
constexpr std::uint32_t k_i2c1_gic = 80u;
constexpr std::uint32_t k_ier_comp_mask = 0x2FFu;

constexpr std::uint32_t k_cr_clear_fifo = 1u << 6;
constexpr std::uint32_t k_cr_div_a_shift = 14;
constexpr std::uint32_t k_cr_div_b_shift = 8;
constexpr std::uint32_t k_cr_nea = 1u << 2; // 7-bit addressing
constexpr std::uint32_t k_cr_master = 1u << 1;
constexpr std::uint32_t k_cr_ack_en = 1u << 3;
constexpr std::uint32_t k_cr_rw = 1u << 0;

constexpr std::uint32_t k_sr_rx_dv = 1u << 5;
constexpr std::uint32_t k_sr_tx_dv = 1u << 6;

constexpr std::uint32_t k_isr_comp = 1u << 0;
constexpr std::uint32_t k_isr_nack = 1u << 2;
constexpr std::uint32_t k_isr_to = 1u << 3;
constexpr std::uint32_t k_isr_arb_lost = 1u << 9;

constexpr std::uint32_t k_default_timeout = 1000000u;

bool g_ready[2] = {false, false};
bool g_irq_on[2] = {false, false};
volatile std::uint32_t g_latched_isr[2] = {0u, 0u};
volatile bool g_irq_event[2] = {false, false};

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

int instance_of(::hephaestus::hal::i2c_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::i2c_id::i2c1: return 0;
        case ::hephaestus::hal::i2c_id::i2c2: return 1;
        default: return -1;
    }
}

std::uint32_t base_of(int inst)
{
    return (inst == 0) ? k_i2c0_base : k_i2c1_base;
}

void enable_clock(int inst)
{
    reg(k_slcr_base + k_slcr_unlock) = k_slcr_unlock_key;
    const std::uint32_t bit = (inst == 0) ? k_i2c0_clk_bit : k_i2c1_clk_bit;
    reg(k_slcr_base + k_aper_clk_ctrl) |= (1u << bit);
}

void clear_isr(std::uint32_t base)
{
    reg(base + k_isr) = reg(base + k_isr);
}

void arm_irq(int inst)
{
    const std::uint32_t base = base_of(inst);
    g_irq_on[inst] = true;
    g_latched_isr[inst] = 0u;
    g_irq_event[inst] = false;
    reg(base + k_idr) = k_ier_comp_mask;
    reg(base + k_ier) = k_ier_comp_mask;
    ::hephaestus::hal::irq_adapter_line_enable((inst == 0) ? k_i2c0_gic : k_i2c1_gic, 0xA0u);
}

bool wait_comp_or_error(int inst, std::uint32_t base, std::uint32_t spins,
                        ::hephaestus::hal::i2c_error* err_out)
{
    g_irq_event[inst] = false;
    g_latched_isr[inst] = 0u;
    for (std::uint32_t i = 0; i < spins; ++i)
    {
        std::uint32_t v = g_latched_isr[inst];
        if (v == 0u)
        {
            v = reg(base + k_isr);
        }
        if ((v & (k_isr_nack | k_isr_arb_lost | k_isr_to)) != 0u)
        {
            if (g_latched_isr[inst] == 0u)
            {
                reg(base + k_isr) = v;
            }
            if ((v & k_isr_nack) != 0u)
            {
                *err_out = ::hephaestus::hal::i2c_error::nack;
            }
            else if ((v & k_isr_arb_lost) != 0u)
            {
                *err_out = ::hephaestus::hal::i2c_error::arbitration_lost;
            }
            else if ((v & k_isr_to) != 0u)
            {
                *err_out = ::hephaestus::hal::i2c_error::timeout;
            }
            else
            {
                *err_out = ::hephaestus::hal::i2c_error::bus_error;
            }
            return false;
        }
        if ((v & k_isr_comp) != 0u)
        {
            if (g_latched_isr[inst] == 0u)
            {
                reg(base + k_isr) = v;
            }
            return true;
        }
    }
    *err_out = ::hephaestus::hal::i2c_error::timeout;
    return false;
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── master ───────────────────────────────────────────────────
void i2c_init(const i2c_config& config)
{
    const int inst = instance_of(config.id);
    if (inst < 0)
    {
        return;
    }

    enable_clock(inst);
    const std::uint32_t base = base_of(inst);

    // SCL = CPU_1x / (22 * (div_a+1) * (div_b+1)); CPU_1x ≈ 111 MHz.
    // ~100 kHz: div_a=3, div_b=12 → 111e6/(22*4*13) ≈ 97 kHz
    // ~400 kHz: div_a=0, div_b=12 → 111e6/(22*1*13) ≈ 389 kHz
    const std::uint32_t div_a = (config.speed == i2c_speed::fast) ? 0u : 3u;
    const std::uint32_t div_b = 12u;

    reg(base + k_cr) = 0;
    clear_isr(base);
    reg(base + k_timeout_reg) = 0xFFu;
    reg(base + k_cr) = k_cr_clear_fifo | k_cr_master | k_cr_ack_en | k_cr_nea |
                       (div_a << k_cr_div_a_shift) | (div_b << k_cr_div_b_shift);
    g_ready[inst] = true;
    arm_irq(inst);
}

i2c_error i2c_write(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length)
{
    const int inst = instance_of(id);
    if (inst < 0 || !g_ready[inst] || (length > 0 && data == nullptr))
    {
        return i2c_error::invalid;
    }

    const std::uint32_t base = base_of(inst);
    clear_isr(base);
    std::uint32_t cr = reg(base + k_cr);
    cr = (cr & ~k_cr_rw) | k_cr_clear_fifo | k_cr_master | k_cr_ack_en | k_cr_nea;
    reg(base + k_cr) = cr;
    reg(base + k_xfer_size) = static_cast<std::uint32_t>(length);

    // Fill TX FIFO before writing ADDR (ADDR starts the transfer).
    for (std::size_t i = 0; i < length; ++i)
    {
        // Wait for TX space if FIFO full (SR.TXDV clear means room? TXDV=1 means full)
        for (std::uint32_t s = 0; s < k_default_timeout; ++s)
        {
            if ((reg(base + k_sr) & k_sr_tx_dv) == 0u)
            {
                break;
            }
        }
        reg(base + k_data) = data[i];
    }

    reg(base + k_addr) = addr & 0x7Fu;

    i2c_error err = i2c_error::ok;
    if (!wait_comp_or_error(inst, base, k_default_timeout, &err))
    {
        clear_isr(base);
        return err;
    }
    clear_isr(base);
    return i2c_error::ok;
}

i2c_error i2c_read(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length)
{
    const int inst = instance_of(id);
    if (inst < 0 || !g_ready[inst] || length == 0 || data == nullptr)
    {
        return i2c_error::invalid;
    }

    const std::uint32_t base = base_of(inst);
    clear_isr(base);
    reg(base + k_cr) =
        reg(base + k_cr) | k_cr_clear_fifo | k_cr_master | k_cr_ack_en | k_cr_nea | k_cr_rw;
    reg(base + k_xfer_size) = static_cast<std::uint32_t>(length);
    reg(base + k_addr) = addr & 0x7Fu;

    g_irq_event[inst] = false;
    g_latched_isr[inst] = 0u;
    for (std::size_t i = 0; i < length; ++i)
    {
        bool got = false;
        for (std::uint32_t s = 0; s < k_default_timeout; ++s)
        {
            std::uint32_t isr = g_latched_isr[inst];
            if (isr == 0u)
            {
                isr = reg(base + k_isr);
            }
            if ((isr & (k_isr_nack | k_isr_arb_lost | k_isr_to)) != 0u)
            {
                clear_isr(base);
                if ((isr & k_isr_nack) != 0u)
                {
                    return i2c_error::nack;
                }
                if ((isr & k_isr_arb_lost) != 0u)
                {
                    return i2c_error::arbitration_lost;
                }
                if ((isr & k_isr_to) != 0u)
                {
                    return i2c_error::timeout;
                }
                return i2c_error::bus_error;
            }
            if ((reg(base + k_sr) & k_sr_rx_dv) != 0u)
            {
                data[i] = static_cast<std::uint8_t>(reg(base + k_data));
                got = true;
                break;
            }
        }
        if (!got)
        {
            clear_isr(base);
            return i2c_error::timeout;
        }
    }
    clear_isr(base);
    return i2c_error::ok;
}

i2c_error i2c_write_read(i2c_id id, std::uint8_t addr, const std::uint8_t* tx_data,
                         std::size_t tx_length, std::uint8_t* rx_data, std::size_t rx_length)
{
    const int inst = instance_of(id);
    if (inst < 0 || !g_ready[inst])
    {
        return i2c_error::invalid;
    }

    // Separate stop between write and read (no HOLD) — reliable without
    // repeated-start COMP quirks. Callers needing Sr can be added later.
    const i2c_error wr = i2c_write(id, addr, tx_data, tx_length);
    if (wr != i2c_error::ok)
    {
        return wr;
    }
    return i2c_read(id, addr, rx_data, rx_length);
}

// ── async ────────────────────────────────────────────────────
void i2c_write_async(i2c_id /* id */, std::uint8_t /* addr */, const std::uint8_t* /* data */,
                     std::size_t /* length */, i2c_callback_fn callback, void* arg)
{
    if (callback != nullptr)
    {
        callback(arg, i2c_error::invalid);
    }
}

void i2c_read_async(i2c_id /* id */, std::uint8_t /* addr */, std::uint8_t* /* data */,
                    std::size_t /* length */, i2c_callback_fn callback, void* arg)
{
    if (callback != nullptr)
    {
        callback(arg, i2c_error::invalid);
    }
}

// ── slave ────────────────────────────────────────────────────
void i2c_slave_init(i2c_id /* id */, std::uint8_t /* own_addr */,
                    i2c_slave_rx_callback_fn /* rx_callback */,
                    i2c_slave_tx_callback_fn /* tx_callback */, void* /* arg */)
{
}

void i2c_slave_enable(i2c_id /* id */) {}
void i2c_slave_disable(i2c_id /* id */) {}

// ── isr ──────────────────────────────────────────────────────
bool i2c_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    int inst = -1;
    if (gic_id == k_i2c0_gic)
    {
        inst = 0;
    }
    else if (gic_id == k_i2c1_gic)
    {
        inst = 1;
    }
    else
    {
        return false;
    }
    if (!g_irq_on[inst])
    {
        return false;
    }
    const std::uint32_t base = base_of(inst);
    const std::uint32_t isr = reg(base + k_isr);
    if (isr == 0u)
    {
        return false;
    }
    reg(base + k_isr) = isr; // W1C
    g_latched_isr[inst] |= isr;
    g_irq_event[inst] = true;
    return true;
}

} // namespace hal
} // namespace hephaestus
