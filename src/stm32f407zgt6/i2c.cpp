// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F2/F4 I2C driver
//
// I2C1: 0x40005400, I2C2: 0x40005800, I2C3: 0x40005C00 (all APB1)
// Registers: CR1(0x00), CR2(0x04), OAR1(0x08), OAR2(0x0C), DR(0x10),
//            SR1(0x14), SR2(0x18), CCR(0x1C), TRISE(0x20)

#include "hephaestus/hal/i2c.hpp"

#include "hephaestus/hal/platform_clock.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_i2c1_base = 0x40005400;
constexpr std::uint32_t k_i2c2_base = 0x40005800;
constexpr std::uint32_t k_i2c3_base = 0x40005C00;
constexpr std::uint32_t k_i2c_count = 3;

// Register offsets
constexpr std::uint32_t k_cr1 = 0x00;
constexpr std::uint32_t k_cr2 = 0x04;
constexpr std::uint32_t k_oar1 = 0x08;
constexpr std::uint32_t k_dr = 0x10;
constexpr std::uint32_t k_sr1 = 0x14;
constexpr std::uint32_t k_sr2 = 0x18;
constexpr std::uint32_t k_ccr = 0x1C;
constexpr std::uint32_t k_trise = 0x20;

// CR1 bits
constexpr std::uint32_t k_cr1_pe = 0;
constexpr std::uint32_t k_cr1_start = 8;
constexpr std::uint32_t k_cr1_stop = 9;
constexpr std::uint32_t k_cr1_ack = 10;
constexpr std::uint32_t k_cr1_swrst = 15;

// CR2 bits
constexpr std::uint32_t k_cr2_iterren = 8;
constexpr std::uint32_t k_cr2_itevten = 9;
constexpr std::uint32_t k_cr2_itbufen = 10;

// SR1 bits
constexpr std::uint32_t k_sr1_sb = 0;
constexpr std::uint32_t k_sr1_addr = 1;
constexpr std::uint32_t k_sr1_btf = 2;
constexpr std::uint32_t k_sr1_stopf = 4;
constexpr std::uint32_t k_sr1_rxne = 6;
constexpr std::uint32_t k_sr1_txe = 7;
constexpr std::uint32_t k_sr1_berr = 8;
constexpr std::uint32_t k_sr1_arlo = 9;
constexpr std::uint32_t k_sr1_af = 10;

// SR2 bits
constexpr std::uint32_t k_sr2_tra = 2;

// CCR bits
constexpr std::uint32_t k_ccr_fs = 15;

// Timeout counter for busy-waits (arbitrary large value)
constexpr std::uint32_t k_timeout = 100000;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

// Read a volatile register and discard the value (used to clear flags)
void read_discard(std::uint32_t addr)
{
    [[maybe_unused]] volatile std::uint32_t tmp = reg(addr);
}

std::uint32_t i2c_base(::hephaestus::hal::i2c_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::i2c_id::i2c1: return k_i2c1_base;
        case ::hephaestus::hal::i2c_id::i2c2: return k_i2c2_base;
        case ::hephaestus::hal::i2c_id::i2c3: return k_i2c3_base;
        default: return k_i2c1_base;
    }
}

bool is_valid_i2c_id(::hephaestus::hal::i2c_id id)
{
    return static_cast<std::uint8_t>(id) < k_i2c_count;
}

::hephaestus::hal::i2c_error check_errors(std::uint32_t base)
{
    std::uint32_t sr1 = reg(base + k_sr1);

    if (sr1 & (1U << k_sr1_af))
    {
        // Clear NACK flag
        reg(base + k_sr1) = ~(1U << k_sr1_af);
        reg(base + k_cr1) |= (1U << k_cr1_stop);
        return ::hephaestus::hal::i2c_error::nack;
    }
    if (sr1 & (1U << k_sr1_berr))
    {
        reg(base + k_sr1) = ~(1U << k_sr1_berr);
        reg(base + k_cr1) |= (1U << k_cr1_stop);
        return ::hephaestus::hal::i2c_error::bus_error;
    }
    if (sr1 & (1U << k_sr1_arlo))
    {
        reg(base + k_sr1) = ~(1U << k_sr1_arlo);
        return ::hephaestus::hal::i2c_error::arbitration_lost;
    }
    return ::hephaestus::hal::i2c_error::ok;
}

bool wait_flag(std::uint32_t base, std::uint32_t reg_off, std::uint32_t bit)
{
    for (std::uint32_t i = 0; i < k_timeout; ++i)
    {
        if (reg(base + reg_off) & (1U << bit))
        {
            return true;
        }
    }
    return false;
}

struct i2c_async_state
{
    const std::uint8_t* tx_buf = nullptr;
    std::uint8_t* rx_buf = nullptr;
    std::size_t length = 0;
    std::size_t index = 0;
    std::uint8_t addr = 0;
    bool is_read = false;
    bool active = false;
    ::hephaestus::hal::i2c_callback_fn callback = nullptr;
    void* arg = nullptr;
};

i2c_async_state s_i2c_state[3];

// --- Slave mode state ---

constexpr std::size_t k_slave_buffer_size = 256;

struct i2c_slave_state
{
    ::hephaestus::hal::i2c_slave_rx_callback_fn rx_callback = nullptr;
    ::hephaestus::hal::i2c_slave_tx_callback_fn tx_callback = nullptr;
    void* arg = nullptr;
    std::uint8_t own_addr = 0;
    bool active = false;

    std::uint8_t rx_buf[k_slave_buffer_size];
    std::size_t rx_index = 0;

    std::uint8_t tx_buf[k_slave_buffer_size];
    std::size_t tx_length = 0;
    std::size_t tx_index = 0;

    bool is_tx = false;
};

i2c_slave_state s_i2c_slave_state[3];

// NVIC register base
constexpr std::uint32_t k_nvic_iser_base = 0xE000E100;
constexpr std::uint32_t k_nvic_icer_base = 0xE000E180;
constexpr std::uint32_t k_nvic_ipr_base = 0xE000E400;

void nvic_enable_irq(std::uint32_t irqn)
{
    reg(k_nvic_iser_base + (irqn / 32) * 4) = (1U << (irqn % 32));
}

void nvic_disable_irq(std::uint32_t irqn)
{
    reg(k_nvic_icer_base + (irqn / 32) * 4) = (1U << (irqn % 32));
}

void nvic_set_priority(std::uint32_t irqn, std::uint8_t priority)
{
    volatile std::uint8_t* ipr = reinterpret_cast<volatile std::uint8_t*>(k_nvic_ipr_base);
    ipr[irqn] = priority;
}

// I2C IRQ numbers (STM32F2/F4)
constexpr std::uint32_t k_i2c_ev_irq[] = {31, 33, 72}; // I2C1_EV, I2C2_EV, I2C3_EV
constexpr std::uint32_t k_i2c_er_irq[] = {32, 34, 73}; // I2C1_ER, I2C2_ER, I2C3_ER

void handle_i2c_slave_event_irq(std::uint8_t idx)
{
    i2c_slave_state& sl = s_i2c_slave_state[idx];
    std::uint32_t base = i2c_base(static_cast<::hephaestus::hal::i2c_id>(idx));
    std::uint32_t sr1 = reg(base + k_sr1);

    // ADDR matched
    if (sr1 & (1U << k_sr1_addr))
    {
        // Clear ADDR by reading SR1 + SR2
        read_discard(base + k_sr1);
        std::uint32_t sr2 = reg(base + k_sr2);

        if (sr2 & (1U << k_sr2_tra))
        {
            // Master read (slave transmitting): call tx_callback to fill buffer
            sl.is_tx = true;
            sl.tx_length = 0;
            sl.tx_index = 0;
            if (sl.tx_callback)
            {
                sl.tx_callback(sl.arg, sl.tx_buf, &sl.tx_length, k_slave_buffer_size);
            }
        }
        else
        {
            // Master write (slave receiving): prepare RX buffer
            sl.is_tx = false;
            sl.rx_index = 0;
        }
        return;
    }

    // RXNE (slave receiving)
    if (!sl.is_tx && (sr1 & (1U << k_sr1_rxne)))
    {
        std::uint8_t byte = static_cast<std::uint8_t>(reg(base + k_dr));
        if (sl.rx_index < k_slave_buffer_size)
        {
            sl.rx_buf[sl.rx_index++] = byte;
        }
        return;
    }

    // TXE (slave transmitting)
    if (sl.is_tx && (sr1 & (1U << k_sr1_txe)))
    {
        if (sl.tx_index < sl.tx_length)
        {
            reg(base + k_dr) = sl.tx_buf[sl.tx_index++];
        }
        else
        {
            reg(base + k_dr) = 0xFF;
        }
        return;
    }

    // STOPF (end of master write)
    if (sr1 & (1U << k_sr1_stopf))
    {
        // Clear STOPF: read SR1 (already done), write CR1 with PE=1
        reg(base + k_cr1) |= (1U << k_cr1_pe);

        if (!sl.is_tx && sl.rx_callback)
        {
            sl.rx_callback(sl.arg, sl.rx_buf, sl.rx_index);
        }
        sl.rx_index = 0;
    }
}

void handle_i2c_event_irq(std::uint8_t idx)
{
    // Master async path
    i2c_async_state& st = s_i2c_state[idx];
    if (st.active)
    {
        std::uint32_t base = i2c_base(static_cast<::hephaestus::hal::i2c_id>(idx));
        std::uint32_t sr1 = reg(base + k_sr1);

        // START sent
        if (sr1 & (1U << k_sr1_sb))
        {
            if (st.is_read)
            {
                reg(base + k_dr) = (st.addr << 1) | 1;
            }
            else
            {
                reg(base + k_dr) = (st.addr << 1) | 0;
            }
            return;
        }

        // ADDR matched
        if (sr1 & (1U << k_sr1_addr))
        {
            // Clear ADDR by reading SR1 + SR2
            read_discard(base + k_sr1);
            read_discard(base + k_sr2);

            if (st.is_read && st.length == 1)
            {
                // Single-byte read: disable ACK before clearing ADDR
                reg(base + k_cr1) &= ~(1U << k_cr1_ack);
                reg(base + k_cr1) |= (1U << k_cr1_stop);
            }
            return;
        }

        // TX empty (write mode)
        if (!st.is_read && (sr1 & (1U << k_sr1_txe)))
        {
            if (st.index < st.length)
            {
                reg(base + k_dr) = st.tx_buf[st.index++];
            }
            else
            {
                // All bytes sent, send STOP
                reg(base + k_cr1) |= (1U << k_cr1_stop);
                reg(base + k_cr2) &= ~((1U << k_cr2_itevten) | (1U << k_cr2_itbufen));
                st.active = false;
                if (st.callback)
                {
                    st.callback(st.arg, ::hephaestus::hal::i2c_error::ok);
                }
            }
            return;
        }

        // RX not empty (read mode)
        if (st.is_read && (sr1 & (1U << k_sr1_rxne)))
        {
            st.rx_buf[st.index++] = static_cast<std::uint8_t>(reg(base + k_dr));

            if (st.index >= st.length)
            {
                reg(base + k_cr2) &= ~((1U << k_cr2_itevten) | (1U << k_cr2_itbufen));
                st.active = false;
                if (st.callback)
                {
                    st.callback(st.arg, ::hephaestus::hal::i2c_error::ok);
                }
            }
            else if (st.index == st.length - 1)
            {
                // Next byte is last: disable ACK, send STOP
                reg(base + k_cr1) &= ~(1U << k_cr1_ack);
                reg(base + k_cr1) |= (1U << k_cr1_stop);
            }
        }
        return;
    }

    // Slave path
    i2c_slave_state& sl = s_i2c_slave_state[idx];
    if (sl.active)
    {
        handle_i2c_slave_event_irq(idx);
    }
}

void handle_i2c_error_irq(std::uint8_t idx)
{
    std::uint32_t base = i2c_base(static_cast<::hephaestus::hal::i2c_id>(idx));

    // Slave mode: AF (acknowledge failure) is normal at end of master read.
    // Master sends NACK on last byte to signal end-of-read.
    i2c_slave_state& sl = s_i2c_slave_state[idx];
    if (sl.active)
    {
        std::uint32_t sr1 = reg(base + k_sr1);
        if (sr1 & (1U << k_sr1_af))
        {
            // Clear AF flag
            reg(base + k_sr1) = ~(1U << k_sr1_af);
            sl.tx_index = 0;
            sl.tx_length = 0;
            return;
        }
    }

    // Master async path
    i2c_async_state& st = s_i2c_state[idx];
    if (!st.active)
    {
        return;
    }

    ::hephaestus::hal::i2c_error err = check_errors(base);

    if (err != ::hephaestus::hal::i2c_error::ok)
    {
        reg(base + k_cr2) &=
            ~((1U << k_cr2_itevten) | (1U << k_cr2_itbufen) | (1U << k_cr2_iterren));
        st.active = false;
        if (st.callback)
        {
            st.callback(st.arg, err);
        }
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── master ───────────────────────────────────────────────────
void i2c_init(const i2c_config& config)
{
    if (!is_valid_i2c_id(config.id))
    {
        return;
    }

    std::uint32_t base = i2c_base(config.id);
    std::uint32_t apb1_mhz = g_apb1_clock / 1000000;

    // Software reset
    reg(base + k_cr1) |= (1U << k_cr1_swrst);
    reg(base + k_cr1) &= ~(1U << k_cr1_swrst);

    // Disable peripheral
    reg(base + k_cr1) &= ~(1U << k_cr1_pe);

    // Set APB1 frequency in CR2 (MHz value in bits [5:0])
    reg(base + k_cr2) = apb1_mhz & 0x3F;

    // Configure clock control
    if (config.speed == i2c_speed::fast)
    {
        // Fast mode: CCR = APB1 / (3 * 400kHz)
        std::uint32_t ccr = g_apb1_clock / (3 * 400000);
        if (ccr < 1)
        {
            ccr = 1;
        }
        reg(base + k_ccr) = ccr | (1U << k_ccr_fs);

        // TRISE = (300ns / tPCLK1) + 1
        reg(base + k_trise) = (apb1_mhz * 300 / 1000) + 1;
    }
    else
    {
        // Standard mode: CCR = APB1 / (2 * 100kHz)
        std::uint32_t ccr = g_apb1_clock / (2 * 100000);
        if (ccr < 4)
        {
            ccr = 4;
        }
        reg(base + k_ccr) = ccr;

        // TRISE = (1000ns / tPCLK1) + 1 = APB1_MHz + 1
        reg(base + k_trise) = apb1_mhz + 1;
    }

    // Enable peripheral + ACK
    reg(base + k_cr1) = (1U << k_cr1_pe) | (1U << k_cr1_ack);
}

i2c_error i2c_write(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length)
{
    if (!is_valid_i2c_id(id))
    {
        return i2c_error::invalid;
    }
    if (length > 0 && data == nullptr)
    {
        return i2c_error::invalid;
    }

    std::uint32_t base = i2c_base(id);

    // Generate START
    reg(base + k_cr1) |= (1U << k_cr1_start);

    // Wait for SB
    if (!wait_flag(base, k_sr1, k_sr1_sb))
    {
        return i2c_error::timeout;
    }

    // Send address with write bit
    reg(base + k_dr) = (addr << 1) | 0;

    // Wait for ADDR
    if (!wait_flag(base, k_sr1, k_sr1_addr))
    {
        i2c_error err = check_errors(base);
        return (err != i2c_error::ok) ? err : i2c_error::timeout;
    }

    // Clear ADDR by reading SR1 + SR2
    read_discard(base + k_sr1);
    read_discard(base + k_sr2);

    // Send data
    for (std::size_t i = 0; i < length; ++i)
    {
        if (!wait_flag(base, k_sr1, k_sr1_txe))
        {
            i2c_error err = check_errors(base);
            return (err != i2c_error::ok) ? err : i2c_error::timeout;
        }
        reg(base + k_dr) = data[i];
    }

    // Wait for BTF (byte transfer finished)
    if (!wait_flag(base, k_sr1, k_sr1_btf))
    {
        i2c_error err = check_errors(base);
        return (err != i2c_error::ok) ? err : i2c_error::timeout;
    }

    // Generate STOP
    reg(base + k_cr1) |= (1U << k_cr1_stop);

    return i2c_error::ok;
}

i2c_error i2c_read(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length)
{
    if (!is_valid_i2c_id(id))
    {
        return i2c_error::invalid;
    }
    if (length > 0 && data == nullptr)
    {
        return i2c_error::invalid;
    }

    std::uint32_t base = i2c_base(id);

    if (length == 0)
    {
        return i2c_error::ok;
    }

    // Enable ACK
    reg(base + k_cr1) |= (1U << k_cr1_ack);

    // Generate START
    reg(base + k_cr1) |= (1U << k_cr1_start);

    // Wait for SB
    if (!wait_flag(base, k_sr1, k_sr1_sb))
    {
        return i2c_error::timeout;
    }

    // Send address with read bit
    reg(base + k_dr) = (addr << 1) | 1;

    // Wait for ADDR
    if (!wait_flag(base, k_sr1, k_sr1_addr))
    {
        i2c_error err = check_errors(base);
        return (err != i2c_error::ok) ? err : i2c_error::timeout;
    }

    if (length == 1)
    {
        // Single byte: disable ACK before clearing ADDR
        reg(base + k_cr1) &= ~(1U << k_cr1_ack);

        // Clear ADDR
        read_discard(base + k_sr1);
        read_discard(base + k_sr2);

        // Generate STOP
        reg(base + k_cr1) |= (1U << k_cr1_stop);

        // Wait for RXNE
        if (!wait_flag(base, k_sr1, k_sr1_rxne))
        {
            return i2c_error::timeout;
        }
        data[0] = static_cast<std::uint8_t>(reg(base + k_dr));
    }
    else
    {
        // Clear ADDR
        read_discard(base + k_sr1);
        read_discard(base + k_sr2);

        for (std::size_t i = 0; i < length; ++i)
        {
            if (i == length - 1)
            {
                // Last byte: disable ACK, send STOP
                reg(base + k_cr1) &= ~(1U << k_cr1_ack);
                reg(base + k_cr1) |= (1U << k_cr1_stop);
            }

            if (!wait_flag(base, k_sr1, k_sr1_rxne))
            {
                i2c_error err = check_errors(base);
                return (err != i2c_error::ok) ? err : i2c_error::timeout;
            }
            data[i] = static_cast<std::uint8_t>(reg(base + k_dr));
        }
    }

    return i2c_error::ok;
}

i2c_error i2c_write_read(i2c_id id, std::uint8_t addr, const std::uint8_t* tx_data,
                         std::size_t tx_length, std::uint8_t* rx_data, std::size_t rx_length)
{
    if (!is_valid_i2c_id(id))
    {
        return i2c_error::invalid;
    }
    if (tx_length > 0 && tx_data == nullptr)
    {
        return i2c_error::invalid;
    }
    if (rx_length > 0 && rx_data == nullptr)
    {
        return i2c_error::invalid;
    }

    std::uint32_t base = i2c_base(id);

    // --- Write phase (no STOP) ---

    // Generate START
    reg(base + k_cr1) |= (1U << k_cr1_start);

    if (!wait_flag(base, k_sr1, k_sr1_sb))
    {
        return i2c_error::timeout;
    }

    reg(base + k_dr) = (addr << 1) | 0;

    if (!wait_flag(base, k_sr1, k_sr1_addr))
    {
        i2c_error err = check_errors(base);
        return (err != i2c_error::ok) ? err : i2c_error::timeout;
    }

    read_discard(base + k_sr1);
    read_discard(base + k_sr2);

    for (std::size_t i = 0; i < tx_length; ++i)
    {
        if (!wait_flag(base, k_sr1, k_sr1_txe))
        {
            i2c_error err = check_errors(base);
            return (err != i2c_error::ok) ? err : i2c_error::timeout;
        }
        reg(base + k_dr) = tx_data[i];
    }

    if (!wait_flag(base, k_sr1, k_sr1_btf))
    {
        i2c_error err = check_errors(base);
        return (err != i2c_error::ok) ? err : i2c_error::timeout;
    }

    // --- Read phase (repeated START) ---
    return i2c_read(id, addr, rx_data, rx_length);
}

void i2c_write_async(i2c_id id, std::uint8_t addr, const std::uint8_t* data, std::size_t length,
                     i2c_callback_fn callback, void* arg)
{
    if (!is_valid_i2c_id(id))
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }
    if (length == 0)
    {
        return;
    }
    if (data == nullptr)
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = i2c_base(id);

    i2c_async_state& st = s_i2c_state[idx];
    st.tx_buf = data;
    st.rx_buf = nullptr;
    st.length = length;
    st.index = 0;
    st.addr = addr;
    st.is_read = false;
    st.active = true;
    st.callback = callback;
    st.arg = arg;

    // Enable event, buffer, and error interrupts
    reg(base + k_cr2) |= (1U << k_cr2_itevten) | (1U << k_cr2_itbufen) | (1U << k_cr2_iterren);

    // Generate START
    reg(base + k_cr1) |= (1U << k_cr1_start);
}

void i2c_read_async(i2c_id id, std::uint8_t addr, std::uint8_t* data, std::size_t length,
                    i2c_callback_fn callback, void* arg)
{
    if (!is_valid_i2c_id(id))
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }
    if (length == 0)
    {
        return;
    }
    if (data == nullptr)
    {
        if (callback != nullptr)
        {
            callback(arg, i2c_error::invalid);
        }
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = i2c_base(id);

    i2c_async_state& st = s_i2c_state[idx];
    st.tx_buf = nullptr;
    st.rx_buf = data;
    st.length = length;
    st.index = 0;
    st.addr = addr;
    st.is_read = true;
    st.active = true;
    st.callback = callback;
    st.arg = arg;

    // Enable ACK
    reg(base + k_cr1) |= (1U << k_cr1_ack);

    // Enable event, buffer, and error interrupts
    reg(base + k_cr2) |= (1U << k_cr2_itevten) | (1U << k_cr2_itbufen) | (1U << k_cr2_iterren);

    // Generate START
    reg(base + k_cr1) |= (1U << k_cr1_start);
}

// --- Slave mode ---

void i2c_slave_init(i2c_id id, std::uint8_t own_addr, i2c_slave_rx_callback_fn rx_callback,
                    i2c_slave_tx_callback_fn tx_callback, void* arg)
{
    if (!is_valid_i2c_id(id))
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = i2c_base(id);
    std::uint32_t apb1_mhz = g_apb1_clock / 1000000;

    // Software reset
    reg(base + k_cr1) |= (1U << k_cr1_swrst);
    reg(base + k_cr1) &= ~(1U << k_cr1_swrst);

    // Disable peripheral
    reg(base + k_cr1) &= ~(1U << k_cr1_pe);

    // Set APB1 frequency in CR2 (MHz value in bits [5:0])
    reg(base + k_cr2) = apb1_mhz & 0x3F;

    // Standard mode: CCR = APB1 / (2 * 100kHz)
    std::uint32_t ccr = g_apb1_clock / (2 * 100000);
    if (ccr < 4)
    {
        ccr = 4;
    }
    reg(base + k_ccr) = ccr;

    // TRISE = APB1_MHz + 1
    reg(base + k_trise) = apb1_mhz + 1;

    // Set own address: bits [7:1] = address, bit [14] = 1 (required by RM0090)
    reg(base + k_oar1) = (static_cast<std::uint32_t>(own_addr) << 1) | (1U << 14);

    // Enable peripheral + ACK
    reg(base + k_cr1) = (1U << k_cr1_pe) | (1U << k_cr1_ack);

    // Store callbacks
    i2c_slave_state& sl = s_i2c_slave_state[idx];
    sl.rx_callback = rx_callback;
    sl.tx_callback = tx_callback;
    sl.arg = arg;
    sl.own_addr = own_addr;
    sl.rx_index = 0;
    sl.tx_index = 0;
    sl.tx_length = 0;
    sl.is_tx = false;
}

void i2c_slave_enable(i2c_id id)
{
    if (!is_valid_i2c_id(id))
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = i2c_base(id);

    // Set NVIC priority and enable for both EV and ER IRQs
    nvic_set_priority(k_i2c_ev_irq[idx], 0x80);
    nvic_set_priority(k_i2c_er_irq[idx], 0x80);
    nvic_enable_irq(k_i2c_ev_irq[idx]);
    nvic_enable_irq(k_i2c_er_irq[idx]);

    // Enable event, buffer, and error interrupts
    reg(base + k_cr2) |= (1U << k_cr2_itevten) | (1U << k_cr2_itbufen) | (1U << k_cr2_iterren);

    s_i2c_slave_state[idx].active = true;
}

void i2c_slave_disable(i2c_id id)
{
    if (!is_valid_i2c_id(id))
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = i2c_base(id);

    // Disable event, buffer, and error interrupts
    reg(base + k_cr2) &= ~((1U << k_cr2_itevten) | (1U << k_cr2_itbufen) | (1U << k_cr2_iterren));

    nvic_disable_irq(k_i2c_ev_irq[idx]);
    nvic_disable_irq(k_i2c_er_irq[idx]);

    s_i2c_slave_state[idx].active = false;
}

} // namespace hal
} // namespace hephaestus

// ISR handlers
extern "C" void i2_c1_ev_irq_handler()
{
    handle_i2c_event_irq(0);
}
extern "C" void i2_c1_er_irq_handler()
{
    handle_i2c_error_irq(0);
}
extern "C" void i2_c2_ev_irq_handler()
{
    handle_i2c_event_irq(1);
}
extern "C" void i2_c2_er_irq_handler()
{
    handle_i2c_error_irq(1);
}
extern "C" void i2_c3_ev_irq_handler()
{
    handle_i2c_event_irq(2);
}
extern "C" void i2_c3_er_irq_handler()
{
    handle_i2c_error_irq(2);
}
