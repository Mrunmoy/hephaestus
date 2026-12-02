// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F2/F4 SPI driver
//
// SPI1: 0x40013000 (APB2), SPI2: 0x40003800 (APB1), SPI3: 0x40003C00 (APB1)
// Registers: CR1(0x00), CR2(0x04), SR(0x08), DR(0x0C)

#include "hephaestus/hal/spi.hpp"

#include "hephaestus/hal/dma.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_spi1_base = 0x40013000;
constexpr std::uint32_t k_spi2_base = 0x40003800;
constexpr std::uint32_t k_spi3_base = 0x40003C00;
constexpr std::uint32_t k_spi_count = 3;

// Register offsets
constexpr std::uint32_t k_cr1 = 0x00;
constexpr std::uint32_t k_cr2 = 0x04;
constexpr std::uint32_t k_sr = 0x08;
constexpr std::uint32_t k_dr = 0x0C;
constexpr std::uint32_t k_i2s_cfgr = 0x1C;

// CR1 bit positions
constexpr std::uint32_t k_cr1_cpha = 0;
constexpr std::uint32_t k_cr1_cpol = 1;
constexpr std::uint32_t k_cr1_mstr = 2;
constexpr std::uint32_t k_cr1_br = 3; // 3 bits [5:3]
constexpr std::uint32_t k_cr1_spe = 6;
constexpr std::uint32_t k_cr1_lsb_first = 7;
constexpr std::uint32_t k_cr1_ssi = 8;
constexpr std::uint32_t k_cr1_ssm = 9;
constexpr std::uint32_t k_cr1_dff = 11;

// CR2 bit positions
constexpr std::uint32_t k_cr2_errie = 5;
constexpr std::uint32_t k_cr2_rxneie = 6;
constexpr std::uint32_t k_cr2_txeie = 7;
constexpr std::uint32_t k_cr2_rxdmaen = 0;
constexpr std::uint32_t k_cr2_txdmaen = 1;

// SR bit positions
constexpr std::uint32_t k_sr_rxne = 0;
constexpr std::uint32_t k_sr_txe = 1;
constexpr std::uint32_t k_sr_bsy = 7;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

std::uint32_t spi_base(::hephaestus::hal::spi_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::spi_id::spi1: return k_spi1_base;
        case ::hephaestus::hal::spi_id::spi2: return k_spi2_base;
        case ::hephaestus::hal::spi_id::spi3: return k_spi3_base;
        default: return k_spi1_base;
    }
}

bool is_valid_spi_id(::hephaestus::hal::spi_id id)
{
    return static_cast<std::uint8_t>(id) < k_spi_count;
}

std::uint32_t disable_irq()
{
    std::uint32_t primask;
    __asm volatile("mrs %0, primask" : "=r"(primask));
    __asm volatile("cpsid i" ::: "memory");
    return primask;
}

void restore_irq(std::uint32_t primask)
{
    __asm volatile("msr primask, %0" ::"r"(primask) : "memory");
}

struct spi_async_state
{
    const std::uint8_t* tx_buf = nullptr;
    std::uint8_t* rx_buf = nullptr;
    std::size_t length = 0;
    std::size_t tx_index = 0;
    std::size_t rx_index = 0;
    ::hephaestus::hal::spi_callback_fn callback = nullptr;
    void* arg = nullptr;
    bool active = false;
};

spi_async_state s_spi_state[3];

// SPI slave RX interrupt state
struct spi_slave_rx_state
{
    ::hephaestus::hal::spi_slave_rx_callback_fn callback = nullptr;
    void* arg = nullptr;
    bool active = false;
};

spi_slave_rx_state s_spi_slave_state[3];

// NVIC registers
constexpr std::uint32_t k_nvic_iser = 0xE000E100;
constexpr std::uint32_t k_nvic_ipr = 0xE000E400;

void nvic_enable_irq(std::uint8_t irqn)
{
    reg(k_nvic_iser + (irqn / 32) * 4) = 1U << (irqn % 32);
}

void nvic_set_priority(std::uint8_t irqn, std::uint8_t priority)
{
    volatile std::uint8_t* ipr = reinterpret_cast<volatile std::uint8_t*>(k_nvic_ipr);
    ipr[irqn] = priority;
}

std::uint8_t spi_irq_number(::hephaestus::hal::spi_id id)
{
    switch (id)
    {
        case ::hephaestus::hal::spi_id::spi1: return 35;
        case ::hephaestus::hal::spi_id::spi2: return 36;
        case ::hephaestus::hal::spi_id::spi3: return 51;
        default: return 35;
    }
}

void handle_spi_irq(std::uint8_t idx)
{
    // Async master transfer path
    spi_async_state& st = s_spi_state[idx];
    if (st.active)
    {
        std::uint32_t base = spi_base(static_cast<::hephaestus::hal::spi_id>(idx));
        std::uint32_t sr = reg(base + k_sr);

        // TX empty -- send next byte
        if ((sr & (1U << k_sr_txe)) && st.tx_index < st.length)
        {
            if (st.tx_buf)
            {
                reg(base + k_dr) = st.tx_buf[st.tx_index];
            }
            else
            {
                reg(base + k_dr) = 0xFF;
            }
            ++st.tx_index;

            // Disable TXE interrupt if all bytes sent
            if (st.tx_index >= st.length)
            {
                reg(base + k_cr2) &= ~(1U << k_cr2_txeie);
            }
        }

        // RX not empty -- read byte
        if ((sr & (1U << k_sr_rxne)) && st.rx_index < st.length)
        {
            std::uint8_t data = static_cast<std::uint8_t>(reg(base + k_dr));
            if (st.rx_buf)
            {
                st.rx_buf[st.rx_index] = data;
            }
            ++st.rx_index;

            // Transfer complete
            if (st.rx_index >= st.length)
            {
                // Disable all SPI interrupts
                reg(base + k_cr2) &=
                    ~((1U << k_cr2_txeie) | (1U << k_cr2_rxneie) | (1U << k_cr2_errie));
                st.active = false;

                if (st.callback)
                {
                    st.callback(st.arg);
                }
            }
        }
        return;
    }

    // Slave RX interrupt path
    spi_slave_rx_state& slave = s_spi_slave_state[idx];
    if (slave.active)
    {
        std::uint32_t base = spi_base(static_cast<::hephaestus::hal::spi_id>(idx));
        if (reg(base + k_sr) & (1U << k_sr_rxne))
        {
            std::uint8_t rx_byte = static_cast<std::uint8_t>(reg(base + k_dr));
            if (slave.callback)
            {
                slave.callback(slave.arg, rx_byte);
            }
        }
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── transfer ─────────────────────────────────────────────────
void spi_init(const spi_config& config)
{
    if (!is_valid_spi_id(config.id))
    {
        return;
    }

    std::uint32_t base = spi_base(config.id);

    // Disable SPI first
    reg(base + k_cr1) &= ~(1U << k_cr1_spe);

    // Build CR1
    std::uint32_t cr1 = 0;

    // Clock polarity and phase from mode
    switch (config.mode)
    {
        case spi_mode::mode0: break;
        case spi_mode::mode1: cr1 |= (1U << k_cr1_cpha); break;
        case spi_mode::mode2: cr1 |= (1U << k_cr1_cpol); break;
        case spi_mode::mode3: cr1 |= (1U << k_cr1_cpol) | (1U << k_cr1_cpha); break;
    }

    if (config.master)
    {
        cr1 |= (1U << k_cr1_mstr);
    }

    cr1 |= (static_cast<std::uint32_t>(config.prescaler) << k_cr1_br);

    if (config.data_size == spi_data_size::bits16)
    {
        cr1 |= (1U << k_cr1_dff);
    }

    if (config.bit_order == spi_bit_order::lsb_first)
    {
        cr1 |= (1U << k_cr1_lsb_first);
    }

    if (config.software_nss)
    {
        cr1 |= (1U << k_cr1_ssm);
        if (config.master)
        {
            cr1 |= (1U << k_cr1_ssi); // SSI=1 for master (prevent MODF)
        }
        // SSI=0 for slave (slave selected)
    }

    reg(base + k_cr1) = cr1;

    // Clear CR2 (no interrupts initially)
    reg(base + k_cr2) = 0;

    // Ensure SPI mode, not I2S (clear I2SMOD bit in I2SCFGR)
    reg(base + k_i2s_cfgr) &= ~(1U << 11);

    // Enable SPI for master mode immediately.
    // For slave mode, SPE is deferred so the application can pre-load
    // DR before enabling (per RM0090: "the data byte must be written
    // to SPI_DR before the master starts to transmit").
    if (config.master)
    {
        reg(base + k_cr1) |= (1U << k_cr1_spe);
    }
}

void spi_transfer(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data, std::size_t length)
{
    if (!is_valid_spi_id(id) || length == 0)
    {
        return;
    }

    std::uint32_t base = spi_base(id);

    for (std::size_t i = 0; i < length; ++i)
    {
        // Wait for TXE
        while (!(reg(base + k_sr) & (1U << k_sr_txe)))
        {
        }

        // Send byte
        if (tx_data)
        {
            reg(base + k_dr) = tx_data[i];
        }
        else
        {
            reg(base + k_dr) = 0xFF;
        }

        // Wait for RXNE
        while (!(reg(base + k_sr) & (1U << k_sr_rxne)))
        {
        }

        // Read byte
        std::uint8_t data = static_cast<std::uint8_t>(reg(base + k_dr));
        if (rx_data)
        {
            rx_data[i] = data;
        }
    }

    // Wait until not busy
    while (reg(base + k_sr) & (1U << k_sr_bsy))
    {
    }
}

std::uint8_t spi_transfer_byte(spi_id id, std::uint8_t tx_byte)
{
    if (!is_valid_spi_id(id))
    {
        return 0;
    }

    std::uint8_t rx = 0;
    spi_transfer(id, &tx_byte, &rx, 1);
    return rx;
}

void spi_transfer_async(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                        std::size_t length, spi_callback_fn callback, void* arg)
{
    if (!is_valid_spi_id(id))
    {
        if (callback != nullptr)
        {
            callback(arg);
        }
        return;
    }
    if (length == 0)
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = spi_base(id);

    std::uint32_t saved = disable_irq();

    spi_async_state& st = s_spi_state[idx];
    st.tx_buf = tx_data;
    st.rx_buf = rx_data;
    st.length = length;
    st.tx_index = 0;
    st.rx_index = 0;
    st.callback = callback;
    st.arg = arg;
    st.active = true;

    // Enable NVIC for SPI IRQ
    nvic_set_priority(spi_irq_number(id), 0x80);
    nvic_enable_irq(spi_irq_number(id));

    // Enable RXNE and TXE interrupts
    reg(base + k_cr2) |= (1U << k_cr2_rxneie) | (1U << k_cr2_txeie) | (1U << k_cr2_errie);

    restore_irq(saved);
}

std::int32_t spi_transfer_dma(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                              std::size_t length, std::uint32_t timeout_loops)
{
    if (!is_valid_spi_id(id) || length == 0 || timeout_loops == 0)
    {
        return ::hephaestus::hal::error::k_invalid;
    }

    // Phase 19 scope: SPI1 only.
    if (id != spi_id::spi1)
    {
        return ::hephaestus::hal::error::k_no_sys;
    }

    std::uint32_t base = spi_base(id);
    rcc_enable_dma_clock(dma_controller::dma2);

    static std::uint8_t dummy_tx = 0xFF;
    static std::uint8_t dummy_rx = 0;

    std::uint8_t* rx_target = (rx_data != nullptr) ? rx_data : &dummy_rx;
    const std::uint8_t* tx_source = (tx_data != nullptr) ? tx_data : &dummy_tx;

    dma_config rx_cfg{};
    rx_cfg.controller = dma_controller::dma2;
    rx_cfg.stream = dma_stream::stream0;
    rx_cfg.channel = dma_channel::channel3;
    rx_cfg.direction = dma_direction::periph_to_memory;
    rx_cfg.peripheral_size = dma_data_size::byte;
    rx_cfg.memory_size = dma_data_size::byte;
    rx_cfg.peripheral_increment = false;
    rx_cfg.memory_increment = (rx_data != nullptr);
    rx_cfg.priority = dma_priority::very_high;
    dma_init(rx_cfg);

    dma_config tx_cfg{};
    tx_cfg.controller = dma_controller::dma2;
    tx_cfg.stream = dma_stream::stream3;
    tx_cfg.channel = dma_channel::channel3;
    tx_cfg.direction = dma_direction::memory_to_periph;
    tx_cfg.peripheral_size = dma_data_size::byte;
    tx_cfg.memory_size = dma_data_size::byte;
    tx_cfg.peripheral_increment = false;
    tx_cfg.memory_increment = (tx_data != nullptr);
    tx_cfg.priority = dma_priority::very_high;
    dma_init(tx_cfg);

    const std::uint32_t dr_addr = base + k_dr;
    dma_start(dma_controller::dma2, dma_stream::stream0, dr_addr,
              reinterpret_cast<std::uint32_t>(rx_target), static_cast<std::uint16_t>(length),
              nullptr, nullptr);
    dma_start(dma_controller::dma2, dma_stream::stream3, dr_addr,
              reinterpret_cast<std::uint32_t>(tx_source), static_cast<std::uint16_t>(length),
              nullptr, nullptr);

    reg(base + k_cr2) |= (1U << k_cr2_rxdmaen) | (1U << k_cr2_txdmaen);

    for (std::uint32_t i = 0; i < timeout_loops; ++i)
    {
        bool rx_busy = dma_is_busy(dma_controller::dma2, dma_stream::stream0);
        bool tx_busy = dma_is_busy(dma_controller::dma2, dma_stream::stream3);
        bool spi_busy = (reg(base + k_sr) & (1U << k_sr_bsy)) != 0;
        if (!rx_busy && !tx_busy && !spi_busy)
        {
            reg(base + k_cr2) &= ~((1U << k_cr2_rxdmaen) | (1U << k_cr2_txdmaen));
            dma_stop(dma_controller::dma2, dma_stream::stream0);
            dma_stop(dma_controller::dma2, dma_stream::stream3);
            return ::hephaestus::hal::error::k_ok;
        }
    }

    reg(base + k_cr2) &= ~((1U << k_cr2_rxdmaen) | (1U << k_cr2_txdmaen));
    dma_stop(dma_controller::dma2, dma_stream::stream0);
    dma_stop(dma_controller::dma2, dma_stream::stream3);
    return ::hephaestus::hal::error::k_timed_out;
}

// ── slave ────────────────────────────────────────────────────
void spi_slave_rx_interrupt_enable(spi_id id, spi_slave_rx_callback_fn callback, void* arg)
{
    if (!is_valid_spi_id(id))
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = spi_base(id);

    std::uint32_t saved = disable_irq();

    spi_slave_rx_state& slave = s_spi_slave_state[idx];
    slave.callback = callback;
    slave.arg = arg;
    slave.active = true;

    // Enable NVIC for SPI IRQ
    nvic_set_priority(spi_irq_number(id), 0x80);
    nvic_enable_irq(spi_irq_number(id));

    // Enable SPE if not already set.  For slave mode, spi_init()
    // defers SPE so this is the first time it gets set.
    reg(base + k_cr1) |= (1U << k_cr1_spe);

    // Enable RXNE interrupt in CR2
    reg(base + k_cr2) |= (1U << k_cr2_rxneie);

    restore_irq(saved);
}

void spi_slave_rx_interrupt_disable(spi_id id)
{
    if (!is_valid_spi_id(id))
    {
        return;
    }

    std::uint8_t idx = static_cast<std::uint8_t>(id);
    std::uint32_t base = spi_base(id);

    std::uint32_t saved = disable_irq();

    // Disable RXNE interrupt in CR2
    reg(base + k_cr2) &= ~(1U << k_cr2_rxneie);

    spi_slave_rx_state& slave = s_spi_slave_state[idx];
    slave.callback = nullptr;
    slave.arg = nullptr;
    slave.active = false;

    restore_irq(saved);
}

void spi_slave_set_tx_byte(spi_id id, std::uint8_t value)
{
    if (!is_valid_spi_id(id))
    {
        return;
    }

    std::uint32_t base = spi_base(id);
    reg(base + k_dr) = value;
}
} // namespace hal
} // namespace hephaestus

// ISR handlers
extern "C" void spi1_irq_handler()
{
    handle_spi_irq(0);
}
extern "C" void spi2_irq_handler()
{
    handle_spi_irq(1);
}
extern "C" void spi3_irq_handler()
{
    handle_spi_irq(2);
}
