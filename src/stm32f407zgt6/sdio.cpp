// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F4 SDIO host-controller mechanisms + public façade.
// Card protocol lives in elysium::sd (storage/sd).
// Reference: RM0090 Section 29 (SDIO)

#include "hephaestus/hal/sdio.hpp"

#include "hephaestus/hal/sd_host.hpp"

#include "hephaestus/hal/dma.hpp"
#include "hephaestus/hal/rcc.hpp"

#include <cstdint>
#include <cstring>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_sdio_base = 0x40012C00;
constexpr std::uint32_t k_rcc_base = 0x40023800;
constexpr std::uint32_t k_gpioc_base = 0x40020800;
constexpr std::uint32_t k_gpiod_base = 0x40020C00;

constexpr std::uint32_t k_rcc_ahb1enr = 0x30;
constexpr std::uint32_t k_rcc_apb2enr = 0x44;

constexpr std::uint32_t k_power = 0x00;
constexpr std::uint32_t k_clkcr = 0x04;
constexpr std::uint32_t k_arg = 0x08;
constexpr std::uint32_t k_cmd = 0x0C;
constexpr std::uint32_t k_resp1 = 0x14;
constexpr std::uint32_t k_resp2 = 0x18;
constexpr std::uint32_t k_resp3 = 0x1C;
constexpr std::uint32_t k_resp4 = 0x20;
constexpr std::uint32_t k_dtimer = 0x24;
constexpr std::uint32_t k_dlen = 0x28;
constexpr std::uint32_t k_dctrl = 0x2C;
constexpr std::uint32_t k_sta = 0x34;
constexpr std::uint32_t k_icr = 0x38;
constexpr std::uint32_t k_fifo = 0x80;

constexpr std::uint32_t k_sta_ccrcfail = (1u << 0);
constexpr std::uint32_t k_sta_dcrcfail = (1u << 1);
constexpr std::uint32_t k_sta_ctimeout = (1u << 2);
constexpr std::uint32_t k_sta_dtimeout = (1u << 3);
constexpr std::uint32_t k_sta_txunderr = (1u << 4);
constexpr std::uint32_t k_sta_rxoverr = (1u << 5);
constexpr std::uint32_t k_sta_cmdrend = (1u << 6);
constexpr std::uint32_t k_sta_cmdsent = (1u << 7);
constexpr std::uint32_t k_sta_dataend = (1u << 8);
constexpr std::uint32_t k_sta_dbckend = (1u << 10);
constexpr std::uint32_t k_sta_txfifohe = (1u << 14);
constexpr std::uint32_t k_sta_rxfifohf = (1u << 15);
constexpr std::uint32_t k_sta_rxdavl = (1u << 21);

constexpr std::uint32_t k_waitresp_none = (0u << 6);
constexpr std::uint32_t k_waitresp_short = (1u << 6);
constexpr std::uint32_t k_waitresp_long = (3u << 6);
constexpr std::uint32_t k_cpsmen = (1u << 10);
constexpr std::uint32_t k_dctrl_dten = (1u << 0);
constexpr std::uint32_t k_dctrl_dtdir = (1u << 1);
constexpr std::uint32_t k_dctrl_dmaen = (1u << 3);
constexpr std::uint32_t k_sdio_fifo_addr = 0x40012C80;
constexpr std::uint32_t k_icr_clear_all = 0x00C007FF;
constexpr std::uint32_t k_data_errors =
    k_sta_dcrcfail | k_sta_dtimeout | k_sta_txunderr | k_sta_rxoverr;
constexpr std::uint32_t k_cmd_timeout = 500000;
constexpr std::uint32_t k_data_timeout = 0xFFFFFFFF;

alignas(4) std::uint8_t g_dma_bounce[512];
::hephaestus::hal::sdio_transfer_mode g_mode = ::hephaestus::hal::sdio_transfer_mode::poll;
std::uint32_t g_dma_fallback = 0;


volatile std::uint32_t& sdio_reg(std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_sdio_base + offset);
}

volatile std::uint32_t& rcc_reg(std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(k_rcc_base + offset);
}

volatile std::uint32_t& gpio_reg(std::uint32_t base, std::uint32_t offset)
{
    return *reinterpret_cast<volatile std::uint32_t*>(base + offset);
}

void config_gpio_pin(std::uint32_t gpio_base, std::uint32_t pin)
{
    gpio_reg(gpio_base, 0x00) &= ~(3u << (pin * 2));
    gpio_reg(gpio_base, 0x00) |= (2u << (pin * 2));
    gpio_reg(gpio_base, 0x04) &= ~(1u << pin);
    gpio_reg(gpio_base, 0x08) &= ~(3u << (pin * 2));
    gpio_reg(gpio_base, 0x08) |= (3u << (pin * 2));
    gpio_reg(gpio_base, 0x0C) &= ~(3u << (pin * 2));
    std::uint32_t afr_index = (pin < 8) ? 0x20 : 0x24;
    std::uint32_t afr_shift = (pin % 8) * 4;
    gpio_reg(gpio_base, afr_index) &= ~(0xFu << afr_shift);
    gpio_reg(gpio_base, afr_index) |= (12u << afr_shift);
}

void config_gpio_pins()
{
    rcc_reg(k_rcc_ahb1enr) |= (1u << 2) | (1u << 3);
    config_gpio_pin(k_gpioc_base, 8);
    config_gpio_pin(k_gpioc_base, 9);
    config_gpio_pin(k_gpioc_base, 10);
    config_gpio_pin(k_gpioc_base, 11);
    config_gpio_pin(k_gpioc_base, 12);
    config_gpio_pin(k_gpiod_base, 2);
}

void delay_ms(std::uint32_t ms)
{
    for (volatile std::uint32_t i = 0; i < ms * 168000;)
    {
        i = i + 1;
    }
}

::hephaestus::hal::sdio_error check_data_error(std::uint32_t sta)
{
    if (sta & k_sta_dcrcfail)
    {
        return ::hephaestus::hal::sdio_error::crc_fail;
    }
    if (sta & k_sta_dtimeout)
    {
        return ::hephaestus::hal::sdio_error::timeout;
    }
    if (sta & k_sta_txunderr)
    {
        return ::hephaestus::hal::sdio_error::write_error;
    }
    if (sta & k_sta_rxoverr)
    {
        return ::hephaestus::hal::sdio_error::read_error;
    }
    return ::hephaestus::hal::sdio_error::ok;
}

void sdio_cleanup()
{
    sdio_reg(k_dctrl) = 0;
    sdio_reg(k_icr) = k_icr_clear_all;
    while (sdio_reg(k_sta) & k_sta_rxdavl)
    {
        [[maybe_unused]] volatile std::uint32_t discard = sdio_reg(k_fifo);
    }
    sdio_reg(k_icr) = k_icr_clear_all;
}

::hephaestus::hal::sdio_error read_fifo_block(std::uint8_t* buf)
{
    for (std::uint32_t i = 0; i < 128; i += 8)
    {
        std::uint32_t wait_count = 0;
        while (!(sdio_reg(k_sta) & k_sta_rxfifohf))
        {
            std::uint32_t sta = sdio_reg(k_sta);
            if (sta & k_data_errors)
            {
                sdio_cleanup();
                return check_data_error(sta);
            }
            if (++wait_count > k_cmd_timeout)
            {
                sdio_cleanup();
                return ::hephaestus::hal::sdio_error::timeout;
            }
        }
        for (std::uint32_t j = 0; j < 8; ++j)
        {
            std::uint32_t word = sdio_reg(k_fifo);
            std::uint32_t offset = (i + j) * 4;
            buf[offset + 0] = static_cast<std::uint8_t>(word & 0xFF);
            buf[offset + 1] = static_cast<std::uint8_t>((word >> 8) & 0xFF);
            buf[offset + 2] = static_cast<std::uint8_t>((word >> 16) & 0xFF);
            buf[offset + 3] = static_cast<std::uint8_t>((word >> 24) & 0xFF);
        }
    }
    return ::hephaestus::hal::sdio_error::ok;
}

::hephaestus::hal::sdio_error write_fifo_block(const std::uint8_t* buf)
{
    for (std::uint32_t i = 0; i < 128; i += 8)
    {
        std::uint32_t wait_count = 0;
        while (!(sdio_reg(k_sta) & k_sta_txfifohe))
        {
            std::uint32_t sta = sdio_reg(k_sta);
            if (sta & k_data_errors)
            {
                sdio_cleanup();
                return check_data_error(sta);
            }
            if (++wait_count > k_cmd_timeout)
            {
                sdio_cleanup();
                return ::hephaestus::hal::sdio_error::timeout;
            }
        }
        for (std::uint32_t j = 0; j < 8; ++j)
        {
            std::uint32_t offset = (i + j) * 4;
            std::uint32_t word = static_cast<std::uint32_t>(buf[offset + 0]) |
                                 (static_cast<std::uint32_t>(buf[offset + 1]) << 8) |
                                 (static_cast<std::uint32_t>(buf[offset + 2]) << 16) |
                                 (static_cast<std::uint32_t>(buf[offset + 3]) << 24);
            sdio_reg(k_fifo) = word;
        }
    }
    return ::hephaestus::hal::sdio_error::ok;
}

void start_sdio_dma(::hephaestus::hal::dma_direction dir)
{
    ::hephaestus::hal::rcc_enable_dma_clock(::hephaestus::hal::dma_controller::dma2);
    ::hephaestus::hal::dma_config cfg{};
    cfg.controller = ::hephaestus::hal::dma_controller::dma2;
    cfg.stream = ::hephaestus::hal::dma_stream::stream6;
    cfg.channel = ::hephaestus::hal::dma_channel::channel4;
    cfg.direction = dir;
    cfg.peripheral_size = ::hephaestus::hal::dma_data_size::word;
    cfg.memory_size = ::hephaestus::hal::dma_data_size::word;
    cfg.peripheral_increment = false;
    cfg.memory_increment = true;
    cfg.priority = ::hephaestus::hal::dma_priority::very_high;
    cfg.peripheral_flow = true;
    ::hephaestus::hal::dma_init(cfg);
    ::hephaestus::hal::dma_start(
        ::hephaestus::hal::dma_controller::dma2, ::hephaestus::hal::dma_stream::stream6, k_sdio_fifo_addr,
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_dma_bounce)), 128, nullptr,
        nullptr);
    ::hephaestus::hal::dma_interrupt_disable(::hephaestus::hal::dma_controller::dma2,
                                          ::hephaestus::hal::dma_stream::stream6);
}

void stop_sdio_dma()
{
    ::hephaestus::hal::dma_stop(::hephaestus::hal::dma_controller::dma2,
                             ::hephaestus::hal::dma_stream::stream6);
}

class f407_sdio_host final : public ::hephaestus::hal::sd_host
{
public:
    [[nodiscard]] ::hephaestus::hal::sdio_error
    send_command(std::uint8_t index, std::uint32_t arg,
                 ::hephaestus::hal::sd_response_type resp) noexcept override
    {
        sdio_reg(k_icr) = k_icr_clear_all;
        sdio_reg(k_arg) = arg;

        std::uint32_t wait_resp = k_waitresp_none;
        if (resp == ::hephaestus::hal::sd_response_type::long_r)
        {
            wait_resp = k_waitresp_long;
        }
        else if (resp != ::hephaestus::hal::sd_response_type::none)
        {
            wait_resp = k_waitresp_short;
        }

        sdio_reg(k_cmd) = (static_cast<std::uint32_t>(index) & 0x3Fu) | wait_resp | k_cpsmen;

        if (resp == ::hephaestus::hal::sd_response_type::none)
        {
            for (std::uint32_t i = 0; i < k_cmd_timeout; ++i)
            {
                if (sdio_reg(k_sta) & k_sta_cmdsent)
                {
                    sdio_reg(k_icr) = k_icr_clear_all;
                    return ::hephaestus::hal::sdio_error::ok;
                }
            }
            return ::hephaestus::hal::sdio_error::timeout;
        }

        for (std::uint32_t i = 0; i < k_cmd_timeout; ++i)
        {
            std::uint32_t sta = sdio_reg(k_sta);
            if (sta & k_sta_ctimeout)
            {
                sdio_reg(k_icr) = k_icr_clear_all;
                return ::hephaestus::hal::sdio_error::timeout;
            }
            if (sta & k_sta_ccrcfail)
            {
                // R3 (OCR) has no CRC — SD PLS ACMD41 / RM0090 short response path.
                if (resp == ::hephaestus::hal::sd_response_type::r3)
                {
                    sdio_reg(k_icr) = k_icr_clear_all;
                    return ::hephaestus::hal::sdio_error::ok;
                }
                sdio_reg(k_icr) = k_icr_clear_all;
                return ::hephaestus::hal::sdio_error::crc_fail;
            }
            if (sta & k_sta_cmdrend)
            {
                sdio_reg(k_icr) = k_icr_clear_all;
                return ::hephaestus::hal::sdio_error::ok;
            }
        }
        return ::hephaestus::hal::sdio_error::timeout;
    }

    [[nodiscard]] std::uint32_t response(std::uint8_t word_index) const noexcept override
    {
        switch (word_index)
        {
            case 0: return sdio_reg(k_resp1);
            case 1: return sdio_reg(k_resp2);
            case 2: return sdio_reg(k_resp3);
            case 3: return sdio_reg(k_resp4);
            default: return 0;
        }
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error set_data_clock() noexcept override
    {
        // CLKDIV=2 -> 48MHz/(2+2) = 12 MHz, 1-bit, CLKEN (board cannot use 4-bit).
        sdio_reg(k_clkcr) = 2u | (1u << 8);
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error
    begin_read_transfer(std::uint32_t byte_count) noexcept override
    {
        m_byte_count = byte_count;
        m_use_dma = (g_mode == ::hephaestus::hal::sdio_transfer_mode::dma) && (byte_count == 512u);
        sdio_cleanup();
        if (m_use_dma)
        {
            start_sdio_dma(::hephaestus::hal::dma_direction::periph_to_memory);
            sdio_reg(k_dtimer) = k_data_timeout;
            sdio_reg(k_dlen) = byte_count;
            sdio_reg(k_dctrl) = k_dctrl_dten | k_dctrl_dtdir | k_dctrl_dmaen | (9u << 4);
            return ::hephaestus::hal::sdio_error::ok;
        }
        sdio_reg(k_dtimer) = k_data_timeout;
        sdio_reg(k_dlen) = byte_count;
        sdio_reg(k_dctrl) = k_dctrl_dten | k_dctrl_dtdir | (9u << 4);
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error
    complete_read_transfer(std::uint8_t* buf, std::uint32_t block_count) noexcept override
    {
        if (m_use_dma)
        {
            ::hephaestus::hal::sdio_error err = ::hephaestus::hal::sdio_error::ok;
            std::uint32_t wait_count = 0;
            while (!(sdio_reg(k_sta) & k_sta_dataend))
            {
                std::uint32_t sta = sdio_reg(k_sta);
                if (sta & k_data_errors)
                {
                    stop_sdio_dma();
                    sdio_cleanup();
                    err = (check_data_error(sta));
                    break;
                }
                if (++wait_count > k_cmd_timeout)
                {
                    stop_sdio_dma();
                    sdio_cleanup();
                    err = ::hephaestus::hal::sdio_error::timeout;
                    break;
                }
            }
            stop_sdio_dma();
            if (err == ::hephaestus::hal::sdio_error::ok)
            {
                std::memcpy(buf, g_dma_bounce, 512);
                return ::hephaestus::hal::sdio_error::ok;
            }
            ++g_dma_fallback;
            // Façade retries the full protocol operation in poll mode (re-issues CMD).
            m_use_dma = false;
            m_dma_failed_need_retry = true;
            return err;
        }

        for (std::uint32_t b = 0; b < block_count; ++b)
        {
            ::hephaestus::hal::sdio_error err = (read_fifo_block(buf + b * 512u));
            if (err != ::hephaestus::hal::sdio_error::ok)
            {
                return err;
            }
        }

        std::uint32_t wait_count = 0;
        while (!(sdio_reg(k_sta) & k_sta_dataend))
        {
            std::uint32_t sta = sdio_reg(k_sta);
            if (sta & k_data_errors)
            {
                sdio_cleanup();
                return (check_data_error(sta));
            }
            if (++wait_count > k_cmd_timeout)
            {
                sdio_cleanup();
                return ::hephaestus::hal::sdio_error::timeout;
            }
        }
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error
    begin_write_transfer(std::uint32_t byte_count) noexcept override
    {
        // Book-keep only: F4 enables DPSM after CMD24/25 (complete_write_transfer).
        m_byte_count = byte_count;
        m_use_dma = (g_mode == ::hephaestus::hal::sdio_transfer_mode::dma) && (byte_count == 512u);
        return ::hephaestus::hal::sdio_error::ok;
    }

    [[nodiscard]] ::hephaestus::hal::sdio_error
    complete_write_transfer(const std::uint8_t* buf, std::uint32_t block_count) noexcept override
    {
        if (m_use_dma)
        {
            std::memcpy(g_dma_bounce, buf, 512);
            start_sdio_dma(::hephaestus::hal::dma_direction::memory_to_periph);
            sdio_reg(k_dtimer) = k_data_timeout;
            sdio_reg(k_dlen) = m_byte_count;
            sdio_reg(k_icr) = k_icr_clear_all;
            sdio_reg(k_dctrl) = k_dctrl_dten | k_dctrl_dmaen | (9u << 4);

            ::hephaestus::hal::sdio_error err = ::hephaestus::hal::sdio_error::ok;
            std::uint32_t wait_count = 0;
            while (true)
            {
                std::uint32_t sta = sdio_reg(k_sta);
                if (sta & k_data_errors)
                {
                    stop_sdio_dma();
                    sdio_cleanup();
                    err = (check_data_error(sta));
                    break;
                }
                if ((sta & k_sta_dataend) && (sta & k_sta_dbckend))
                {
                    break;
                }
                if (++wait_count > k_cmd_timeout)
                {
                    stop_sdio_dma();
                    sdio_cleanup();
                    err = ::hephaestus::hal::sdio_error::timeout;
                    break;
                }
            }
            stop_sdio_dma();
            if (err == ::hephaestus::hal::sdio_error::ok)
            {
                return ::hephaestus::hal::sdio_error::ok;
            }
            ++g_dma_fallback;
            m_use_dma = false;
            m_dma_failed_need_retry = true;
            return err;
        }

        sdio_reg(k_dtimer) = k_data_timeout;
        sdio_reg(k_dlen) = m_byte_count;
        sdio_reg(k_icr) = k_icr_clear_all;
        sdio_reg(k_dctrl) = k_dctrl_dten | (9u << 4);

        for (std::uint32_t b = 0; b < block_count; ++b)
        {
            ::hephaestus::hal::sdio_error err = (write_fifo_block(buf + b * 512u));
            if (err != ::hephaestus::hal::sdio_error::ok)
            {
                return err;
            }
        }

        std::uint32_t wait_count = 0;
        while (true)
        {
            std::uint32_t sta = sdio_reg(k_sta);
            if (sta & k_data_errors)
            {
                sdio_cleanup();
                return (check_data_error(sta));
            }
            if ((sta & k_sta_dataend) && (sta & k_sta_dbckend))
            {
                break;
            }
            if (++wait_count > k_cmd_timeout)
            {
                sdio_cleanup();
                return ::hephaestus::hal::sdio_error::timeout;
            }
        }
        return ::hephaestus::hal::sdio_error::ok;
    }

    void finish_transfer() noexcept override
    {
        sdio_reg(k_dctrl) = 0;
        sdio_reg(k_icr) = k_icr_clear_all;
        m_use_dma = false;
        m_dma_failed_need_retry = false;
    }

    void abort_transfer() noexcept override
    {
        stop_sdio_dma();
        sdio_cleanup();
        m_use_dma = false;
        m_dma_failed_need_retry = false;
    }

    [[nodiscard]] bool dma_failed_need_retry() const noexcept
    {
        return m_dma_failed_need_retry;
    }

    void clear_dma_retry() noexcept
    {
        m_dma_failed_need_retry = false;
    }

private:
    std::uint32_t m_byte_count = 0;
    bool m_use_dma = false;
    bool m_dma_failed_need_retry = false;
};

f407_sdio_host g_host{};

} // namespace

namespace hephaestus
{
namespace hal
{
sdio_error sdio_hw_bringup() noexcept
{
    rcc_reg(k_rcc_apb2enr) |= (1u << 11);
    config_gpio_pins();
    sdio_reg(k_power) = 0x03;
    delay_ms(2);
    // Identification clock ≤400 kHz: CLKDIV=118 -> 48MHz/120.
    sdio_reg(k_clkcr) = 118u | (1u << 8);
    delay_ms(2);
    return sdio_error::ok;
}

sd_host& sdio_hw_host() noexcept
{
    return g_host;
}

void sdio_set_transfer_mode(sdio_transfer_mode mode)
{
    g_mode = mode;
}

sdio_transfer_mode sdio_get_transfer_mode()
{
    return g_mode;
}

std::uint32_t sdio_dma_fallback_count()
{
    return g_dma_fallback;
}

void sdio_hw_note_dma_fallback() noexcept
{
    ++g_dma_fallback;
}


sdio_error sdio_hw_idma_read_block(std::uint32_t /*addr*/, std::uint8_t* /*buf*/) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_idma_write_block(std::uint32_t /*addr*/,
                                    const std::uint8_t* /*buf*/) noexcept
{
    return sdio_error::unsupported;
}

void sdio_hw_set_card_info(const sdio_card_info& /*info*/, bool /*present*/) noexcept
{
}

bool sdio_hw_card_inserted() noexcept
{
    return true;
}

} // namespace hal
} // namespace hephaestus
