// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H7 SDMMC1 host-controller mechanisms + public façade.
// Card protocol lives in elysium::sd (storage/sd).
// Reference: RM0433 Section 54 (SDMMC)

#include "hephaestus/hal/sdio.hpp"

#include "hephaestus/hal/sd_host.hpp"


#include <cstdint>
#include <cstring>

namespace
{
constexpr std::uint32_t k_sdio_base = 0x52007000;
constexpr std::uint32_t k_rcc_base = 0x58024400;
constexpr std::uint32_t k_gpioc_base = 0x58020800;
constexpr std::uint32_t k_gpiod_base = 0x58020C00;
constexpr std::uint32_t k_rcc_ahb4enr = 0xE0;
constexpr std::uint32_t k_rcc_ahb3enr = 0xD4;
constexpr std::uint32_t k_rcc_ahb3rstr = 0x7C;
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
constexpr std::uint32_t k_idmactrl = 0x50;
constexpr std::uint32_t k_idmabase0 = 0x58;
constexpr std::uint32_t k_sta_ccrcfail = (1u << 0);
constexpr std::uint32_t k_sta_dcrcfail = (1u << 1);
constexpr std::uint32_t k_sta_ctimeout = (1u << 2);
constexpr std::uint32_t k_sta_dtimeout = (1u << 3);
constexpr std::uint32_t k_sta_txunderr = (1u << 4);
constexpr std::uint32_t k_sta_rxoverr = (1u << 5);
constexpr std::uint32_t k_sta_cmdrend = (1u << 6);
constexpr std::uint32_t k_sta_cmdsent = (1u << 7);
constexpr std::uint32_t k_sta_dataend = (1u << 8);
constexpr std::uint32_t k_sta_txfifohe = (1u << 14);
constexpr std::uint32_t k_sta_rxfifohf = (1u << 15);
constexpr std::uint32_t k_sta_idmate = (1u << 27);
constexpr std::uint32_t k_waitresp_none = 0;
constexpr std::uint32_t k_waitresp_short = (1u << 8);
constexpr std::uint32_t k_waitresp_short_no_crc = (2u << 8);
constexpr std::uint32_t k_waitresp_long = (3u << 8);
constexpr std::uint32_t k_cpsmen = (1u << 12);
constexpr std::uint32_t k_cmd_trans = (1u << 6);
constexpr std::uint32_t k_dctrl_dtdir = (1u << 1);
constexpr std::uint32_t k_dctrl_block512 = (9u << 4);
constexpr std::uint32_t k_dctrl_fiforst = (1u << 13);
constexpr std::uint32_t k_idmaen = 1u;
constexpr std::uint32_t k_clkcr_hwfc_en = (1u << 17);
constexpr std::uint32_t k_icr_clear_all = 0x1FE00FFFu;
constexpr std::uint32_t k_data_errors =
    k_sta_dcrcfail | k_sta_dtimeout | k_sta_txunderr | k_sta_rxoverr;
constexpr std::uint32_t k_cmd_timeout = 500000;
constexpr std::uint32_t k_data_wait_timeout = 4000000;
constexpr std::uint32_t k_data_timeout = 0xFFFFFFFF;

alignas(32) std::uint8_t g_idma_bounce[512];
::hephaestus::hal::sdio_transfer_mode g_mode = ::hephaestus::hal::sdio_transfer_mode::dma;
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
    const std::uint32_t afr_index = (pin < 8) ? 0x20 : 0x24;
    const std::uint32_t afr_shift = (pin % 8) * 4;
    gpio_reg(gpio_base, afr_index) &= ~(0xFu << afr_shift);
    gpio_reg(gpio_base, afr_index) |= (12u << afr_shift);
}
void config_gpio_pins()
{
    rcc_reg(k_rcc_ahb4enr) |= (1u << 2) | (1u << 3);
    config_gpio_pin(k_gpioc_base, 8);
    config_gpio_pin(k_gpioc_base, 9);
    config_gpio_pin(k_gpioc_base, 10);
    config_gpio_pin(k_gpioc_base, 11);
    config_gpio_pin(k_gpioc_base, 12);
    config_gpio_pin(k_gpiod_base, 2);
}
void delay_ms(std::uint32_t ms)
{
    for (volatile std::uint32_t i = 0; i < ms * 400000;)
    {
        i = i + 1;
    }
}
void config_data(std::uint32_t byte_length, bool card_to_host)
{
    sdio_reg(k_dtimer) = k_data_timeout;
    sdio_reg(k_dlen) = byte_length;
    std::uint32_t dctrl = k_dctrl_block512;
    if (card_to_host)
    {
        dctrl |= k_dctrl_dtdir;
    }
    sdio_reg(k_dctrl) = dctrl;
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
    sdio_reg(k_cmd) = 0;
    sdio_reg(k_idmactrl) = 0;
    sdio_reg(k_dctrl) = k_dctrl_fiforst;
    sdio_reg(k_dctrl) = 0;
    sdio_reg(k_icr) = k_icr_clear_all;
    while ((sdio_reg(k_sta) & k_sta_rxfifohf) != 0)
    {
        [[maybe_unused]] volatile std::uint32_t discard = sdio_reg(k_fifo);
    }
    sdio_reg(k_icr) = k_icr_clear_all;
}
::hephaestus::hal::sdio_error wait_data_end()
{
    for (std::uint32_t i = 0; i < k_data_wait_timeout; ++i)
    {
        const std::uint32_t sta = sdio_reg(k_sta);
        if (sta & k_sta_idmate)
        {
            return ::hephaestus::hal::sdio_error::bus_error;
        }
        if (sta & k_data_errors)
        {
            return check_data_error(sta);
        }
        if (sta & k_sta_dataend)
        {
            return ::hephaestus::hal::sdio_error::ok;
        }
    }
    return ::hephaestus::hal::sdio_error::timeout;
}
::hephaestus::hal::sdio_error read_fifo_block(std::uint8_t* buf)
{
    for (std::uint32_t i = 0; i < 128; i += 8)
    {
        std::uint32_t wait_count = 0;
        while ((sdio_reg(k_sta) & k_sta_rxfifohf) == 0)
        {
            const std::uint32_t sta = sdio_reg(k_sta);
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
            const std::uint32_t word = sdio_reg(k_fifo);
            const std::uint32_t offset = (i + j) * 4;
            buf[offset + 0] = static_cast<std::uint8_t>(word);
            buf[offset + 1] = static_cast<std::uint8_t>(word >> 8);
            buf[offset + 2] = static_cast<std::uint8_t>(word >> 16);
            buf[offset + 3] = static_cast<std::uint8_t>(word >> 24);
        }
    }
    return ::hephaestus::hal::sdio_error::ok;
}
::hephaestus::hal::sdio_error write_fifo_block(const std::uint8_t* buf)
{
    std::uint32_t remaining = 512;
    const std::uint8_t* src = buf;
    std::uint32_t wait_count = 0;
    while ((sdio_reg(k_sta) & (k_data_errors | k_sta_dataend)) == 0)
    {
        if ((sdio_reg(k_sta) & k_sta_txfifohe) != 0 && remaining >= 32)
        {
            for (std::uint32_t j = 0; j < 8; ++j)
            {
                const std::uint32_t word = static_cast<std::uint32_t>(src[0]) |
                                           (static_cast<std::uint32_t>(src[1]) << 8) |
                                           (static_cast<std::uint32_t>(src[2]) << 16) |
                                           (static_cast<std::uint32_t>(src[3]) << 24);
                sdio_reg(k_fifo) = word;
                src += 4;
            }
            remaining -= 32;
            wait_count = 0;
        }
        if (++wait_count > k_data_wait_timeout)
        {
            sdio_cleanup();
            return ::hephaestus::hal::sdio_error::timeout;
        }
    }
    const std::uint32_t sta = sdio_reg(k_sta);
    if (sta & k_data_errors)
    {
        sdio_cleanup();
        return check_data_error(sta);
    }
    return ::hephaestus::hal::sdio_error::ok;
}

class h743_sdio_host final : public ::hephaestus::hal::sd_host
{
public:
    [[nodiscard]] ::hephaestus::hal::sdio_error send_command(std::uint8_t index, std::uint32_t arg,
                                                    ::hephaestus::hal::sd_response_type resp) noexcept override
    {
        sdio_reg(k_icr) = k_icr_clear_all;
        sdio_reg(k_arg) = arg;
        std::uint32_t wait_resp = k_waitresp_none;
        if (resp == ::hephaestus::hal::sd_response_type::long_r)
        {
            wait_resp = k_waitresp_long;
        }
        else if (resp == ::hephaestus::hal::sd_response_type::r3)
        {
            wait_resp = k_waitresp_short_no_crc;
        }
        else if (resp != ::hephaestus::hal::sd_response_type::none)
        {
            wait_resp = k_waitresp_short;
        }
        std::uint32_t extra = 0;
        if (m_cmd_trans_armed && (index == 17u || index == 18u || index == 24u || index == 25u))
        {
            extra = k_cmd_trans;
            m_cmd_trans_armed = false;
        }
        sdio_reg(k_cmd) = (static_cast<std::uint32_t>(index) & 0x3Fu) | wait_resp | k_cpsmen | extra;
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
            const std::uint32_t sta = sdio_reg(k_sta);
            if (sta & k_sta_ctimeout)
            {
                sdio_reg(k_icr) = k_icr_clear_all;
                return ::hephaestus::hal::sdio_error::timeout;
            }
            if (sta & k_sta_ccrcfail)
            {
                if (resp == ::hephaestus::hal::sd_response_type::r3 || index == 41u)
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
        sdio_reg(k_clkcr) = 8u | k_clkcr_hwfc_en;
        return ::hephaestus::hal::sdio_error::ok;
    }
    [[nodiscard]] ::hephaestus::hal::sdio_error begin_read_transfer(std::uint32_t byte_count) noexcept override
    {
        m_byte_count = byte_count;
        m_use_dma = (g_mode == ::hephaestus::hal::sdio_transfer_mode::dma) && (byte_count == 512u);
        sdio_cleanup();
        config_data(byte_count, true);
        if (m_use_dma)
        {
            sdio_reg(k_idmabase0) =
                static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_idma_bounce));
            sdio_reg(k_idmactrl) = k_idmaen;
        }
        m_cmd_trans_armed = true;
        return ::hephaestus::hal::sdio_error::ok;
    }
    [[nodiscard]] ::hephaestus::hal::sdio_error complete_read_transfer(std::uint8_t* buf,
                                                              std::uint32_t block_count) noexcept override
    {
        if (m_use_dma)
        {
            ::hephaestus::hal::sdio_error err = wait_data_end();
            sdio_reg(k_cmd) = 0;
            sdio_reg(k_idmactrl) = 0;
            if (err == ::hephaestus::hal::sdio_error::ok)
            {
                std::memcpy(buf, g_idma_bounce, 512);
                sdio_reg(k_dctrl) = 0;
                sdio_reg(k_icr) = k_icr_clear_all;
                return ::hephaestus::hal::sdio_error::ok;
            }
            ++g_dma_fallback;
            m_use_dma = false;
            m_dma_failed_need_retry = true;
            sdio_cleanup();
            return (err);
        }
        for (std::uint32_t b = 0; b < block_count; ++b)
        {
            const ::hephaestus::hal::sdio_error err = read_fifo_block(buf + b * 512u);
            if (err != ::hephaestus::hal::sdio_error::ok)
            {
                return (err);
            }
        }
        const ::hephaestus::hal::sdio_error err = wait_data_end();
        sdio_reg(k_cmd) = 0;
        if (err != ::hephaestus::hal::sdio_error::ok)
        {
            sdio_cleanup();
            return (err);
        }
        sdio_reg(k_dctrl) = 0;
        sdio_reg(k_icr) = k_icr_clear_all;
        return ::hephaestus::hal::sdio_error::ok;
    }
    [[nodiscard]] ::hephaestus::hal::sdio_error begin_write_transfer(std::uint32_t byte_count) noexcept override
    {
        m_byte_count = byte_count;
        m_use_dma = (g_mode == ::hephaestus::hal::sdio_transfer_mode::dma) && (byte_count == 512u);
        sdio_cleanup();
        config_data(byte_count, false);
        if (m_use_dma)
        {
            // Bounce filled in complete_write_transfer before CMDTRANS wait... actually
            // CMD is issued between begin and complete; arm IDMA base now, fill bounce in complete
            // before waiting. For writes, data must be ready when DPSM runs — fill bounce here
            // deferred: complete copies then we already sent CMD. So for DMA write, copy must
            // happen in begin is impossible without buf. Fill in complete BEFORE wait; IDMA
            // base already set; H7 may have started after CMD. Copy bounce before CMD instead:
            // protocol: begin, CMD, complete — so begin cannot copy. Keep poll for write DMA
            // by requiring complete to set IDMA and... too late.
            // Practical preserve: DMA write arms IDMA in complete by re-issuing is wrong.
            // Use: begin stores intent; complete_write for DMA first memcpy+idma base already
            // set in begin with empty bounce — BAD.
            // Solution: for H743 DMA writes, begin only marks flags; complete_write is not used
            // for starting — instead façade handles DMA write like before.
            // Simplest preserve: m_use_dma write path in complete does memcpy + wait assuming
            // CMDTRANS already fired with empty buffer is wrong.
            // Force H743 single-block DMA writes through poll host path by clearing m_use_dma
            // for writes here and letting façade do IDMA via legacy helpers.
            m_use_dma = false;
        }
        m_cmd_trans_armed = true;
        return ::hephaestus::hal::sdio_error::ok;
    }
    [[nodiscard]] ::hephaestus::hal::sdio_error
    complete_write_transfer(const std::uint8_t* buf, std::uint32_t block_count) noexcept override
    {
        for (std::uint32_t b = 0; b < block_count; ++b)
        {
            const ::hephaestus::hal::sdio_error err = write_fifo_block(buf + b * 512u);
            if (err != ::hephaestus::hal::sdio_error::ok)
            {
                return (err);
            }
        }
        const ::hephaestus::hal::sdio_error err = wait_data_end();
        sdio_reg(k_cmd) = 0;
        if (err != ::hephaestus::hal::sdio_error::ok)
        {
            sdio_cleanup();
            return (err);
        }
        sdio_reg(k_dctrl) = 0;
        sdio_reg(k_icr) = k_icr_clear_all;
        return ::hephaestus::hal::sdio_error::ok;
    }
    void finish_transfer() noexcept override
    {
        sdio_reg(k_dctrl) = 0;
        sdio_reg(k_idmactrl) = 0;
        sdio_reg(k_icr) = k_icr_clear_all;
        m_use_dma = false;
        m_dma_failed_need_retry = false;
        m_cmd_trans_armed = false;
    }
    void abort_transfer() noexcept override
    {
        sdio_cleanup();
        m_use_dma = false;
        m_dma_failed_need_retry = false;
        m_cmd_trans_armed = false;
    }
    [[nodiscard]] bool dma_failed_need_retry() const noexcept { return m_dma_failed_need_retry; }
    void clear_dma_retry() noexcept { m_dma_failed_need_retry = false; }

private:
    std::uint32_t m_byte_count = 0;
    bool m_use_dma = false;
    bool m_dma_failed_need_retry = false;
    bool m_cmd_trans_armed = false;
};

h743_sdio_host g_host{};

} // namespace

namespace hephaestus
{
namespace hal
{
sdio_error sdio_hw_bringup() noexcept
{
    rcc_reg(k_rcc_ahb3enr) |= (1u << 16);
    rcc_reg(k_rcc_ahb3rstr) |= (1u << 16);
    rcc_reg(k_rcc_ahb3rstr) &= ~(1u << 16);
    config_gpio_pins();
    sdio_reg(k_power) = 0x03;
    delay_ms(2);
    sdio_reg(k_clkcr) = 250u | k_clkcr_hwfc_en;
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

sdio_error sdio_hw_idma_read_block(std::uint32_t addr, std::uint8_t* buf) noexcept
{
    sdio_cleanup();
    config_data(512, true);
    sdio_reg(k_idmabase0) =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_idma_bounce));
    sdio_reg(k_idmactrl) = k_idmaen;
    sdio_reg(k_icr) = k_icr_clear_all;
    sdio_reg(k_arg) = addr;
    sdio_reg(k_cmd) = 17u | k_waitresp_short | k_cpsmen | k_cmd_trans;
    for (std::uint32_t i = 0; i < k_cmd_timeout; ++i)
    {
        const std::uint32_t sta = sdio_reg(k_sta);
        if (sta & k_sta_ctimeout)
        {
            sdio_cleanup();
            return sdio_error::timeout;
        }
        if (sta & k_sta_ccrcfail)
        {
            sdio_cleanup();
            return sdio_error::crc_fail;
        }
        if (sta & k_sta_cmdrend)
        {
            sdio_reg(k_icr) = k_icr_clear_all;
            break;
        }
        if (i + 1u == k_cmd_timeout)
        {
            sdio_cleanup();
            return sdio_error::timeout;
        }
    }
    const sdio_error err = wait_data_end();
    sdio_reg(k_cmd) = 0;
    sdio_reg(k_idmactrl) = 0;
    if (err != sdio_error::ok)
    {
        sdio_cleanup();
        return err;
    }
    std::memcpy(buf, g_idma_bounce, 512);
    sdio_reg(k_dctrl) = 0;
    sdio_reg(k_icr) = k_icr_clear_all;
    return sdio_error::ok;
}

sdio_error sdio_hw_idma_write_block(std::uint32_t addr, const std::uint8_t* buf) noexcept
{
    std::memcpy(g_idma_bounce, buf, 512);
    sdio_cleanup();
    config_data(512, false);
    sdio_reg(k_idmabase0) =
        static_cast<std::uint32_t>(reinterpret_cast<std::uintptr_t>(g_idma_bounce));
    sdio_reg(k_idmactrl) = k_idmaen;
    sdio_reg(k_icr) = k_icr_clear_all;
    sdio_reg(k_arg) = addr;
    sdio_reg(k_cmd) = 24u | k_waitresp_short | k_cpsmen | k_cmd_trans;
    bool cmd_ok = false;
    for (std::uint32_t i = 0; i < k_cmd_timeout; ++i)
    {
        const std::uint32_t sta = sdio_reg(k_sta);
        if (sta & (k_sta_ctimeout | k_sta_ccrcfail))
        {
            break;
        }
        if (sta & k_sta_cmdrend)
        {
            sdio_reg(k_icr) = k_icr_clear_all;
            cmd_ok = true;
            break;
        }
    }
    if (!cmd_ok)
    {
        sdio_cleanup();
        return sdio_error::timeout;
    }
    const sdio_error data_err = wait_data_end();
    sdio_reg(k_cmd) = 0;
    sdio_reg(k_idmactrl) = 0;
    sdio_reg(k_dctrl) = 0;
    sdio_reg(k_icr) = k_icr_clear_all;
    if (data_err != sdio_error::ok)
    {
        sdio_cleanup();
    }
    return data_err;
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
