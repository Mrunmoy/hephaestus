// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Physical STM32H743 SDMMC1 multi-block IDMA & polled CMD25 qualification suite (Board H7-A).

#include "common/stm32_suite_common.hpp"
#include "hephaestus/drivers/sd_driver.hpp"
#include "hephaestus/hal/clock_us.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "hephaestus/hal/sdio.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

constexpr std::uintptr_t k_scb_ccr = 0xE000ED14U;
constexpr std::uintptr_t k_ccsidr = 0xE000ED80U;
constexpr std::uintptr_t k_csselr = 0xE000ED84U;
constexpr std::uintptr_t k_dcisw = 0xE000EF60U;

constexpr std::array<std::uint32_t, 7U> k_sector_counts{1U, 2U, 4U, 8U, 16U, 32U, 64U};
constexpr std::uint32_t k_max_sectors = 64U;
constexpr std::uint32_t k_block_bytes = 512U;
constexpr std::uint32_t k_scratch_lba = 65536U;
constexpr std::uint32_t k_scratch_span = 4096U;
constexpr std::uint32_t k_bench_samples = 1000U;
constexpr std::uint32_t k_before_samples = 16U;
#ifndef HEPHAESTUS_SDMMC_ENDURANCE_SECONDS
#define HEPHAESTUS_SDMMC_ENDURANCE_SECONDS 0U
#endif
constexpr std::uint64_t k_endurance_seconds =
    static_cast<std::uint64_t>(HEPHAESTUS_SDMMC_ENDURANCE_SECONDS);
constexpr std::size_t k_endurance_lat_cap = (k_endurance_seconds > 0U) ? 4096U : 1U;

struct guarded_io_buffers
{
    alignas(32) std::array<std::uint8_t, 64U> pre_sentinel{};
    alignas(32) std::array<std::uint8_t, k_max_sectors * k_block_bytes> tx{};
    alignas(32) std::array<std::uint8_t, 64U> mid_sentinel{};
    alignas(32) std::array<std::uint8_t, k_max_sectors * k_block_bytes> rx{};
    alignas(32) std::array<std::uint8_t, 64U> post_sentinel{};
};

guarded_io_buffers g_io{};
alignas(32) std::array<std::uint8_t, k_max_sectors * k_block_bytes> g_ref{};
std::array<std::uint32_t, k_bench_samples> g_lat_rd{};
std::array<std::uint32_t, k_bench_samples> g_lat_wr{};
std::array<std::uint32_t, k_endurance_lat_cap> g_end_lat{};

volatile std::uint32_t& mmio_reg(std::uintptr_t addr) noexcept
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

void enable_dcache() noexcept
{
    mmio_reg(k_csselr) = 0U;
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
    const std::uint32_t ccsidr = mmio_reg(k_ccsidr);
    const std::uint32_t sets = (ccsidr >> 13U) & 0x7FFFU;
    const std::uint32_t ways = (ccsidr >> 3U) & 0x3FFU;
    for (std::uint32_t set = 0U; set <= sets; ++set)
    {
        for (std::uint32_t way = 0U; way <= ways; ++way)
        {
            mmio_reg(k_dcisw) = (set << 5U) | (way << 30U);
        }
    }
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
    mmio_reg(k_scb_ccr) |= (1U << 16U);
    __asm volatile("dsb" ::: "memory");
    __asm volatile("isb" ::: "memory");
}

void log_str(const char* s) noexcept
{
    hephaestus::hw_test::write_str(hephaestus::hal::uart_id::usart1, s);
}

void log_u32(std::uint32_t v) noexcept
{
    hephaestus::hw_test::write_u32(hephaestus::hal::uart_id::usart1, v);
}

void log_u64(std::uint64_t v) noexcept
{
    if (v == 0U)
    {
        hephaestus::hal::uart_put_char(hephaestus::hal::uart_id::usart1, '0');
        return;
    }
    std::array<char, 24U> buf{};
    std::size_t pos = 0U;
    while (v > 0U && pos < buf.size())
    {
        buf[pos++] = static_cast<char>('0' + (v % 10ULL));
        v /= 10ULL;
    }
    while (pos > 0U)
    {
        --pos;
        hephaestus::hal::uart_put_char(hephaestus::hal::uart_id::usart1, buf[pos]);
    }
}

void log_hex32(std::uint32_t v) noexcept
{
    hephaestus::hw_test::write_hex32(hephaestus::hal::uart_id::usart1, v);
}

void log_mib_s(std::uint64_t bytes, std::uint64_t total_us) noexcept
{
    if (total_us == 0U)
    {
        log_str("0.00");
        return;
    }
    // (bytes / 1048576) / (total_us / 1e6) -> scale by 100 for 2 decimals.
    const std::uint64_t num = bytes * 1000000ULL * 100ULL;
    const std::uint64_t den = total_us * 1048576ULL;
    const std::uint64_t scaled = num / den;
    const std::uint32_t whole = static_cast<std::uint32_t>(scaled / 100ULL);
    const std::uint32_t frac = static_cast<std::uint32_t>(scaled % 100ULL);
    log_u32(whole);
    log_str(".");
    if (frac < 10U)
    {
        log_str("0");
    }
    log_u32(frac);
}

std::uint32_t crc32_ieee(const std::uint8_t* data, std::size_t len) noexcept
{
    std::uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t i = 0U; i < len; ++i)
    {
        crc ^= data[i];
        for (std::uint32_t b = 0U; b < 8U; ++b)
        {
            const std::uint32_t mask = (crc & 1U) != 0U ? 0xEDB88320U : 0U;
            crc = (crc >> 1U) ^ mask;
        }
    }
    return ~crc;
}

void fill_pattern(std::uint8_t* dst, std::size_t len, std::uint32_t seed) noexcept
{
    for (std::size_t i = 0U; i < len; ++i)
    {
        dst[i] = static_cast<std::uint8_t>((i * 41U + seed * 17U + 0x5AU) & 0xFFU);
    }
}

void init_sentinels() noexcept
{
    for (std::size_t i = 0U; i < 64U; ++i)
    {
        g_io.pre_sentinel[i] = static_cast<std::uint8_t>(0xA5U ^ static_cast<std::uint8_t>(i));
        g_io.mid_sentinel[i] = static_cast<std::uint8_t>(0x5AU ^ static_cast<std::uint8_t>(i));
        g_io.post_sentinel[i] = static_cast<std::uint8_t>(0x3CU ^ static_cast<std::uint8_t>(i));
    }
}

bool check_sentinels() noexcept
{
    for (std::size_t i = 0U; i < 64U; ++i)
    {
        if (g_io.pre_sentinel[i] !=
                static_cast<std::uint8_t>(0xA5U ^ static_cast<std::uint8_t>(i)) ||
            g_io.mid_sentinel[i] !=
                static_cast<std::uint8_t>(0x5AU ^ static_cast<std::uint8_t>(i)) ||
            g_io.post_sentinel[i] !=
                static_cast<std::uint8_t>(0x3CU ^ static_cast<std::uint8_t>(i)))
        {
            return false;
        }
    }
    return true;
}

struct sd_card_ctx
{
    std::uint32_t rca{0U};
    std::uint32_t block_count{0U};
    bool high_capacity{false};
};

std::uint32_t card_addr(const sd_card_ctx& card, std::uint32_t lba) noexcept
{
    return card.high_capacity ? lba : (lba * k_block_bytes);
}

bool init_sd_card(hephaestus::drivers::stm32_sdmmc_h7& drv, sd_card_ctx& out) noexcept
{
    if (drv.bringup() != hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    if (drv.send_command(0U, 0U, hephaestus::hal::sd_response_type::none) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    if (drv.send_command(8U, 0x000001AAU, hephaestus::hal::sd_response_type::short_r) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    if ((drv.response(0U) & 0xFFFU) != 0x1AAU)
    {
        return false;
    }

    bool ready = false;
    bool hc = false;
    for (std::uint32_t i = 0U; i < 1000U; ++i)
    {
        if (drv.send_command(55U, 0U, hephaestus::hal::sd_response_type::short_r) !=
            hephaestus::hal::sdio_error::ok)
        {
            return false;
        }
        if (drv.send_command(41U, 0x40300000U, hephaestus::hal::sd_response_type::r3) !=
            hephaestus::hal::sdio_error::ok)
        {
            return false;
        }
        const std::uint32_t ocr = drv.response(0U);
        if ((ocr & (1U << 31U)) != 0U)
        {
            ready = true;
            hc = (ocr & (1U << 30U)) != 0U;
            break;
        }
    }
    if (!ready)
    {
        return false;
    }
    if (drv.send_command(2U, 0U, hephaestus::hal::sd_response_type::long_r) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    if (drv.send_command(3U, 0U, hephaestus::hal::sd_response_type::short_r) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    const std::uint32_t rca = (drv.response(0U) >> 16U) & 0xFFFFU;
    if (drv.send_command(9U, rca << 16U, hephaestus::hal::sd_response_type::long_r) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    const std::uint32_t csd1 = drv.response(1U);
    const std::uint32_t csd2 = drv.response(2U);
    std::uint32_t blocks = 0U;
    if (hc)
    {
        const std::uint32_t c_size = ((csd1 & 0x3FU) << 16U) | ((csd2 >> 16U) & 0xFFFFU);
        blocks = (c_size + 1U) * 1024U;
    }
    if (drv.send_command(7U, rca << 16U, hephaestus::hal::sd_response_type::short_r) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    if (drv.set_data_clock() != hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    if (!hc)
    {
        if (drv.send_command(16U, 512U, hephaestus::hal::sd_response_type::short_r) !=
            hephaestus::hal::sdio_error::ok)
        {
            return false;
        }
    }
    if (drv.send_command(55U, rca << 16U, hephaestus::hal::sd_response_type::short_r) !=
            hephaestus::hal::sdio_error::ok ||
        drv.send_command(6U, 2U, hephaestus::hal::sd_response_type::short_r) !=
            hephaestus::hal::sdio_error::ok ||
        drv.set_bus_width_4bit(true) != hephaestus::hal::sdio_error::ok)
    {
        return false;
    }

    out.rca = rca;
    out.block_count = blocks;
    out.high_capacity = hc;
    hephaestus::hal::sdio_card_info info{rca, blocks, k_block_bytes, hc};
    hephaestus::hal::sdio_hw_set_card_info(info, true);
    return true;
}

bool wait_card_tran(hephaestus::hal::sd_host& host, std::uint32_t rca) noexcept
{
    for (std::uint32_t i = 0U; i < 200000U; ++i)
    {
        if (host.send_command(13U, rca << 16U, hephaestus::hal::sd_response_type::short_r) ==
            hephaestus::hal::sdio_error::ok)
        {
            const std::uint32_t st = host.response(0U);
            if (((st >> 9U) & 0xFU) == 4U && (st & (1U << 8U)) != 0U)
            {
                return true;
            }
        }
    }
    return false;
}

bool test_repeated_init(hephaestus::drivers::stm32_sdmmc_h7& drv, sd_card_ctx& card) noexcept
{
    sd_card_ctx first{};
    for (std::uint32_t i = 0U; i < 3U; ++i)
    {
        sd_card_ctx cur{};
        if (!init_sd_card(drv, cur))
        {
            return false;
        }
        if (i == 0U)
        {
            first = cur;
        }
        else if (cur.block_count != first.block_count || cur.high_capacity != first.high_capacity ||
                 cur.rca == 0U)
        {
            return false;
        }
    }
    card = first;
    log_str("[INIT] rca=");
    log_hex32(card.rca);
    log_str(" blocks=");
    log_u32(card.block_count);
    log_str(" hc=");
    log_u32(card.high_capacity ? 1U : 0U);
    log_str(" dcache=");
    log_u32((mmio_reg(k_scb_ccr) >> 16U) & 1U);
    log_str("\r\n");
    return card.block_count > (k_scratch_lba + k_scratch_span);
}

bool test_polled_cmd25(hephaestus::drivers::stm32_sdmmc_h7& drv, const sd_card_ctx& card) noexcept
{
    for (std::uint32_t sectors : k_sector_counts)
    {
        const std::size_t bytes = static_cast<std::size_t>(sectors) * k_block_bytes;
        const std::uint32_t lba = k_scratch_lba + sectors;
        const std::uint32_t caddr = card_addr(card, lba);
        fill_pattern(g_io.tx.data(), bytes, 0x10U + sectors);
        const std::uint32_t exp_crc = crc32_ieee(g_io.tx.data(), bytes);

        drv.abort_transfer();
        if (drv.begin_write_transfer(static_cast<std::uint32_t>(bytes)) !=
            hephaestus::hal::sdio_error::ok)
        {
            return false;
        }
        const std::uint8_t wcmd = (sectors > 1U) ? 25U : 24U;
        if (drv.send_command(wcmd, caddr, hephaestus::hal::sd_response_type::short_r) !=
            hephaestus::hal::sdio_error::ok)
        {
            drv.abort_transfer();
            return false;
        }
        if (drv.complete_write_transfer(g_io.tx.data(), sectors) != hephaestus::hal::sdio_error::ok)
        {
            if (sectors > 1U)
            {
                static_cast<void>(
                    drv.send_command(12U, 0U, hephaestus::hal::sd_response_type::short_r));
            }
            drv.abort_transfer();
            return false;
        }
        if (sectors > 1U && drv.send_command(12U, 0U, hephaestus::hal::sd_response_type::short_r) !=
                                hephaestus::hal::sdio_error::ok)
        {
            drv.abort_transfer();
            return false;
        }
        drv.finish_transfer();
        if (!wait_card_tran(drv, card.rca))
        {
            return false;
        }

        // Read back via polled/sd_host read and verify CRC32
        g_io.rx.fill(0U);
        drv.set_transfer_mode(hephaestus::hal::sdio_transfer_mode::poll);
        drv.abort_transfer();
        if (drv.begin_read_transfer(static_cast<std::uint32_t>(bytes)) !=
            hephaestus::hal::sdio_error::ok)
        {
            drv.set_transfer_mode(hephaestus::hal::sdio_transfer_mode::dma);
            return false;
        }
        const std::uint8_t rcmd = (sectors > 1U) ? 18U : 17U;
        if (drv.send_command(rcmd, caddr, hephaestus::hal::sd_response_type::short_r) !=
                hephaestus::hal::sdio_error::ok ||
            drv.complete_read_transfer(g_io.rx.data(), sectors) != hephaestus::hal::sdio_error::ok)
        {
            if (sectors > 1U)
            {
                static_cast<void>(
                    drv.send_command(12U, 0U, hephaestus::hal::sd_response_type::short_r));
            }
            drv.abort_transfer();
            drv.set_transfer_mode(hephaestus::hal::sdio_transfer_mode::dma);
            return false;
        }
        if (sectors > 1U)
        {
            static_cast<void>(
                drv.send_command(12U, 0U, hephaestus::hal::sd_response_type::short_r));
        }
        drv.finish_transfer();
        drv.set_transfer_mode(hephaestus::hal::sdio_transfer_mode::dma);
        if (sectors > 1U && !wait_card_tran(drv, card.rca))
        {
            return false;
        }

        const std::uint32_t got_crc = crc32_ieee(g_io.rx.data(), bytes);
        if (got_crc != exp_crc || !check_sentinels())
        {
            return false;
        }
    }
    return true;
}

bool test_guards_and_sentinels(const sd_card_ctx& card) noexcept
{
    const std::uint32_t caddr = card_addr(card, k_scratch_lba + 200U);

    // 1. Unaligned AXI SRAM (+1 and +4 under 32B D-cache) must return unsupported without fault.
    if (hephaestus::hal::sdio_hw_idma_read_blocks(caddr, g_io.rx.data() + 1U, 4U) !=
        hephaestus::hal::sdio_error::unsupported)
    {
        return false;
    }
    if (hephaestus::hal::sdio_hw_idma_read_blocks(caddr, g_io.rx.data() + 4U, 4U) !=
        hephaestus::hal::sdio_error::unsupported)
    {
        return false;
    }
    if (hephaestus::hal::sdio_hw_idma_write_blocks(caddr, g_io.tx.data() + 4U, 4U) !=
        hephaestus::hal::sdio_error::unsupported)
    {
        return false;
    }

    // 2. Non-AXI domains (DTCM, D2 SRAM1, D3 SRAM4) must be rejected cleanly before IDMA starts.
    auto* dtcm = reinterpret_cast<std::uint8_t*>(0x20000000U);
    auto* d2_sram = reinterpret_cast<std::uint8_t*>(0x30000000U);
    auto* d3_sram = reinterpret_cast<std::uint8_t*>(0x38000000U);
    if (hephaestus::hal::sdio_hw_idma_read_blocks(caddr, dtcm, 2U) !=
            hephaestus::hal::sdio_error::unsupported ||
        hephaestus::hal::sdio_hw_idma_read_blocks(caddr, d2_sram, 2U) !=
            hephaestus::hal::sdio_error::unsupported ||
        hephaestus::hal::sdio_hw_idma_read_blocks(caddr, d3_sram, 2U) !=
            hephaestus::hal::sdio_error::unsupported ||
        hephaestus::hal::sdio_hw_idma_write_blocks(caddr, dtcm, 2U) !=
            hephaestus::hal::sdio_error::unsupported ||
        hephaestus::hal::sdio_hw_idma_write_blocks(caddr, d2_sram, 2U) !=
            hephaestus::hal::sdio_error::unsupported)
    {
        return false;
    }

    // 3. Invalid block count (0 or > 65535) and null pointer.
    if (hephaestus::hal::sdio_hw_idma_read_blocks(caddr, g_io.rx.data(), 0U) !=
            hephaestus::hal::sdio_error::bus_error ||
        hephaestus::hal::sdio_hw_idma_write_blocks(caddr, nullptr, 4U) !=
            hephaestus::hal::sdio_error::bus_error)
    {
        return false;
    }

    // 4. D-cache coherency + adjacent sentinel check: dirty g_io.rx in CPU cache with wrong bytes,
    //    then read via IDMA and confirm both card data CRC and all 3 sentinels survive intact.
    const std::uint32_t sectors = 16U;
    const std::size_t bytes = sectors * k_block_bytes;
    fill_pattern(g_io.tx.data(), bytes, 0x77U);
    const std::uint32_t exp_crc = crc32_ieee(g_io.tx.data(), bytes);
    if (hephaestus::hal::sdio_hw_idma_write_blocks(caddr, g_io.tx.data(), sectors) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    // Poison g_io.rx in D-cache (dirty lines) without manual cache ops before idma_read_blocks.
    std::memset(g_io.rx.data(), 0xCC, bytes);
    init_sentinels();
    if (hephaestus::hal::sdio_hw_idma_read_blocks(caddr, g_io.rx.data(), sectors) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    const std::uint32_t got_crc = crc32_ieee(g_io.rx.data(), bytes);
    return got_crc == exp_crc && check_sentinels();
}

bool test_seq_nonseq_and_interop(hephaestus::drivers::stm32_sdmmc_h7& drv,
                                 const sd_card_ctx& card) noexcept
{
    // Mixed transfer sizes in reverse/jagged order + non-sequential LBAs
    constexpr std::array<std::uint32_t, 7U> k_jagged{64U, 1U, 32U, 2U, 16U, 4U, 8U};
    constexpr std::array<std::uint32_t, 7U> k_offsets{500U, 10U, 1200U, 300U, 900U, 50U, 1500U};

    for (std::size_t i = 0U; i < k_jagged.size(); ++i)
    {
        const std::uint32_t sectors = k_jagged[i];
        const std::size_t bytes = static_cast<std::size_t>(sectors) * k_block_bytes;
        const std::uint32_t lba = k_scratch_lba + k_offsets[i];
        const std::uint32_t caddr = card_addr(card, lba);

        fill_pattern(g_io.tx.data(), bytes, 0x33U + static_cast<std::uint32_t>(i));
        const std::uint32_t exp_crc = crc32_ieee(g_io.tx.data(), bytes);
        if (drv.idma_write_blocks(caddr, g_io.tx.data(), sectors) !=
            hephaestus::hal::sdio_error::ok)
        {
            return false;
        }

        // Verify via idma_read_blocks
        std::memset(g_io.rx.data(), 0x00, bytes);
        if (drv.idma_read_blocks(caddr, g_io.rx.data(), sectors) != hephaestus::hal::sdio_error::ok)
        {
            return false;
        }
        if (crc32_ieee(g_io.rx.data(), bytes) != exp_crc)
        {
            return false;
        }

        // Cross-check first and last sector with legacy single-block idma_read_block
        if (drv.idma_read_block(caddr, g_ref.data()) != hephaestus::hal::sdio_error::ok ||
            std::memcmp(g_ref.data(), g_io.tx.data(), k_block_bytes) != 0)
        {
            return false;
        }
        if (sectors > 1U)
        {
            const std::uint32_t last_caddr = card_addr(card, lba + sectors - 1U);
            if (drv.idma_read_block(last_caddr, g_ref.data()) != hephaestus::hal::sdio_error::ok ||
                std::memcmp(g_ref.data(), g_io.tx.data() + ((sectors - 1U) * k_block_bytes),
                            k_block_bytes) != 0)
            {
                return false;
            }
        }
    }

    // Also test legacy single-block write followed by multi-block idma_read_blocks
    const std::uint32_t seq_lba = k_scratch_lba + 2000U;
    fill_pattern(g_io.tx.data(), 4U * k_block_bytes, 0x99U);
    const std::uint32_t exp_seq_crc = crc32_ieee(g_io.tx.data(), 4U * k_block_bytes);
    for (std::uint32_t s = 0U; s < 4U; ++s)
    {
        if (drv.idma_write_block(card_addr(card, seq_lba + s),
                                 g_io.tx.data() + (s * k_block_bytes)) !=
                hephaestus::hal::sdio_error::ok ||
            !wait_card_tran(drv, card.rca))
        {
            return false;
        }
    }
    std::memset(g_io.rx.data(), 0x55, 4U * k_block_bytes);
    if (drv.idma_read_blocks(card_addr(card, seq_lba), g_io.rx.data(), 4U) !=
        hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    return crc32_ieee(g_io.rx.data(), 4U * k_block_bytes) == exp_seq_crc && check_sentinels();
}

bool test_error_abort_recovery(hephaestus::drivers::stm32_sdmmc_h7& drv,
                               const sd_card_ctx& card) noexcept
{
    // 1. Begin a transfer and abort before issuing command, then confirm immediate recovery.
    if (drv.begin_read_transfer(4096U) != hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    drv.abort_transfer();

    // 2. Out-of-range read and write (beyond card capacity) must fail cleanly without leaving
    //    host IDMA or card CSR wedged.
    const std::uint32_t bad_addr = card_addr(card, card.block_count + 1024U);
    if (drv.idma_read_blocks(bad_addr, g_io.rx.data(), 4U) == hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    if (drv.idma_write_blocks(bad_addr, g_io.tx.data(), 4U) == hephaestus::hal::sdio_error::ok)
    {
        return false;
    }

    // 3. Immediately perform a valid multi-block IDMA write + readback CRC32 check.
    const std::uint32_t caddr = card_addr(card, k_scratch_lba + 2200U);
    constexpr std::size_t k_bytes = 8U * k_block_bytes;
    fill_pattern(g_io.tx.data(), k_bytes, 0xABU);
    const std::uint32_t exp_crc = crc32_ieee(g_io.tx.data(), k_bytes);
    if (drv.idma_write_blocks(caddr, g_io.tx.data(), 8U) != hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    std::memset(g_io.rx.data(), 0U, k_bytes);
    if (drv.idma_read_blocks(caddr, g_io.rx.data(), 8U) != hephaestus::hal::sdio_error::ok)
    {
        return false;
    }
    return crc32_ieee(g_io.rx.data(), k_bytes) == exp_crc && check_sentinels();
}

bool run_benchmarks(hephaestus::drivers::stm32_sdmmc_h7& drv, const sd_card_ctx& card,
                    hephaestus::hw_test::suite_runner& runner) noexcept
{
    for (std::uint32_t sectors : k_sector_counts)
    {
        const std::size_t bytes = static_cast<std::size_t>(sectors) * k_block_bytes;
        const std::uint32_t base_lba = k_scratch_lba + 2500U;
        const std::uint32_t caddr = card_addr(card, base_lba);

        // BEFORE: single-block IDMA loop (idma_write_block + Tran wait, idma_read_block)
        std::uint64_t before_wr_total_us = 0U;
        std::uint64_t before_rd_total_us = 0U;
        for (std::uint32_t it = 0U; it < k_before_samples; ++it)
        {
            fill_pattern(g_io.tx.data(), bytes, 0x100U + it + sectors);
            const std::uint32_t tw0 = hephaestus::hal::clock_us();
            for (std::uint32_t s = 0U; s < sectors; ++s)
            {
                if (drv.idma_write_block(card_addr(card, base_lba + s),
                                         g_io.tx.data() + (s * k_block_bytes)) !=
                        hephaestus::hal::sdio_error::ok ||
                    !wait_card_tran(drv, card.rca))
                {
                    return false;
                }
            }
            before_wr_total_us += static_cast<std::uint64_t>(hephaestus::hal::clock_us() - tw0);

            const std::uint32_t tr0 = hephaestus::hal::clock_us();
            for (std::uint32_t s = 0U; s < sectors; ++s)
            {
                if (drv.idma_read_block(card_addr(card, base_lba + s),
                                        g_io.rx.data() + (s * k_block_bytes)) !=
                    hephaestus::hal::sdio_error::ok)
                {
                    return false;
                }
            }
            before_rd_total_us += static_cast<std::uint64_t>(hephaestus::hal::clock_us() - tr0);
            if (std::memcmp(g_io.tx.data(), g_io.rx.data(), bytes) != 0)
            {
                return false;
            }
        }

        // AFTER: multi-block hardware IDMA (idma_write_blocks + idma_read_blocks)
        const std::uint32_t xfer_start = drv.idma_transfer_count();
        std::uint64_t after_wr_total_us = 0U;
        std::uint64_t after_rd_total_us = 0U;
        for (std::uint32_t it = 0U; it < k_bench_samples; ++it)
        {
            fill_pattern(g_io.tx.data(), bytes, 0x500U + it + sectors);
            const std::uint32_t exp_crc = crc32_ieee(g_io.tx.data(), bytes);

            const std::uint32_t tw0 = hephaestus::hal::clock_us();
            const auto wrc =
                hephaestus::hal::sdio_hw_idma_write_blocks(caddr, g_io.tx.data(), sectors);
            const std::uint32_t wdt = hephaestus::hal::clock_us() - tw0;
            if (wrc != hephaestus::hal::sdio_error::ok)
            {
                return false;
            }
            g_lat_wr[it] = wdt;
            after_wr_total_us += wdt;

            const std::uint32_t tr0 = hephaestus::hal::clock_us();
            const auto rrc =
                hephaestus::hal::sdio_hw_idma_read_blocks(caddr, g_io.rx.data(), sectors);
            const std::uint32_t rdt = hephaestus::hal::clock_us() - tr0;
            if (rrc != hephaestus::hal::sdio_error::ok)
            {
                return false;
            }
            g_lat_rd[it] = rdt;
            after_rd_total_us += rdt;

            if (crc32_ieee(g_io.rx.data(), bytes) != exp_crc)
            {
                return false;
            }
        }
        const std::uint32_t xfer_delta = drv.idma_transfer_count() - xfer_start;

        std::sort(g_lat_wr.begin(), g_lat_wr.end());
        std::sort(g_lat_rd.begin(), g_lat_rd.end());

        const std::uint32_t w_p50 = g_lat_wr[(k_bench_samples * 50U) / 100U];
        const std::uint32_t w_p95 = g_lat_wr[(k_bench_samples * 95U) / 100U];
        const std::uint32_t w_p99 = g_lat_wr[(k_bench_samples * 99U) / 100U];
        const std::uint32_t w_p999 = g_lat_wr[(k_bench_samples * 999U) / 1000U];
        const std::uint32_t w_max = g_lat_wr[k_bench_samples - 1U];

        const std::uint32_t r_p50 = g_lat_rd[(k_bench_samples * 50U) / 100U];
        const std::uint32_t r_p95 = g_lat_rd[(k_bench_samples * 95U) / 100U];
        const std::uint32_t r_p99 = g_lat_rd[(k_bench_samples * 99U) / 100U];
        const std::uint32_t r_p999 = g_lat_rd[(k_bench_samples * 999U) / 1000U];
        const std::uint32_t r_max = g_lat_rd[k_bench_samples - 1U];

        const std::uint64_t before_bytes = static_cast<std::uint64_t>(bytes) * k_before_samples;
        const std::uint64_t after_bytes = static_cast<std::uint64_t>(bytes) * k_bench_samples;

        log_str("[BENCH sectors=");
        log_u32(sectors);
        log_str("] BEFORE_1BLK rd=");
        log_mib_s(before_bytes, before_rd_total_us);
        log_str(" MiB/s wr=");
        log_mib_s(before_bytes, before_wr_total_us);
        log_str(" MiB/s | AFTER_IDMA rd=");
        log_mib_s(after_bytes, after_rd_total_us);
        log_str(" MiB/s (P50=");
        log_u32(r_p50);
        log_str(" P95=");
        log_u32(r_p95);
        log_str(" P99=");
        log_u32(r_p99);
        log_str(" P99.9=");
        log_u32(r_p999);
        log_str(" max=");
        log_u32(r_max);
        log_str(" us) wr=");
        log_mib_s(after_bytes, after_wr_total_us);
        log_str(" MiB/s (P50=");
        log_u32(w_p50);
        log_str(" P95=");
        log_u32(w_p95);
        log_str(" P99=");
        log_u32(w_p99);
        log_str(" P99.9=");
        log_u32(w_p999);
        log_str(" max=");
        log_u32(w_max);
        log_str(" us) dma_xfers=");
        log_u32(xfer_delta);
        log_str(" fallbacks=");
        log_u32(hephaestus::hal::sdio_dma_fallback_count());
        log_str("\r\n");
    }

    runner.metric_u32("idma_total_xfers", drv.idma_transfer_count(), "xfers");
    runner.metric_u32("dma_fallbacks", hephaestus::hal::sdio_dma_fallback_count(), "count");
    return hephaestus::hal::sdio_dma_fallback_count() == 0U && check_sentinels();
}

struct endurance_slot
{
    std::uint32_t seed{0U};
    std::uint32_t crc{0U};
    std::uint16_t sectors{0U};
};

[[maybe_unused]] void log_endurance_checkpoint(
    std::uint64_t elapsed_s, std::uint64_t ops, std::uint64_t rd_bytes, std::uint64_t wr_bytes,
    std::uint64_t idma_xfers, std::uint32_t fallbacks, std::uint32_t injected_errs,
    std::uint32_t recovered_errs, std::uint32_t unexpected_errs, std::uint32_t integrity_violations,
    std::uint32_t sentinel_violations, std::size_t lat_count, std::uint32_t lat_max) noexcept
{
    std::uint32_t p50 = 0U;
    std::uint32_t p95 = 0U;
    std::uint32_t p99 = 0U;
    std::uint32_t p999 = 0U;
    if (lat_count > 0U)
    {
        std::sort(g_end_lat.begin(), g_end_lat.begin() + static_cast<std::ptrdiff_t>(lat_count));
        p50 = g_end_lat[(lat_count * 50U) / 100U];
        p95 = g_end_lat[(lat_count * 95U) / 100U];
        p99 = g_end_lat[(lat_count * 99U) / 100U];
        p999 = g_end_lat[(lat_count * 999U) / 1000U];
    }

    log_str("[ENDURANCE] elapsed_s=");
    log_u64(elapsed_s);
    log_str(" ops=");
    log_u64(ops);
    log_str(" rd_kib=");
    log_u64(rd_bytes / 1024ULL);
    log_str(" wr_kib=");
    log_u64(wr_bytes / 1024ULL);
    log_str(" idma_xfers=");
    log_u64(idma_xfers);
    log_str(" fallbacks=");
    log_u32(fallbacks);
    log_str(" injected_errs=");
    log_u32(injected_errs);
    log_str(" recovered_errs=");
    log_u32(recovered_errs);
    log_str(" unexpected_errs=");
    log_u32(unexpected_errs);
    log_str(" integrity_violations=");
    log_u32(integrity_violations);
    log_str(" sentinel_violations=");
    log_u32(sentinel_violations);
    log_str(" P50=");
    log_u32(p50);
    log_str(" P95=");
    log_u32(p95);
    log_str(" P99=");
    log_u32(p99);
    log_str(" P99.9=");
    log_u32(p999);
    log_str(" max=");
    log_u32(lat_max);
    log_str(" us\r\n");
}

[[maybe_unused]] bool run_endurance_loop(hephaestus::drivers::stm32_sdmmc_h7& drv,
                                         const sd_card_ctx& card, bool initial_qual_ok) noexcept
{
    if (!initial_qual_ok)
    {
        log_str("ENDURANCE VERDICT: FAIL\r\n");
        return false;
    }

    constexpr std::uint32_t k_end_base_lba = k_scratch_lba + 4096U;
    constexpr std::uint32_t k_end_slot_count = 64U;
    constexpr std::uint32_t k_end_slot_stride = 64U;
    constexpr std::uint64_t k_target_us = k_endurance_seconds * 1000000ULL;
    constexpr std::uint64_t k_checkpoint_period_us =
        (k_endurance_seconds >= 60ULL) ? 60000000ULL : 5000000ULL;
    constexpr std::uint64_t k_inject_period_us =
        (k_endurance_seconds >= 600ULL) ? 600000000ULL : 5000000ULL;

    std::array<endurance_slot, k_end_slot_count> slots{};

    std::uint32_t prev_tick = hephaestus::hal::clock_us();
    std::uint64_t elapsed_us = 0ULL;
    const auto advance_clock = [&]() noexcept
    {
        const std::uint32_t now = hephaestus::hal::clock_us();
        elapsed_us += static_cast<std::uint64_t>(static_cast<std::uint32_t>(now - prev_tick));
        prev_tick = now;
    };

    const std::uint32_t base_idma_xfers = drv.idma_transfer_count();
    std::uint64_t ops = 0ULL;
    std::uint64_t rd_bytes = 0ULL;
    std::uint64_t wr_bytes = 0ULL;
    std::uint32_t injected_errs = 0U;
    std::uint32_t recovered_errs = 0U;
    std::uint32_t unexpected_errs = 0U;
    std::uint32_t integrity_violations = 0U;
    std::uint32_t sentinel_violations = 0U;
    std::size_t lat_count = 0U;
    std::uint32_t lat_max = 0U;

    const auto record_lat = [&](std::uint32_t dt_us) noexcept
    {
        if (lat_count < g_end_lat.size())
        {
            g_end_lat[lat_count++] = dt_us;
        }
        if (dt_us > lat_max)
        {
            lat_max = dt_us;
        }
    };

    const auto verify_readback_slot = [&](std::uint32_t s_idx, const std::uint8_t* expected_buf,
                                          std::uint32_t expected_crc, std::uint32_t sectors,
                                          bool use_hal_fn) noexcept -> bool
    {
        const std::size_t bytes = static_cast<std::size_t>(sectors) * k_block_bytes;
        const std::uint32_t caddr = card_addr(card, k_end_base_lba + (s_idx * k_end_slot_stride));
        std::memset(g_io.rx.data(), 0xA5 ^ static_cast<int>(s_idx + ops), bytes);
        const std::uint32_t t0 = hephaestus::hal::clock_us();
        const auto rc =
            use_hal_fn ? hephaestus::hal::sdio_hw_idma_read_blocks(caddr, g_io.rx.data(), sectors)
                       : drv.idma_read_blocks(caddr, g_io.rx.data(), sectors);
        const std::uint32_t dt = hephaestus::hal::clock_us() - t0;
        advance_clock();
        ++ops;
        rd_bytes += bytes;
        record_lat(dt);

        if (rc != hephaestus::hal::sdio_error::ok)
        {
            ++unexpected_errs;
            drv.abort_transfer();
            return false;
        }
        if (crc32_ieee(g_io.rx.data(), bytes) != expected_crc ||
            std::memcmp(expected_buf, g_io.rx.data(), bytes) != 0)
        {
            ++integrity_violations;
            return false;
        }
        if (!check_sentinels())
        {
            ++sentinel_violations;
            return false;
        }
        return true;
    };

    log_str("[ENDURANCE] START target_s=");
    log_u64(k_endurance_seconds);
    log_str(" scratch_lba=");
    log_u32(k_end_base_lba);
    log_str(" slots=");
    log_u32(k_end_slot_count);
    log_str("\r\n");

    std::uint64_t next_checkpoint_us = k_checkpoint_period_us;
    std::uint64_t next_inject_us = k_inject_period_us;
    std::uint64_t wr_budget_us = 0ULL;
    std::uint32_t op_seq = 0U;

    while (elapsed_us < k_target_us)
    {
        const std::uint32_t sectors = k_sector_counts[op_seq % k_sector_counts.size()];
        const std::size_t bytes = static_cast<std::size_t>(sectors) * k_block_bytes;
        const std::uint32_t slot_idx = ((op_seq * 7U) + 3U) % k_end_slot_count;
        const std::uint32_t caddr =
            card_addr(card, k_end_base_lba + (slot_idx * k_end_slot_stride));
        const std::uint32_t seed = (op_seq * 131U) + sectors + slot_idx + 1U;
        const bool use_hal = (op_seq & 1U) == 0U;

        fill_pattern(g_io.tx.data(), bytes, seed);
        const std::uint32_t exp_crc = crc32_ieee(g_io.tx.data(), bytes);

        const std::uint32_t wt0 = hephaestus::hal::clock_us();
        const auto w_rc =
            use_hal ? hephaestus::hal::sdio_hw_idma_write_blocks(caddr, g_io.tx.data(), sectors)
                    : drv.idma_write_blocks(caddr, g_io.tx.data(), sectors);
        const std::uint32_t w_dt = hephaestus::hal::clock_us() - wt0;
        advance_clock();
        ++ops;
        wr_bytes += bytes;
        record_lat(w_dt);

        if (w_rc != hephaestus::hal::sdio_error::ok)
        {
            ++unexpected_errs;
            drv.abort_transfer();
        }
        else if (verify_readback_slot(slot_idx, g_io.tx.data(), exp_crc, sectors, !use_hal))
        {
            slots[slot_idx] = endurance_slot{seed, exp_crc, static_cast<std::uint16_t>(sectors)};
        }

        // Mixed read verification on an earlier written slot.
        const std::uint32_t mix_idx = (slot_idx + 17U + (op_seq % 47U)) % k_end_slot_count;
        if (slots[mix_idx].sectors > 0U)
        {
            const std::uint32_t rsec = slots[mix_idx].sectors;
            const std::size_t rbytes = static_cast<std::size_t>(rsec) * k_block_bytes;
            fill_pattern(g_ref.data(), rbytes, slots[mix_idx].seed);
            static_cast<void>(
                verify_readback_slot(mix_idx, g_ref.data(), slots[mix_idx].crc, rsec, use_hal));
        }

        // Periodic controlled error injection and verified recovery.
        if (elapsed_us >= next_inject_us)
        {
            next_inject_us += k_inject_period_us;
            const std::uint32_t mode = injected_errs % 3U;
            ++injected_errs;
            bool recovered = false;
            const std::uint32_t bad_addr = card_addr(card, card.block_count + 2048U);
            if (mode == 0U)
            {
                if (drv.begin_read_transfer(4096U) == hephaestus::hal::sdio_error::ok)
                {
                    drv.abort_transfer();
                    recovered = true;
                }
            }
            else if (mode == 1U)
            {
                recovered = drv.idma_read_blocks(bad_addr, g_io.rx.data(), 4U) !=
                            hephaestus::hal::sdio_error::ok;
            }
            else
            {
                const auto wr_oob = drv.idma_write_blocks(bad_addr, g_io.tx.data(), 4U);
                const auto unaligned =
                    hephaestus::hal::sdio_hw_idma_read_blocks(caddr, g_io.rx.data() + 4U, 4U);
                recovered = (wr_oob != hephaestus::hal::sdio_error::ok) &&
                            (unaligned == hephaestus::hal::sdio_error::unsupported);
            }

            if (recovered && slots[slot_idx].sectors > 0U)
            {
                fill_pattern(g_ref.data(), bytes, slots[slot_idx].seed);
                recovered = verify_readback_slot(slot_idx, g_ref.data(), slots[slot_idx].crc,
                                                 sectors, false);
            }
            if (recovered)
            {
                ++recovered_errs;
            }
            else
            {
                ++unexpected_errs;
            }
        }

        const auto maybe_emit_checkpoint = [&]() noexcept
        {
            while (elapsed_us >= next_checkpoint_us)
            {
                const std::uint64_t xfers =
                    static_cast<std::uint64_t>(drv.idma_transfer_count() - base_idma_xfers);
                log_endurance_checkpoint(elapsed_us / 1000000ULL, ops, rd_bytes, wr_bytes, xfers,
                                         hephaestus::hal::sdio_dma_fallback_count(), injected_errs,
                                         recovered_errs, unexpected_errs, integrity_violations,
                                         sentinel_violations, lat_count, lat_max);
                lat_count = 0U;
                lat_max = 0U;
                next_checkpoint_us += k_checkpoint_period_us;
            }
        };

        // Wear-conscious write pacing (~150 KiB/s average -> ~4.1 GiB over 8 hours).
        wr_budget_us += static_cast<std::uint64_t>(sectors) * 3333ULL;
        if (elapsed_us > wr_budget_us + 250000ULL)
        {
            wr_budget_us = elapsed_us - 250000ULL;
        }
        while (elapsed_us < wr_budget_us && elapsed_us < k_target_us)
        {
            advance_clock();
            maybe_emit_checkpoint();
        }

        maybe_emit_checkpoint();
        ++op_seq;
    }

    const std::uint32_t fallbacks = hephaestus::hal::sdio_dma_fallback_count();
    if (lat_count > 0U)
    {
        const std::uint64_t final_xfers =
            static_cast<std::uint64_t>(drv.idma_transfer_count() - base_idma_xfers);
        log_endurance_checkpoint(elapsed_us / 1000000ULL, ops, rd_bytes, wr_bytes, final_xfers,
                                 fallbacks, injected_errs, recovered_errs, unexpected_errs,
                                 integrity_violations, sentinel_violations, lat_count, lat_max);
    }

    const bool passed = (unexpected_errs == 0U) && (integrity_violations == 0U) &&
                        (sentinel_violations == 0U) && (fallbacks == 0U) &&
                        (recovered_errs == injected_errs) && (ops > 0ULL);
    log_str(passed ? "ENDURANCE VERDICT: PASS\r\n" : "ENDURANCE VERDICT: FAIL\r\n");
    return passed;
}

} // namespace

int main()
{
    enable_dcache();
    hephaestus::hw_test::init_stm32_usart1_console();
    hephaestus::hal::clock_us_init();
    init_sentinels();

    hephaestus::hw_test::suite_runner runner{hephaestus::hal::uart_id::usart1, "h743-sdmmc-qual"};
    runner.banner("Hephaestus H743 SDMMC1 Multi-Block IDMA Qualification");

    auto& host = hephaestus::hal::sdio_hw_host();
    auto& drv = static_cast<hephaestus::drivers::stm32_sdmmc_h7&>(host);

    sd_card_ctx card{};
    if (!runner.record("sd-repeated-init", test_repeated_init(drv, card)))
    {
        [[maybe_unused]] const bool ok = runner.summarize();
        if constexpr (k_endurance_seconds > 0U)
        {
            log_str("ENDURANCE VERDICT: FAIL\r\n");
        }
        while (true)
        {
            __asm volatile("wfi");
        }
    }

    runner.record("polled-cmd25-write-read", test_polled_cmd25(drv, card));
    runner.record("idma-guards-sentinels", test_guards_and_sentinels(card));
    runner.record("idma-seq-nonseq-interop", test_seq_nonseq_and_interop(drv, card));
    runner.record("idma-error-abort-recovery", test_error_abort_recovery(drv, card));
    runner.record("idma-bench-1-to-64-sectors", run_benchmarks(drv, card, runner));

    const bool qual_ok = runner.summarize();
    if constexpr (k_endurance_seconds > 0U)
    {
        static_cast<void>(run_endurance_loop(drv, card, qual_ok));
    }
    while (true)
    {
        __asm volatile("wfi");
    }
}
