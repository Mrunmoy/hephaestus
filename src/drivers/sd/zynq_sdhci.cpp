// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/cache.hpp"
#include "hephaestus/drivers/sd_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
constexpr std::uint32_t k_sdma_system_addr = 0x00U;
constexpr std::uint32_t k_sdma_boundary_512k = 7U << 12U;
constexpr std::uint32_t k_host_dma_sel_mask = 0x18U;
constexpr std::uint32_t k_blk_size_count = 0x04U;
constexpr std::uint32_t k_argument = 0x08U;
constexpr std::uint32_t k_xfer_mode_cmd = 0x0CU;
constexpr std::uint32_t k_response0 = 0x10U;
constexpr std::uint32_t k_response1 = 0x14U;
constexpr std::uint32_t k_response2 = 0x18U;
constexpr std::uint32_t k_response3 = 0x1CU;
constexpr std::uint32_t k_buffer = 0x20U;
constexpr std::uint32_t k_present_state = 0x24U;
constexpr std::uint32_t k_host_power = 0x28U;
constexpr std::uint32_t k_clock_timeout_reset = 0x2CU;
constexpr std::uint32_t k_int_status = 0x30U;
constexpr std::uint32_t k_int_status_en = 0x34U;
constexpr std::uint32_t k_int_signal_en = 0x38U;
constexpr std::uint32_t k_capabilities = 0x40U;

constexpr std::uint32_t k_ps_cmd_inhibit = 1U << 0U;
constexpr std::uint32_t k_ps_dat_inhibit = 1U << 1U;
// SD Host Controller Spec v3.00 §2.2.9. DAT Line Active.
constexpr std::uint32_t k_ps_dat_line_active = 1U << 2U;
constexpr std::uint32_t k_ps_buf_write_ready = 1U << 10U;
constexpr std::uint32_t k_ps_buf_read_ready = 1U << 11U;
constexpr std::uint32_t k_ps_card_inserted = 1U << 16U;
constexpr std::uint32_t k_ps_dat0_level = 1U << 20U;

constexpr std::uint32_t k_host_ctrl4_bit = 1U << 1U;
constexpr std::uint32_t k_host_cd_test_level = 1U << 6U;
constexpr std::uint32_t k_host_cd_test_enable = 1U << 7U;
constexpr std::uint32_t k_power_on330 = 0x0FU;

constexpr std::uint32_t k_clk_int_en = 1U << 0U;
constexpr std::uint32_t k_clk_int_stable = 1U << 1U;
constexpr std::uint32_t k_clk_sd_en = 1U << 2U;
constexpr std::uint32_t k_reset_all = 1U << 24U;
constexpr std::uint32_t k_reset_cmd = 1U << 25U;
constexpr std::uint32_t k_reset_dat = 1U << 26U;

constexpr std::uint32_t k_int_cmd_complete = 1U << 0U;
constexpr std::uint32_t k_int_xfer_complete = 1U << 1U;
constexpr std::uint32_t k_int_dma = 1U << 3U;
constexpr std::uint32_t k_int_buf_write_ready = 1U << 4U;
constexpr std::uint32_t k_int_buf_read_ready = 1U << 5U;
constexpr std::uint32_t k_int_error = 1U << 15U;
constexpr std::uint32_t k_int_cmd_timeout = 1U << 16U;
constexpr std::uint32_t k_int_cmd_crc = 1U << 17U;
constexpr std::uint32_t k_int_cmd_end_bit = 1U << 18U;
constexpr std::uint32_t k_int_cmd_index = 1U << 19U;
constexpr std::uint32_t k_int_data_timeout = 1U << 20U;
constexpr std::uint32_t k_int_data_crc = 1U << 21U;
constexpr std::uint32_t k_int_data_end_bit = 1U << 22U;

constexpr std::uint32_t k_int_status_enable_mask =
    k_int_cmd_complete | k_int_xfer_complete | k_int_dma | k_int_buf_write_ready |
    k_int_buf_read_ready | k_int_error | k_int_cmd_timeout | k_int_cmd_crc | k_int_cmd_end_bit |
    k_int_cmd_index | k_int_data_timeout | k_int_data_crc | k_int_data_end_bit;

constexpr std::uint32_t k_trns_dma_en = 1U << 0U;
constexpr std::uint32_t k_trns_blk_cnt_en = 1U << 1U;
constexpr std::uint32_t k_trns_read = 1U << 4U;
constexpr std::uint32_t k_trns_multi = 1U << 5U;

constexpr std::uint32_t k_cmd_resp_none = 0x00U;
constexpr std::uint32_t k_cmd_resp_long = 0x01U;
constexpr std::uint32_t k_cmd_resp_short = 0x02U;
constexpr std::uint32_t k_cmd_resp_short_busy = 0x03U;
constexpr std::uint32_t k_cmd_crc = 0x08U;
constexpr std::uint32_t k_cmd_index = 0x10U;
constexpr std::uint32_t k_cmd_data = 0x20U;

constexpr std::uint32_t k_cap_base_clock_mask = 0x3F00U;
constexpr std::uint32_t k_cap_base_clock_shift = 8U;
constexpr std::uint32_t k_timeout_ctrl = 0x0EU;
constexpr std::uint32_t k_ident_clock_hz = 400000U;
constexpr std::uint32_t k_data_clock_hz = 12500000U;
constexpr std::uint32_t k_block_size = 512U;
constexpr std::uint32_t k_words_per_block = k_block_size / 4U;

constexpr std::uint32_t make_clock_reg(std::uint32_t divisor, bool sd_enable) noexcept
{
    std::uint32_t clk = k_clk_int_en | ((divisor & 0xFFU) << 8U);
    if (sd_enable)
    {
        clk |= k_clk_sd_en;
    }
    return clk | (k_timeout_ctrl << 16U);
}

hal::sdio_error map_interrupt_errors(std::uint32_t status, bool is_write) noexcept
{
    if ((status & (k_int_cmd_timeout | k_int_data_timeout)) != 0U)
    {
        return hal::sdio_error::timeout;
    }
    if ((status & (k_int_cmd_crc | k_int_data_crc)) != 0U)
    {
        return is_write ? hal::sdio_error::write_error : hal::sdio_error::crc_fail;
    }
    if ((status & k_int_data_end_bit) != 0U)
    {
        return is_write ? hal::sdio_error::write_error : hal::sdio_error::read_error;
    }
    if ((status & (k_int_cmd_end_bit | k_int_cmd_index | k_int_error)) != 0U)
    {
        return hal::sdio_error::bus_error;
    }
    return hal::sdio_error::ok;
}
} // namespace

void zynq_sdhci::soft_reset_all() noexcept
{
    m_env.bus->set_bits32(m_desc.sdio_base, k_clock_timeout_reset, k_reset_all);
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) & k_reset_all) == 0U)
        {
            return;
        }
    }
}

bool zynq_sdhci::soft_reset_dat() noexcept
{
    m_env.bus->set_bits32(m_desc.sdio_base, k_clock_timeout_reset, k_reset_dat);
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) & k_reset_dat) == 0U)
        {
            return true;
        }
    }
    return false;
}

void zynq_sdhci::clear_data_status() noexcept
{
    m_latched_int &= ~(k_int_xfer_complete | k_int_dma);
    m_env.bus->write32(m_desc.sdio_base, k_int_status, k_int_xfer_complete | k_int_dma);
}

void zynq_sdhci::recover_cmd_line() noexcept
{
    m_short_resp = m_env.bus->read32(m_desc.sdio_base, k_response0);
    m_resp_held = true;
    m_env.bus->set_bits32(m_desc.sdio_base, k_clock_timeout_reset, k_reset_cmd);
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) & k_reset_cmd) == 0U)
        {
            return;
        }
    }
}

void zynq_sdhci::reset_dat_or_hold() noexcept
{
    if (!soft_reset_dat())
    {
        m_dat_unknown = true;
    }
}

void zynq_sdhci::soft_reset_cmd_dat() noexcept
{
    m_env.bus->set_bits32(m_desc.sdio_base, k_clock_timeout_reset, k_reset_cmd | k_reset_dat);
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) &
             (k_reset_cmd | k_reset_dat)) == 0U)
        {
            return;
        }
    }
}

void zynq_sdhci::clear_interrupts() noexcept
{
    m_env.bus->write32(m_desc.sdio_base, k_int_status, 0xFFFFFFFFU);
    m_latched_int = 0U;
}

bool zynq_sdhci::set_sd_clock_hz(std::uint32_t target_hz) noexcept
{
    m_env.bus->write32(m_desc.sdio_base, k_clock_timeout_reset, make_clock_reg(0U, false));
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) & k_clk_int_stable) != 0U)
        {
            break;
        }
    }
    if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) & k_clk_int_stable) == 0U)
    {
        return false;
    }

    std::uint32_t divisor = 0U;
    if (target_hz < m_base_clock_hz)
    {
        divisor = (m_base_clock_hz + (2U * target_hz) - 1U) / (2U * target_hz);
        if (divisor > 0xFFU)
        {
            divisor = 0xFFU;
        }
        if (divisor == 0U)
        {
            divisor = 1U;
        }
    }

    m_env.bus->write32(m_desc.sdio_base, k_clock_timeout_reset, make_clock_reg(divisor, false));
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) & k_clk_int_stable) != 0U)
        {
            break;
        }
    }
    if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) & k_clk_int_stable) == 0U)
    {
        return false;
    }

    m_env.bus->write32(m_desc.sdio_base, k_clock_timeout_reset, make_clock_reg(divisor, true));
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2000U);
    }
    return true;
}

bool zynq_sdhci::wait_inhibit_clear(bool wait_dat) noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        const std::uint32_t ps = m_env.bus->read32(m_desc.sdio_base, k_present_state);
        if ((ps & k_ps_cmd_inhibit) != 0U)
        {
            continue;
        }
        if (wait_dat && ((ps & k_ps_dat_inhibit) != 0U))
        {
            continue;
        }
        return true;
    }
    return false;
}

hal::sdio_error zynq_sdhci::wait_dat0_ready() noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        if ((m_env.bus->read32(m_desc.sdio_base, k_present_state) & k_ps_dat0_level) != 0U)
        {
            return hal::sdio_error::ok;
        }
    }
    return hal::sdio_error::timeout;
}

hal::sdio_error zynq_sdhci::send_cmd_raw(std::uint32_t index, std::uint32_t arg,
                                         std::uint32_t cmd_flags, std::uint32_t xfer_mode,
                                         bool wait_dat) noexcept
{
    if (!wait_inhibit_clear(wait_dat))
    {
        return hal::sdio_error::bus_error;
    }

    m_resp_held = false;
    clear_interrupts();
    m_env.bus->write32(m_desc.sdio_base, k_argument, arg);

    const std::uint32_t cmd = ((index & 0x3FU) << 8U) | (cmd_flags & 0xFFU);
    m_env.bus->write32(m_desc.sdio_base, k_xfer_mode_cmd, (cmd << 16U) | (xfer_mode & 0xFFFFU));

    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        const std::uint32_t status =
            m_latched_int | m_env.bus->read32(m_desc.sdio_base, k_int_status);
        if ((status & k_int_error) != 0U)
        {
            if (index == 41U && (status & k_int_cmd_crc) != 0U &&
                (status & (k_int_cmd_timeout | k_int_cmd_end_bit | k_int_cmd_index)) == 0U)
            {
                m_latched_int &= ~status;
                m_env.bus->write32(m_desc.sdio_base, k_int_status, status);
                recover_cmd_line();
                return hal::sdio_error::ok;
            }
            const hal::sdio_error err = map_interrupt_errors(status, false);
            m_latched_int &= ~status;
            m_env.bus->write32(m_desc.sdio_base, k_int_status, status);
            recover_cmd_line();
            return err;
        }
        if ((status & k_int_cmd_complete) != 0U)
        {
            m_latched_int &= ~k_int_cmd_complete;
            m_env.bus->write32(m_desc.sdio_base, k_int_status, k_int_cmd_complete);
            return hal::sdio_error::ok;
        }
    }
    recover_cmd_line();
    return hal::sdio_error::timeout;
}

hal::sdio_error zynq_sdhci::send_app_cmd(std::uint32_t rca, std::uint32_t acmd_index,
                                         std::uint32_t arg, std::uint32_t cmd_flags) noexcept
{
    const std::uint32_t app_flags = k_cmd_resp_short | k_cmd_crc | k_cmd_index;
    const hal::sdio_error err = send_cmd_raw(55U, rca << 16U, app_flags, 0U, false);
    if (err != hal::sdio_error::ok)
    {
        return err;
    }
    return send_cmd_raw(acmd_index, arg, cmd_flags, 0U, false);
}

hal::sdio_error zynq_sdhci::read_buffer_block(std::uint8_t* buf) noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        const std::uint32_t status = m_env.bus->read32(m_desc.sdio_base, k_int_status);
        if ((status & k_int_error) != 0U)
        {
            const hal::sdio_error err = map_interrupt_errors(status, false);
            clear_interrupts();
            reset_dat_or_hold();
            return err;
        }
        if ((status & k_int_buf_read_ready) != 0U ||
            (m_env.bus->read32(m_desc.sdio_base, k_present_state) & k_ps_buf_read_ready) != 0U)
        {
            m_env.bus->write32(m_desc.sdio_base, k_int_status, k_int_buf_read_ready);
            break;
        }
        if ((i + 1U) == m_desc.poll_timeout)
        {
            reset_dat_or_hold();
            return hal::sdio_error::timeout;
        }
    }

    for (std::uint32_t w = 0U; w < k_words_per_block; ++w)
    {
        const std::uint32_t word = m_env.bus->read32(m_desc.sdio_base, k_buffer);
        const std::uint32_t offset = w * 4U;
        buf[offset + 0U] = static_cast<std::uint8_t>(word & 0xFFU);
        buf[offset + 1U] = static_cast<std::uint8_t>((word >> 8U) & 0xFFU);
        buf[offset + 2U] = static_cast<std::uint8_t>((word >> 16U) & 0xFFU);
        buf[offset + 3U] = static_cast<std::uint8_t>((word >> 24U) & 0xFFU);
    }
    return hal::sdio_error::ok;
}

hal::sdio_error zynq_sdhci::write_buffer_block(const std::uint8_t* buf) noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        const std::uint32_t status = m_env.bus->read32(m_desc.sdio_base, k_int_status);
        if ((status & k_int_error) != 0U)
        {
            const hal::sdio_error err = map_interrupt_errors(status, true);
            clear_interrupts();
            reset_dat_or_hold();
            return err;
        }
        if ((status & k_int_buf_write_ready) != 0U ||
            (m_env.bus->read32(m_desc.sdio_base, k_present_state) & k_ps_buf_write_ready) != 0U)
        {
            m_env.bus->write32(m_desc.sdio_base, k_int_status, k_int_buf_write_ready);
            break;
        }
        if ((i + 1U) == m_desc.poll_timeout)
        {
            reset_dat_or_hold();
            return hal::sdio_error::timeout;
        }
    }

    for (std::uint32_t w = 0U; w < k_words_per_block; ++w)
    {
        const std::uint32_t offset = w * 4U;
        const std::uint32_t word = static_cast<std::uint32_t>(buf[offset + 0U]) |
                                   (static_cast<std::uint32_t>(buf[offset + 1U]) << 8U) |
                                   (static_cast<std::uint32_t>(buf[offset + 2U]) << 16U) |
                                   (static_cast<std::uint32_t>(buf[offset + 3U]) << 24U);
        m_env.bus->write32(m_desc.sdio_base, k_buffer, word);
    }
    return hal::sdio_error::ok;
}

hal::sdio_error zynq_sdhci::wait_transfer_complete(bool is_write) noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.poll_timeout; ++i)
    {
        const std::uint32_t status =
            m_latched_int | m_env.bus->read32(m_desc.sdio_base, k_int_status);
        if ((status & k_int_error) != 0U)
        {
            const hal::sdio_error err = map_interrupt_errors(status, is_write);
            clear_interrupts();
            if (m_multi_block)
            {
                // CMD12 STOP_TRANSMISSION (R1b) before the data-line reset. Not soft_reset_all.
                const hal::sdio_error stop = send_cmd_raw(
                    12U, 0U, k_cmd_resp_short_busy | k_cmd_crc | k_cmd_index, 0U, false);
                if (stop != hal::sdio_error::ok)
                {
                    m_dat_unknown = true;
                    reset_dat_or_hold();
                    return hal::sdio_error::device_owned;
                }
                m_multi_block = false;
            }
            reset_dat_or_hold();
            return err;
        }
        if ((status & k_int_dma) != 0U)
        {
            // SDHCI: the system-address register already holds the next boundary. Writing
            // that value resumes the channel. The interrupt itself is W1C and is not an error.
            const std::uint32_t next = m_env.bus->read32(m_desc.sdio_base, k_sdma_system_addr);
            m_env.bus->write32(m_desc.sdio_base, k_sdma_system_addr, next);
            m_latched_int &= ~k_int_dma;
            m_env.bus->write32(m_desc.sdio_base, k_int_status, k_int_dma);
        }
        if ((status & k_int_xfer_complete) != 0U)
        {
            m_latched_int &= ~k_int_xfer_complete;
            m_env.bus->write32(m_desc.sdio_base, k_int_status, k_int_xfer_complete);
            m_multi_block = false;
            return hal::sdio_error::ok;
        }
    }
    clear_data_status();
    if (m_multi_block)
    {
        const hal::sdio_error stop =
            send_cmd_raw(12U, 0U, k_cmd_resp_short_busy | k_cmd_crc | k_cmd_index, 0U, false);
        if (stop != hal::sdio_error::ok)
        {
            m_dat_unknown = true;
            return hal::sdio_error::device_owned;
        }
        m_multi_block = false;
    }
    if (!soft_reset_dat())
    {
        m_dat_unknown = true;
        return hal::sdio_error::device_owned;
    }
    // SDHCI §2.2.9: DAT Line Active must be clear before the buffer is reusable.
    if ((m_env.bus->read32(m_desc.sdio_base, k_present_state) & k_ps_dat_line_active) != 0U)
    {
        m_dat_unknown = true;
        return hal::sdio_error::device_owned;
    }
    return hal::sdio_error::timeout;
}

hal::sdio_error zynq_sdhci::bringup() noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    m_stage = 0U;
    m_card_present = false;
    m_card_info = {};
    m_host_ready = false;

    m_env.bus->clear_bus_fault();
    m_stage = 1U;
    if (m_hooks != nullptr)
    {
        m_hooks->prepare_clocks_and_mio(*m_env.bus);
    }
    m_stage = 3U;

    soft_reset_cmd_dat();
    if ((m_env.bus->read32(m_desc.sdio_base, k_clock_timeout_reset) &
         (k_reset_cmd | k_reset_dat | k_reset_all)) != 0U)
    {
        soft_reset_all();
    }

    const std::uint32_t caps = m_env.bus->read32(m_desc.sdio_base, k_capabilities);
    std::uint32_t mhz = (caps & k_cap_base_clock_mask) >> k_cap_base_clock_shift;
    if (mhz == 0U)
    {
        mhz = m_desc.default_base_clock_mhz;
    }
    m_base_clock_hz = mhz * 1000000U;
    m_stage = 4U;

    const bool mio_ins = (m_hooks != nullptr) ? m_hooks->is_card_inserted_mio(*m_env.bus) : true;
    const bool ps_ins =
        (m_env.bus->read32(m_desc.sdio_base, k_present_state) & k_ps_card_inserted) != 0U;
    const std::uint32_t host_ctrl =
        (mio_ins && !ps_ins) ? (k_host_cd_test_enable | k_host_cd_test_level) : 0U;
    m_env.bus->write32(m_desc.sdio_base, k_host_power, (k_power_on330 << 8U) | host_ctrl);
    if (m_env.clock != nullptr)
    {
        m_env.clock->delay_us(2000U);
    }

    m_stage = 5U;
    if (!set_sd_clock_hz(k_ident_clock_hz))
    {
        m_stage = 50U;
        return hal::sdio_error::bus_error;
    }

    m_env.bus->write32(m_desc.sdio_base, k_int_status_en, k_int_status_enable_mask);
    clear_interrupts();
    m_irq_on = true;
    m_env.bus->write32(m_desc.sdio_base, k_int_signal_en, k_int_status_enable_mask);
    if (m_env.irqs != nullptr)
    {
        m_env.irqs->enable_line(m_desc.gic_irq, 0xA0U);
    }

    soft_reset_cmd_dat();
    clear_interrupts();
    m_host_ready = true;
    m_dat_unknown = false;
    m_stage = 6U;

    if (!card_inserted())
    {
        m_stage = 7U;
        return hal::sdio_error::no_card;
    }
    return hal::sdio_error::ok;
}

bool zynq_sdhci::card_inserted() noexcept
{
    if (m_host_ready &&
        (m_env.bus->read32(m_desc.sdio_base, k_present_state) & k_ps_card_inserted) != 0U)
    {
        return true;
    }
    if (m_hooks != nullptr)
    {
        return m_hooks->is_card_inserted_mio(*m_env.bus);
    }
    return false;
}

void zynq_sdhci::set_card_info(const hal::sdio_card_info& info, bool present) noexcept
{
    m_card_info = info;
    m_card_present = present;
    if (present)
    {
        m_stage = 40U;
    }
}

hal::sdio_error zynq_sdhci::set_transfer_mode(hal::sdio_transfer_mode mode) noexcept
{
    // UG585 Ch. 13 SDMA. ADMA2 stays unsupported (EN247 4-byte burst alignment + descriptor table).
    if (mode != hal::sdio_transfer_mode::poll && mode != hal::sdio_transfer_mode::dma)
    {
        return hal::sdio_error::unsupported;
    }
    m_mode = mode;
    return hal::sdio_error::ok;
}

hal::sdio_transfer_mode zynq_sdhci::transfer_mode() const noexcept
{
    return m_mode;
}

hal::sdio_error zynq_sdhci::program_sdma(std::uintptr_t addr, bool is_read,
                                         std::uint32_t block_count) noexcept
{
    if (m_env.bus == nullptr || !m_host_ready || block_count == 0U || block_count > 65535U)
    {
        return hal::sdio_error::bus_error;
    }
    if ((addr & 3U) != 0U)
    {
        // EN247: SDMA/ADMA2 data bursts require 4-byte alignment.
        return hal::sdio_error::unsupported;
    }
    std::uint32_t host = m_env.bus->read32(m_desc.sdio_base, k_host_power);
    host &= ~k_host_dma_sel_mask; // bits[4:3] = 00 selects SDMA
    m_env.bus->write32(m_desc.sdio_base, k_host_power, host);
    clear_data_status();
    m_env.bus->write32(m_desc.sdio_base, k_sdma_system_addr, static_cast<std::uint32_t>(addr));
    m_env.bus->write32(m_desc.sdio_base, k_blk_size_count,
                       (block_count << 16U) | k_sdma_boundary_512k | k_block_size);
    std::uint32_t xfer = k_trns_dma_en | k_trns_blk_cnt_en | (is_read ? k_trns_read : 0U);
    std::uint8_t cmd = is_read ? 17U : 24U;
    if (block_count > 1U)
    {
        xfer |= k_trns_multi;
        cmd = is_read ? 18U : 25U;
        m_multi_block = true;
    }
    const std::uint32_t flags = k_cmd_resp_short | k_cmd_crc | k_cmd_index | k_cmd_data;
    const hal::sdio_error rc = send_cmd_raw(cmd, m_pending_card_arg, flags, xfer, true);
    if (rc != hal::sdio_error::ok)
    {
        if (block_count > 1U)
        {
            const hal::sdio_error stop =
                send_cmd_raw(12U, 0U, k_cmd_resp_short_busy | k_cmd_crc | k_cmd_index, 0U, false);
            if (stop != hal::sdio_error::ok)
            {
                m_dat_unknown = true;
                return hal::sdio_error::device_owned;
            }
            m_multi_block = false;
        }
        clear_data_status();
        if (!soft_reset_dat())
        {
            m_dat_unknown = true;
            return hal::sdio_error::device_owned;
        }
        if ((m_env.bus->read32(m_desc.sdio_base, k_present_state) & k_ps_dat_line_active) != 0U)
        {
            m_dat_unknown = true;
            return hal::sdio_error::device_owned;
        }
    }
    return rc;
}

namespace
{
[[nodiscard]] hal::sdio_error sdma_lines(const core::environment& env, std::uintptr_t addr,
                                         std::size_t bytes) noexcept
{
    if (env.cache == nullptr || !env.allows_privileged_cache_ops())
    {
        return hal::sdio_error::ok;
    }
    if (!range_owns_cache_lines(addr, bytes, env.cache->maintenance_line_bytes()))
    {
        return hal::sdio_error::unsupported;
    }
    return hal::sdio_error::ok;
}
} // namespace

hal::sdio_error zynq_sdhci::read_block_sdma(std::uint32_t card_arg, std::uint8_t* buf) noexcept
{
    if (buf == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_dat_unknown)
    {
        return hal::sdio_error::device_owned;
    }
    const auto pa = reinterpret_cast<std::uintptr_t>(buf);
    const hal::sdio_error lines = sdma_lines(m_env, pa, k_block_size);
    if (lines != hal::sdio_error::ok)
    {
        return lines;
    }
    m_pending_card_arg = card_arg;
    if (m_env.cache != nullptr && m_env.allows_privileged_cache_ops())
    {
        m_env.cache->clean_for_device(pa, k_block_size);
        m_env.cache->invalidate_from_device(pa, k_block_size);
    }
    const hal::sdio_error rc = program_sdma(pa, true, 1U);
    if (rc != hal::sdio_error::ok)
    {
        return rc;
    }
    const hal::sdio_error done = wait_transfer_complete(false);
    if (done == hal::sdio_error::ok && m_env.cache != nullptr &&
        m_env.allows_privileged_cache_ops())
    {
        m_env.cache->invalidate_from_device(pa, k_block_size);
    }
    return done;
}

hal::sdio_error zynq_sdhci::write_block_sdma(std::uint32_t card_arg,
                                             const std::uint8_t* buf) noexcept
{
    if (buf == nullptr)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_dat_unknown)
    {
        return hal::sdio_error::device_owned;
    }
    const auto pa = reinterpret_cast<std::uintptr_t>(buf);
    const hal::sdio_error lines = sdma_lines(m_env, pa, k_block_size);
    if (lines != hal::sdio_error::ok)
    {
        return lines;
    }
    m_pending_card_arg = card_arg;
    if (m_env.cache != nullptr && m_env.allows_privileged_cache_ops())
    {
        m_env.cache->clean_for_device(pa, k_block_size);
    }
    const hal::sdio_error rc = program_sdma(pa, false, 1U);
    if (rc != hal::sdio_error::ok)
    {
        return rc;
    }
    return wait_transfer_complete(true);
}

hal::sdio_error zynq_sdhci::read_blocks_sdma(std::uint32_t card_arg, std::uint8_t* buf,
                                             std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_dat_unknown)
    {
        return hal::sdio_error::device_owned;
    }
    if (block_count == 1U)
    {
        return read_block_sdma(card_arg, buf);
    }
    const std::size_t bytes = static_cast<std::size_t>(block_count) * k_block_size;
    const auto pa = reinterpret_cast<std::uintptr_t>(buf);
    const hal::sdio_error lines = sdma_lines(m_env, pa, bytes);
    if (lines != hal::sdio_error::ok)
    {
        return lines;
    }
    m_pending_card_arg = card_arg;
    if (m_env.cache != nullptr && m_env.allows_privileged_cache_ops())
    {
        m_env.cache->clean_for_device(pa, bytes);
        m_env.cache->invalidate_from_device(pa, bytes);
    }
    const hal::sdio_error rc = program_sdma(pa, true, block_count);
    if (rc != hal::sdio_error::ok)
    {
        m_multi_block = false;
        return rc;
    }
    const hal::sdio_error done = wait_transfer_complete(false);
    if (done == hal::sdio_error::ok && m_env.cache != nullptr &&
        m_env.allows_privileged_cache_ops())
    {
        m_env.cache->invalidate_from_device(pa, bytes);
    }
    return done;
}

hal::sdio_error zynq_sdhci::write_blocks_sdma(std::uint32_t card_arg, const std::uint8_t* buf,
                                              std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    if (m_dat_unknown)
    {
        return hal::sdio_error::device_owned;
    }
    if (block_count == 1U)
    {
        return write_block_sdma(card_arg, buf);
    }
    const std::size_t bytes = static_cast<std::size_t>(block_count) * k_block_size;
    const auto pa = reinterpret_cast<std::uintptr_t>(buf);
    const hal::sdio_error lines = sdma_lines(m_env, pa, bytes);
    if (lines != hal::sdio_error::ok)
    {
        return lines;
    }
    m_pending_card_arg = card_arg;
    if (m_env.cache != nullptr && m_env.allows_privileged_cache_ops())
    {
        m_env.cache->clean_for_device(pa, bytes);
    }
    const hal::sdio_error rc = program_sdma(pa, false, block_count);
    if (rc != hal::sdio_error::ok)
    {
        m_multi_block = false;
        return rc;
    }
    return wait_transfer_complete(true);
}

std::uint32_t zynq_sdhci::dma_fallback_count() const noexcept
{
    return m_dma_fallback;
}

void zynq_sdhci::note_dma_fallback() noexcept
{
    ++m_dma_fallback;
}

std::uint32_t zynq_sdhci::stage() const noexcept
{
    return m_stage;
}

bool zynq_sdhci::handle_irq_by_gic_id(std::uint32_t gic_id) noexcept
{
    if (!m_irq_on || gic_id != m_desc.gic_irq || m_env.bus == nullptr)
    {
        return false;
    }
    const std::uint32_t st = m_env.bus->read32(m_desc.sdio_base, k_int_status);
    if (st == 0U)
    {
        return false;
    }
    m_env.bus->write32(m_desc.sdio_base, k_int_status, st);
    m_latched_int = m_latched_int | st;
    return true;
}

hal::sdio_error zynq_sdhci::send_command(std::uint8_t index, std::uint32_t arg,
                                         hal::sd_response_type resp) noexcept
{
    std::uint32_t flags = k_cmd_resp_none;
    bool wait_dat = false;
    if (resp == hal::sd_response_type::long_r)
    {
        flags = k_cmd_resp_long | k_cmd_crc;
    }
    else if (resp == hal::sd_response_type::r3)
    {
        flags = k_cmd_resp_short;
    }
    else if (resp != hal::sd_response_type::none)
    {
        flags = k_cmd_resp_short | k_cmd_crc | k_cmd_index;
        if (index == 7U || index == 12U)
        {
            flags = k_cmd_resp_short_busy | k_cmd_crc | k_cmd_index;
            wait_dat = true;
        }
    }

    std::uint32_t xfer = 0U;
    if (m_data_armed && (index == 17U || index == 18U || index == 24U || index == 25U))
    {
        flags |= k_cmd_data;
        xfer = m_pending_xfer;
        wait_dat = true;
        m_data_armed = false;
    }

    const hal::sdio_error err = send_cmd_raw(index, arg, flags, xfer, wait_dat);
    if (err != hal::sdio_error::ok)
    {
        return err;
    }

    if (!m_resp_held)
    {
        m_short_resp = m_env.bus->read32(m_desc.sdio_base, k_response0);
    }
    if (index == 3U)
    {
        m_rca = (m_short_resp >> 16U) & 0xFFFFU;
    }
    if (index == 7U)
    {
        m_rca = (arg >> 16U) & 0xFFFFU;
        const hal::sdio_error wait_rc = wait_dat0_ready();
        if (wait_rc != hal::sdio_error::ok)
        {
            return wait_rc;
        }
    }
    if (resp == hal::sd_response_type::long_r)
    {
        const std::uint32_t r0 = m_short_resp;
        const std::uint32_t r1 = m_env.bus->read32(m_desc.sdio_base, k_response1);
        const std::uint32_t r2 = m_env.bus->read32(m_desc.sdio_base, k_response2);
        const std::uint32_t r3 = m_env.bus->read32(m_desc.sdio_base, k_response3);
        m_long_resp[0U] = (r3 << 8U) | (r2 >> 24U);
        m_long_resp[1U] = (r2 << 8U) | (r1 >> 24U);
        m_long_resp[2U] = (r1 << 8U) | (r0 >> 24U);
        m_long_resp[3U] = (r0 << 8U);
        m_long_valid = true;
    }
    else
    {
        m_long_valid = false;
    }
    return hal::sdio_error::ok;
}

std::uint32_t zynq_sdhci::response(std::uint8_t word_index) const noexcept
{
    if (m_long_valid && word_index < 4U)
    {
        return m_long_resp[word_index];
    }
    return (word_index == 0U) ? m_short_resp : 0U;
}

hal::sdio_error zynq_sdhci::set_data_clock() noexcept
{
    const hal::sdio_error acmd =
        send_app_cmd(m_rca, 6U, 2U, k_cmd_resp_short | k_cmd_crc | k_cmd_index);
    const std::uint32_t host_pwr = m_env.bus->read32(m_desc.sdio_base, k_host_power);
    std::uint32_t host_ctrl = host_pwr & (k_host_cd_test_enable | k_host_cd_test_level);
    if (acmd == hal::sdio_error::ok)
    {
        host_ctrl |= k_host_ctrl4_bit;
    }
    m_env.bus->write32(m_desc.sdio_base, k_host_power, (k_power_on330 << 8U) | host_ctrl);
    return set_sd_clock_hz(k_data_clock_hz) ? hal::sdio_error::ok : hal::sdio_error::bus_error;
}

hal::sdio_error zynq_sdhci::begin_read_transfer(std::uint32_t byte_count) noexcept
{
    if (byte_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    const std::uint32_t blocks =
        (byte_count / k_block_size) == 0U ? 1U : (byte_count / k_block_size);
    m_env.bus->write32(m_desc.sdio_base, k_blk_size_count, (blocks << 16U) | k_block_size);
    m_pending_xfer = k_trns_blk_cnt_en | k_trns_read;
    if (blocks > 1U)
    {
        m_pending_xfer |= k_trns_multi;
    }
    m_data_armed = true;
    m_is_write = false;
    return hal::sdio_error::ok;
}

hal::sdio_error zynq_sdhci::complete_read_transfer(std::uint8_t* buf,
                                                   std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U || block_count > (0xFFFFFFFFU / k_block_size))
    {
        return hal::sdio_error::bus_error;
    }
    for (std::uint32_t b = 0U; b < block_count; ++b)
    {
        const hal::sdio_error err =
            read_buffer_block(buf + (static_cast<std::size_t>(b) * k_block_size));
        if (err != hal::sdio_error::ok)
        {
            reset_dat_or_hold();
            return err;
        }
    }
    return wait_transfer_complete(false);
}

hal::sdio_error zynq_sdhci::begin_write_transfer(std::uint32_t byte_count) noexcept
{
    if (byte_count == 0U)
    {
        return hal::sdio_error::bus_error;
    }
    const std::uint32_t blocks =
        (byte_count / k_block_size) == 0U ? 1U : (byte_count / k_block_size);
    m_env.bus->write32(m_desc.sdio_base, k_blk_size_count, (blocks << 16U) | k_block_size);
    m_pending_xfer = k_trns_blk_cnt_en;
    if (blocks > 1U)
    {
        m_pending_xfer |= k_trns_multi;
    }
    m_data_armed = true;
    m_is_write = true;
    return hal::sdio_error::ok;
}

hal::sdio_error zynq_sdhci::complete_write_transfer(const std::uint8_t* buf,
                                                    std::uint32_t block_count) noexcept
{
    if (buf == nullptr || block_count == 0U || block_count > (0xFFFFFFFFU / k_block_size))
    {
        return hal::sdio_error::bus_error;
    }
    for (std::uint32_t b = 0U; b < block_count; ++b)
    {
        const hal::sdio_error err =
            write_buffer_block(buf + (static_cast<std::size_t>(b) * k_block_size));
        if (err != hal::sdio_error::ok)
        {
            reset_dat_or_hold();
            return err;
        }
    }
    return wait_transfer_complete(true);
}

void zynq_sdhci::finish_transfer() noexcept
{
    if (!m_is_write && (wait_dat0_ready() != hal::sdio_error::ok))
    {
        reset_dat_or_hold();
    }
    m_data_armed = false;
    m_pending_xfer = 0U;
}

void zynq_sdhci::abort_transfer() noexcept
{
    reset_dat_or_hold();
    m_data_armed = false;
    m_pending_xfer = 0U;
}

} // namespace hephaestus::drivers
