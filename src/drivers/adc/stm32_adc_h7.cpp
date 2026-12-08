// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/adc_driver.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/dma_driver.hpp"

namespace hephaestus::drivers
{
namespace
{
// RM0433 §25.6 / §25.8. Common block sits at master + 0x300.
constexpr std::uint32_t k_isr = 0x00U;
constexpr std::uint32_t k_cr = 0x08U;
constexpr std::uint32_t k_cfgr = 0x0CU;
constexpr std::uint32_t k_smpr1 = 0x14U;
constexpr std::uint32_t k_smpr2 = 0x18U;
constexpr std::uint32_t k_pcsel = 0x1CU;
constexpr std::uint32_t k_sqr1 = 0x30U;
constexpr std::uint32_t k_dr = 0x40U;
constexpr std::uint32_t k_ccr = 0x08U;

constexpr std::uint32_t k_isr_adrdy = 1U << 0U;
constexpr std::uint32_t k_isr_eoc = 1U << 2U;
constexpr std::uint32_t k_isr_ovr = 1U << 4U;

constexpr std::uint32_t k_cr_aden = 1U << 0U;
constexpr std::uint32_t k_cr_addis = 1U << 1U;
constexpr std::uint32_t k_cr_adstart = 1U << 2U;
constexpr std::uint32_t k_cr_adstp = 1U << 4U;
constexpr std::uint32_t k_cr_boost = 1U << 8U;
constexpr std::uint32_t k_cr_advregen = 1U << 28U;
constexpr std::uint32_t k_cr_deeppwd = 1U << 29U;
constexpr std::uint32_t k_cr_adcal = 1U << 31U;

// RM0433 §25.6.4 RES for revision Y, which still converts on revision V.
constexpr std::uint32_t k_res_16 = 0U;
constexpr std::uint32_t k_res_12 = 2U;
constexpr std::uint32_t k_res_10 = 3U;
constexpr std::uint32_t k_res_8 = 4U;

// CKMODE = 10: synchronous kernel clock = HCLK/2 (RM0433 §25.7.2).
constexpr std::uint32_t k_ccr_ckmode_hclk_div2 = 2U << 16U;
// RM0433 §25.7.2. Writable only while the ADC is disabled. Table 209 connects
// VREFINT to ADC3 VINP[19].
constexpr std::uint32_t k_ccr_vrefen = 1U << 22U;
constexpr std::uint32_t k_cfgr_cont = 1U << 13U;
constexpr std::uint32_t k_cfgr_dmngt_mask = 3U;
constexpr std::uint32_t k_cfgr_dmngt_oneshot = 1U;
constexpr std::uint32_t k_cfgr_dmngt_circular = 3U;
constexpr std::uint32_t k_cfgr_extsel_shift = 5U;
constexpr std::uint32_t k_cfgr_extsel_mask = 0x1FU << k_cfgr_extsel_shift;
constexpr std::uint32_t k_cfgr_exten_shift = 10U;
constexpr std::uint32_t k_cfgr_exten_mask = 3U << k_cfgr_exten_shift;

[[nodiscard]] std::uint32_t resolution_field(hal::adc_resolution resolution) noexcept
{
    switch (resolution)
    {
        case hal::adc_resolution::bits10: return k_res_10;
        case hal::adc_resolution::bits8: return k_res_8;
        case hal::adc_resolution::bits6: return 0xFFU;
        case hal::adc_resolution::bits12:
        default: return k_res_12;
    }
}

} // namespace

const stm32_adc_h7_desc k_stm32h743_adc_desc{
    {0x40022000U, 0x40022100U, 0x58026000U},
    {0x40022300U, 0x40022300U, 0x58026300U},
    19U,
};

stm32_adc_h7::stm32_adc_h7(const stm32_adc_h7_desc& desc, core::environment& env, stm32_dma_v2* dma,
                           core::ownership_registry* ownership, std::uint32_t owner_id) noexcept
    : m_desc(&desc)
    , m_env(&env)
    , m_dma(dma)
    , m_ownership(ownership)
    , m_owner_id(owner_id)
{
}

bool stm32_adc_h7::valid_id(hal::adc_id id) noexcept
{
    return static_cast<std::uint8_t>(id) < 3U;
}

std::size_t stm32_adc_h7::index_of(hal::adc_id id) noexcept
{
    return static_cast<std::size_t>(id);
}

std::int32_t stm32_adc_h7::init(const hal::adc_config& config) noexcept
{
    if (m_desc == nullptr || m_env == nullptr || !m_env->is_complete() || !valid_id(config.id))
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t res = resolution_field(config.resolution);
    if (res == 0xFFU)
    {
        // RM0433 §25.6.4 has no 6-bit encoding.
        return hal::error::k_no_sys;
    }
    if (config.enable_vrefint && config.id != hal::adc_id::adc3)
    {
        // RM0433 Table 209: VREFINT is ADC3 VINP[19], not an ADC1 or ADC2 input.
        return hal::error::k_no_sys;
    }
    static_assert(k_res_16 == 0U, "RM0433 16-bit RES field is the reset encoding");

    const std::size_t idx = index_of(config.id);
    bool acquired_now = false;
    if (m_ownership != nullptr && m_ownership->verify_owner(idx, m_owner_id) != hal::error::k_ok)
    {
        const std::int32_t acq = m_ownership->acquire(idx, m_owner_id, m_env->domain);
        if (acq != hal::error::k_ok)
        {
            return acq;
        }
        acquired_now = true;
    }

    const std::int32_t clk_rc = m_env->clocks->enable_peripheral(clock_token_adc(config.id));
    if (clk_rc != hal::error::k_ok && clk_rc != hal::error::k_no_entry)
    {
        if (acquired_now)
        {
            const std::int32_t rel = m_ownership->release(idx, m_owner_id);
            if (rel != hal::error::k_ok)
            {
                return rel;
            }
        }
        return clk_rc;
    }

    const std::uintptr_t base = m_desc->bases[idx];
    m_env->bus->clear_bus_fault();
    // Leave deep-power-down, then enable the regulator before calibration (RM0433 §25.4.6).
    std::uint32_t cr = m_env->bus->read32(base, k_cr);
    cr &= ~k_cr_deeppwd;
    cr |= k_cr_advregen;
    m_env->bus->write32(base, k_cr, cr);
    // The ADC clock must be running before ADCAL. CKMODE = HCLK/2 (RM0433 §25.4.6, §25.7.2).
    std::uint32_t ccr = k_ccr_ckmode_hclk_div2;
    if (config.enable_vrefint)
    {
        ccr |= k_ccr_vrefen;
    }
    m_env->bus->write32(m_desc->common_bases[idx], k_ccr, ccr);
    // RM0433 §25.4.6: wait tADCVREG_STUP before calibration. 10 us covers the minimum.
    m_env->clock->delay_us(10U);

    m_env->bus->set_bits32(base, k_cr, k_cr_adcal);
    const std::int32_t cal_rc = core::wait_register_bits(
        *m_env->bus, base, k_cr, k_cr_adcal, 0U, *m_env->clock, 100000U, k_default_max_polls);
    if (cal_rc != hal::error::k_ok)
    {
        return cal_rc;
    }

    m_env->bus->write32(base, k_cfgr, res << 2U);
    m_env->bus->set_bits32(base, k_cr, k_cr_boost | k_cr_aden);
    const std::int32_t ready_rc =
        core::wait_register_bits(*m_env->bus, base, k_isr, k_isr_adrdy, k_isr_adrdy, *m_env->clock,
                                 100000U, k_default_max_polls);
    if (ready_rc != hal::error::k_ok || m_env->bus->had_bus_fault())
    {
        return ready_rc == hal::error::k_ok ? hal::error::k_io : ready_rc;
    }

    m_state[idx].ready = true;
    m_state[idx].sample_time = config.sample_time;
    return hal::error::k_ok;
}

std::int32_t stm32_adc_h7::deinit(hal::adc_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    m_env->bus->set_bits32(m_desc->bases[idx], k_cr, k_cr_addis);
    m_state[idx].ready = false;
    if (m_ownership != nullptr)
    {
        const std::int32_t rel = m_ownership->release(idx, m_owner_id);
        if (rel != hal::error::k_ok)
        {
            return rel;
        }
    }
    return hal::error::k_ok;
}

std::int32_t stm32_adc_h7::read(hal::adc_id id, std::uint8_t channel, std::uint16_t* out_value,
                                std::uint32_t timeout_loops) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || out_value == nullptr ||
        channel > m_desc->max_channel)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->bases[idx];
    const std::uint32_t smp = static_cast<std::uint32_t>(m_state[idx].sample_time) & 7U;
    m_env->bus->clear_bus_fault();
    m_env->bus->write32(base, k_pcsel, 1U << channel);
    if (channel < 10U)
    {
        m_env->bus->write32(base, k_smpr1, smp << (channel * 3U));
    }
    else
    {
        m_env->bus->write32(base, k_smpr2, smp << ((channel - 10U) * 3U));
    }
    m_env->bus->write32(base, k_sqr1, static_cast<std::uint32_t>(channel) << 6U);
    m_env->bus->write32(base, k_isr, k_isr_eoc | k_isr_ovr | k_isr_adrdy);
    m_env->bus->set_bits32(base, k_cr, k_cr_adstart);

    std::uint32_t status = 0U;
    const std::int32_t rc =
        core::wait_register_any(*m_env->bus, base, k_isr, k_isr_eoc, k_isr_ovr, *m_env->clock,
                                100000U, status, timeout_loops == 0U ? 1U : timeout_loops);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    const std::uint32_t sample = m_env->bus->read32(base, k_dr);
    if (m_env->bus->had_bus_fault())
    {
        return hal::error::k_io;
    }
    *out_value = static_cast<std::uint16_t>(sample & 0xFFFFU);
    return hal::error::k_ok;
}

// dma_init / dma_start / dma_stop follow the channel helpers below.

namespace
{
void program_channel(core::mmio_bus& bus, std::uintptr_t base, std::uint8_t channel,
                     std::uint32_t sample_time) noexcept
{
    const std::uint32_t smp = sample_time & 7U;
    bus.write32(base, k_pcsel, 1U << channel);
    if (channel < 10U)
    {
        bus.write32(base, k_smpr1, smp << (channel * 3U));
    }
    else
    {
        bus.write32(base, k_smpr2, smp << ((channel - 10U) * 3U));
    }
    bus.write32(base, k_sqr1, static_cast<std::uint32_t>(channel) << 6U);
}

[[nodiscard]] std::uint8_t adc_request(hal::adc_id id) noexcept
{
    switch (id)
    {
        case hal::adc_id::adc1: return k_h7_dmamux_adc1;
        case hal::adc_id::adc2: return k_h7_dmamux_adc2;
        case hal::adc_id::adc3: return k_h7_dmamux_adc3;
        default: return 0U;
    }
}

[[nodiscard]] hal::dma_stream adc_stream(hal::adc_id id) noexcept
{
    switch (id)
    {
        case hal::adc_id::adc2: return hal::dma_stream::stream5;
        case hal::adc_id::adc3: return hal::dma_stream::stream6;
        case hal::adc_id::adc1:
        default: return hal::dma_stream::stream4;
    }
}

// RM0433 Table 212. F407 EXTSEL numbers are not written into this register.
[[nodiscard]] int map_extsel(hal::adc_ext_trigger trigger) noexcept
{
    switch (trigger)
    {
        case hal::adc_ext_trigger::tim3_trgo: return 4;
        case hal::adc_ext_trigger::tim4_cc4: return 5;
        case hal::adc_ext_trigger::tim2_trgo: return 11;
        case hal::adc_ext_trigger::tim5_cc1: return -1;
        default: return -1;
    }
}
} // namespace

std::int32_t stm32_adc_h7::dma_init(const hal::adc_dma_config& config) noexcept
{
    if (!valid_id(config.id) || m_desc == nullptr || m_env == nullptr || m_env->bus == nullptr ||
        config.channel > m_desc->max_channel || config.samples == nullptr ||
        config.sample_count == 0U)
    {
        return hal::error::k_invalid;
    }
    const int extsel = map_extsel(config.trigger);
    if (extsel < 0)
    {
        return hal::error::k_no_sys;
    }
    if (config.edge == hal::adc_trigger_edge::none)
    {
        return hal::error::k_invalid;
    }
    // RM0433 Table 103 and Table 124: adc3_dma is DMAMUX1 request 115, and the
    // DMA2 peripheral master can read AHB4. DMAMUX2 request 17 is the BDMA path.
    if (m_dma == nullptr)
    {
        return hal::error::k_no_sys;
    }
    const std::size_t idx = index_of(config.id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }

    const std::uintptr_t base = m_desc->bases[idx];
    program_channel(*m_env->bus, base, config.channel,
                    static_cast<std::uint32_t>(config.sample_time));
    std::uint32_t cfgr = m_env->bus->read32(base, k_cfgr);
    cfgr &= ~(k_cfgr_dmngt_mask | k_cfgr_extsel_mask | k_cfgr_exten_mask | k_cfgr_cont);
    cfgr |= k_cfgr_dmngt_circular;
    cfgr |= (static_cast<std::uint32_t>(extsel) << k_cfgr_extsel_shift);
    cfgr |= (static_cast<std::uint32_t>(config.edge) << k_cfgr_exten_shift);
    m_env->bus->write32(base, k_cfgr, cfgr);

    hal::dma_config dcfg{};
    dcfg.controller = hal::dma_controller::dma2;
    dcfg.stream = adc_stream(config.id);
    dcfg.channel = hal::dma_channel::channel0;
    dcfg.direction = hal::dma_direction::periph_to_memory;
    dcfg.peripheral_size = hal::dma_data_size::half_word;
    dcfg.memory_size = hal::dma_data_size::half_word;
    dcfg.memory_increment = true;
    dcfg.circular = true;
    dcfg.half_transfer_interrupt = true;
    dcfg.dmamux_request = adc_request(config.id);
    const std::int32_t dma_rc = m_dma->init_stream(dcfg);
    if (dma_rc != hal::error::k_ok)
    {
        return dma_rc;
    }

    m_state[idx].dma_samples = config.samples;
    m_state[idx].dma_count = config.sample_count;
    m_state[idx].dma_notify = config.dma_notify;
    m_state[idx].dma_notify_arg = config.dma_notify_arg;
    m_state[idx].dma_armed = true;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_h7::dma_start(hal::adc_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || m_dma == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].dma_armed || m_state[idx].dma_samples == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->bases[idx];
    const std::int32_t started = m_dma->start_transfer(
        hal::dma_controller::dma2, adc_stream(id), base + k_dr,
        reinterpret_cast<std::uintptr_t>(m_state[idx].dma_samples), m_state[idx].dma_count,
        m_state[idx].dma_notify, m_state[idx].dma_notify_arg);
    if (started != hal::error::k_ok)
    {
        return started;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(base, k_cr, k_cr_adstart);
    if (m_env->bus->had_bus_fault())
    {
        const std::int32_t stopped = m_dma->stop_stream(hal::dma_controller::dma2, adc_stream(id));
        if (stopped != hal::error::k_ok)
        {
            return hal::error::device_retains_buffer(stopped) ? stopped
                                                              : hal::error::k_device_owned;
        }
        return hal::error::k_io;
    }
    return hal::error::k_ok;
}

std::int32_t stm32_adc_h7::dma_stop(hal::adc_id id) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    const std::uintptr_t base = m_desc->bases[idx];
    m_env->bus->set_bits32(base, k_cr, k_cr_adstp);
    std::uint32_t cfgr = m_env->bus->read32(base, k_cfgr);
    cfgr &= ~(k_cfgr_dmngt_mask | k_cfgr_exten_mask);
    m_env->bus->write32(base, k_cfgr, cfgr);
    if (m_dma != nullptr)
    {
        const std::int32_t stopped = m_dma->stop_stream(hal::dma_controller::dma2, adc_stream(id));
        if (stopped != hal::error::k_ok)
        {
            return hal::error::device_retains_buffer(stopped) ? stopped
                                                              : hal::error::k_device_owned;
        }
    }
    m_state[idx].dma_armed = false;
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_h7::start_continuous(hal::adc_id id, std::uint8_t channel) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || channel > m_desc->max_channel)
    {
        return hal::error::k_invalid;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->bases[idx];
    program_channel(*m_env->bus, base, channel,
                    static_cast<std::uint32_t>(m_state[idx].sample_time));
    std::uint32_t cfgr = m_env->bus->read32(base, k_cfgr);
    cfgr |= k_cfgr_cont;
    m_env->bus->write32(base, k_cfgr, cfgr);
    m_env->bus->write32(base, k_isr, k_isr_eoc | k_isr_ovr);
    m_env->bus->set_bits32(base, k_cr, k_cr_adstart);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_h7::read_continuous(hal::adc_id id, std::uint16_t* out_value,
                                           std::uint32_t timeout_loops) noexcept
{
    if (!valid_id(id) || m_env == nullptr || out_value == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->bases[index_of(id)];
    std::uint32_t status = 0U;
    const std::int32_t rc =
        core::wait_register_any(*m_env->bus, base, k_isr, k_isr_eoc, k_isr_ovr, *m_env->clock,
                                100000U, status, timeout_loops == 0U ? 1U : timeout_loops);
    if (rc != hal::error::k_ok)
    {
        return rc;
    }
    *out_value = static_cast<std::uint16_t>(m_env->bus->read32(base, k_dr) & 0xFFFFU);
    m_env->bus->write32(base, k_isr, k_isr_eoc);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_h7::stop_continuous(hal::adc_id id) noexcept
{
    if (!valid_id(id) || m_env == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->bases[index_of(id)];
    m_env->bus->set_bits32(base, k_cr, k_cr_adstp);
    std::uint32_t cfgr = m_env->bus->read32(base, k_cfgr);
    cfgr &= ~k_cfgr_cont;
    m_env->bus->write32(base, k_cfgr, cfgr);
    return m_env->bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t stm32_adc_h7::transfer_dma(hal::adc_id id, std::uint16_t* buffer, std::uint16_t count,
                                        bool circular, std::uint32_t timeout_loops) noexcept
{
    if (!valid_id(id) || m_desc == nullptr || m_env == nullptr || !m_env->is_complete() ||
        buffer == nullptr || count == 0U || timeout_loops == 0U)
    {
        return hal::error::k_invalid;
    }
    if (m_dma == nullptr)
    {
        return hal::error::k_no_sys;
    }
    const std::size_t idx = index_of(id);
    if (!m_state[idx].ready)
    {
        return hal::error::k_invalid;
    }
    const std::uintptr_t base = m_desc->bases[idx];
    std::uint32_t cfgr = m_env->bus->read32(base, k_cfgr);
    cfgr &= ~k_cfgr_dmngt_mask;
    cfgr |= circular ? k_cfgr_dmngt_circular : k_cfgr_dmngt_oneshot;
    if (circular || count > 1U)
    {
        cfgr |= k_cfgr_cont;
    }
    m_env->bus->write32(base, k_cfgr, cfgr);

    const hal::dma_stream stream = adc_stream(id);
    hal::dma_config cfg{};
    cfg.controller = hal::dma_controller::dma2;
    cfg.stream = stream;
    cfg.channel = hal::dma_channel::channel0;
    cfg.direction = hal::dma_direction::periph_to_memory;
    cfg.peripheral_size = hal::dma_data_size::half_word;
    cfg.memory_size = hal::dma_data_size::half_word;
    cfg.memory_increment = true;
    cfg.circular = circular;
    cfg.dmamux_request = adc_request(id);
    const std::int32_t init_rc = m_dma->init_stream(cfg);
    if (init_rc != hal::error::k_ok)
    {
        return init_rc;
    }
    const std::int32_t start_rc =
        m_dma->start_transfer(cfg.controller, stream, base + k_dr,
                              reinterpret_cast<std::uintptr_t>(buffer), count, nullptr, nullptr);
    if (start_rc != hal::error::k_ok)
    {
        return start_rc;
    }
    m_env->bus->clear_bus_fault();
    m_env->bus->set_bits32(base, k_cr, k_cr_adstart);
    if (m_env->bus->had_bus_fault())
    {
        const std::int32_t stopped = m_dma->stop_stream(cfg.controller, stream);
        if (stopped != hal::error::k_ok)
        {
            return hal::error::device_retains_buffer(stopped) ? stopped
                                                              : hal::error::k_device_owned;
        }
        return hal::error::k_io;
    }
    std::int32_t result = hal::error::k_timed_out;
    for (std::uint32_t i = 0U; i < timeout_loops; ++i)
    {
        if (!m_dma->is_busy(cfg.controller, stream))
        {
            result = hal::error::k_ok;
            break;
        }
    }
    m_env->bus->set_bits32(base, k_cr, k_cr_adstp);
    const std::int32_t stop_rc = m_dma->stop_stream(cfg.controller, stream);
    if (stop_rc != hal::error::k_ok)
    {
        return hal::error::device_retains_buffer(stop_rc) ? stop_rc : hal::error::k_device_owned;
    }
    if (result == hal::error::k_ok && m_env->cache != nullptr &&
        m_env->allows_privileged_cache_ops())
    {
        m_env->cache->invalidate_from_device(reinterpret_cast<std::uintptr_t>(buffer),
                                             static_cast<std::size_t>(count) *
                                                 sizeof(std::uint16_t));
    }
    return result;
}

} // namespace hephaestus::drivers
