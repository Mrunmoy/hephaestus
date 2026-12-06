// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/drivers/usb_dwc2.hpp"

#include <cstdint>
#include <cstring>

namespace hephaestus
{
namespace drivers
{
namespace
{

namespace usb = hal::usb;

constexpr std::uint32_t k_gotgctl = 0x000U;
constexpr std::uint32_t k_gahbcfg = 0x008U;
constexpr std::uint32_t k_gusbcfg = 0x00CU;
constexpr std::uint32_t k_grstctl = 0x010U;
constexpr std::uint32_t k_gintsts = 0x014U;
constexpr std::uint32_t k_gintmsk = 0x018U;
constexpr std::uint32_t k_grxstsp = 0x020U;
constexpr std::uint32_t k_grxfsiz = 0x024U;
constexpr std::uint32_t k_dieptxf0 = 0x028U;
constexpr std::uint32_t k_gccfg = 0x038U;
constexpr std::uint32_t k_dieptxf1 = 0x104U;

constexpr std::uint32_t k_dcfg = 0x000U;
constexpr std::uint32_t k_dctl = 0x004U;
constexpr std::uint32_t k_diepmsk = 0x010U;
constexpr std::uint32_t k_doepmsk = 0x014U;
constexpr std::uint32_t k_daintmsk = 0x01CU;
constexpr std::uint32_t k_diepempmsk = 0x034U;

constexpr std::uint32_t k_diepctl_base = 0x100U;
constexpr std::uint32_t k_diepint_base = 0x108U;
constexpr std::uint32_t k_dieptsiz_base = 0x110U;
constexpr std::uint32_t k_dtxfsts_base = 0x118U;

constexpr std::uint32_t k_doepctl_base = 0x300U;
constexpr std::uint32_t k_doepint_base = 0x308U;
constexpr std::uint32_t k_doeptsiz_base = 0x310U;
constexpr std::uint32_t k_ep_reg_spacing = 0x20U;

constexpr std::uint32_t k_grstctl_csrst = 1U << 0U;
constexpr std::uint32_t k_grstctl_rxfflsh = 1U << 4U;
constexpr std::uint32_t k_grstctl_txfflsh = 1U << 5U;
constexpr std::uint32_t k_grstctl_txfnum_shift = 6U;
constexpr std::uint32_t k_grstctl_txfnum_all = 0x10U << k_grstctl_txfnum_shift;
constexpr std::uint32_t k_grstctl_ahbidl = 1U << 31U;

constexpr std::uint32_t k_gahbcfg_gint = 1U << 0U;
constexpr std::uint32_t k_gusbcfg_physel = 1U << 6U;
constexpr std::uint32_t k_gusbcfg_trdt_shift = 10U;
constexpr std::uint32_t k_gusbcfg_trdt_mask = 0xFU << k_gusbcfg_trdt_shift;
constexpr std::uint32_t k_gusbcfg_fhmod = 1U << 29U;
constexpr std::uint32_t k_gusbcfg_fdmod = 1U << 30U;

constexpr std::uint32_t k_gccfg_pwrdwn = 1U << 16U;
constexpr std::uint32_t k_gccfg_vbusasen = 1U << 18U;
constexpr std::uint32_t k_gccfg_vbusbsen = 1U << 19U;
constexpr std::uint32_t k_gccfg_novbussens = 1U << 21U;
constexpr std::uint32_t k_gccfg_vbden = 1U << 21U;
constexpr std::uint32_t k_gotgctl_bvaloen = 1U << 6U;
constexpr std::uint32_t k_gotgctl_bvaloval = 1U << 7U;

constexpr std::uint32_t k_dcfg_dspd_mask = 0x3U;
constexpr std::uint32_t k_dcfg_dspd_full_speed = 0x3U;
constexpr std::uint32_t k_dcfg_dad_shift = 4U;
constexpr std::uint32_t k_dcfg_dad_mask = 0x7FU << k_dcfg_dad_shift;

constexpr std::uint32_t k_dctl_sdis = 1U << 1U;
constexpr std::uint32_t k_dctl_cginak = 1U << 8U;
constexpr std::uint32_t k_gintsts_cmod_host = 1U << 0U;

constexpr std::uint32_t k_diemsk_xfrcm = 1U << 0U;
constexpr std::uint32_t k_diemsk_epdm = 1U << 1U;
constexpr std::uint32_t k_doemsk_stupm = 1U << 3U;
constexpr std::uint32_t k_doemsk_otepsprm = 1U << 5U;

constexpr std::uint32_t k_gint_sof = 1U << 3U;
constexpr std::uint32_t k_gint_rxflvl = 1U << 4U;
constexpr std::uint32_t k_gint_usbsusp = 1U << 11U;
constexpr std::uint32_t k_gint_usbrst = 1U << 12U;
constexpr std::uint32_t k_gint_enumdne = 1U << 13U;
constexpr std::uint32_t k_gint_iepint = 1U << 18U;
constexpr std::uint32_t k_gint_oepint = 1U << 19U;
constexpr std::uint32_t k_gint_wkuint = 1U << 31U;

constexpr std::uint32_t k_grxsts_epnum_mask = 0x0FU;
constexpr std::uint32_t k_grxsts_bcnt_shift = 4U;
constexpr std::uint32_t k_grxsts_bcnt_mask = 0x7FFU << k_grxsts_bcnt_shift;
constexpr std::uint32_t k_grxsts_pktsts_shift = 17U;
constexpr std::uint32_t k_grxsts_pktsts_mask = 0x0FU << k_grxsts_pktsts_shift;
constexpr std::uint32_t k_pktsts_global_out_nak = 1U;
constexpr std::uint32_t k_pktsts_out_data = 2U;
constexpr std::uint32_t k_pktsts_out_complete = 3U;
constexpr std::uint32_t k_pktsts_setup_complete = 4U;
constexpr std::uint32_t k_pktsts_setup_data = 6U;

constexpr std::uint32_t k_ep_ena = 1U << 31U;
constexpr std::uint32_t k_ep_dis = 1U << 30U;
constexpr std::uint32_t k_sd0_pid = 1U << 28U;
constexpr std::uint32_t k_snak = 1U << 27U;
constexpr std::uint32_t k_cnak = 1U << 26U;
constexpr std::uint32_t k_tx_fnum_shift = 22U;
constexpr std::uint32_t k_ep_stall = 1U << 21U;
constexpr std::uint32_t k_eptyp_bulk = 2U << 18U;
constexpr std::uint32_t k_ep_usbaep = 1U << 15U;

constexpr std::uint32_t k_diepint_xfrc = 1U << 0U;
constexpr std::uint32_t k_diepint_epdisd = 1U << 1U;
constexpr std::uint32_t k_diepint_ittxfe = 1U << 4U;
constexpr std::uint32_t k_diepint_inepne = 1U << 6U;
constexpr std::uint32_t k_diepint_txfe = 1U << 7U;
constexpr std::uint32_t k_diepint_nak = 1U << 13U;

constexpr std::uint32_t k_doepint_xfrc = 1U << 0U;
constexpr std::uint32_t k_doepint_stup = 1U << 3U;
constexpr std::uint32_t k_doepint_otepspr = 1U << 5U;
constexpr std::uint32_t k_ep_int_clear_mask = 0xFB7FU;

constexpr std::uint8_t k_req_dir_in = 0x80U;
constexpr std::uint8_t k_req_type_mask = 0x60U;
constexpr std::uint8_t k_req_type_standard = 0x00U;
constexpr std::uint8_t k_req_recipient_mask = 0x1FU;
constexpr std::uint8_t k_req_recipient_interface = 0x01U;
constexpr std::uint8_t k_req_recipient_endpoint = 0x02U;
constexpr std::uint16_t k_feature_endpoint_halt = 0x0000U;

constexpr std::uint32_t k_event_reset = 1U << 0U;
constexpr std::uint32_t k_event_enumerated = 1U << 1U;
constexpr std::uint32_t k_event_suspend = 1U << 2U;
constexpr std::uint32_t k_event_resume = 1U << 3U;
constexpr std::uint32_t k_event_sof = 1U << 4U;

class irq_scope
{
public:
    explicit irq_scope(core::irq_guard_policy* guard) noexcept
        : m_guard(guard)
    {
        if (m_guard != nullptr)
        {
            m_state = m_guard->lock();
        }
    }

    ~irq_scope() noexcept
    {
        if (m_guard != nullptr)
        {
            m_guard->unlock(m_state);
        }
    }

    irq_scope(const irq_scope&) = delete;
    irq_scope& operator=(const irq_scope&) = delete;

private:
    core::irq_guard_policy* m_guard = nullptr;
    std::uint32_t m_state = 0U;
};

hal::setup_packet parse_setup_packet(const std::uint8_t* raw) noexcept
{
    hal::setup_packet setup{};
    setup.bm_request_type = raw[0];
    setup.b_request = raw[1];
    setup.w_value = static_cast<std::uint16_t>(raw[2]) |
                    static_cast<std::uint16_t>(static_cast<std::uint16_t>(raw[3]) << 8U);
    setup.w_index = static_cast<std::uint16_t>(raw[4]) |
                    static_cast<std::uint16_t>(static_cast<std::uint16_t>(raw[5]) << 8U);
    setup.w_length = static_cast<std::uint16_t>(raw[6]) |
                     static_cast<std::uint16_t>(static_cast<std::uint16_t>(raw[7]) << 8U);
    return setup;
}

} // namespace

std::uint32_t dwc2_device::read_reg(std::uint32_t off) const noexcept
{
    if (m_env.bus == nullptr)
    {
        return 0U;
    }
    return m_env.bus->read32(m_desc.otg_base, off);
}

void dwc2_device::write_reg(std::uint32_t off, std::uint32_t val) const noexcept
{
    if (m_env.bus == nullptr)
    {
        return;
    }
    m_env.bus->write32(m_desc.otg_base, off, val);
}

bool dwc2_device::wait_bit_set(std::uint32_t off, std::uint32_t mask) const noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.reset_timeout_loops; ++i)
    {
        if ((read_reg(off) & mask) == mask)
        {
            return true;
        }
    }
    return false;
}

bool dwc2_device::wait_bit_clear(std::uint32_t off, std::uint32_t mask) const noexcept
{
    for (std::uint32_t i = 0U; i < m_desc.reset_timeout_loops; ++i)
    {
        if ((read_reg(off) & mask) == 0U)
        {
            return true;
        }
    }
    return false;
}

std::uint32_t dwc2_device::compute_trdt() const noexcept
{
    const std::uint32_t hz = m_hooks.read_core_clock_hz();
    if (hz >= 200000000U)
    {
        return 9U;
    }
    if (hz >= 32000000U)
    {
        return 6U;
    }
    return 9U;
}

std::int32_t dwc2_device::core_soft_reset() const noexcept
{
    const std::uint32_t grstctl_addr = core_reg(k_grstctl);
    if (!wait_bit_set(grstctl_addr, k_grstctl_ahbidl))
    {
        return hal::error::k_timed_out;
    }
    write_reg(grstctl_addr, read_reg(grstctl_addr) | k_grstctl_csrst);
    if (!wait_bit_clear(grstctl_addr, k_grstctl_csrst))
    {
        return hal::error::k_timed_out;
    }
    return hal::error::k_ok;
}

std::int32_t dwc2_device::flush_rx_fifo() const noexcept
{
    const std::uint32_t grstctl_addr = core_reg(k_grstctl);
    write_reg(grstctl_addr, read_reg(grstctl_addr) | k_grstctl_rxfflsh);
    if (!wait_bit_clear(grstctl_addr, k_grstctl_rxfflsh))
    {
        return hal::error::k_timed_out;
    }
    return hal::error::k_ok;
}

std::int32_t dwc2_device::flush_all_tx_fifos() const noexcept
{
    const std::uint32_t grstctl_addr = core_reg(k_grstctl);
    const std::uint32_t cur = read_reg(grstctl_addr);
    write_reg(grstctl_addr, (cur & ~(0x1FU << k_grstctl_txfnum_shift)) | k_grstctl_txfnum_all |
                                k_grstctl_txfflsh);
    if (!wait_bit_clear(grstctl_addr, k_grstctl_txfflsh))
    {
        return hal::error::k_timed_out;
    }
    return hal::error::k_ok;
}

void dwc2_device::flush_tx_fifo(std::uint8_t fifo_num) const noexcept
{
    const std::uint32_t grstctl_addr = core_reg(k_grstctl);
    for (std::uint32_t i = 0U; i < m_desc.ep_disable_timeout; ++i)
    {
        if ((read_reg(grstctl_addr) & k_grstctl_ahbidl) != 0U)
        {
            break;
        }
    }
    write_reg(grstctl_addr,
              (static_cast<std::uint32_t>(fifo_num) << k_grstctl_txfnum_shift) | k_grstctl_txfflsh);
    for (std::uint32_t i = 0U; i < m_desc.ep_disable_timeout; ++i)
    {
        if ((read_reg(grstctl_addr) & k_grstctl_txfflsh) == 0U)
        {
            break;
        }
    }
}

void dwc2_device::read_rx_fifo(std::uint8_t* dst, std::uint16_t byte_count) const noexcept
{
    const std::uint32_t word_count = (static_cast<std::uint32_t>(byte_count) + 3U) / 4U;
    for (std::uint32_t i = 0U; i < word_count; ++i)
    {
        const std::uint32_t word = read_reg(fifo_reg(0U));
        const std::uint32_t bytes_left = static_cast<std::uint32_t>(byte_count) - (i * 4U);
        const std::uint32_t to_copy = bytes_left < 4U ? bytes_left : 4U;
        std::memcpy(dst + (static_cast<std::size_t>(i) * 4U), &word, to_copy);
    }
}

void dwc2_device::drain_rx_fifo(std::uint16_t byte_count) const noexcept
{
    const std::uint32_t word_count = (static_cast<std::uint32_t>(byte_count) + 3U) / 4U;
    for (std::uint32_t i = 0U; i < word_count; ++i)
    {
        [[maybe_unused]] const std::uint32_t word = read_reg(fifo_reg(0U));
    }
}

void dwc2_device::apply_endpoint_masks() const noexcept
{
    write_reg(dev_reg(k_diepmsk), k_diemsk_xfrcm | k_diemsk_epdm);
    write_reg(dev_reg(k_doepmsk), k_doemsk_stupm | k_doemsk_otepsprm);
    write_reg(dev_reg(k_daintmsk), (1U << 0U) | (1U << 16U));
}

void dwc2_device::apply_fifo_map() const noexcept
{
    if (m_rx_fifo_words == 0U || m_ep0_tx_fifo_words == 0U)
    {
        return;
    }
    write_reg(core_reg(k_grxfsiz), m_rx_fifo_words);
    write_reg(core_reg(k_dieptxf0),
              (static_cast<std::uint32_t>(m_ep0_tx_fifo_words) << 16U) | m_rx_fifo_words);
}

std::uint32_t dwc2_device::take_pending_event() noexcept
{
    const irq_scope guard(m_env.irq_guard);
    std::uint32_t pending = m_pending_events;
    if (pending != 0U)
    {
        const std::uint32_t selected = pending & (~pending + 1U);
        m_pending_events &= ~selected;
        pending = selected;
    }
    return pending;
}

std::int32_t dwc2_device::dispatch_pending_setup() noexcept
{
    if (!m_has_pending_setup)
    {
        return hal::error::k_no_data;
    }
    if (m_ep0_external_protocol)
    {
        return hal::error::k_ok;
    }
    m_has_pending_setup = false;
    return ep0_handle_setup(m_pending_setup);
}

std::int32_t dwc2_device::dispatch_setup_if_complete() noexcept
{
    const std::uint32_t doepint = read_reg(dev_reg(k_doepint_base));
    if ((doepint & k_doepint_stup) != 0U)
    {
        write_reg(dev_reg(k_doepint_base), k_doepint_stup | k_doepint_xfrc);
        if (m_ep0_external_protocol)
        {
            const std::int32_t poll_status = ep0_poll_in_complete();
            if (poll_status == hal::error::k_ok || poll_status == hal::error::k_no_data)
            {
                ep0_cancel_pending_transfers();
            }
        }
        return dispatch_pending_setup();
    }
    return hal::error::k_no_data;
}

std::int32_t dwc2_device::handle_out_data_status(std::uint8_t ep_num,
                                                 std::uint16_t byte_count) noexcept
{
    if (ep_num == 0U)
    {
        if (m_ep0_external_protocol)
        {
            std::int32_t status = hal::error::k_ok;
            if (byte_count == 0U)
            {
                status = ep0_push_out_data(nullptr, 0U);
            }
            else if (byte_count > usb::k_ep0_max_packet)
            {
                drain_rx_fifo(byte_count);
                ep0_stall();
                status = hal::error::k_invalid;
            }
            else
            {
                std::uint8_t packet[usb::k_ep0_max_packet] = {};
                read_rx_fifo(packet, byte_count);
                status = ep0_push_out_data(packet, byte_count);
            }
            if (status == hal::error::k_ok)
            {
                write_reg(dev_reg(k_doepint_base), k_doepint_xfrc);
            }
            return status;
        }

        if (byte_count > 0U)
        {
            drain_rx_fifo(byte_count);
            ep0_stall();
            return hal::error::k_invalid;
        }
        const std::int32_t status = ep0_handle_status_out();
        if (status == hal::error::k_ok)
        {
            write_reg(dev_reg(k_doepint_base), k_doepint_xfrc);
        }
        return status;
    }

    if (byte_count > usb::k_bulk_max_packet)
    {
        drain_rx_fifo(byte_count);
        [[maybe_unused]] const std::int32_t rearm_ign = bulk_rearm_out(ep_num);
        return hal::error::k_invalid;
    }

    std::uint8_t packet[usb::k_bulk_max_packet] = {};
    if (byte_count > 0U)
    {
        read_rx_fifo(packet, byte_count);
    }
    const std::int32_t queue_status = bulk_queue_received_packet(ep_num, packet, byte_count);
    const std::int32_t rearmed = bulk_rearm_out(ep_num);
    if (queue_status != hal::error::k_ok)
    {
        return queue_status;
    }
    return rearmed;
}

void dwc2_device::handle_irq() noexcept
{
    if (!m_initialized || !m_started)
    {
        return;
    }
    m_in_isr = true;
    ep0_handle_in_interrupt();
    bulk_handle_in_interrupt();
    hal::usb_device_event event = hal::usb_device_event::none;
    const std::int32_t polled = poll_event(&event);
    if (polled != hal::error::k_ok && polled != hal::error::k_no_data)
    {
        event = hal::usb_device_event::none;
    }
    switch (event)
    {
        case hal::usb_device_event::reset: m_pending_events |= k_event_reset; break;
        case hal::usb_device_event::enumerated: m_pending_events |= k_event_enumerated; break;
        case hal::usb_device_event::suspend: m_pending_events |= k_event_suspend; break;
        case hal::usb_device_event::resume: m_pending_events |= k_event_resume; break;
        case hal::usb_device_event::sof: m_pending_events |= k_event_sof; break;
        case hal::usb_device_event::none: break;
    }
    m_in_isr = false;
}

std::int32_t dwc2_device::init(const hal::usb_device_config& config) noexcept
{
    if (m_env.bus == nullptr)
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t fifo_total = static_cast<std::uint32_t>(config.rx_fifo_words) +
                                     static_cast<std::uint32_t>(config.ep0_tx_fifo_words) +
                                     m_desc.bulk_tx_fifo_words;
    if (config.rx_fifo_words == 0U || config.ep0_tx_fifo_words == 0U ||
        fifo_total > m_desc.total_fifo_words)
    {
        return hal::error::k_invalid;
    }

    m_hooks.prepare_device(*m_env.bus, m_env.clocks);
    write_reg(pcgcctl_reg(), 0U);
    write_reg(core_reg(k_gahbcfg), 0U);

    write_reg(core_reg(k_gusbcfg), read_reg(core_reg(k_gusbcfg)) | k_gusbcfg_physel);

    const std::int32_t reset_status = core_soft_reset();
    if (reset_status != hal::error::k_ok)
    {
        m_hooks.disable_clocks(m_env.clocks);
        return reset_status;
    }

    std::uint32_t gusbcfg = read_reg(core_reg(k_gusbcfg));
    gusbcfg &= ~(k_gusbcfg_fhmod | k_gusbcfg_trdt_mask);
    gusbcfg |= k_gusbcfg_fdmod | (compute_trdt() << k_gusbcfg_trdt_shift);
    write_reg(core_reg(k_gusbcfg), gusbcfg);

    if (!wait_bit_clear(core_reg(k_gintsts), k_gintsts_cmod_host))
    {
        m_hooks.disable_clocks(m_env.clocks);
        return hal::error::k_timed_out;
    }

    std::uint32_t gccfg = read_reg(core_reg(k_gccfg)) | k_gccfg_pwrdwn;
    if (m_desc.vbus_model == dwc2_vbus_model::h7_vbden)
    {
        gccfg &= ~k_gccfg_vbden;
        write_reg(core_reg(k_gccfg), gccfg);
        std::uint32_t gotg = read_reg(core_reg(k_gotgctl));
        gotg &= ~((1U << 2U) | (1U << 3U) | (1U << 4U) | (1U << 5U));
        gotg |= k_gotgctl_bvaloen | k_gotgctl_bvaloval;
        write_reg(core_reg(k_gotgctl), gotg);
    }
    else
    {
        if (config.vbus_sensing)
        {
            gccfg &= ~k_gccfg_novbussens;
            gccfg |= k_gccfg_vbusbsen;
        }
        else
        {
            gccfg |= k_gccfg_novbussens;
            gccfg &= ~(k_gccfg_vbusasen | k_gccfg_vbusbsen);
        }
        write_reg(core_reg(k_gccfg), gccfg);
    }

    std::uint32_t dcfg = read_reg(dev_reg(k_dcfg));
    dcfg &= ~k_dcfg_dspd_mask;
    dcfg |= k_dcfg_dspd_full_speed;
    write_reg(dev_reg(k_dcfg), dcfg);

    m_rx_fifo_words = config.rx_fifo_words;
    m_ep0_tx_fifo_words = config.ep0_tx_fifo_words;
    apply_fifo_map();

    write_reg(core_reg(k_gintsts), 0xFFFFFFFFU);
    std::uint32_t gint_mask = k_gint_rxflvl | k_gint_usbrst | k_gint_enumdne | k_gint_usbsusp |
                              k_gint_wkuint | k_gint_iepint | k_gint_oepint;
    if (config.sof_interrupt)
    {
        gint_mask |= k_gint_sof;
    }
    write_reg(core_reg(k_gintmsk), gint_mask);
    apply_endpoint_masks();
    write_reg(core_reg(k_gahbcfg), read_reg(core_reg(k_gahbcfg)) | k_gahbcfg_gint);
    write_reg(dev_reg(k_dctl), read_reg(dev_reg(k_dctl)) | k_dctl_sdis);

    m_initialized = true;
    m_started = false;
    m_enumerated = false;
    m_pending_events = 0U;
    m_has_pending_setup = false;
    return m_env.bus->had_bus_fault() ? hal::error::k_io : hal::error::k_ok;
}

std::int32_t dwc2_device::start() noexcept
{
    if (!m_initialized)
    {
        return hal::error::k_invalid;
    }
    write_reg(dev_reg(k_dctl), read_reg(dev_reg(k_dctl)) & ~k_dctl_sdis);
    m_started = true;
    if (m_env.irqs != nullptr)
    {
        m_env.irqs->enable_line(m_desc.irq_num, m_desc.irq_priority);
    }
    return hal::error::k_ok;
}

void dwc2_device::stop() noexcept
{
    if (!m_initialized)
    {
        return;
    }
    if (m_env.irqs != nullptr)
    {
        m_env.irqs->disable_line(m_desc.irq_num);
    }
    write_reg(dev_reg(k_dctl), read_reg(dev_reg(k_dctl)) | k_dctl_sdis);
    m_started = false;
    m_enumerated = false;
}

std::int32_t dwc2_device::poll_event(hal::usb_device_event* out_event) noexcept
{
    if (out_event == nullptr)
    {
        return hal::error::k_invalid;
    }
    *out_event = hal::usb_device_event::none;
    if (!m_initialized || !m_started)
    {
        return hal::error::k_invalid;
    }

    if (!m_in_isr)
    {
        const std::uint32_t event = take_pending_event();
        if ((event & k_event_reset) != 0U)
        {
            *out_event = hal::usb_device_event::reset;
        }
        else if ((event & k_event_enumerated) != 0U)
        {
            *out_event = hal::usb_device_event::enumerated;
        }
        else if ((event & k_event_suspend) != 0U)
        {
            *out_event = hal::usb_device_event::suspend;
        }
        else if ((event & k_event_resume) != 0U)
        {
            *out_event = hal::usb_device_event::resume;
        }
        else if (event != 0U)
        {
            *out_event = hal::usb_device_event::sof;
        }
        if (*out_event != hal::usb_device_event::none)
        {
            return hal::error::k_ok;
        }
    }

    const std::uint32_t gintsts = read_reg(core_reg(k_gintsts));
    if ((gintsts & k_gint_usbrst) != 0U)
    {
        write_reg(core_reg(k_gintsts), k_gint_usbrst);
        m_enumerated = false;
        m_has_pending_setup = false;
        if (m_ep0_external_protocol)
        {
            ep0_cancel_pending_transfers();
        }
        if (flush_rx_fifo() != hal::error::k_ok || flush_all_tx_fifos() != hal::error::k_ok)
        {
            return hal::error::k_timed_out;
        }
        write_reg(dev_reg(k_dcfg), read_reg(dev_reg(k_dcfg)) & ~k_dcfg_dad_mask);
        [[maybe_unused]] const std::int32_t bulk_ign = bulk_deinit(1U);
        ep0_reset();
        const std::int32_t ep0_status = ep0_init();
        if (ep0_status != hal::error::k_ok)
        {
            return ep0_status;
        }
        apply_fifo_map();
        bulk_reset_fifo_map();
        apply_endpoint_masks();
        *out_event = hal::usb_device_event::reset;
        return hal::error::k_ok;
    }

    if ((gintsts & k_gint_enumdne) != 0U)
    {
        write_reg(core_reg(k_gintsts), k_gint_enumdne);
        write_reg(dev_reg(k_dctl), read_reg(dev_reg(k_dctl)) | k_dctl_cginak);
        m_enumerated = true;
        *out_event = hal::usb_device_event::enumerated;
        return hal::error::k_ok;
    }

    if ((gintsts & k_gint_usbsusp) != 0U)
    {
        write_reg(core_reg(k_gintsts), k_gint_usbsusp);
        *out_event = hal::usb_device_event::suspend;
        return hal::error::k_ok;
    }

    if ((gintsts & k_gint_wkuint) != 0U)
    {
        write_reg(core_reg(k_gintsts), k_gint_wkuint);
        *out_event = hal::usb_device_event::resume;
        return hal::error::k_ok;
    }

    if ((gintsts & k_gint_rxflvl) != 0U)
    {
        const std::int32_t rx_status = process_rx_fifo();
        if (rx_status != hal::error::k_ok && rx_status != hal::error::k_no_data)
        {
            return rx_status;
        }
    }

    if ((gintsts & k_gint_oepint) != 0U)
    {
        const std::uint32_t doepint = read_reg(dev_reg(k_doepint_base));
        if ((doepint & k_doepint_stup) != 0U)
        {
            const std::int32_t stup_status = dispatch_setup_if_complete();
            if (stup_status != hal::error::k_ok && stup_status != hal::error::k_no_data)
            {
                return stup_status;
            }
        }
        else if ((doepint & k_doepint_otepspr) != 0U)
        {
            write_reg(dev_reg(k_doepint_base), k_doepint_otepspr | k_doepint_xfrc);
            const std::int32_t status_out = ep0_handle_status_out();
            if (status_out != hal::error::k_ok)
            {
                return status_out;
            }
        }
    }

    if ((gintsts & k_gint_sof) != 0U)
    {
        write_reg(core_reg(k_gintsts), k_gint_sof);
        *out_event = hal::usb_device_event::sof;
        return hal::error::k_ok;
    }

    return hal::error::k_no_data;
}

std::int32_t dwc2_device::process_rx_fifo() noexcept
{
    if (!m_initialized || !m_started)
    {
        return hal::error::k_invalid;
    }
    bool did_work = false;
    std::int32_t result = hal::error::k_ok;

    constexpr std::uint32_t k_max_rx_drain_packets = 256U;
    std::uint32_t packets_drained = 0U;
    while ((read_reg(core_reg(k_gintsts)) & k_gint_rxflvl) != 0U)
    {
        if (m_env.bus->had_bus_fault())
        {
            return hal::error::k_io;
        }
        if (++packets_drained > k_max_rx_drain_packets)
        {
            return (result == hal::error::k_ok) ? hal::error::k_busy : result;
        }
        const std::uint32_t status = read_reg(core_reg(k_grxstsp));
        const std::uint8_t ep_num = static_cast<std::uint8_t>(status & k_grxsts_epnum_mask);
        const std::uint16_t byte_count =
            static_cast<std::uint16_t>((status & k_grxsts_bcnt_mask) >> k_grxsts_bcnt_shift);
        const std::uint32_t pkt_status = (status & k_grxsts_pktsts_mask) >> k_grxsts_pktsts_shift;
        did_work = true;

        switch (pkt_status)
        {
            case k_pktsts_setup_data:
            {
                if (ep_num != 0U || byte_count != 8U)
                {
                    drain_rx_fifo(byte_count);
                    ep0_stall();
                    result = hal::error::k_invalid;
                    break;
                }
                std::uint8_t raw_setup[8] = {};
                read_rx_fifo(raw_setup, sizeof(raw_setup));
                m_pending_setup = parse_setup_packet(raw_setup);
                m_has_pending_setup = true;
                break;
            }
            case k_pktsts_out_data:
            {
                const std::int32_t out_status = handle_out_data_status(ep_num, byte_count);
                if (out_status != hal::error::k_ok && result == hal::error::k_ok)
                {
                    result = out_status;
                }
                break;
            }
            case k_pktsts_out_complete:
            case k_pktsts_global_out_nak:
            case k_pktsts_setup_complete: break;
            default:
                drain_rx_fifo(byte_count);
                result = hal::error::k_invalid;
                break;
        }
    }

    const std::int32_t setup_status = dispatch_setup_if_complete();
    if (setup_status == hal::error::k_ok)
    {
        did_work = true;
    }
    else if (setup_status != hal::error::k_no_data && result == hal::error::k_ok)
    {
        did_work = true;
        result = setup_status;
    }

    return did_work ? result : hal::error::k_no_data;
}

std::int32_t dwc2_device::bulk_receive_ep1(std::uint8_t* buf, std::uint16_t max_len) noexcept
{
    std::uint16_t out_len = 0U;
    const std::int32_t status = bulk_receive(1U, buf, max_len, &out_len);
    if (status != hal::error::k_ok)
    {
        return status;
    }
    return static_cast<std::int32_t>(out_len);
}

std::int32_t dwc2_device::bulk_transmit_ep1(const std::uint8_t* buf, std::uint16_t len) noexcept
{
    const std::int32_t status = bulk_send(1U, buf, len);
    if (status != hal::error::k_ok)
    {
        return status;
    }
    return static_cast<std::int32_t>(len);
}

bool dwc2_device::take_pending_setup(hal::setup_packet* out) noexcept
{
    if (out == nullptr || !m_has_pending_setup || !m_ep0_external_protocol)
    {
        return false;
    }
    *out = m_pending_setup;
    m_has_pending_setup = false;
    return true;
}

// ── EP0 Engine ──────────────────────────────────────────────────────────────

void dwc2_device::ep0_abort_in() noexcept
{
    write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~1U);
    if ((read_reg(dev_reg(k_diepctl_base)) & k_ep_ena) != 0U)
    {
        write_reg(dev_reg(k_diepint_base), k_diepint_epdisd);
        write_reg(dev_reg(k_diepctl_base), read_reg(dev_reg(k_diepctl_base)) | k_snak | k_ep_dis);
        for (std::uint32_t i = 0U; i < m_desc.ep_disable_timeout; ++i)
        {
            if ((read_reg(dev_reg(k_diepint_base)) & k_diepint_epdisd) != 0U)
            {
                break;
            }
        }
        write_reg(dev_reg(k_diepint_base), k_diepint_epdisd | k_diepint_xfrc | k_diepint_ittxfe);
    }
    flush_tx_fifo(0U);
    write_reg(dev_reg(k_dieptsiz_base), 0U);
    m_ep0_tx_length = 0U;
    m_ep0_tx_offset = 0U;
}

void dwc2_device::ep0_arm_status_out_internal() noexcept
{
    write_reg(dev_reg(k_doeptsiz_base), (1U << 19U) | usb::k_ep0_max_packet);
    write_reg(dev_reg(k_doepctl_base), read_reg(dev_reg(k_doepctl_base)) | k_ep_ena | k_cnak);
    m_ep0_state = ep0_state::status_out;
}

void dwc2_device::ep0_arm_setup_out() noexcept
{
    write_reg(dev_reg(k_doeptsiz_base), (3U << 29U) | (1U << 19U) | usb::k_ep0_max_packet);
    write_reg(dev_reg(k_doepctl_base), read_reg(dev_reg(k_doepctl_base)) | k_ep_ena | k_cnak);
    m_ep0_state = ep0_state::idle;
}

void dwc2_device::ep0_fill_tx_fifo() noexcept
{
    if (m_ep0_tx_offset >= m_ep0_tx_length)
    {
        write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~1U);
        return;
    }
    const std::uint32_t remaining =
        static_cast<std::uint32_t>(m_ep0_tx_length) - static_cast<std::uint32_t>(m_ep0_tx_offset);
    const std::uint32_t needed_words = (remaining + 3U) / 4U;
    if ((read_reg(dev_reg(k_dtxfsts_base)) & 0xFFFFU) < needed_words)
    {
        return;
    }
    for (std::uint32_t i = 0U; i < needed_words; ++i)
    {
        std::uint32_t word = 0U;
        const std::uint32_t bytes_left = remaining - (i * 4U);
        const std::uint32_t to_copy = bytes_left < 4U ? bytes_left : 4U;
        std::memcpy(&word, m_ep0_tx_buffer + m_ep0_tx_offset + (static_cast<std::size_t>(i) * 4U),
                    to_copy);
        write_reg(fifo_reg(0U), word);
    }
    m_ep0_tx_offset = m_ep0_tx_length;
    write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~1U);
}

void dwc2_device::ep0_push_xfer_completion(hal::usb_ep0_xfer_kind kind, std::uint16_t len,
                                           bool cancelled) noexcept
{
    const std::uint8_t next =
        static_cast<std::uint8_t>((m_ep0_xfer_tail + 1U) % k_xfer_queue_depth);
    if (next == m_ep0_xfer_head)
    {
        m_ep0_xfer_head = static_cast<std::uint8_t>((m_ep0_xfer_head + 1U) % k_xfer_queue_depth);
    }
    m_ep0_xfer_queue[m_ep0_xfer_tail] = hal::usb_ep0_xfer_completion{
        .kind = kind,
        .actual_length = len,
        .cancelled = cancelled,
    };
    m_ep0_xfer_tail = next;
}

std::int32_t dwc2_device::ep0_init() noexcept
{
    m_ep0_stalled = false;
    m_ep0_config_value = 0U;
    m_ep0_deferred_address = 0U;
    m_ep0_address_pending = false;
    m_ep0_state = ep0_state::idle;
    m_ep0_tx_length = 0U;
    m_ep0_tx_offset = 0U;
    m_ep0_ext_in_pending = false;
    m_ep0_ext_in_len = 0U;
    m_ep0_ext_out_pending = false;
    m_ep0_ext_out_buffer = nullptr;
    m_ep0_ext_out_capacity = 0U;
    m_ep0_ext_out_received = 0U;
    m_ep0_xfer_head = 0U;
    m_ep0_xfer_tail = 0U;

    write_reg(dev_reg(k_diepctl_base), k_ep_usbaep | k_snak);
    write_reg(dev_reg(k_doepctl_base), k_ep_usbaep);
    ep0_arm_setup_out();
    return hal::error::k_ok;
}

std::int32_t dwc2_device::ep0_send_data(const std::uint8_t* data, std::uint16_t len) noexcept
{
    if (len > usb::k_ep0_max_packet)
    {
        return hal::error::k_invalid;
    }
    if (len > 0U && data == nullptr)
    {
        return hal::error::k_invalid;
    }
    if (m_ep0_external_protocol)
    {
        ep0_abort_in();
        if (m_ep0_address_pending)
        {
            std::uint32_t dcfg = read_reg(dev_reg(k_dcfg));
            dcfg &= ~k_dcfg_dad_mask;
            dcfg |= (static_cast<std::uint32_t>(m_ep0_deferred_address) << k_dcfg_dad_shift) &
                    k_dcfg_dad_mask;
            write_reg(dev_reg(k_dcfg), dcfg);
            m_ep0_address_pending = false;
        }
    }
    else if ((read_reg(dev_reg(k_diepctl_base)) & k_ep_ena) != 0U)
    {
        return hal::error::k_busy;
    }

    write_reg(dev_reg(k_diepint_base), k_diepint_xfrc | k_diepint_epdisd | k_diepint_ittxfe |
                                           k_diepint_inepne | k_diepint_nak);
    if (len > 0U)
    {
        std::memcpy(m_ep0_tx_buffer, data, len);
    }
    m_ep0_tx_length = len;
    m_ep0_tx_offset = 0U;
    write_reg(dev_reg(k_dieptsiz_base), (1U << 19U) | len);

    std::uint32_t ctl = read_reg(dev_reg(k_diepctl_base));
    ctl &= ~k_ep_stall;
    ctl |= k_ep_ena | k_cnak;
    write_reg(dev_reg(k_diepctl_base), ctl);

    if (len > 0U)
    {
        write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) | 1U);
    }
    else
    {
        write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~1U);
    }

    if (m_ep0_external_protocol)
    {
        m_ep0_ext_in_pending = true;
        m_ep0_ext_in_len = len;
        m_ep0_state = (len > 0U) ? ep0_state::data_in : ep0_state::status_in;
        return hal::error::k_ok;
    }
    m_ep0_state = (len > 0U) ? ep0_state::data_in : ep0_state::status_in;
    return hal::error::k_ok;
}

std::int32_t dwc2_device::ep0_send_zlp() noexcept
{
    return ep0_send_data(nullptr, 0U);
}

std::int32_t dwc2_device::ep0_poll_in_complete() noexcept
{
    if (m_ep0_state != ep0_state::data_in && m_ep0_state != ep0_state::status_in)
    {
        return hal::error::k_no_data;
    }
    const std::uint32_t diepint = read_reg(dev_reg(k_diepint_base));
    if ((diepint & k_diepint_xfrc) == 0U)
    {
        return hal::error::k_no_data;
    }
    write_reg(dev_reg(k_diepint_base), k_diepint_xfrc);

    if (m_ep0_external_protocol)
    {
        const std::uint16_t actual = m_ep0_ext_in_len;
        m_ep0_ext_in_pending = false;
        m_ep0_ext_in_len = 0U;
        m_ep0_state = ep0_state::idle;
        ep0_push_xfer_completion(hal::usb_ep0_xfer_kind::in_complete, actual, false);
        return hal::error::k_ok;
    }

    if (m_ep0_state == ep0_state::status_in)
    {
        if (m_ep0_address_pending)
        {
            std::uint32_t dcfg = read_reg(dev_reg(k_dcfg));
            dcfg &= ~k_dcfg_dad_mask;
            dcfg |= (static_cast<std::uint32_t>(m_ep0_deferred_address) << k_dcfg_dad_shift) &
                    k_dcfg_dad_mask;
            write_reg(dev_reg(k_dcfg), dcfg);
            m_ep0_address_pending = false;
        }
        ep0_arm_setup_out();
    }
    else
    {
        ep0_arm_status_out_internal();
    }
    return hal::error::k_ok;
}

void dwc2_device::ep0_handle_in_interrupt() noexcept
{
    const std::uint32_t diepint = read_reg(dev_reg(k_diepint_base));
    if ((diepint & k_diepint_txfe) != 0U && (read_reg(dev_reg(k_diepempmsk)) & 1U) != 0U)
    {
        ep0_fill_tx_fifo();
    }
    if ((diepint & k_diepint_xfrc) != 0U)
    {
        [[maybe_unused]] const std::int32_t ign = ep0_poll_in_complete();
    }
    const std::uint32_t leftover = diepint & ~(k_diepint_txfe | k_diepint_xfrc);
    if (leftover != 0U)
    {
        write_reg(dev_reg(k_diepint_base), leftover);
    }
}

std::int32_t dwc2_device::ep0_handle_status_out() noexcept
{
    if (m_ep0_external_protocol)
    {
        const bool had_out = m_ep0_ext_out_pending;
        const std::uint16_t received = m_ep0_ext_out_received;
        m_ep0_ext_out_pending = false;
        m_ep0_ext_out_buffer = nullptr;
        m_ep0_ext_out_capacity = 0U;
        m_ep0_ext_out_received = 0U;
        if (had_out)
        {
            ep0_push_xfer_completion(hal::usb_ep0_xfer_kind::out_complete, received, false);
        }
        ep0_arm_setup_out();
        return hal::error::k_ok;
    }
    if (m_ep0_state != ep0_state::status_out)
    {
        return hal::error::k_no_data;
    }
    ep0_arm_setup_out();
    return hal::error::k_ok;
}

void dwc2_device::ep0_stall() noexcept
{
    m_ep0_stalled = true;
    m_ep0_state = ep0_state::stalled;
    write_reg(dev_reg(k_diepctl_base), read_reg(dev_reg(k_diepctl_base)) | k_ep_stall | k_snak);
    write_reg(dev_reg(k_doepctl_base), read_reg(dev_reg(k_doepctl_base)) | k_ep_stall | k_snak);
    ep0_arm_setup_out();
}

void dwc2_device::ep0_reset() noexcept
{
    m_ep0_stalled = false;
    m_ep0_config_value = 0U;
    m_ep0_deferred_address = 0U;
    m_ep0_address_pending = false;
    m_ep0_state = ep0_state::idle;
    m_ep0_tx_length = 0U;
    m_ep0_tx_offset = 0U;
    m_ep0_ext_in_pending = false;
    m_ep0_ext_in_len = 0U;
    m_ep0_ext_out_pending = false;
    m_ep0_ext_out_buffer = nullptr;
    m_ep0_ext_out_capacity = 0U;
    m_ep0_ext_out_received = 0U;
    m_ep0_xfer_head = 0U;
    m_ep0_xfer_tail = 0U;
    write_reg(dev_reg(k_diepempmsk), 0U);
    write_reg(dev_reg(k_diepint_base), k_ep_int_clear_mask);
    write_reg(dev_reg(k_doepint_base), k_ep_int_clear_mask);
}

std::int32_t dwc2_device::ep0_handle_get_descriptor(const hal::setup_packet& setup) noexcept
{
    const std::uint8_t desc_type = static_cast<std::uint8_t>(setup.w_value >> 8U);
    const std::uint8_t desc_index = static_cast<std::uint8_t>(setup.w_value & 0xFFU);
    const std::uint8_t* src = nullptr;
    std::uint16_t src_len = 0U;

    switch (desc_type)
    {
        case usb::k_desc_type_device:
            src = m_ep0_bootloader_mode ? usb::k_bootloader_device_descriptor
                                        : usb::k_device_descriptor;
            src_len = m_ep0_bootloader_mode ? usb::k_bootloader_device_descriptor_len
                                            : usb::k_device_descriptor_len;
            break;
        case usb::k_desc_type_config:
            src = usb::k_config_descriptor;
            src_len = usb::k_config_descriptor_len;
            break;
        case usb::k_desc_type_string:
        {
            const auto* table = m_ep0_bootloader_mode ? usb::k_bootloader_string_descriptors
                                                      : usb::k_string_descriptors;
            const std::uint8_t count = m_ep0_bootloader_mode ? usb::k_bootloader_string_desc_count
                                                             : usb::k_string_desc_count;
            if (desc_index >= count)
            {
                ep0_stall();
                return hal::error::k_invalid;
            }
            src = table[desc_index].data;
            src_len = table[desc_index].length;
            break;
        }
        default: ep0_stall(); return hal::error::k_invalid;
    }

    const std::uint16_t send_len = setup.w_length < src_len ? setup.w_length : src_len;
    if (send_len > usb::k_ep0_max_packet)
    {
        ep0_stall();
        return hal::error::k_invalid;
    }
    return ep0_send_data(src, send_len);
}

std::int32_t dwc2_device::ep0_handle_set_configuration(const hal::setup_packet& setup) noexcept
{
    const std::uint8_t cfg = static_cast<std::uint8_t>(setup.w_value & 0xFFU);
    if (cfg > 1U)
    {
        ep0_stall();
        return hal::error::k_invalid;
    }
    m_ep0_config_value = cfg;
    if (cfg == 1U)
    {
        const std::int32_t bulk_st = bulk_init(1U);
        if (bulk_st != hal::error::k_ok)
        {
            ep0_stall();
            return bulk_st;
        }
    }
    else
    {
        const std::int32_t bulk_st = bulk_deinit(1U);
        if (bulk_st != hal::error::k_ok)
        {
            ep0_stall();
            return bulk_st;
        }
    }
    return ep0_send_zlp();
}

std::int32_t dwc2_device::ep0_handle_get_status(const hal::setup_packet& setup) noexcept
{
    std::uint8_t status_bytes[2] = {0U, 0U};
    const std::uint8_t recipient = setup.bm_request_type & k_req_recipient_mask;
    if (recipient == k_req_recipient_endpoint)
    {
        const std::uint8_t ep_num = static_cast<std::uint8_t>(setup.w_index & 0x0FU);
        const bool is_in = (setup.w_index & k_req_dir_in) != 0U;
        if ((ep_num == 1U && bulk_is_halted(1U, is_in)) || (ep_num == 0U && m_ep0_stalled))
        {
            status_bytes[0] = 1U;
        }
        else if (ep_num > 1U)
        {
            ep0_stall();
            return hal::error::k_invalid;
        }
    }
    const std::uint16_t send_len = setup.w_length < 2U ? setup.w_length : 2U;
    return ep0_send_data(status_bytes, send_len);
}

std::int32_t dwc2_device::ep0_handle_feature(const hal::setup_packet& setup,
                                             bool set_feature) noexcept
{
    const std::uint8_t recipient = setup.bm_request_type & k_req_recipient_mask;
    if (recipient != k_req_recipient_endpoint || setup.w_value != k_feature_endpoint_halt)
    {
        ep0_stall();
        return hal::error::k_invalid;
    }
    const std::uint8_t ep_num = static_cast<std::uint8_t>(setup.w_index & 0x0FU);
    const bool is_in = (setup.w_index & k_req_dir_in) != 0U;
    if (ep_num != 1U)
    {
        ep0_stall();
        return hal::error::k_invalid;
    }
    if (set_feature)
    {
        bulk_set_halt(1U, is_in, true);
    }
    else
    {
        const std::int32_t clr = bulk_clear_halt(1U, is_in);
        if (clr != hal::error::k_ok)
        {
            ep0_stall();
            return clr;
        }
    }
    return ep0_send_zlp();
}

std::int32_t dwc2_device::ep0_handle_setup(const hal::setup_packet& setup) noexcept
{
    ep0_abort_in();
    write_reg(dev_reg(k_diepctl_base), read_reg(dev_reg(k_diepctl_base)) & ~k_ep_stall);
    write_reg(dev_reg(k_doepctl_base), read_reg(dev_reg(k_doepctl_base)) & ~k_ep_stall);
    m_ep0_stalled = false;
    m_ep0_state = ep0_state::idle;

    if ((setup.bm_request_type & k_req_type_mask) != k_req_type_standard)
    {
        ep0_stall();
        return hal::error::k_invalid;
    }

    switch (setup.b_request)
    {
        case usb::k_req_get_descriptor: return ep0_handle_get_descriptor(setup);
        case usb::k_req_set_address:
            m_ep0_deferred_address = static_cast<std::uint8_t>(setup.w_value & 0x7FU);
            m_ep0_address_pending = true;
            return ep0_send_zlp();
        case usb::k_req_set_configuration: return ep0_handle_set_configuration(setup);
        case usb::k_req_get_configuration:
        {
            const std::uint8_t cfg = m_ep0_config_value;
            return ep0_send_data(&cfg, 1U);
        }
        case usb::k_req_get_status: return ep0_handle_get_status(setup);
        case usb::k_req_get_interface:
        {
            if ((setup.bm_request_type & k_req_recipient_mask) != k_req_recipient_interface ||
                setup.w_index != 0U)
            {
                ep0_stall();
                return hal::error::k_invalid;
            }
            const std::uint8_t alt = 0U;
            return ep0_send_data(&alt, 1U);
        }
        case usb::k_req_set_interface:
            if ((setup.bm_request_type & k_req_recipient_mask) != k_req_recipient_interface ||
                setup.w_index != 0U || setup.w_value != 0U)
            {
                ep0_stall();
                return hal::error::k_invalid;
            }
            return ep0_send_zlp();
        case usb::k_req_clear_feature: return ep0_handle_feature(setup, false);
        case usb::k_req_set_feature: return ep0_handle_feature(setup, true);
        default: ep0_stall(); return hal::error::k_invalid;
    }
}

void dwc2_device::ep0_set_external_protocol(bool enabled) noexcept
{
    m_ep0_external_protocol = enabled;
    m_ep0_ext_in_pending = false;
    m_ep0_ext_in_len = 0U;
    m_ep0_ext_out_pending = false;
    m_ep0_ext_out_buffer = nullptr;
    m_ep0_ext_out_capacity = 0U;
    m_ep0_ext_out_received = 0U;
    m_ep0_xfer_head = 0U;
    m_ep0_xfer_tail = 0U;
}

std::int32_t dwc2_device::ep0_arm_status_out() noexcept
{
    m_ep0_ext_out_pending = false;
    m_ep0_ext_out_buffer = nullptr;
    m_ep0_ext_out_capacity = 0U;
    m_ep0_ext_out_received = 0U;
    ep0_arm_status_out_internal();
    return hal::error::k_ok;
}

std::int32_t dwc2_device::ep0_arm_out_data(std::uint8_t* buffer, std::uint16_t max_len) noexcept
{
    if ((buffer == nullptr && max_len > 0U) || max_len > usb::k_ep0_max_packet)
    {
        return hal::error::k_invalid;
    }
    m_ep0_ext_out_buffer = buffer;
    m_ep0_ext_out_capacity = max_len;
    m_ep0_ext_out_received = 0U;
    m_ep0_ext_out_pending = true;
    write_reg(dev_reg(k_doeptsiz_base), (1U << 19U) | usb::k_ep0_max_packet);
    write_reg(dev_reg(k_doepctl_base), read_reg(dev_reg(k_doepctl_base)) | k_ep_ena | k_cnak);
    m_ep0_state = ep0_state::data_out;
    return hal::error::k_ok;
}

void dwc2_device::ep0_arm_for_setup() noexcept
{
    ep0_arm_setup_out();
}

void dwc2_device::ep0_cancel_pending_transfers() noexcept
{
    if (m_ep0_ext_in_pending)
    {
        if (ep0_poll_in_complete() != hal::error::k_ok && m_ep0_ext_in_pending)
        {
            ep0_abort_in();
            m_ep0_ext_in_pending = false;
            ep0_push_xfer_completion(hal::usb_ep0_xfer_kind::in_complete, 0U, true);
        }
    }
    if (m_ep0_ext_out_pending)
    {
        m_ep0_ext_out_pending = false;
        m_ep0_ext_out_buffer = nullptr;
        m_ep0_ext_out_capacity = 0U;
        m_ep0_ext_out_received = 0U;
        ep0_push_xfer_completion(hal::usb_ep0_xfer_kind::out_complete, 0U, true);
    }
}

bool dwc2_device::ep0_take_xfer_completion(hal::usb_ep0_xfer_completion* out) noexcept
{
    if (out == nullptr || m_ep0_xfer_head == m_ep0_xfer_tail)
    {
        return false;
    }
    *out = m_ep0_xfer_queue[m_ep0_xfer_head];
    m_ep0_xfer_head = static_cast<std::uint8_t>((m_ep0_xfer_head + 1U) % k_xfer_queue_depth);
    return true;
}

std::int32_t dwc2_device::ep0_push_out_data(const std::uint8_t* data, std::uint16_t len) noexcept
{
    if (!m_ep0_external_protocol)
    {
        return hal::error::k_invalid;
    }
    if (len == 0U)
    {
        return ep0_handle_status_out();
    }
    if (!m_ep0_ext_out_pending || m_ep0_ext_out_buffer == nullptr || len > m_ep0_ext_out_capacity)
    {
        ep0_stall();
        if (m_ep0_ext_out_pending)
        {
            m_ep0_ext_out_pending = false;
            ep0_push_xfer_completion(hal::usb_ep0_xfer_kind::out_complete, 0U, true);
        }
        return hal::error::k_invalid;
    }
    std::memcpy(m_ep0_ext_out_buffer, data, len);
    m_ep0_ext_out_received = len;
    return ep0_handle_status_out();
}

// ── Bulk Endpoints ──────────────────────────────────────────────────────────

void dwc2_device::bulk_disable_endpoint(std::uint32_t ctl_off) const noexcept
{
    const std::uint32_t int_off = ctl_off + 8U;
    if ((read_reg(ctl_off) & k_ep_ena) == 0U)
    {
        write_reg(ctl_off, read_reg(ctl_off) | k_snak);
        return;
    }
    write_reg(int_off, k_diepint_epdisd);
    write_reg(ctl_off, read_reg(ctl_off) | k_snak | k_ep_dis);
    for (std::uint32_t i = 0U; i < m_desc.ep_disable_timeout; ++i)
    {
        if ((read_reg(int_off) & k_diepint_epdisd) != 0U)
        {
            break;
        }
    }
    write_reg(int_off, k_diepint_epdisd | k_diepint_xfrc | k_diepint_ittxfe);
}

void dwc2_device::bulk_fill_tx_fifo(std::uint8_t ep_num) noexcept
{
    if (m_bulk_tx_offset >= m_bulk_tx_length)
    {
        write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~(1U << ep_num));
        return;
    }
    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    const std::uint32_t remaining =
        static_cast<std::uint32_t>(m_bulk_tx_length) - static_cast<std::uint32_t>(m_bulk_tx_offset);
    const std::uint32_t needed_words = (remaining + 3U) / 4U;
    if ((read_reg(dev_reg(k_dtxfsts_base + ep_offset)) & 0xFFFFU) < needed_words)
    {
        return;
    }
    for (std::uint32_t i = 0U; i < needed_words; ++i)
    {
        std::uint32_t word = 0U;
        const std::uint32_t bytes_left = remaining - (i * 4U);
        const std::uint32_t to_copy = bytes_left < 4U ? bytes_left : 4U;
        std::memcpy(&word, m_bulk_tx_buffer + m_bulk_tx_offset + (static_cast<std::size_t>(i) * 4U),
                    to_copy);
        write_reg(fifo_reg(ep_num), word);
    }
    m_bulk_tx_offset = m_bulk_tx_length;
    write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~(1U << ep_num));
}

void dwc2_device::bulk_reset_queue_for_endpoint(std::uint8_t ep_num) noexcept
{
    // Caller must hold m_env.irq_guard.
    rx_packet kept[k_rx_queue_depth] = {};
    std::uint8_t kept_count = 0U;
    for (std::uint8_t i = 0U; i < m_rx_count; ++i)
    {
        const rx_packet& pkt = m_rx_queue[(m_rx_head + i) % k_rx_queue_depth];
        if (pkt.ep_num != ep_num)
        {
            kept[kept_count++] = pkt;
        }
    }
    for (std::uint8_t i = 0U; i < kept_count; ++i)
    {
        m_rx_queue[i] = kept[i];
    }
    m_rx_head = 0U;
    m_rx_tail = static_cast<std::uint8_t>(kept_count % k_rx_queue_depth);
    m_rx_count = kept_count;
}

void dwc2_device::bulk_reset_fifo_map() noexcept
{
    const std::uint32_t rx_words = read_reg(core_reg(k_grxfsiz)) & 0xFFFFU;
    const std::uint32_t ep0_tx = read_reg(core_reg(k_dieptxf0));
    const std::uint32_t ep0_start = ep0_tx & 0xFFFFU;
    const std::uint32_t ep0_words = (ep0_tx >> 16U) & 0xFFFFU;
    std::uint32_t ep1_start = ep0_start + ep0_words;
    if (ep1_start < rx_words)
    {
        ep1_start = rx_words;
    }
    write_reg(core_reg(k_dieptxf1),
              (static_cast<std::uint32_t>(m_desc.bulk_ep1_tx_fifo_words) << 16U) | ep1_start);
}

std::int32_t dwc2_device::bulk_init(std::uint8_t ep_num) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return hal::error::k_invalid;
    }
    const irq_scope guard(m_env.irq_guard);
    bulk_reset_fifo_map();

    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    bulk_disable_endpoint(dev_reg(k_diepctl_base + ep_offset));
    bulk_disable_endpoint(dev_reg(k_doepctl_base + ep_offset));
    flush_tx_fifo(ep_num);
    write_reg(dev_reg(k_dieptsiz_base + ep_offset), 0U);
    m_bulk_tx_length = 0U;
    m_bulk_tx_offset = 0U;
    write_reg(dev_reg(k_diepint_base + ep_offset), k_ep_int_clear_mask);
    write_reg(dev_reg(k_doepint_base + ep_offset), k_ep_int_clear_mask);

    const std::uint32_t diepctl = k_ep_usbaep | k_eptyp_bulk | k_sd0_pid | usb::k_bulk_max_packet |
                                  (static_cast<std::uint32_t>(ep_num) << k_tx_fnum_shift) | k_snak;
    write_reg(dev_reg(k_diepctl_base + ep_offset), diepctl);

    const std::uint32_t doepctl = k_ep_usbaep | k_eptyp_bulk | k_sd0_pid | usb::k_bulk_max_packet;
    write_reg(dev_reg(k_doepctl_base + ep_offset), doepctl);
    write_reg(dev_reg(k_doeptsiz_base + ep_offset), (1U << 19U) | usb::k_bulk_max_packet);
    write_reg(dev_reg(k_doepctl_base + ep_offset),
              read_reg(dev_reg(k_doepctl_base + ep_offset)) | k_ep_ena | k_cnak);
    write_reg(dev_reg(k_daintmsk), read_reg(dev_reg(k_daintmsk)) | (1U << ep_num));

    m_bulk_initialized[ep_num - 1U] = true;
    m_bulk_in_halted[ep_num - 1U] = false;
    m_bulk_out_halted[ep_num - 1U] = false;
    bulk_reset_queue_for_endpoint(ep_num);
    return hal::error::k_ok;
}

std::int32_t dwc2_device::bulk_deinit(std::uint8_t ep_num) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return hal::error::k_invalid;
    }
    const irq_scope guard(m_env.irq_guard);
    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~(1U << ep_num));
    write_reg(dev_reg(k_daintmsk),
              read_reg(dev_reg(k_daintmsk)) & ~((1U << ep_num) | (1U << (16U + ep_num))));
    bulk_disable_endpoint(dev_reg(k_diepctl_base + ep_offset));
    bulk_disable_endpoint(dev_reg(k_doepctl_base + ep_offset));
    flush_tx_fifo(ep_num);
    write_reg(dev_reg(k_dieptsiz_base + ep_offset), 0U);
    write_reg(dev_reg(k_diepctl_base + ep_offset), 0U);
    write_reg(dev_reg(k_doepctl_base + ep_offset), 0U);
    m_bulk_tx_length = 0U;
    m_bulk_tx_offset = 0U;
    m_bulk_initialized[ep_num - 1U] = false;
    m_bulk_in_halted[ep_num - 1U] = false;
    m_bulk_out_halted[ep_num - 1U] = false;
    bulk_reset_queue_for_endpoint(ep_num);
    return hal::error::k_ok;
}

std::int32_t dwc2_device::bulk_send(std::uint8_t ep_num, const std::uint8_t* data,
                                    std::uint16_t len) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || len > usb::k_bulk_max_packet)
    {
        return hal::error::k_invalid;
    }
    if (len > 0U && data == nullptr)
    {
        return hal::error::k_invalid;
    }

    const irq_scope guard(m_env.irq_guard);
    if (!m_bulk_initialized[ep_num - 1U] || m_bulk_in_halted[ep_num - 1U])
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    if ((read_reg(dev_reg(k_diepctl_base + ep_offset)) & k_ep_ena) != 0U)
    {
        return hal::error::k_busy;
    }

    write_reg(dev_reg(k_diepint_base + ep_offset), k_ep_int_clear_mask);
    if (len > 0U)
    {
        std::memcpy(m_bulk_tx_buffer, data, len);
    }
    m_bulk_tx_length = len;
    m_bulk_tx_offset = 0U;
    write_reg(dev_reg(k_dieptsiz_base + ep_offset), (1U << 19U) | len);

    std::uint32_t ctl = read_reg(dev_reg(k_diepctl_base + ep_offset));
    ctl |= k_ep_ena | k_cnak;
    write_reg(dev_reg(k_diepctl_base + ep_offset), ctl);

    if (len > 0U)
    {
        write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) | (1U << ep_num));
    }
    else
    {
        write_reg(dev_reg(k_diepempmsk), read_reg(dev_reg(k_diepempmsk)) & ~(1U << ep_num));
    }
    return hal::error::k_ok;
}

std::int32_t dwc2_device::bulk_receive(std::uint8_t ep_num, std::uint8_t* buf,
                                       std::uint16_t max_len, std::uint16_t* out_len) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || buf == nullptr || out_len == nullptr)
    {
        return hal::error::k_invalid;
    }
    *out_len = 0U;

    const irq_scope guard(m_env.irq_guard);
    if (!m_bulk_initialized[ep_num - 1U])
    {
        return hal::error::k_invalid;
    }
    for (std::uint8_t i = 0U; i < m_rx_count; ++i)
    {
        const std::uint8_t idx = static_cast<std::uint8_t>((m_rx_head + i) % k_rx_queue_depth);
        if (m_rx_queue[idx].ep_num != ep_num)
        {
            continue;
        }
        const std::uint16_t pkt_len = m_rx_queue[idx].len;
        if (pkt_len > max_len)
        {
            return hal::error::k_invalid;
        }
        if (pkt_len > 0U)
        {
            std::memcpy(buf, m_rx_queue[idx].data, pkt_len);
        }
        *out_len = pkt_len;
        for (std::uint8_t shift = i; static_cast<std::uint8_t>(shift + 1U) < m_rx_count; ++shift)
        {
            const std::uint8_t dst =
                static_cast<std::uint8_t>((m_rx_head + shift) % k_rx_queue_depth);
            const std::uint8_t src =
                static_cast<std::uint8_t>((m_rx_head + shift + 1U) % k_rx_queue_depth);
            m_rx_queue[dst] = m_rx_queue[src];
        }
        --m_rx_count;
        m_rx_tail = static_cast<std::uint8_t>((m_rx_head + m_rx_count) % k_rx_queue_depth);
        return hal::error::k_ok;
    }
    return hal::error::k_no_data;
}

std::int32_t dwc2_device::bulk_queue_received_packet(std::uint8_t ep_num, const std::uint8_t* data,
                                                     std::uint16_t len) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || len > usb::k_bulk_max_packet)
    {
        return hal::error::k_invalid;
    }
    if (len > 0U && data == nullptr)
    {
        return hal::error::k_invalid;
    }
    const irq_scope guard(m_env.irq_guard);
    if (!m_bulk_initialized[ep_num - 1U] || m_rx_count >= k_rx_queue_depth)
    {
        return hal::error::k_invalid;
    }
    rx_packet& slot = m_rx_queue[m_rx_tail];
    slot.ep_num = ep_num;
    slot.len = len;
    if (len > 0U)
    {
        std::memcpy(slot.data, data, len);
    }
    m_rx_tail = static_cast<std::uint8_t>((m_rx_tail + 1U) % k_rx_queue_depth);
    ++m_rx_count;
    return hal::error::k_ok;
}

std::int32_t dwc2_device::bulk_rearm_out(std::uint8_t ep_num) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return hal::error::k_invalid;
    }
    const irq_scope guard(m_env.irq_guard);
    if (!m_bulk_initialized[ep_num - 1U] || m_bulk_out_halted[ep_num - 1U])
    {
        return hal::error::k_invalid;
    }
    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    write_reg(dev_reg(k_doeptsiz_base + ep_offset), (1U << 19U) | usb::k_bulk_max_packet);
    write_reg(dev_reg(k_doepctl_base + ep_offset),
              read_reg(dev_reg(k_doepctl_base + ep_offset)) | k_ep_ena | k_cnak);
    return hal::error::k_ok;
}

void dwc2_device::bulk_set_halt(std::uint8_t ep_num, bool in_endpoint, bool halted) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return;
    }
    const irq_scope guard(m_env.irq_guard);
    if (!m_bulk_initialized[ep_num - 1U])
    {
        return;
    }
    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    const std::uint32_t ctl_addr =
        in_endpoint ? dev_reg(k_diepctl_base + ep_offset) : dev_reg(k_doepctl_base + ep_offset);
    if (in_endpoint)
    {
        m_bulk_in_halted[ep_num - 1U] = halted;
    }
    else
    {
        m_bulk_out_halted[ep_num - 1U] = halted;
    }

    if (halted)
    {
        write_reg(ctl_addr, read_reg(ctl_addr) | k_ep_stall | k_snak);
        return;
    }
    std::uint32_t ctl = read_reg(ctl_addr);
    ctl &= ~k_ep_stall;
    ctl |= k_sd0_pid;
    if (!in_endpoint)
    {
        ctl |= k_cnak;
    }
    write_reg(ctl_addr, ctl);
}

bool dwc2_device::bulk_is_halted(std::uint8_t ep_num, bool in_endpoint) const noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return false;
    }
    return in_endpoint ? m_bulk_in_halted[ep_num - 1U] : m_bulk_out_halted[ep_num - 1U];
}

std::int32_t dwc2_device::bulk_clear_halt(std::uint8_t ep_num, bool in_endpoint) noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep)
    {
        return hal::error::k_invalid;
    }
    if (!m_bulk_initialized[ep_num - 1U])
    {
        return hal::error::k_invalid;
    }
    bulk_set_halt(ep_num, in_endpoint, false);
    if (!in_endpoint)
    {
        return bulk_rearm_out(ep_num);
    }
    return hal::error::k_ok;
}

bool dwc2_device::bulk_tx_ready(std::uint8_t ep_num) const noexcept
{
    if (ep_num == 0U || ep_num > k_max_bulk_ep || !m_bulk_initialized[ep_num - 1U] ||
        m_bulk_in_halted[ep_num - 1U])
    {
        return false;
    }
    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    return (read_reg(dev_reg(k_diepctl_base + ep_offset)) & k_ep_ena) == 0U;
}

void dwc2_device::bulk_handle_in_interrupt() noexcept
{
    const std::uint8_t ep_num = 1U;
    if (!m_bulk_initialized[ep_num - 1U])
    {
        return;
    }
    const std::uint32_t ep_offset = static_cast<std::uint32_t>(ep_num) * k_ep_reg_spacing;
    const std::uint32_t diepint = read_reg(dev_reg(k_diepint_base + ep_offset));
    if ((diepint & k_diepint_txfe) != 0U &&
        (read_reg(dev_reg(k_diepempmsk)) & (1U << ep_num)) != 0U)
    {
        bulk_fill_tx_fifo(ep_num);
    }
    if ((diepint & (k_diepint_xfrc | k_diepint_epdisd | k_diepint_ittxfe)) != 0U)
    {
        write_reg(dev_reg(k_diepint_base + ep_offset),
                  diepint & (k_diepint_xfrc | k_diepint_epdisd | k_diepint_ittxfe));
    }
}

} // namespace drivers
} // namespace hephaestus
