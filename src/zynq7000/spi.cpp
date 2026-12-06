// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/spi.hpp"

#include "hephaestus/core/platform_env.hpp"
#include "hephaestus/drivers/clock_control.hpp"
#include "hephaestus/drivers/spi_driver.hpp"
#include "hephaestus/hal/periph_irq.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

constexpr std::uintptr_t k_slcr_base = 0xF8000000U;
constexpr std::uint32_t k_slcr_lock = 0x004U;
constexpr std::uint32_t k_slcr_unlock = 0x008U;
constexpr std::uint32_t k_slcr_lock_key = 0x767BU;
constexpr std::uint32_t k_slcr_unlock_key = 0xDF0DU;
constexpr std::uint32_t k_spi_clk_ctrl = 0x158U;
constexpr std::uint32_t k_spi_rst_ctrl = 0x21CU;
constexpr std::uint32_t k_mio_pin_18 = 0x748U;
constexpr std::uint32_t k_spi0_ss0_mux = 0x000032A0U;

constexpr std::uintptr_t k_devcfg_base = 0xF8007000U;
constexpr std::uint32_t k_devcfg_ctrl = 0x00U;
constexpr std::uint32_t k_devcfg_status = 0x14U;
constexpr std::uint32_t k_devcfg_unlock = 0x34U;
constexpr std::uint32_t k_devcfg_unlock_key = 0x757BDF0DU;
constexpr std::uint32_t k_pl_prog_b = 1U << 30U;
constexpr std::uint32_t k_pl_init = 1U << 4U;

class zynq_spi_board_hooks final : public hephaestus::drivers::cadence_spi_board_hooks
{
public:
    void prepare_clock_and_reset(std::uint8_t inst) noexcept override
    {
        auto& bus = *hephaestus::soc::env().bus;

        // Release PL PROG_B so EMIO SS0 defaults high (UG585 Table 17-6 / §17.5.4).
        bus.write32(k_devcfg_base, k_devcfg_unlock, k_devcfg_unlock_key);
        if ((bus.read32(k_devcfg_base, k_devcfg_status) & k_pl_init) == 0U)
        {
            bus.set_bits32(k_devcfg_base, k_devcfg_ctrl, k_pl_prog_b);
            [[maybe_unused]] const std::int32_t wait_rc = hephaestus::core::wait_register_bits(
                bus, k_devcfg_base, k_devcfg_status, k_pl_init, k_pl_init,
                *hephaestus::soc::env().clock, 100000U, 2000000U);
        }

        // UG585 §17.4.2: ensure SPI_Ref_Clk > CPU_1x (IO PLL 1000 MHz / 8 = 125 MHz).
        const std::uint32_t clk = bus.read32(k_slcr_base, k_spi_clk_ctrl);
        const std::uint32_t div = (clk >> 8U) & 0x3FU;
        const std::uint8_t target_div =
            (div == 0U || div > 8U) ? 8U : static_cast<std::uint8_t>(div);
        [[maybe_unused]] const std::int32_t clk_rc =
            hephaestus::soc::slcr_gate().configure_spi_ref_clock(inst, target_div);

        const std::uint32_t rst_mask = (inst == 0U) ? 0x5U : 0xAU;
        [[maybe_unused]] const std::int32_t rst_rc =
            hephaestus::soc::slcr_gate().pulse_reset(k_spi_rst_ctrl, rst_mask);
    }

    void select_cs_before_transfer(std::uint8_t inst) noexcept override
    {
        if (inst != 0U || m_ss0_borrowed)
        {
            return;
        }
        auto& env = hephaestus::soc::env();
        const hephaestus::core::irq_lock_guard lock(*env.irq_guard);
        env.bus->write32(k_slcr_base, k_slcr_unlock, k_slcr_unlock_key);
        m_saved_mio18 = env.bus->read32(k_slcr_base, k_mio_pin_18);
        env.bus->write32(k_slcr_base, k_mio_pin_18, k_spi0_ss0_mux);
        env.bus->write32(k_slcr_base, k_slcr_lock, k_slcr_lock_key);
        m_ss0_borrowed = true;
    }

    void release_cs_after_transfer(std::uint8_t inst) noexcept override
    {
        if (inst != 0U || !m_ss0_borrowed)
        {
            return;
        }
        auto& env = hephaestus::soc::env();
        const hephaestus::core::irq_lock_guard lock(*env.irq_guard);
        env.bus->write32(k_slcr_base, k_slcr_unlock, k_slcr_unlock_key);
        env.bus->write32(k_slcr_base, k_mio_pin_18, m_saved_mio18);
        env.bus->write32(k_slcr_base, k_slcr_lock, k_slcr_lock_key);
        m_ss0_borrowed = false;
    }

private:
    std::uint32_t m_saved_mio18{0U};
    bool m_ss0_borrowed{false};
};

zynq_spi_board_hooks s_spi_hooks{};
hephaestus::drivers::cadence_spi s_spi{hephaestus::drivers::k_zynq7000_spi_desc,
                                       hephaestus::soc::env(), &s_spi_hooks};

static_assert(std::is_trivially_destructible_v<zynq_spi_board_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::cadence_spi>);

} // namespace

namespace hephaestus
{
namespace hal
{

void spi_init(const spi_config& config)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.init(config);
}

void spi_transfer(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data, std::size_t length)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.transfer(id, tx_data, rx_data, length);
}

std::uint8_t spi_transfer_byte(spi_id id, std::uint8_t tx_byte)
{
    return s_spi.transfer_byte(id, tx_byte);
}

void spi_transfer_async(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                        std::size_t length, spi_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc =
        s_spi.transfer_async(id, tx_data, rx_data, length, callback, arg);
}

std::int32_t spi_transfer_dma(spi_id id, const std::uint8_t* tx_data, std::uint8_t* rx_data,
                              std::size_t length, std::uint32_t timeout_loops)
{
    return s_spi.transfer_dma(id, tx_data, rx_data, length, timeout_loops);
}

void spi_slave_rx_interrupt_enable(spi_id id, spi_slave_rx_callback_fn callback, void* arg)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.slave_rx_interrupt_enable(id, callback, arg);
}

void spi_slave_rx_interrupt_disable(spi_id id)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.slave_rx_interrupt_disable(id);
}

void spi_slave_set_tx_byte(spi_id id, std::uint8_t value)
{
    [[maybe_unused]] const std::int32_t rc = s_spi.slave_set_tx_byte(id, value);
}

bool spi_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    return s_spi.handle_irq_by_gic_id(gic_id);
}

} // namespace hal
} // namespace hephaestus
