// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/qspi_flash.hpp"

#include "hephaestus/drivers/flash_driver.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

class pynq_qspi_hooks final : public hephaestus::drivers::zynq_qspi_board_hooks
{
public:
    void prepare_board_clocks_and_pins(hephaestus::core::mmio_bus& bus) noexcept override
    {
        constexpr std::uintptr_t k_slcr = 0xF8000000U;
        constexpr std::uint32_t k_slcr_lock = 0x004U;
        constexpr std::uint32_t k_slcr_unlock = 0x008U;
        constexpr std::uint32_t k_aper_clk_ctrl = 0x12CU;
        constexpr std::uint32_t k_qspi_clk_ctrl = 0x14CU;
        constexpr std::uint32_t k_lqspi_rst_ctrl = 0x230U;

        bus.write32(k_slcr, k_slcr_unlock, 0xDF0DU);
        // PYNQ-Z2 ps7_init MIO[1:6] = QSPI (L0_SEL), LVCMOS3.3.
        bus.write32(k_slcr, 0x704U, 0x00001602U);
        bus.write32(k_slcr, 0x708U, 0x00000602U);
        bus.write32(k_slcr, 0x70CU, 0x00000602U);
        bus.write32(k_slcr, 0x710U, 0x00000602U);
        bus.write32(k_slcr, 0x714U, 0x00000602U);
        bus.write32(k_slcr, 0x718U, 0x00000602U);

        // UG585 B.28 APER_CLK_CTRL bit 23 = LQSPI_CPU_1XCLKACT.
        bus.set_bits32(k_slcr, k_aper_clk_ctrl, 1U << 23U);
        // IO PLL / 5, CLKACT (UG585 §12.4, ps7_init 0x501).
        bus.write32(k_slcr, k_qspi_clk_ctrl, (5U << 8U) | 1U);
        // Ensure out of SLCR reset without pulsing reset under live APB/JTAG.
        bus.write32(k_slcr, k_lqspi_rst_ctrl, 0U);
        bus.write32(k_slcr, k_slcr_lock, 0x767BU);
    }
};

pynq_qspi_hooks s_qspi_hooks{};
hephaestus::drivers::zynq_qspi s_qspi{hephaestus::drivers::k_zynq7000_qspi_desc,
                                      hephaestus::soc::env(), &s_qspi_hooks};

static_assert(std::is_trivially_destructible_v<pynq_qspi_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::zynq_qspi>);

} // namespace

namespace hephaestus::hal
{

std::int32_t qspi_init()
{
    return s_qspi.init();
}

std::int32_t qspi_read_id(std::uint8_t id[3])
{
    return s_qspi.read_id(id);
}

std::int32_t qspi_read(std::uint32_t addr, void* buf, std::uint32_t len)
{
    return s_qspi.read(addr, buf, len);
}

std::int32_t qspi_erase_sector(std::uint32_t addr)
{
    return s_qspi.erase_sector(addr);
}

std::int32_t qspi_program_page(std::uint32_t addr, const void* data, std::uint32_t len)
{
    return s_qspi.program_page(addr, data, len);
}

} // namespace hephaestus::hal
