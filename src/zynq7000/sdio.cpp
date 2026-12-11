// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sdio.hpp"

#include "hephaestus/drivers/sd_driver.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "soc_env.hpp"

#include <type_traits>

// Elysium ABI breadcrumb symbol for app/pynq-sdio-test (lives solely in Zynq SoC adapter).
std::uint32_t g_msos_sdio_debug_stage = 0;

namespace
{

class pynq_sdhci_hooks final : public hephaestus::drivers::zynq_sdhci_board_hooks
{
public:
    void prepare_clocks_and_mio(hephaestus::core::mmio_bus& bus) noexcept override
    {
        constexpr std::uintptr_t k_slcr = 0xF8000000U;
        constexpr std::uintptr_t k_gpio = 0xE000A000U;
        constexpr std::uint32_t k_slcr_lock = 0x004U;
        constexpr std::uint32_t k_slcr_unlock = 0x008U;
        constexpr std::uint32_t k_aper_clk_ctrl = 0x12CU;
        constexpr std::uint32_t k_sdio_clk_ctrl = 0x150U;
        constexpr std::uint32_t k_sd0_rst_ctrl = 0x240U;
        constexpr std::uint32_t k_mio_pin_base = 0x700U;
        constexpr std::uint32_t k_sd0_wp_cd_sel = 0x830U;

        bus.write32(k_slcr, k_slcr_unlock, 0xDF0DU);
        bus.set_bits32(k_slcr, k_aper_clk_ctrl, (1U << 10U) | (1U << 22U));

        std::uint32_t clk = bus.read32(k_slcr, k_sdio_clk_ctrl);
        if ((clk & 0x3F00U) == 0U)
        {
            clk = 32U << 8U;
        }
        clk |= 1U;
        bus.write32(k_slcr, k_sdio_clk_ctrl, clk);
        bus.clear_bits32(k_slcr, k_sd0_rst_ctrl, 1U);

        for (std::uint32_t pin = 40U; pin <= 45U; ++pin)
        {
            bus.write32(k_slcr, k_mio_pin_base + (pin * 4U), 0x1280U);
        }
        bus.write32(k_slcr, k_mio_pin_base + (46U * 4U), 0x1200U); // MIO46 WP
        bus.write32(k_slcr, k_mio_pin_base + (47U * 4U), 0x1201U); // MIO47 CD
        bus.write32(k_slcr, k_sd0_wp_cd_sel, 0x002F0037U);

        // Ensure MIO 46/47 (bank1 bits 14/15) are GPIO inputs.
        constexpr std::uint32_t k_mio_bits = (1U << 14U) | (1U << 15U);
        bus.clear_bits32(k_gpio, 0x244U, k_mio_bits); // DIRM_1
        bus.clear_bits32(k_gpio, 0x248U, k_mio_bits); // OEN_1

        bus.write32(k_slcr, k_slcr_lock, 0x767BU);
    }

    [[nodiscard]] bool is_card_inserted_mio(hephaestus::core::mmio_bus& bus) noexcept override
    {
        constexpr std::uintptr_t k_slcr = 0xF8000000U;
        constexpr std::uintptr_t k_gpio = 0xE000A000U;
        bus.write32(k_slcr, 0x008U, 0xDF0DU);
        bus.set_bits32(k_slcr, 0x12CU, 1U << 22U);
        bus.write32(k_slcr, 0x700U + (46U * 4U), 0x1200U);
        bus.write32(k_slcr, 0x700U + (47U * 4U), 0x1201U);
        bus.write32(k_slcr, 0x830U, 0x002F0037U);
        constexpr std::uint32_t k_mio_bits = (1U << 14U) | (1U << 15U);
        bus.clear_bits32(k_gpio, 0x244U, k_mio_bits);
        bus.clear_bits32(k_gpio, 0x248U, k_mio_bits);
        bus.write32(k_slcr, 0x004U, 0x767BU);

        const std::uint32_t data = bus.read32(k_gpio, 0x064U); // DATA_1_RO
        return (data & (1U << 15U)) == 0U;                     // MIO47 active-low
    }
};

pynq_sdhci_hooks s_sdhci_hooks{};
hephaestus::drivers::zynq_sdhci s_sdhci{hephaestus::drivers::k_zynq7000_sdhci_desc,
                                        hephaestus::soc::env(), &s_sdhci_hooks};

static_assert(std::is_trivially_destructible_v<pynq_sdhci_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::zynq_sdhci>);

} // namespace

namespace hephaestus::hal
{

sdio_error sdio_hw_bringup() noexcept
{
    const sdio_error rc = s_sdhci.bringup();
    g_msos_sdio_debug_stage = s_sdhci.stage();
    return rc;
}

sd_host& sdio_hw_host() noexcept
{
    return s_sdhci;
}

void sdio_hw_set_card_info(const sdio_card_info& info, bool present) noexcept
{
    s_sdhci.set_card_info(info, present);
    g_msos_sdio_debug_stage = s_sdhci.stage();
}

bool sdio_hw_card_inserted() noexcept
{
    return s_sdhci.card_inserted();
}

void sdio_set_transfer_mode(sdio_transfer_mode mode)
{
    [[maybe_unused]] const sdio_error rc = s_sdhci.set_transfer_mode(mode);
}

sdio_transfer_mode sdio_get_transfer_mode()
{
    return s_sdhci.transfer_mode();
}

std::uint32_t sdio_dma_fallback_count()
{
    return s_sdhci.dma_fallback_count();
}

void sdio_hw_note_dma_fallback() noexcept
{
    s_sdhci.note_dma_fallback();
}

sdio_error sdio_hw_idma_read_block(std::uint32_t addr, std::uint8_t* buf) noexcept
{
    return s_sdhci.read_block_sdma(addr, buf);
}

sdio_error sdio_hw_idma_read_blocks(std::uint32_t /* addr */, std::uint8_t* /* buf */,
                                    std::uint32_t /* block_count */) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_sdma_read_blocks(std::uint32_t card_arg, std::uint8_t* buf,
                                    std::uint32_t block_count) noexcept
{
    return s_sdhci.read_blocks_sdma(card_arg, buf, block_count);
}

sdio_error sdio_hw_idma_write_block(std::uint32_t addr, const std::uint8_t* buf) noexcept
{
    return s_sdhci.write_block_sdma(addr, buf);
}

sdio_error sdio_hw_idma_write_blocks(std::uint32_t /* addr */, const std::uint8_t* /* buf */,
                                     std::uint32_t /* block_count */) noexcept
{
    return sdio_error::unsupported;
}

bool sdio_irq_handler_by_gic_id(std::uint32_t gic_id)
{
    return s_sdhci.handle_irq_by_gic_id(gic_id);
}

} // namespace hephaestus::hal
