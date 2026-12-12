// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sdio.hpp"

#include "hephaestus/drivers/sd_driver.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

void config_sdmmc_af12_pin(hephaestus::core::mmio_bus& bus, std::uintptr_t gpio_base,
                           std::uint32_t pin) noexcept
{
    bus.modify32(gpio_base, 0x00U, 3U << (pin * 2U), 2U << (pin * 2U));
    bus.clear_bits32(gpio_base, 0x04U, 1U << pin);
    bus.modify32(gpio_base, 0x08U, 3U << (pin * 2U), 3U << (pin * 2U));
    bus.clear_bits32(gpio_base, 0x0CU, 3U << (pin * 2U));
    const std::uint32_t afr_off = (pin < 8U) ? 0x20U : 0x24U;
    const std::uint32_t afr_shift = (pin % 8U) * 4U;
    bus.modify32(gpio_base, afr_off, 0xFU << afr_shift, 12U << afr_shift);
}

class h743_sdmmc_hooks final : public hephaestus::drivers::stm32_sdmmc_board_hooks
{
public:
    void prepare_pins_and_clocks(hephaestus::core::mmio_bus& bus) noexcept override
    {
        constexpr std::uintptr_t k_rcc = 0x58024400U;
        constexpr std::uintptr_t k_gpioc = 0x58020800U;
        constexpr std::uintptr_t k_gpiod = 0x58020C00U;
        bus.set_bits32(k_rcc, 0xD4U, 1U << 16U); // RCC_AHB3ENR.SDMMC1EN
        bus.set_bits32(k_rcc, 0x7CU, 1U << 16U); // RCC_AHB3RSTR.SDMMC1RST
        bus.clear_bits32(k_rcc, 0x7CU, 1U << 16U);
        bus.set_bits32(k_rcc, 0xE0U, (1U << 2U) | (1U << 3U)); // RCC_AHB4ENR.GPIOC/D
        config_sdmmc_af12_pin(bus, k_gpioc, 8U);
        config_sdmmc_af12_pin(bus, k_gpioc, 9U);
        config_sdmmc_af12_pin(bus, k_gpioc, 10U);
        config_sdmmc_af12_pin(bus, k_gpioc, 11U);
        config_sdmmc_af12_pin(bus, k_gpioc, 12U);
        config_sdmmc_af12_pin(bus, k_gpiod, 2U);
    }
};

h743_sdmmc_hooks s_sdmmc_hooks{};
hephaestus::drivers::stm32_sdmmc_h7 s_sdmmc{hephaestus::drivers::k_stm32h743_sdmmc_desc,
                                            hephaestus::soc::env(), &s_sdmmc_hooks};

static_assert(std::is_trivially_destructible_v<h743_sdmmc_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_sdmmc_h7>);

} // namespace

namespace hephaestus::hal
{

sdio_error sdio_hw_bringup() noexcept
{
    return s_sdmmc.bringup();
}

sd_host& sdio_hw_host() noexcept
{
    return s_sdmmc;
}

void sdio_set_transfer_mode(sdio_transfer_mode mode)
{
    s_sdmmc.set_transfer_mode(mode);
}

sdio_transfer_mode sdio_get_transfer_mode()
{
    return s_sdmmc.transfer_mode();
}

std::uint32_t sdio_dma_fallback_count()
{
    return s_sdmmc.dma_fallback_count();
}

void sdio_hw_note_dma_fallback() noexcept
{
    s_sdmmc.note_dma_fallback();
}

sdio_error sdio_hw_idma_read_block(std::uint32_t addr, std::uint8_t* buf) noexcept
{
    return s_sdmmc.idma_read_block(addr, buf);
}

sdio_error sdio_hw_idma_read_blocks(std::uint32_t addr, std::uint8_t* buf,
                                    std::uint32_t block_count) noexcept
{
    return s_sdmmc.idma_read_blocks(addr, buf, block_count);
}

sdio_error sdio_hw_sdma_read_blocks(std::uint32_t /* card_arg */, std::uint8_t* /* buf */,
                                    std::uint32_t /* block_count */) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_idma_write_block(std::uint32_t addr, const std::uint8_t* buf) noexcept
{
    return s_sdmmc.idma_write_block(addr, buf);
}

sdio_error sdio_hw_idma_write_blocks(std::uint32_t addr, const std::uint8_t* buf,
                                     std::uint32_t block_count) noexcept
{
    return s_sdmmc.idma_write_blocks(addr, buf, block_count);
}

void sdio_hw_set_card_info(const sdio_card_info& info, bool present) noexcept
{
    s_sdmmc.set_rca(present ? info.rca : 0U);
}

bool sdio_hw_card_inserted() noexcept
{
    return true;
}

} // namespace hephaestus::hal
