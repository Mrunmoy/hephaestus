// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

#include "hephaestus/hal/sdio.hpp"

#include "hephaestus/drivers/sd_driver.hpp"
#include "hephaestus/hal/sd_host.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

void config_sdio_af12_pin(hephaestus::core::mmio_bus& bus, std::uintptr_t gpio_base,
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

class f746_sdio_hooks final : public hephaestus::drivers::stm32_sdio_board_hooks
{
public:
    void prepare_pins_and_clocks(hephaestus::core::mmio_bus& bus) noexcept override
    {
        constexpr std::uintptr_t k_rcc = 0x40023800U;
        constexpr std::uintptr_t k_gpioc = 0x40020800U;
        constexpr std::uintptr_t k_gpiod = 0x40020C00U;
        bus.set_bits32(k_rcc, 0x44U, 1U << 11U);               // RCC_APB2ENR.SDIOEN
        bus.set_bits32(k_rcc, 0x30U, (1U << 2U) | (1U << 3U)); // RCC_AHB1ENR.GPIOC/D
        config_sdio_af12_pin(bus, k_gpioc, 8U);
        config_sdio_af12_pin(bus, k_gpioc, 9U);
        config_sdio_af12_pin(bus, k_gpioc, 10U);
        config_sdio_af12_pin(bus, k_gpioc, 11U);
        config_sdio_af12_pin(bus, k_gpioc, 12U);
        config_sdio_af12_pin(bus, k_gpiod, 2U);
    }
};

f746_sdio_hooks s_sdio_hooks{};
hephaestus::drivers::stm32_sdio s_sdio{hephaestus::drivers::k_stm32f746_sdmmc1_desc,
                                       hephaestus::soc::env(), &hephaestus::soc::dma_driver(),
                                       &s_sdio_hooks};

static_assert(std::is_trivially_destructible_v<f746_sdio_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::stm32_sdio>);

} // namespace

namespace hephaestus::hal
{

sdio_error sdio_hw_bringup() noexcept
{
    return s_sdio.bringup();
}

sd_host& sdio_hw_host() noexcept
{
    return s_sdio;
}

void sdio_set_transfer_mode(sdio_transfer_mode mode)
{
    s_sdio.set_transfer_mode(mode);
}

sdio_transfer_mode sdio_get_transfer_mode()
{
    return s_sdio.transfer_mode();
}

std::uint32_t sdio_dma_fallback_count()
{
    return s_sdio.dma_fallback_count();
}

void sdio_hw_note_dma_fallback() noexcept
{
    s_sdio.note_dma_fallback();
}

sdio_error sdio_hw_idma_read_block(std::uint32_t /* addr */, std::uint8_t* /* buf */) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_idma_read_blocks(std::uint32_t /* addr */, std::uint8_t* /* buf */,
                                    std::uint32_t /* block_count */) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_sdma_read_blocks(std::uint32_t /* card_arg */, std::uint8_t* /* buf */,
                                    std::uint32_t /* block_count */) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_idma_write_block(std::uint32_t /* addr */,
                                    const std::uint8_t* /* buf */) noexcept
{
    return sdio_error::unsupported;
}

sdio_error sdio_hw_idma_write_blocks(std::uint32_t /* addr */, const std::uint8_t* /* buf */,
                                     std::uint32_t /* block_count */) noexcept
{
    return sdio_error::unsupported;
}

void sdio_hw_set_card_info(const sdio_card_info& /* info */, bool /* present */) noexcept {}

// NUCLEO-F746ZG has no SD socket and no card-detect line. A board that wires one overrides
// stm32f746_sdio_card_detect(); without it the port reports no card instead of claiming one.
__attribute__((weak)) bool stm32f746_sdio_card_detect() noexcept
{
    return false;
}

bool sdio_hw_card_inserted() noexcept
{
    return stm32f746_sdio_card_detect();
}

} // namespace hephaestus::hal
