// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// Zynq-7000 PS MIO GPIO (UG585 Ch. 14).
//
// Port A pin N maps to MIO N (0..53). EMIO / PL LEDs require a bitstream and
// are not driven by this driver.

#include "hephaestus/hal/gpio.hpp"

#include <cstdint>

// ── file-local ───────────────────────────────────────────────
namespace
{
constexpr std::uint32_t k_gpio_base = 0xE000A000u;

// Bank register offsets (bank 0 at base; bank stride 0x40 for DATA path).
constexpr std::uint32_t k_data = 0x040u;    // + bank*0x04
constexpr std::uint32_t k_data_ro = 0x060u; // + bank*0x04
constexpr std::uint32_t k_dirm = 0x204u;    // + bank*0x40
constexpr std::uint32_t k_oen = 0x208u;     // + bank*0x40

constexpr std::uint8_t k_mio_count = 54u;

volatile std::uint32_t& reg(std::uint32_t addr)
{
    return *reinterpret_cast<volatile std::uint32_t*>(addr);
}

bool mio_from_port_pin(::hephaestus::hal::gpio_port port, std::uint8_t pin, std::uint8_t* mio_out)
{
    if (port != ::hephaestus::hal::gpio_port::A || pin >= k_mio_count || mio_out == nullptr)
    {
        return false;
    }
    *mio_out = pin;
    return true;
}

void bank_bit(std::uint8_t mio, std::uint8_t* bank, std::uint8_t* bit)
{
    if (mio < 32u)
    {
        *bank = 0;
        *bit = mio;
    }
    else
    {
        *bank = 1;
        *bit = static_cast<std::uint8_t>(mio - 32u);
    }
}
} // namespace

namespace hephaestus
{
namespace hal
{
// ── output ───────────────────────────────────────────────────
void gpio_init(const gpio_config& config)
{
    std::uint8_t mio = 0;
    if (!mio_from_port_pin(config.port, config.pin, &mio))
    {
        return;
    }

    std::uint8_t bank = 0;
    std::uint8_t bit = 0;
    bank_bit(mio, &bank, &bit);
    const std::uint32_t mask = 1u << bit;
    const std::uint32_t dirm = k_gpio_base + k_dirm + static_cast<std::uint32_t>(bank) * 0x40u;
    const std::uint32_t oen = k_gpio_base + k_oen + static_cast<std::uint32_t>(bank) * 0x40u;

    if (config.mode == pin_mode::output)
    {
        reg(dirm) |= mask;
        reg(oen) |= mask;
    }
    else if (config.mode == pin_mode::input)
    {
        reg(oen) &= ~mask;
        reg(dirm) &= ~mask;
    }
    // AF/Analog: leave pinmux to SLCR; do not touch DIRM here.
}

void gpio_set(gpio_port port, std::uint8_t pin)
{
    std::uint8_t mio = 0;
    if (!mio_from_port_pin(port, pin, &mio))
    {
        return;
    }
    std::uint8_t bank = 0;
    std::uint8_t bit = 0;
    bank_bit(mio, &bank, &bit);
    // MASK_DATA_LSW: upper 16 = mask (0=update), lower 16 = data. Use full bank DATA.
    const std::uint32_t data = k_gpio_base + k_data + static_cast<std::uint32_t>(bank) * 0x04u;
    reg(data) |= (1u << bit);
}

void gpio_clear(gpio_port port, std::uint8_t pin)
{
    std::uint8_t mio = 0;
    if (!mio_from_port_pin(port, pin, &mio))
    {
        return;
    }
    std::uint8_t bank = 0;
    std::uint8_t bit = 0;
    bank_bit(mio, &bank, &bit);
    const std::uint32_t data = k_gpio_base + k_data + static_cast<std::uint32_t>(bank) * 0x04u;
    reg(data) &= ~(1u << bit);
}

void gpio_toggle(gpio_port port, std::uint8_t pin)
{
    std::uint8_t mio = 0;
    if (!mio_from_port_pin(port, pin, &mio))
    {
        return;
    }
    std::uint8_t bank = 0;
    std::uint8_t bit = 0;
    bank_bit(mio, &bank, &bit);
    const std::uint32_t data = k_gpio_base + k_data + static_cast<std::uint32_t>(bank) * 0x04u;
    reg(data) ^= (1u << bit);
}

void gpio_reset_pin(gpio_port port, std::uint8_t pin)
{
    gpio_clear(port, pin);
}

// ── input ────────────────────────────────────────────────────
bool gpio_read(gpio_port port, std::uint8_t pin)
{
    std::uint8_t mio = 0;
    if (!mio_from_port_pin(port, pin, &mio))
    {
        return false;
    }
    std::uint8_t bank = 0;
    std::uint8_t bit = 0;
    bank_bit(mio, &bank, &bit);
    const std::uint32_t data_ro =
        k_gpio_base + k_data_ro + static_cast<std::uint32_t>(bank) * 0x04u;
    return (reg(data_ro) & (1u << bit)) != 0u;
}
} // namespace hal
} // namespace hephaestus
