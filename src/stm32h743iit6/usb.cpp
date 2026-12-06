// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32H743 USB2 OTG_FS device SoC adapter delegating to drivers::dwc2_device.

#include "hephaestus/hal/usb.hpp"

#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/usb_protocol_bridge.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

class stm32h743_usb_hooks final : public hephaestus::drivers::dwc2_board_hooks
{
public:
    void prepare_device(hephaestus::core::mmio_bus& bus,
                        hephaestus::core::clock_gate* /*clocks*/) noexcept override
    {
        hephaestus::soc::prepare_usb2_fs_phy_and_pins(bus);
    }

    void disable_clocks(hephaestus::core::clock_gate* /*clocks*/) noexcept override
    {
        hephaestus::hal::rcc_disable_usb_fs_clock();
    }

    [[nodiscard]] std::uint32_t read_core_clock_hz() const noexcept override
    {
        return system_core_clock;
    }
};

stm32h743_usb_hooks s_usb_hooks{};
hephaestus::drivers::dwc2_device s_usb_device{hephaestus::drivers::k_stm32h743_usb2_fs_device_desc,
                                              hephaestus::soc::env(), s_usb_hooks};

static_assert(std::is_trivially_destructible_v<stm32h743_usb_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::dwc2_device>);

} // namespace

namespace hephaestus::soc
{

void prepare_usb2_fs_phy_and_pins(core::mmio_bus& bus) noexcept
{
    // External VDD33USB (PWR_CR3.USB33DEN=1, USBREGEN=0); bounded USB33RDY poll
    // is non-fatal on boards feeding VDD33USB externally (RM0433).
    constexpr std::uintptr_t k_pwr_base = 0x58024800U;
    constexpr std::uint32_t k_pwr_cr3 = 0x0CU;
    std::uint32_t cr3 = bus.read32(k_pwr_base, k_pwr_cr3);
    cr3 |= (1U << 24U);
    cr3 &= ~(1U << 25U);
    bus.write32(k_pwr_base, k_pwr_cr3, cr3);
    for (std::uint32_t i = 0U; i < 50000U; ++i)
    {
        if ((bus.read32(k_pwr_base, k_pwr_cr3) & (1U << 26U)) != 0U)
        {
            break;
        }
    }

    hal::rcc_enable_usb_fs_clock();
    hal::rcc_reset_peripheral(0x80U, 27U); // AHB1RSTR.USB2OTGFSRST
    [[maybe_unused]] const std::uint32_t sync =
        bus.read32(drivers::k_stm32h743_usb2_fs_device_desc.otg_base, 0x008U);

    hal::rcc_enable_gpio_clock(hal::gpio_port::A);
    hal::gpio_config pin{};
    pin.port = hal::gpio_port::A;
    pin.pin = 11U;
    pin.mode = hal::pin_mode::alternate_function;
    pin.pull = hal::pull_mode::none;
    pin.speed = hal::output_speed::very_high;
    pin.alternate_function = 10U;
    hal::gpio_init(pin);

    pin.pin = 12U;
    hal::gpio_init(pin);
}

drivers::dwc2_device& usb_device_driver() noexcept
{
    return s_usb_device;
}

} // namespace hephaestus::soc

namespace hephaestus
{
namespace hal
{

extern "C" void otg_fs_irq_handler()
{
    s_usb_device.handle_irq();
}

std::int32_t usb_device_init(const usb_device_config& config)
{
    return s_usb_device.init(config);
}

std::int32_t usb_device_start()
{
    return s_usb_device.start();
}

void usb_device_stop()
{
    s_usb_device.stop();
}

std::int32_t usb_device_poll_event(usb_device_event* out_event)
{
    return s_usb_device.poll_event(out_event);
}

std::int32_t usb_device_process_rx_fifo()
{
    return s_usb_device.process_rx_fifo();
}

bool usb_device_enumerated()
{
    return s_usb_device.enumerated();
}

bool usb_device_take_pending_setup(setup_packet* out)
{
    return s_usb_device.take_pending_setup(out);
}

std::int32_t usb_device_bulk_receive(std::uint8_t* buf, std::uint16_t max_len)
{
    return s_usb_device.bulk_receive_ep1(buf, max_len);
}

std::int32_t usb_device_bulk_transmit(const std::uint8_t* buf, std::uint16_t len)
{
    return s_usb_device.bulk_transmit_ep1(buf, len);
}

} // namespace hal
} // namespace hephaestus
