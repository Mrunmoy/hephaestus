// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Mrunmoy <mrunmoy@gmail.com>

// STM32F207 OTG_FS device SoC adapter delegating to drivers::dwc2_device.

#include "hephaestus/hal/usb.hpp"

#include "hephaestus/hal/gpio.hpp"
#include "hephaestus/hal/platform_clock.hpp"
#include "hephaestus/hal/rcc.hpp"
#include "hephaestus/hal/usb_protocol_bridge.hpp"
#include "soc_env.hpp"

#include <type_traits>

namespace
{

class stm32f207_usb_hooks final : public hephaestus::drivers::dwc2_board_hooks
{
public:
    void prepare_device(hephaestus::core::mmio_bus& /*bus*/,
                        hephaestus::core::clock_gate* /*clocks*/) noexcept override
    {
        hephaestus::hal::rcc_enable_usb_fs_clock();
        hephaestus::hal::rcc_enable_gpio_clock(hephaestus::hal::gpio_port::A);

        hephaestus::hal::gpio_config pin{};
        pin.port = hephaestus::hal::gpio_port::A;
        pin.pin = 11;
        pin.mode = hephaestus::hal::pin_mode::alternate_function;
        pin.pull = hephaestus::hal::pull_mode::none;
        pin.speed = hephaestus::hal::output_speed::very_high;
        pin.alternate_function = 10;
        hephaestus::hal::gpio_init(pin);

        pin.pin = 12;
        hephaestus::hal::gpio_init(pin);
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

stm32f207_usb_hooks s_usb_hooks{};
hephaestus::drivers::dwc2_device s_usb_device{hephaestus::drivers::k_stm32f207_usb_fs_device_desc,
                                              hephaestus::soc::env(), s_usb_hooks};

static_assert(std::is_trivially_destructible_v<stm32f207_usb_hooks>);
static_assert(std::is_trivially_destructible_v<hephaestus::drivers::dwc2_device>);

} // namespace

namespace hephaestus::soc
{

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
